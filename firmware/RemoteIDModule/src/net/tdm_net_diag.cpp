#include "net/tdm_net_diag.h"

#if !defined(ARDUINO) || defined(TDM_ENABLE_EG800K)

#include <stdio.h>
#include <string.h>

static void copySafe(char *dst, size_t dst_cap, const char *src)
{
    if (dst == nullptr || dst_cap == 0U) {
        return;
    }
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    size_t n = strlen(src);
    if (n >= dst_cap) {
        n = dst_cap - 1U;
    }
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static void jsonEscapeInto(const char *src, char *dst, size_t dst_cap)
{
    if (dst == nullptr || dst_cap == 0U) {
        return;
    }
    size_t out = 0;
    if (src != nullptr) {
        for (size_t i = 0; src[i] != '\0' && out + 2U < dst_cap; ++i) {
            const char c = src[i];
            if (c == '"' || c == '\\') {
                if (out + 3U >= dst_cap) break;
                dst[out++] = '\\';
                dst[out++] = c;
            } else if ((unsigned char)c >= 0x20U) {
                dst[out++] = c;
            }
        }
    }
    dst[out] = '\0';
}

static void formatGpsJson(const TDM2421DiagGpsPoint &g, char *out, size_t out_cap)
{
    if (!g.valid) {
        snprintf(out, out_cap, "{\"valid\":false}");
        return;
    }
    snprintf(out, out_cap, "{\"valid\":true,\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.1f}",
             g.lat, g.lon, g.alt);
}

void TDM2421NetDiag::begin(uint32_t boot_id, const char *reset_reason)
{
    boot_id_ = (boot_id > 0U) ? boot_id : 1U;
    next_seq_ = 1U;
    copySafe(reset_reason_, sizeof(reset_reason_),
             (reset_reason != nullptr && reset_reason[0] != '\0') ? reset_reason : "UNKNOWN");
    current_ip_[0] = '\0';
    ever_connected_ = false;
    in_outage_ = false;
    outage_lost_mono_ms_ = 0;
    outage_drop_reason_[0] = '\0';
    outage_lost_rssi_ = 0;
    memset(&outage_lost_gps_, 0, sizeof(outage_lost_gps_));
    outage_count_ = 0;
    ip_change_count_ = 0;
    head_ = 0;
    tail_ = 0;
    count_ = 0;
}

void TDM2421NetDiag::enqueueEvent(const TDM2421DiagEvent &ev)
{
    if (count_ >= TDM2421_DIAG_QUEUE_CAP) {
        // Nếu hàng đợi đầy do mất ACK kéo dài: ưu tiên giữ lại sự kiện BOOT ở đầu hàng đợi (nếu có)
        // và loại bỏ sự kiện cũ nhất kế tiếp để nhường chỗ cho sự kiện mới nhất.
        if (queue_[head_].type == TDM2421DiagEventType::BOOT && count_ > 1U) {
            const size_t second = (head_ + 1U) % TDM2421_DIAG_QUEUE_CAP;
            queue_[second] = queue_[head_];
            head_ = second;
            count_--;
        } else {
            head_ = (head_ + 1U) % TDM2421_DIAG_QUEUE_CAP;
            count_--;
        }
    }

    TDM2421DiagEvent copy = ev;
    copy.boot_id = boot_id_;
    copy.seq = next_seq_++;
    copy.inflight_pid = 0;
    copy.last_send_mono_ms = 0;
    copy.sent_once = false;

    queue_[tail_] = copy;
    tail_ = (tail_ + 1U) % TDM2421_DIAG_QUEUE_CAP;
    count_++;
}

void TDM2421NetDiag::resetInflightOnDisconnect()
{
    for (size_t i = 0; i < count_; ++i) {
        const size_t idx = (head_ + i) % TDM2421_DIAG_QUEUE_CAP;
        queue_[idx].inflight_pid = 0;
    }
}

void TDM2421NetDiag::onMqttDisconnected(uint32_t now_mono_ms,
                                        const char *drop_reason,
                                        int rssi_dbm,
                                        const TDM2421DiagGpsPoint &gps)
{
    resetInflightOnDisconnect();

    if (!ever_connected_) {
        return;
    }
    // Chỉ chốt mốc bắt đầu mất sóng ở lần rớt đầu tiên; các lần thử reconnect thất bại tiếp theo
    // không được ghi đè mất mốc thời gian rớt mạng gốc.
    if (!in_outage_) {
        in_outage_ = true;
        outage_lost_mono_ms_ = now_mono_ms;
        copySafe(outage_drop_reason_, sizeof(outage_drop_reason_),
                 (drop_reason != nullptr && drop_reason[0] != '\0') ? drop_reason : "unknown");
        outage_lost_rssi_ = rssi_dbm;
        outage_lost_gps_ = gps;
    }
}

void TDM2421NetDiag::onMqttConnected(uint32_t now_mono_ms,
                                     const char *current_ip,
                                     int rssi_dbm,
                                     int csq,
                                     const TDM2421DiagGpsPoint &gps)
{
    resetInflightOnDisconnect();

    const char *safe_ip = (current_ip != nullptr) ? current_ip : "";

    if (!ever_connected_) {
        ever_connected_ = true;
        if (safe_ip[0] != '\0') {
            copySafe(current_ip_, sizeof(current_ip_), safe_ip);
        }

        TDM2421DiagEvent boot_ev {};
        boot_ev.type = TDM2421DiagEventType::BOOT;
        boot_ev.mono_start_ms = 0U;
        boot_ev.mono_end_ms = now_mono_ms;
        boot_ev.duration_ms = now_mono_ms;
        boot_ev.rssi_1_dbm = rssi_dbm;
        boot_ev.csq = csq;
        copySafe(boot_ev.reason, sizeof(boot_ev.reason), reset_reason_);
        copySafe(boot_ev.new_ip, sizeof(boot_ev.new_ip), current_ip_);
        boot_ev.gps_1 = gps;
        enqueueEvent(boot_ev);
        return;
    }

    const bool had_outage = in_outage_;
    if (in_outage_) {
        in_outage_ = false;
        outage_count_++;

        TDM2421DiagEvent out_ev {};
        out_ev.type = TDM2421DiagEventType::OUTAGE;
        out_ev.mono_start_ms = outage_lost_mono_ms_;
        out_ev.mono_end_ms = now_mono_ms;
        out_ev.duration_ms = (uint32_t)(now_mono_ms - outage_lost_mono_ms_);
        out_ev.rssi_1_dbm = outage_lost_rssi_;
        out_ev.rssi_2_dbm = rssi_dbm;
        out_ev.csq = csq;
        copySafe(out_ev.reason, sizeof(out_ev.reason), outage_drop_reason_);
        copySafe(out_ev.old_ip, sizeof(out_ev.old_ip), current_ip_);
        copySafe(out_ev.new_ip, sizeof(out_ev.new_ip), safe_ip[0] != '\0' ? safe_ip : current_ip_);
        out_ev.gps_1 = outage_lost_gps_;
        out_ev.gps_2 = gps;
        enqueueEvent(out_ev);
    }

    if (safe_ip[0] != '\0') {
        if (current_ip_[0] == '\0') {
            copySafe(current_ip_, sizeof(current_ip_), safe_ip);
        } else if (strcmp(current_ip_, safe_ip) != 0) {
            ip_change_count_++;

            TDM2421DiagEvent ip_ev {};
            ip_ev.type = TDM2421DiagEventType::IP_CHANGE;
            ip_ev.mono_start_ms = now_mono_ms;
            ip_ev.mono_end_ms = now_mono_ms;
            ip_ev.duration_ms = 0U;
            ip_ev.rssi_1_dbm = rssi_dbm;
            ip_ev.csq = csq;
            copySafe(ip_ev.reason, sizeof(ip_ev.reason), had_outage ? "after_outage" : "reconnect_change");
            copySafe(ip_ev.old_ip, sizeof(ip_ev.old_ip), current_ip_);
            copySafe(ip_ev.new_ip, sizeof(ip_ev.new_ip), safe_ip);
            ip_ev.gps_1 = gps;
            enqueueEvent(ip_ev);

            copySafe(current_ip_, sizeof(current_ip_), safe_ip);
        }
    }
}

bool TDM2421NetDiag::observeIpWhileConnected(uint32_t now_mono_ms,
                                             const char *current_ip,
                                             int rssi_dbm,
                                             int csq,
                                             const TDM2421DiagGpsPoint &gps)
{
    if (!ever_connected_ || current_ip == nullptr || current_ip[0] == '\0') {
        return false;
    }
    if (current_ip_[0] == '\0') {
        copySafe(current_ip_, sizeof(current_ip_), current_ip);
        return false;
    }
    if (strcmp(current_ip_, current_ip) != 0) {
        ip_change_count_++;

        TDM2421DiagEvent ip_ev {};
        ip_ev.type = TDM2421DiagEventType::IP_CHANGE;
        ip_ev.mono_start_ms = now_mono_ms;
        ip_ev.mono_end_ms = now_mono_ms;
        ip_ev.duration_ms = 0U;
        ip_ev.rssi_1_dbm = rssi_dbm;
        ip_ev.csq = csq;
        copySafe(ip_ev.reason, sizeof(ip_ev.reason), "live_change");
        copySafe(ip_ev.old_ip, sizeof(ip_ev.old_ip), current_ip_);
        copySafe(ip_ev.new_ip, sizeof(ip_ev.new_ip), current_ip);
        ip_ev.gps_1 = gps;
        enqueueEvent(ip_ev);

        copySafe(current_ip_, sizeof(current_ip_), current_ip);
        return true;
    }
    return false;
}

bool TDM2421NetDiag::hasReadyToSend(uint32_t now_mono_ms, uint32_t retry_timeout_ms) const
{
    if (count_ == 0U) {
        return false;
    }
    const TDM2421DiagEvent &front = queue_[head_];
    if (front.inflight_pid == 0U) {
        return true;
    }
    return (uint32_t)(now_mono_ms - front.last_send_mono_ms) >= retry_timeout_ms;
}

uint64_t TDM2421NetDiag::monoToUnixMs(uint32_t target_mono_ms, uint32_t now_mono_ms, uint64_t now_unix_ms)
{
    if (now_unix_ms == 0ULL) {
        return 0ULL;
    }
    const uint32_t age_ms = (uint32_t)(now_mono_ms - target_mono_ms);
    return (now_unix_ms > (uint64_t)age_ms) ? (now_unix_ms - (uint64_t)age_ms) : 0ULL;
}

void TDM2421NetDiag::resolveRidAndTopic(const char *c2_tx_topic,
                                        const char *uas_id,
                                        const char *device_id,
                                        const char *subtopic,
                                        char *out_rid,
                                        size_t out_rid_cap,
                                        char *out_topic,
                                        size_t out_topic_cap)
{
    const char *fallback_rid =
        (uas_id != nullptr && uas_id[0] != '\0') ? uas_id :
        ((device_id != nullptr && device_id[0] != '\0') ? device_id : "TDM2421");
    const char *safe_sub = (subtopic != nullptr && subtopic[0] != '\0') ? subtopic : "boot";

    if (c2_tx_topic != nullptr && c2_tx_topic[0] != '\0') {
        const size_t len = strlen(c2_tx_topic);
        if (len > 3U && strcmp(c2_tx_topic + len - 3U, "/tx") == 0) {
            const size_t prefix_len = len - 3U;
            // Tách tên RID là phần tử cuối ngay trước "/tx"
            const char *last_slash = nullptr;
            for (size_t i = 0; i < prefix_len; ++i) {
                if (c2_tx_topic[i] == '/') {
                    last_slash = c2_tx_topic + i;
                }
            }
            if (last_slash != nullptr && (size_t)((c2_tx_topic + prefix_len) - (last_slash + 1)) > 0U) {
                const size_t rid_len = (size_t)((c2_tx_topic + prefix_len) - (last_slash + 1));
                if (out_rid != nullptr && out_rid_cap > 0U) {
                    const size_t cp = (rid_len < out_rid_cap - 1U) ? rid_len : (out_rid_cap - 1U);
                    memcpy(out_rid, last_slash + 1, cp);
                    out_rid[cp] = '\0';
                }
                if (out_topic != nullptr && out_topic_cap > 0U) {
                    snprintf(out_topic, out_topic_cap, "%.*s/event/%s",
                             (int)prefix_len, c2_tx_topic, safe_sub);
                }
                return;
            }
        }
    }

    copySafe(out_rid, out_rid_cap, fallback_rid);
    if (out_topic != nullptr && out_topic_cap > 0U) {
        snprintf(out_topic, out_topic_cap, "p3000m/c2/%s/event/%s", fallback_rid, safe_sub);
    }
}

bool TDM2421NetDiag::prepareFrontPublish(const char *c2_tx_topic,
                                         const char *uas_id,
                                         const char *device_id,
                                         uint32_t now_mono_ms,
                                         uint64_t now_unix_ms,
                                         uint16_t next_packet_id,
                                         char *out_topic,
                                         size_t out_topic_cap,
                                         char *out_payload,
                                         size_t out_payload_cap,
                                         uint16_t &used_packet_id,
                                         bool &out_dup)
{
    if (count_ == 0U || out_topic == nullptr || out_payload == nullptr) {
        return false;
    }

    const TDM2421DiagEvent &ev = queue_[head_];
    used_packet_id = (ev.inflight_pid != 0U) ? ev.inflight_pid : ((next_packet_id != 0U) ? next_packet_id : 1U);
    out_dup = ev.sent_once;

    const char *sub = (ev.type == TDM2421DiagEventType::BOOT) ? "boot" :
                      ((ev.type == TDM2421DiagEventType::OUTAGE) ? "outage" : "ip");
    char rid_raw[32] {};
    resolveRidAndTopic(c2_tx_topic, uas_id, device_id, sub,
                       rid_raw, sizeof(rid_raw), out_topic, out_topic_cap);

    char rid_esc[48] {};
    char reason_esc[40] {};
    char old_ip_esc[48] {};
    char new_ip_esc[48] {};
    jsonEscapeInto(rid_raw, rid_esc, sizeof(rid_esc));
    jsonEscapeInto(ev.reason, reason_esc, sizeof(reason_esc));
    jsonEscapeInto(ev.old_ip, old_ip_esc, sizeof(old_ip_esc));
    jsonEscapeInto(ev.new_ip, new_ip_esc, sizeof(new_ip_esc));

    char gps1_buf[96] {};
    char gps2_buf[96] {};
    formatGpsJson(ev.gps_1, gps1_buf, sizeof(gps1_buf));
    formatGpsJson(ev.gps_2, gps2_buf, sizeof(gps2_buf));

    const uint64_t start_ts_ms = monoToUnixMs(ev.mono_start_ms, now_mono_ms, now_unix_ms);
    const uint64_t end_ts_ms = monoToUnixMs(ev.mono_end_ms, now_mono_ms, now_unix_ms);

    int n = 0;
    switch (ev.type) {
    case TDM2421DiagEventType::BOOT:
        n = snprintf(
            out_payload, out_payload_cap,
            "{\"v\":1,\"type\":\"BOOT\",\"rid\":\"%s\",\"boot_id\":%lu,\"seq\":%lu,"
            "\"reset_reason\":\"%s\",\"boot_ts_ms\":%llu,\"connected_ts_ms\":%llu,"
            "\"boot_to_net_ms\":%lu,\"uptime_ms\":%lu,\"end_mono_ms\":%lu,"
            "\"ip\":\"%s\",\"rssi_dbm\":%d,\"csq\":%d,\"gps\":%s}",
            rid_esc,
            (unsigned long)ev.boot_id,
            (unsigned long)ev.seq,
            reason_esc,
            (unsigned long long)start_ts_ms,
            (unsigned long long)end_ts_ms,
            (unsigned long)ev.duration_ms,
            (unsigned long)now_mono_ms,
            (unsigned long)ev.mono_end_ms,
            new_ip_esc,
            ev.rssi_1_dbm,
            ev.csq,
            gps1_buf);
        break;

    case TDM2421DiagEventType::OUTAGE:
        n = snprintf(
            out_payload, out_payload_cap,
            "{\"v\":1,\"type\":\"OUTAGE\",\"rid\":\"%s\",\"boot_id\":%lu,\"seq\":%lu,"
            "\"drop_reason\":\"%s\",\"lost_ts_ms\":%llu,\"recovered_ts_ms\":%llu,"
            "\"duration_ms\":%lu,\"uptime_ms\":%lu,\"start_mono_ms\":%lu,\"end_mono_ms\":%lu,"
            "\"old_ip\":\"%s\",\"ip\":\"%s\",\"rssi_lost_dbm\":%d,\"rssi_rec_dbm\":%d,"
            "\"csq\":%d,\"gps_lost\":%s,\"gps_rec\":%s}",
            rid_esc,
            (unsigned long)ev.boot_id,
            (unsigned long)ev.seq,
            reason_esc,
            (unsigned long long)start_ts_ms,
            (unsigned long long)end_ts_ms,
            (unsigned long)ev.duration_ms,
            (unsigned long)now_mono_ms,
            (unsigned long)ev.mono_start_ms,
            (unsigned long)ev.mono_end_ms,
            old_ip_esc,
            new_ip_esc,
            ev.rssi_1_dbm,
            ev.rssi_2_dbm,
            ev.csq,
            gps1_buf,
            gps2_buf);
        break;

    case TDM2421DiagEventType::IP_CHANGE:
        n = snprintf(
            out_payload, out_payload_cap,
            "{\"v\":1,\"type\":\"IP_CHANGE\",\"rid\":\"%s\",\"boot_id\":%lu,\"seq\":%lu,"
            "\"cause\":\"%s\",\"ts_ms\":%llu,\"uptime_ms\":%lu,\"end_mono_ms\":%lu,"
            "\"old_ip\":\"%s\",\"new_ip\":\"%s\",\"rssi_dbm\":%d,\"csq\":%d,\"gps\":%s}",
            rid_esc,
            (unsigned long)ev.boot_id,
            (unsigned long)ev.seq,
            reason_esc,
            (unsigned long long)end_ts_ms,
            (unsigned long)now_mono_ms,
            (unsigned long)ev.mono_end_ms,
            old_ip_esc,
            new_ip_esc,
            ev.rssi_1_dbm,
            ev.csq,
            gps1_buf);
        break;
    }

    return (n > 0 && (size_t)n < out_payload_cap);
}

void TDM2421NetDiag::markFrontSent(uint32_t now_mono_ms, uint16_t packet_id)
{
    if (count_ == 0U) {
        return;
    }
    TDM2421DiagEvent &ev = queue_[head_];
    ev.inflight_pid = packet_id;
    ev.last_send_mono_ms = now_mono_ms;
    ev.sent_once = true;
}

bool TDM2421NetDiag::onPuback(uint16_t packet_id)
{
    if (count_ == 0U || packet_id == 0U) {
        return false;
    }
    if (queue_[head_].inflight_pid != packet_id) {
        return false;
    }
    head_ = (head_ + 1U) % TDM2421_DIAG_QUEUE_CAP;
    count_--;
    return true;
}

bool TDM2421NetDiag::buildHeartbeat(const char *c2_tx_topic,
                                    const char *uas_id,
                                    const char *device_id,
                                    uint32_t now_mono_ms,
                                    uint64_t now_unix_ms,
                                    const char *current_ip,
                                    int rssi_dbm,
                                    int csq,
                                    char *out_topic,
                                    size_t out_topic_cap,
                                    char *out_payload,
                                    size_t out_payload_cap) const
{
    if (out_topic == nullptr || out_payload == nullptr) {
        return false;
    }
    char rid_raw[32] {};
    resolveRidAndTopic(c2_tx_topic, uas_id, device_id, "hb",
                       rid_raw, sizeof(rid_raw), out_topic, out_topic_cap);

    char rid_esc[48] {};
    char ip_esc[48] {};
    jsonEscapeInto(rid_raw, rid_esc, sizeof(rid_esc));
    jsonEscapeInto((current_ip != nullptr && current_ip[0] != '\0') ? current_ip : current_ip_,
                   ip_esc, sizeof(ip_esc));

    const int n = snprintf(
        out_payload, out_payload_cap,
        "{\"v\":1,\"type\":\"HB\",\"rid\":\"%s\",\"boot_id\":%lu,\"ts_ms\":%llu,"
        "\"uptime_ms\":%lu,\"ip\":\"%s\",\"rssi_dbm\":%d,\"csq\":%d}",
        rid_esc,
        (unsigned long)boot_id_,
        (unsigned long long)now_unix_ms,
        (unsigned long)now_mono_ms,
        ip_esc,
        rssi_dbm,
        csq);
    return (n > 0 && (size_t)n < out_payload_cap);
}

#endif // !ARDUINO || TDM_ENABLE_EG800K
