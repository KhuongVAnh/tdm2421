#include "net/tdm_net_worker.h"

#if defined(TDM_ENABLE_EG800K)

#include <esp_system.h>
#include <string.h>
#include "c2/c2_bridge.h"
#include "core/debug.h"
#include "core/parameters.h"
#include "core/tdm_config.h"
#include "mavlink/fc_mavlink.h"
#include "modem/eg800k_gnss.h"
#include "modem/eg800k_modem.h"
#include "mqtt/mqtt_packet.h"
#include "rid/gnss_store.h"
#include "rid/rid_json_builder.h"

// Chu kỳ cập nhật cường độ sóng LTE RSSI/CSQ & kiểm tra IP PDP (10 giây/lần).
static const uint32_t SIGNAL_REFRESH_INTERVAL_MS = 10000;

TDM2421NetWorker tdm_net_worker;

const char *TDM2421NetWorker::mapResetReason(int reason_code)
{
    switch ((esp_reset_reason_t)reason_code) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT_PIN";
    case ESP_RST_SW:        return "SW_RESET";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
    }
}

TDM2421DiagGpsPoint TDM2421NetWorker::captureDiagGps()
{
    TDM2421DiagGpsPoint pt {};
    TDM2421GnssRecord rec {};
    const TDM2421GnssSource src = tdm2421_gnss.selectActive(rec, millis());
    if (src != TDM2421GnssSource::NONE && rec.valid) {
        pt.valid = true;
        pt.lat = rec.latitude;
        pt.lon = rec.longitude;
        pt.alt = rec.altitude_msl_m;
    }
    return pt;
}

void TDM2421NetWorker::begin()
{
    snapshot_mutex_ = xSemaphoreCreateMutex();
    pub_mutex_ = xSemaphoreCreateMutex();

    tdm_config.begin();
    const char *rst_str = mapResetReason((int)esp_reset_reason());
    net_diag_.begin(tdm_config.bootId(), rst_str);
    tdmDebugPrintf(1, "[DIAG] boot_id=%lu reset_reason=%s\r\n",
                   (unsigned long)net_diag_.bootId(), net_diag_.resetReason());

    eg800k_modem.begin(onMqttPublishEntry, this);

    // Chạy riêng một FreeRTOS task cho toàn bộ giao tiếp AT/TCP/MQTT để không bao giờ
    // làm nghẽn vòng lặp loop() xử lý UART1 MAVLink hay phát sóng Wi-Fi/BLE Beacon.
    xTaskCreate(taskEntry, "tdm_mqtt", 8192, this, 1, nullptr);
}

bool TDM2421NetWorker::isMqttConnected() const
{
    return mqtt_ok_ && eg800k_modem.isSocketOk();
}

void TDM2421NetWorker::markMqttDisconnected(const char *fallback_reason)
{
    const bool was_connected = mqtt_ok_;
    mqtt_ok_ = false;
    c2_subscribed_ = false;
    mqtt_liveness_.reset(millis());
    if (was_connected) {
        const Eg800kModemStatus mst = eg800k_modem.getStatus();
        const char *reason = (mst.lastDropReason[0] != '\0')
            ? mst.lastDropReason
            : ((fallback_reason != nullptr && fallback_reason[0] != '\0') ? fallback_reason : "socket_drop");
        net_diag_.onMqttDisconnected(millis(), reason, mst.rssiDbm, captureDiagGps());
        tdmDebugPrintf(1, "[DIAG] MQTT lost reason=%s rssi=%d dBm\r\n", reason, mst.rssiDbm);
    } else {
        net_diag_.resetInflightOnDisconnect();
    }
}

void TDM2421NetWorker::drainPubacks()
{
    uint16_t ack_pid = 0;
    while (eg800k_modem.takePuback(ack_pid)) {
        if (net_diag_.onPuback(ack_pid)) {
            tdmDebugPrintf(1, "[DIAG] PUBACK ok pid=%u pending=%u\r\n",
                           (unsigned)ack_pid, (unsigned)net_diag_.pendingCount());
        }
    }
}

// Đồng bộ trạng thái rớt socket/mạng từ modem sang cờ trạng thái phiên MQTT.
void TDM2421NetWorker::syncDropState()
{
    if (eg800k_modem.consumeSocketDropEvent() ||
        !eg800k_modem.isSocketOk() ||
        !eg800k_modem.isNetworkOk()) {
        markMqttDisconnected("socket_drop");
    }
}

// Cập nhật mốc RX thực tế từ Broker (PUBLISH uplink, PUBACK, PINGRESP) cho bộ kiểm tra liveness 2 chiều.
void TDM2421NetWorker::syncBrokerLiveness()
{
    const uint32_t now = millis();
    if (eg800k_modem.consumeBrokerRxActivity()) {
        mqtt_liveness_.onBrokerRx(now);
    }
    if (eg800k_modem.takePingresp()) {
        mqtt_liveness_.onPingResp(now);
    }
}

// Kiểm tra đường truyền 2 chiều với Broker:
//   1) Quá 10s không có gói nào từ Broker (hoặc quá 15s không gửi gói nào) -> gửi PINGREQ (2 byte).
//   2) Quá 5s sau khi gửi PINGREQ mà không nhận PINGRESP -> chủ động đóng TCP cũ để reconnect ngay.
void TDM2421NetWorker::checkMqttLiveness()
{
    if (!mqtt_ok_) {
        return;
    }
    syncBrokerLiveness();
    const uint32_t now = millis();
    if (mqtt_liveness_.isPingTimedOut(now)) {
        tdmDebugPrintln(1, "[RAW MQTT] PINGRESP timeout; closing stale TCP socket");
        eg800k_modem.closeTcp();
        (void)eg800k_modem.consumeSocketDropEvent();
        eg800k_modem.setDropReason("ping_timeout");
        eg800k_modem.setError("MQTT PINGRESP timeout");
        markMqttDisconnected("ping_timeout");
        return;
    }
    if (mqtt_liveness_.shouldSendPing(now)) {
        uint8_t pingreq[2];
        const size_t n = MqttPacket::encodePingReq(pingreq, sizeof(pingreq));
        if (n > 0 && eg800k_modem.rawTcpSend(pingreq, n, 500)) {
            mqtt_liveness_.onPingSent(millis());
            syncBrokerLiveness();
        } else {
            syncDropState();
            if (mqtt_ok_) {
                markMqttDisconnected("ping_send_fail");
            }
        }
    }
}

void TDM2421NetWorker::submit(const ODID_UAS_Data &uas, uint8_t wifi_channel)
{
    if (snapshot_mutex_ == nullptr || !uas.LocationValid) {
        return;
    }
    // Timeout 5ms đảm bảo loop() không bao giờ bị treo nếu task nền đang copy snapshot.
    if (xSemaphoreTake(snapshot_mutex_, pdMS_TO_TICKS(5)) == pdTRUE) {
        memcpy(&snapshot_, &uas, sizeof(snapshot_));
        snapshot_wifi_channel_ = wifi_channel;
        have_snapshot_ = true;
        xSemaphoreGive(snapshot_mutex_);
    }
}

void TDM2421NetWorker::taskEntry(void *arg)
{
    static_cast<TDM2421NetWorker *>(arg)->task();
}

void TDM2421NetWorker::onMqttPublishEntry(const char *topic, size_t topic_len,
                                           const uint8_t *payload, size_t payload_len, void *ctx)
{
    if (ctx != nullptr) {
        static_cast<TDM2421NetWorker *>(ctx)->handleMqttPublish(topic, topic_len, payload, payload_len);
    }
}

// Xử lý gói MQTT PUBLISH chiều Uplink (GCS/QGC -> Broker -> ESP32 -> FC):
// Kiểm tra đúng topic c2_rx_topic, tách từng frame MAVLink v1/v2 qua wire framer
// rồi đẩy vào hàng đợi uplink để loop() ghi nguyên vẹn xuống Serial1 cho FC.
void TDM2421NetWorker::handleMqttPublish(const char *topic, size_t topic_len,
                                         const uint8_t *payload, size_t payload_len)
{
    TDM2421Config cfg {};
    tdm_config.get(cfg);
    if (!cfg.c2_enable || topic == nullptr || payload == nullptr || payload_len == 0) {
        return;
    }
    const size_t expected_len = strlen(cfg.c2_rx_topic);
    if (topic_len != expected_len || memcmp(topic, cfg.c2_rx_topic, expected_len) != 0) {
        return;
    }

    uint8_t frame_buf[TDM2421_C2_MAX_FRAME_LEN] {};
    uint16_t frame_len = 0;
    uint16_t accepted = 0;
    for (size_t i = 0; i < payload_len; i++) {
        if (mavlink_parse_c2_uplink_byte(payload[i], frame_buf, frame_len)) {
            if (tdm2421_c2.pushUplinkFrame(frame_buf, frame_len, millis())) {
                accepted++;
            }
        }
    }
    if (accepted > 0) {
        tdmDebugPrintf(2, "[C2 RX] accepted=%u frames bytes=%u\r\n",
                       (unsigned)accepted, (unsigned)payload_len);
    }
}

bool TDM2421NetWorker::rawMqttConnect()
{
    TDM2421Config cfg {};
    tdm_config.get(cfg);

    uint8_t packet[272];
    const size_t pkt_len = MqttPacket::encodeConnect(
        cfg.mqtt_client, cfg.mqtt_user, cfg.mqtt_pass,
        TDM2421MqttLiveness::KEEPALIVE_SEC, packet, sizeof(packet));
    if (pkt_len == 0 || !eg800k_modem.rawTcpSend(packet, pkt_len, 1500)) {
        return false;
    }

    const uint32_t start = millis();
    while ((uint32_t)(millis() - start) < 5000U) {
        eg800k_modem.pumpRx();
        if (!eg800k_modem.isSocketOk()) break;
        uint8_t rc = 0xFF;
        if (eg800k_modem.takeConnack(rc)) {
            if (rc == 0x00) {
                tdmDebugPrintln(1, "[RAW MQTT] CONNACK accepted");
                return true;
            }
            tdmDebugPrintf(1, "[RAW MQTT] CONNACK rejected rc=0x%02X\r\n", (unsigned)rc);
            return false;
        }
        delay(2);
    }

    tdmDebugPrintln(1, "[RAW MQTT] CONNACK timeout");
    return false;
}

bool TDM2421NetWorker::rawMqttSubscribe(const char *topic, uint16_t packet_id)
{
    uint8_t packet[160];
    const size_t pkt_len = MqttPacket::encodeSubscribe(topic, packet_id, packet, sizeof(packet));
    if (pkt_len == 0 || !eg800k_modem.rawTcpSend(packet, pkt_len, 1500)) {
        return false;
    }

    const uint32_t start = millis();
    while ((uint32_t)(millis() - start) < 3000U) {
        eg800k_modem.pumpRx();
        if (!eg800k_modem.isSocketOk()) break;
        uint16_t ack_pid = 0;
        uint8_t rc = 0x80;
        if (eg800k_modem.takeSuback(ack_pid, rc)) {
            if (ack_pid == packet_id && rc != 0x80U) {
                tdmDebugPrintf(1, "[C2 MQTT] SUBACK ok topic='%s' qos=%u\r\n", topic, (unsigned)rc);
                return true;
            }
            tdmDebugPrintf(1, "[C2 MQTT] SUBACK rejected pid=%u rc=0x%02X\r\n",
                           (unsigned)ack_pid, (unsigned)rc);
            return false;
        }
        delay(2);
    }
    tdmDebugPrintln(1, "[C2 MQTT] SUBACK timeout");
    return false;
}

bool TDM2421NetWorker::rawMqttPublish(const char *topic, const uint8_t *payload, size_t payload_len)
{
    uint8_t packet[1460];
    const size_t pos = MqttPacket::encodePublish(topic, payload, payload_len, packet, sizeof(packet));
    if (pos == 0 || !eg800k_modem.rawTcpSend(packet, pos, 500)) {
        return false;
    }
    mqtt_liveness_.onTx(millis());
    return true;
}

/*
  Xả hàng đợi C2 Downlink (FC -> ESP32 -> MQTT Broker):
    1) Lật Ping-Pong buffer (swapDownlinkForSend) để lấy toàn bộ các frame MAVLink đã gom được
       trong lúc lệnh AT+QISEND trước đó đang bận, không chặn chiều nhận UART1 từ FC.
    2) Ràng buộc cốt lõi cho QGroundControl / bridge UDP:
       MỖI frame MAVLink phải được bọc thành 1 gói MQTT PUBLISH riêng biệt (1 PUBLISH = 1 MAVLink packet)
       để đầu nhận nhận đúng từng datagram đơn lẻ, tránh lỗi gộp nhiều gói MAVLink vào 1 gói UDP.
    3) Tối ưu băng thông AT UART0:
       Nhiều gói MQTT PUBLISH độc lập được xếp nối tiếp nhau trong cùng 1 buffer TCP <= 1460 B (1 MSS)
       để gửi đi chỉ bằng 1 lần giao dịch `AT+QISEND=0,<len>`, vừa đạt tốc độ cao vừa giữ nguyên ranh giới gói MQTT.
 */
bool TDM2421NetWorker::flushC2Downlink(const char *topic, uint32_t &pubs, uint32_t &frames, uint32_t &bytes)
{
    if (topic == nullptr || topic[0] == '\0') {
        return true;
    }
    if (tdm2421_c2.swapDownlinkForSend() == 0U) {
        return true;
    }

    const size_t topic_len = strlen(topic);
    uint8_t tcp_buf[1460];

    while (tdm2421_c2.peekSendFrameLen() > 0U) {
        size_t tcp_len = 0;
        uint32_t chunk_pubs = 0;
        uint32_t chunk_frames = 0;
        uint32_t chunk_bytes = 0;

        while (true) {
            const uint16_t next_len = tdm2421_c2.peekSendFrameLen();
            if (next_len == 0U) {
                break;
            }
            const size_t pkt_size = MqttPacket::publishPacketSize(topic_len, next_len);
            if (pkt_size == 0U || pkt_size > sizeof(tcp_buf)) {
                // Bỏ qua frame dị thường vượt quá kích thước 1 MSS TCP để không kẹt hàng đợi.
                uint8_t discard[TDM2421_C2_MAX_FRAME_LEN];
                uint16_t discard_len = 0;
                (void)tdm2421_c2.popSendFrame(discard, discard_len);
                continue;
            }
            if (tcp_len + pkt_size > sizeof(tcp_buf)) {
                // Đã đầy 1 chuyến QISEND (<= 1460 B), đẩy đi trước rồi quay lại lấy tiếp.
                break;
            }

            uint8_t frame_buf[TDM2421_C2_MAX_FRAME_LEN];
            uint16_t frame_len = 0;
            if (!tdm2421_c2.popSendFrame(frame_buf, frame_len)) {
                break;
            }
            const size_t written = MqttPacket::encodePublish(
                topic, frame_buf, frame_len, tcp_buf + tcp_len, sizeof(tcp_buf) - tcp_len);
            if (written == 0U) {
                break;
            }
            tcp_len += written;
            chunk_pubs++;
            chunk_frames++;
            chunk_bytes += frame_len;
        }

        if (tcp_len == 0U) {
            break;
        }
        if (!eg800k_modem.rawTcpSend(tcp_buf, tcp_len, 500)) {
            markMqttDisconnected("c2_send_fail");
            eg800k_modem.setError("C2 MQTT publish failed");
            return false;
        }
        mqtt_liveness_.onTx(millis());
        pubs += chunk_pubs;
        frames += chunk_frames;
        bytes += chunk_bytes;
        // Bơm luồng RX ngay giữa các đợt gửi để kịp thời đón các bản tin C2 Uplink (GCS -> FC) và PUBACK.
        eg800k_modem.pumpRx();
        syncBrokerLiveness();
        drainPubacks();
        syncDropState();
        if (!mqtt_ok_) {
            return false;
        }
    }
    return true;
}

bool TDM2421NetWorker::flushDiagEvents(const TDM2421Config &cfg)
{
    if (!mqtt_ok_ || !eg800k_modem.isSocketOk()) {
        return false;
    }
    const uint32_t now_mono = millis();
    if (!net_diag_.hasReadyToSend(now_mono)) {
        return true;
    }

    if (++mqtt_msg_id_ == 0U) {
        mqtt_msg_id_ = 1U;
    }

    char topic[128] {};
    char payload[640] {};
    uint16_t used_pid = 0;
    bool dup = false;
    if (!net_diag_.prepareFrontPublish(
            cfg.c2_tx_topic, g.uas_id, cfg.device_id,
            now_mono, eg800k_modem.nowUnixMs(), mqtt_msg_id_,
            topic, sizeof(topic), payload, sizeof(payload),
            used_pid, dup)) {
        return false;
    }

    uint8_t packet[840];
    const size_t pkt_len = MqttPacket::encodePublishEx(
        topic, (const uint8_t *)payload, strlen(payload),
        1U, true, dup, used_pid, packet, sizeof(packet));
    if (pkt_len == 0U || !eg800k_modem.rawTcpSend(packet, pkt_len, 500)) {
        markMqttDisconnected("diag_send_fail");
        eg800k_modem.setError("Diag MQTT publish failed");
        return false;
    }

    mqtt_liveness_.onTx(millis());
    net_diag_.markFrontSent(millis(), used_pid);
    tdmDebugPrintf(1, "[DIAG] sent QoS1 retain topic='%s' pid=%u dup=%u bytes=%u\r\n",
                   topic, (unsigned)used_pid, dup ? 1U : 0U, (unsigned)strlen(payload));
    eg800k_modem.pumpRx();
    syncBrokerLiveness();
    drainPubacks();
    syncDropState();
    return mqtt_ok_;
}

void TDM2421NetWorker::sendIdleHeartbeatIfNeeded(const TDM2421Config &cfg)
{
    if (!mqtt_ok_ || !eg800k_modem.isSocketOk()) {
        return;
    }
    const uint32_t now_mono = millis();
    const TDM2421C2Stats cst = tdm2421_c2.getStats();
    const bool c2_recently_active = cfg.c2_enable && cst.lastTxMs != 0U &&
                                    ((uint32_t)(now_mono - cst.lastTxMs) < SIGNAL_REFRESH_INTERVAL_MS);
    if (c2_recently_active) {
        return;
    }

    const Eg800kModemStatus mst = eg800k_modem.getStatus();
    char topic[128] {};
    char payload[256] {};
    if (!net_diag_.buildHeartbeat(
            cfg.c2_tx_topic, g.uas_id, cfg.device_id,
            now_mono, eg800k_modem.nowUnixMs(),
            mst.lteIp, mst.rssiDbm, mst.signalQualityCsq,
            topic, sizeof(topic), payload, sizeof(payload))) {
        return;
    }
    if (!rawMqttPublish(topic, (const uint8_t *)payload, strlen(payload))) {
        markMqttDisconnected("hb_send_fail");
    }
}

// Thiết lập mới phiên kết nối TCP + MQTT CONNECT + SUBSCRIBE topic C2 RX.
bool TDM2421NetWorker::ensureMQTT()
{
    if (mqtt_ok_ && eg800k_modem.isSocketOk()) {
        return true;
    }

    TDM2421Config cfg {};
    tdm_config.get(cfg);

    // Xóa backlog C2 cũ trước khi mở phiên mới để tránh dồn gói tin lỗi thời gửi bù lên GCS/FC.
    tdm2421_c2.clearDownlinkBacklog();
    tdm2421_c2.clearUplinkQueue();
    c2_subscribed_ = false;

    if (!eg800k_modem.rawTcpOpen(cfg.mqtt_host, cfg.mqtt_port)) {
        return false;
    }
    if (!rawMqttConnect()) {
        eg800k_modem.closeTcp();
        eg800k_modem.setError("Raw MQTT CONNECT failed");
        return false;
    }

    if (cfg.c2_enable && cfg.c2_rx_topic[0] != '\0') {
        if (++mqtt_msg_id_ == 0) mqtt_msg_id_ = 1;
        if (!rawMqttSubscribe(cfg.c2_rx_topic, mqtt_msg_id_)) {
            eg800k_modem.closeTcp();
            eg800k_modem.setError("C2 MQTT SUBSCRIBE failed");
            return false;
        }
        c2_subscribed_ = true;
    }

    // Lấy mức sóng hiện tại ngay lần kết nối đầu để bản tin BOOT/OUTAGE luôn có chỉ số RSSI thực.
    if (eg800k_modem.getStatus().signalQualityCsq == 99) {
        eg800k_modem.refreshSignal();
    }

    mqtt_ok_ = true;
    (void)eg800k_modem.consumeBrokerRxActivity();
    (void)eg800k_modem.takePingresp();
    mqtt_liveness_.reset(millis());
    eg800k_modem.setDropReason("");
    eg800k_modem.setError("");
    tdmDebugPrintln(1, "[RAW MQTT] connected");

    const Eg800kModemStatus mst = eg800k_modem.getStatus();
    net_diag_.onMqttConnected(millis(), mst.lteIp, mst.rssiDbm, mst.signalQualityCsq, captureDiagGps());
    flushDiagEvents(cfg);
    return true;
}

bool TDM2421NetWorker::publishSnapshot()
{
    ODID_UAS_Data uas {};
    uint8_t wifi_channel = 6;
    TDM2421Config cfg {};
    tdm_config.get(cfg);

    if (snapshot_mutex_ == nullptr ||
        xSemaphoreTake(snapshot_mutex_, pdMS_TO_TICKS(20)) != pdTRUE) {
        return false;
    }
    if (!have_snapshot_) {
        xSemaphoreGive(snapshot_mutex_);
        return true;
    }
    memcpy(&uas, &snapshot_, sizeof(uas));
    wifi_channel = snapshot_wifi_channel_;
    xSemaphoreGive(snapshot_mutex_);

    if (!uas.LocationValid) return true;

    const Eg800kModemStatus mst = eg800k_modem.getStatus();
    const uint32_t millis_now = millis();
    const uint32_t time_delta_ms = (uint32_t)(millis_now - eg800k_modem.millisBase());
    const uint64_t ts = mst.timeOk ? (eg800k_modem.unixBaseMs() + time_delta_ms) : 0;
    msg_count_++;

    char payload[1024];
    const int n = RidJsonBuilder::buildP3000mPayload(
        uas, cfg.device_id, cfg.bandwidth, cfg.version, wifi_channel,
        mst.rssiDbm, mst.signalQualityCsq, msg_count_, ts, payload, sizeof(payload));
    if (n <= 0) {
        eg800k_modem.setError("JSON buffer overflow");
        tdmDebugPrintln(1, "[MQTT] JSON buffer overflow");
        return false;
    }

    tdmDebugPrintf(2, "[RAW MQTT] publish msgCnt=%lu bytes=%d\r\n",
                   (unsigned long)msg_count_, n);
    if (!rawMqttPublish(cfg.mqtt_topic, (const uint8_t *)payload, (size_t)n)) {
        markMqttDisconnected("rid_send_fail");
        eg800k_modem.setError("Raw MQTT publish failed");
        return false;
    }

    if (pub_mutex_ && xSemaphoreTake(pub_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        last_publish_ok_ms_ = millis();
        xSemaphoreGive(pub_mutex_);
    }
    eg800k_modem.setError("");

#if TDM2421_DEBUG_LEVEL > 0
    static uint32_t status_last_ms = 0;
    static uint32_t status_last_count = 0;
    const uint32_t status_now_ms = millis();
    if (status_last_ms == 0) {
        status_last_ms = status_now_ms;
        status_last_count = msg_count_;
    } else if ((uint32_t)(status_now_ms - status_last_ms) >= 1000U) {
        const uint32_t dt = (uint32_t)(status_now_ms - status_last_ms);
        const uint32_t dn = (uint32_t)(msg_count_ - status_last_count);
        const float hz = dt > 0 ? ((float)dn * 1000.0f / (float)dt) : 0.0f;
        status_last_ms = status_now_ms;
        status_last_count = msg_count_;

        TDM2421GNSSFix status_gnss {};
        const bool status_gnss_valid = eg800k_gnss.getLatestFix(status_gnss, 10000);

        char gnss_text[64];
        if (!status_gnss_valid) {
            snprintf(gnss_text, sizeof(gnss_text), "NO_FIX sats=%u", (unsigned)status_gnss.satellites);
        } else if (status_gnss.fix_type >= 3) {
            snprintf(gnss_text, sizeof(gnss_text), "3D sats=%u hdop=%.1f",
                     (unsigned)status_gnss.satellites, status_gnss.hdop);
        } else if (status_gnss.fix_type == 2) {
            snprintf(gnss_text, sizeof(gnss_text), "2D sats=%u hdop=%.1f",
                     (unsigned)status_gnss.satellites, status_gnss.hdop);
        } else {
            snprintf(gnss_text, sizeof(gnss_text), "SEARCH sats=%u", (unsigned)status_gnss.satellites);
        }

        tdmDebugPrintf(1,
            "[STATUS] MQTT=%.2fHz sent=%lu sendErr=%lu GNSS=%s LTE=%d dBm\r\n",
            hz, (unsigned long)msg_count_, (unsigned long)mst.rawSendError,
            gnss_text, mst.rssiDbm);

        tdmDebugPrintf(2,
            "[TIME DEBUG] unix_base=%llu millis_base=%lu millis_now=%lu delta=%lu ts=%llu bytes=%d sendOK=%lu\r\n",
            (unsigned long long)eg800k_modem.unixBaseMs(),
            (unsigned long)eg800k_modem.millisBase(),
            (unsigned long)millis_now,
            (unsigned long)time_delta_ms,
            (unsigned long long)ts, n,
            (unsigned long)mst.rawSendOk);
    }
#endif
    return true;
}

String TDM2421NetWorker::statusJson() const
{
    const Eg800kModemStatus mst = eg800k_modem.getStatus();
    uint32_t local_last_pub = last_publish_ok_ms_;
    if (pub_mutex_ && xSemaphoreTake(pub_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        local_last_pub = last_publish_ok_ms_;
        xSemaphoreGive(pub_mutex_);
    }

    TDM2421Config cfg {};
    tdm_config.get(cfg);

    String s = "{";
    s += "\"simReady\":" + String(mst.simReady ? "true" : "false") + ",";
    s += "\"lteRegistered\":" + String(mst.registered ? "true" : "false") + ",";
    s += "\"pdpActive\":" + String(mst.networkOk ? "true" : "false") + ",";
    s += "\"mqttConnected\":" + String(isMqttConnected() ? "true" : "false") + ",";
    s += "\"c2Subscribed\":" + String(c2_subscribed_ ? "true" : "false") + ",";
    s += "\"timeSynced\":" + String(mst.timeOk ? "true" : "false") + ",";
    s += "\"lteIp\":\"" + TDM2421ConfigStore::jsonEscape(mst.lteIp) + "\",";
    s += "\"rssiDbm\":" + String(mst.rssiDbm) + ",";
    s += "\"signalQuality\":" + String(mst.signalQualityCsq) + ",";
    s += "\"msgCnt\":" + String(msg_count_) + ",";
    s += "\"publishIntervalMs\":" + String(cfg.publish_interval_ms) + ",";
    s += "\"lastPublishAgeMs\":" + String(local_last_pub == 0 ? 0 : (millis() - local_last_pub)) + ",";
    s += "\"lastError\":\"" + TDM2421ConfigStore::jsonEscape(mst.lastError) + "\",";
    s += "\"broker\":\"" + TDM2421ConfigStore::jsonEscape(String(cfg.mqtt_host) + ":" + String(cfg.mqtt_port)) + "\",";
    s += "\"topic\":\"" + TDM2421ConfigStore::jsonEscape(cfg.mqtt_topic) + "\",";
    s += "\"c2TxTopic\":\"" + TDM2421ConfigStore::jsonEscape(cfg.c2_tx_topic) + "\",";
    s += "\"c2RxTopic\":\"" + TDM2421ConfigStore::jsonEscape(cfg.c2_rx_topic) + "\",";
    s += "\"deviceId\":\"" + TDM2421ConfigStore::jsonEscape(cfg.device_id) + "\",";
    s += "\"uavSerial\":\"" + TDM2421ConfigStore::jsonEscape(cfg.uav_serial) + "\",";
    s += "\"bootId\":" + String(net_diag_.bootId()) + ",";
    s += "\"resetReason\":\"" + TDM2421ConfigStore::jsonEscape(net_diag_.resetReason()) + "\",";
    s += "\"outageCount\":" + String(net_diag_.outageCount()) + ",";
    s += "\"ipChangeCount\":" + String(net_diag_.ipChangeCount()) + ",";
    s += "\"diagPending\":" + String((unsigned int)net_diag_.pendingCount()) + ",";

    TDM2421GNSSFix gf {};
    const bool gv = eg800k_gnss.getLatestFix(gf, 15000);
    s += "\"gnssValid\":" + String(gv ? "true" : "false") + ",";
    s += "\"gnssLat\":" + String(gf.latitude, 7) + ",";
    s += "\"gnssLon\":" + String(gf.longitude, 7) + ",";
    s += "\"gnssAlt\":" + String(gf.altitude_m, 1) + ",";
    s += "\"gnssSpeed\":" + String(gf.speed_mps, 2) + ",";
    s += "\"gnssCourse\":" + String(gf.course_deg, 1) + ",";
    s += "\"gnssEngineRunning\":" + String(eg800k_gnss.isEngineRunning() ? "true" : "false") + ",";
    s += "\"gnssHdop\":" + String(gf.hdop, 2) + ",";
    s += "\"gnssPdop\":" + String(gf.pdop, 2) + ",";
    s += "\"gnssVdop\":" + String(gf.vdop, 2) + ",";
    s += "\"gnssDopValid\":" + String(gf.dop_valid ? "true" : "false") + ",";
    s += "\"gnssFixType\":" + String(gf.fix_type) + ",";
    const String fixText = gf.fix_type == 3 ? "3D FIX" : (gf.fix_type == 2 ? "2D FIX" : "NO FIX");
    s += "\"gnssFixText\":\"" + fixText + "\",";
    s += "\"gnssSatellites\":" + String(gf.satellites) + ",";
    s += "\"gnssSatellitesUsed\":" + String(gf.satellites_used) + ",";
    s += "\"gnssCourseValid\":" + String(gf.course_valid ? "true" : "false") + ",";
    s += "\"gnssUtc\":\"" + TDM2421ConfigStore::jsonEscape(gf.utc) + "\",";
    s += "\"gnssDate\":\"" + TDM2421ConfigStore::jsonEscape(gf.date) + "\",";
    s += "\"gnssAgeMs\":" + String(gf.age_ms);
    s += "}";
    return s;
}

// Vòng lặp điều phối chính của FreeRTOS task "tdm_mqtt".
void TDM2421NetWorker::task()
{
    // Chờ hệ thống nguồn và modem EG800K ổn định sau khi cấp điện.
    delay(1000);

    uint32_t last_reconnect = 0;
    uint32_t last_publish = 0;
    uint32_t last_time_sync = 0;
    uint32_t last_signal = 0;
    uint32_t last_gnss = 0;
    uint32_t last_modem_probe = 0;
    bool modem_seen = false;

    for (;;) {
        const uint32_t now = millis();

        // Nếu người dùng vừa lưu cấu hình mới qua Web UI, chủ động ngắt phiên hiện tại để kết nối lại.
        if (tdm_config.consumeReconfigureRequested()) {
            eg800k_modem.disconnectForReconfigure();
            markMqttDisconnected("reconfigure");
        }

        TDM2421Config cfg {};
        tdm_config.get(cfg);

        // Dò tìm modem EG800K trên UART0 và bật ngay bộ thu GNSS nội bộ ngay cả khi chưa có SIM/4G.
        if (!modem_seen && now - last_modem_probe >= 5000UL) {
            last_modem_probe = now;
            modem_seen = eg800k_modem.probeReady();
            if (modem_seen) eg800k_gnss.ensureRunning(eg800k_modem);
        }

        syncDropState();

        // Nhánh mất kết nối LTE hoặc MQTT: vẫn duy trì đọc GNSS dự phòng (1.5s/lần) cho Wi-Fi/BLE RID,
        // đồng thời thử khôi phục mạng & phiên MQTT theo chu kỳ reconnect_interval_ms.
        if (!eg800k_modem.isNetworkOk() || !mqtt_ok_) {
            if (modem_seen && now - last_gnss >= 1500UL) {
                last_gnss = now;
                eg800k_gnss.refresh(eg800k_modem, false);
            }
            if (now - last_reconnect >= cfg.reconnect_interval_ms) {
                last_reconnect = now;
                if (!modem_seen) {
                    modem_seen = eg800k_modem.probeReady();
                    if (!modem_seen) {
                        delay(1000);
                        continue;
                    }
                    eg800k_gnss.ensureRunning(eg800k_modem);
                }
                if (!eg800k_modem.ensureNetwork(cfg.apn)) {
                    delay(100);
                    continue;
                }
                if (!eg800k_modem.isTimeSynced()) {
                    eg800k_modem.syncTime();
                }
                ensureMQTT();
            }
            delay(20);
            continue;
        }

        // Đồng bộ lại mốc thời gian thực mạng di động (AT+QLTS=2) mỗi 1 giờ để khử trôi thạch anh millis().
        if (!eg800k_modem.isTimeSynced() || now - last_time_sync >= 3600000UL) {
            if (eg800k_modem.syncTime()) {
                last_time_sync = now;
            }
        }

        // Đọc và phân tách luồng URC/MQTT đến từ broker trước khi thực hiện chu kỳ gửi.
        eg800k_modem.pumpRx();
        syncBrokerLiveness();
        drainPubacks();
        syncDropState();
        if (!mqtt_ok_) {
            delay(5);
            continue;
        }

        // Ưu tiên 1: xả tức thì các frame MAVLink C2 (1 frame = 1 MQTT PUBLISH).
        static uint32_t c2_stat_last_ms = 0;
        static uint32_t c2_stat_pubs = 0;
        static uint32_t c2_stat_frames = 0;
        static uint32_t c2_stat_bytes = 0;
        if (cfg.c2_enable && cfg.c2_tx_topic[0] != '\0') {
            flushC2Downlink(cfg.c2_tx_topic, c2_stat_pubs, c2_stat_frames, c2_stat_bytes);
        }

        // Ưu tiên 1.5: xả sự kiện chẩn đoán BOOT / OUTAGE / IP_CHANGE (QoS 1, Retain = 1, không chặn).
        if (mqtt_ok_ && net_diag_.hasReadyToSend(millis())) {
            flushDiagEvents(cfg);
        }

#if TDM2421_DEBUG_LEVEL > 0 && !TDM2421_ENABLE_RID
        if (c2_stat_last_ms == 0) {
            c2_stat_last_ms = now;
        } else if ((uint32_t)(now - c2_stat_last_ms) >= 1000U) {
            const uint32_t dt = (uint32_t)(now - c2_stat_last_ms);
            const float pub_hz = dt > 0 ? ((float)c2_stat_pubs * 1000.0f / (float)dt) : 0.0f;
            const TDM2421C2Stats cst = tdm2421_c2.getStats();
            const Eg800kModemStatus mst = eg800k_modem.getStatus();
            tdmDebugPrintf(1,
                "[C2 STAT] pub=%.1fHz (%lu frames, %lu B/s) rx=%lu txDrop=%lu sendErr=%lu\r\n",
                pub_hz,
                (unsigned long)c2_stat_frames,
                (unsigned long)(dt > 0 ? (c2_stat_bytes * 1000UL / dt) : 0UL),
                (unsigned long)cst.rxFrames,
                (unsigned long)cst.txDropped,
                (unsigned long)mst.rawSendError);
            c2_stat_last_ms = now;
            c2_stat_pubs = 0;
            c2_stat_frames = 0;
            c2_stat_bytes = 0;
        }
#else
        (void)c2_stat_last_ms; (void)c2_stat_pubs; (void)c2_stat_frames; (void)c2_stat_bytes;
#endif

#if TDM2421_ENABLE_RID
        // Ưu tiên 2: publish JSON Remote ID theo chu kỳ deadline định sẵn.
        if ((uint32_t)(now - last_publish) >= cfg.publish_interval_ms) {
            if (last_publish == 0 || (uint32_t)(now - last_publish) >= 2U * cfg.publish_interval_ms) {
                last_publish = now;
            } else {
                last_publish += cfg.publish_interval_ms;
            }
            publishSnapshot();
            eg800k_modem.pumpRx();
            syncBrokerLiveness();
            drainPubacks();
            syncDropState();
        }
#else
        (void)last_publish;
#endif

        // Kiểm tra sống/chết 2 chiều với Broker (PINGREQ khi quá 10s không có RX, timeout 5s chờ PINGRESP).
        checkMqttLiveness();
        if (!mqtt_ok_) {
            delay(5);
            continue;
        }

        // Warm-lock thông minh cho EG800K GNSS (10s khi FC GPS tươi, 1.5s khi fallback).
        const uint32_t gnss_period_ms = mav_location_fresh_ ? 10000UL : 1500UL;
        if (modem_seen && (uint32_t)(now - last_gnss) >= gnss_period_ms) {
            last_gnss = now;
            eg800k_gnss.refresh(eg800k_modem, mav_location_fresh_);
        }

        if (now - last_signal >= SIGNAL_REFRESH_INTERVAL_MS) {
            last_signal = now;
            eg800k_modem.refreshSignal();
            if (eg800k_modem.refreshPdpIp()) {
                const Eg800kModemStatus mst = eg800k_modem.getStatus();
                const bool ip_changed = net_diag_.observeIpWhileConnected(
                    millis(), mst.lteIp, mst.rssiDbm, mst.signalQualityCsq, captureDiagGps());
                if (ip_changed && mqtt_ok_) {
                    // Sự kiện IP_CHANGE đã được lưu vào hàng đợi RAM QoS 1; đóng ngay socket TCP cũ
                    // để mở phiên mới trên IP mới rồi đẩy báo cáo lên Broker qua socket mới.
                    tdmDebugPrintf(1, "[RAW MQTT] LTE IP changed to %s; closing stale TCP socket\r\n", mst.lteIp);
                    eg800k_modem.closeTcp();
                    (void)eg800k_modem.consumeSocketDropEvent();
                    eg800k_modem.setDropReason("ip_changed");
                    eg800k_modem.setError("LTE IP changed; reconnecting");
                    markMqttDisconnected("ip_changed");
                } else if (mqtt_ok_) {
                    sendIdleHeartbeatIfNeeded(cfg);
                }
            } else {
                syncDropState();
            }
        }

        // Nếu trong Ping-Pong buffer đã có thêm byte MAVLink C2 mới đến lúc vừa gửi xong,
        // chỉ nhường CPU nhanh (taskYIELD) thay vì ngủ 1ms để giảm tối đa độ trễ C2.
        if (cfg.c2_enable && tdm2421_c2.downlinkBytes() > 0U) {
            taskYIELD();
        } else {
            delay(1);
        }
    }
}

#endif // TDM_ENABLE_EG800K
