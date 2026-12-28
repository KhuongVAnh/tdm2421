#include "modem/eg800k_modem.h"

#if !defined(ARDUINO) || defined(TDM_ENABLE_EG800K)

#include <stdio.h>
#include <string.h>

#if defined(ARDUINO) && defined(TDM_ENABLE_EG800K)
#include "core/board_config.h"
#include "core/debug.h"
#endif

namespace Eg800kTimeParser {

// Công thức Howard Hinnant tính số ngày kể từ mốc Unix Epoch (1970-01-01) mà không cần mktime/timegm.
static int64_t daysFromCivil(int y, unsigned m, unsigned d)
{
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? (unsigned)-3 : 9U)) + 2U) / 5U + d - 1U;
    const unsigned doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return (int64_t)era * 146097LL + (int64_t)doe - 719468LL;
}

// Giải mã thời gian trạm gốc nhà mạng từ lệnh AT+QLTS=2 (múi giờ tzq tính theo đơn vị 15 phút, ví dụ +28 = UTC+7).
uint64_t parseQltsToUnixMs(const char *response)
{
    if (response == nullptr) return 0;
    const char *p = strstr(response, "+QLTS:");
    if (p == nullptr) return 0;
    const char *q1 = strchr(p, '"');
    if (q1 == nullptr) return 0;
    const char *q2 = strchr(q1 + 1, '"');
    if (q2 == nullptr) return 0;

    char buf[48] {};
    size_t len = (size_t)(q2 - (q1 + 1));
    if (len >= sizeof(buf)) len = sizeof(buf) - 1U;
    memcpy(buf, q1 + 1, len);
    buf[len] = '\0';

    int year = 0, mon = 0, day = 0, hour = 0, minute = 0, sec = 0, tzq = 0;
    char sign = '+';
    if (sscanf(buf, "%d/%d/%d,%d:%d:%d%c%d",
               &year, &mon, &day, &hour, &minute, &sec, &sign, &tzq) != 8) {
        return 0;
    }
    if (year < 2024 || year > 2100 || mon < 1 || mon > 12 || day < 1 || day > 31) {
        return 0;
    }

    const int64_t local_s = daysFromCivil(year, (unsigned)mon, (unsigned)day) * 86400LL +
                            (int64_t)hour * 3600LL + (int64_t)minute * 60LL + (int64_t)sec;
    int32_t tz_s = tzq * 15 * 60;
    if (sign == '-') tz_s = -tz_s;
    const int64_t utc_s = local_s - tz_s;
    return utc_s > 0 ? (uint64_t)utc_s * 1000ULL : 0;
}

} // namespace Eg800kTimeParser

namespace Eg800kIpParser {

bool parseQiactIp(const char *response, char *out_ip, size_t out_cap)
{
    if (out_ip != nullptr && out_cap > 0U) {
        out_ip[0] = '\0';
    }
    if (response == nullptr || out_ip == nullptr || out_cap < 8U) {
        return false;
    }

    const char *cur = response;
    while ((cur = strstr(cur, "+QIACT:")) != nullptr) {
        const char *line_end = strchr(cur, '\n');
        const size_t line_len = (line_end != nullptr) ? (size_t)(line_end - cur) : strlen(cur);
        char line[128] {};
        const size_t copy_len = (line_len < sizeof(line) - 1U) ? line_len : (sizeof(line) - 1U);
        memcpy(line, cur, copy_len);
        line[copy_len] = '\0';

        int cid = 0, state = 0, ctype = 0;
        if (sscanf(line, "+QIACT: %d,%d,%d", &cid, &state, &ctype) >= 2 && cid == 1 && state == 1) {
            const char *q1 = strchr(line, '"');
            const char *q2 = (q1 != nullptr) ? strchr(q1 + 1, '"') : nullptr;
            if (q1 != nullptr && q2 != nullptr) {
                if (q2 <= q1 + 1) {
                    out_ip[0] = '\0';
                    return false;
                }
                size_t ip_len = (size_t)(q2 - (q1 + 1));
                if (ip_len >= out_cap) {
                    ip_len = out_cap - 1U;
                }
                memcpy(out_ip, q1 + 1, ip_len);
                out_ip[ip_len] = '\0';
                if (strcmp(out_ip, "0.0.0.0") == 0) {
                    out_ip[0] = '\0';
                    return false;
                }
                return true;
            }
            return true;
        }
        cur = (line_end != nullptr) ? (line_end + 1) : (cur + line_len);
    }
    return false;
}

} // namespace Eg800kIpParser

#if defined(ARDUINO) && defined(TDM_ENABLE_EG800K)

Eg800kModem eg800k_modem;

template <size_t N>
static void copyCStr(char (&dst)[N], const char *src)
{
    memset(dst, 0, N);
    if (src != nullptr) {
        strncpy(dst, src, N - 1U);
    }
}

void Eg800kModem::begin(TDM2421ModemRxDemux::PublishCallback on_publish, void *publish_ctx)
{
    if (state_mutex_ == nullptr) {
        state_mutex_ = xSemaphoreCreateMutex();
    }
    on_publish_ = on_publish;
    publish_ctx_ = publish_ctx;
}

void Eg800kModem::setError(const char *msg)
{
    if (state_mutex_ && xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        copyCStr(last_error_, msg ? msg : "");
        xSemaphoreGive(state_mutex_);
    }
}

void Eg800kModem::setError(const String &msg)
{
    setError(msg.c_str());
}

void Eg800kModem::setDropReason(const char *reason)
{
    if (state_mutex_ && xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        copyCStr(last_drop_reason_, reason ? reason : "");
        xSemaphoreGive(state_mutex_);
    } else {
        copyCStr(last_drop_reason_, reason ? reason : "");
    }
}

void Eg800kModem::updateCachedIp(const char *new_ip)
{
    if (new_ip == nullptr || new_ip[0] == '\0') {
        return;
    }
    if (state_mutex_ && xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        copyCStr(lte_ip_, new_ip);
        xSemaphoreGive(state_mutex_);
    } else {
        copyCStr(lte_ip_, new_ip);
    }
}

bool Eg800kModem::consumeSocketDropEvent()
{
    const bool v = socket_drop_event_;
    socket_drop_event_ = false;
    return v;
}

bool Eg800kModem::takePingresp()
{
    const bool v = pingresp_received_;
    pingresp_received_ = false;
    return v;
}

bool Eg800kModem::consumeBrokerRxActivity()
{
    const bool v = broker_rx_activity_;
    broker_rx_activity_ = false;
    return v;
}

// Duy nhất hàm này được phép đọc byte từ Serial0: tự động tách riêng các bản tin URC nhị phân
// "+QIURC: \"recv\",0,<len>" đẩy vào vòng đệm MQTT (để không bao giờ rớt lệnh điều khiển C2 ngay cả khi
// đang chạy dở lệnh AT+CSQ hay AT+QGPSLOC), đồng thời giữ lại phần text AT thuần cho sendAT()/waitFor().
void Eg800kModem::pumpRx()
{
    const uint32_t now_ms = millis();
    while (MODEM_SERIAL.available()) {
        const uint8_t b = (uint8_t)MODEM_SERIAL.read();
        rx_demux_.feedByte(b, now_ms);
    }
    rx_demux_.checkTimeout(now_ms, 1000);

    if (rx_demux_.consumePdpDeactivated()) {
        network_ok_ = false;
        raw_socket_ok_ = false;
        pdp_needs_deact_ = true;
        socket_drop_event_ = true;
        setDropReason("pdp_deact");
        setError("LTE PDP context deactivated");
        tdmDebugPrintln(1, "[RAW MQTT] LTE PDP deactivated (+QIURC pdpdeact)");
    }
    if (rx_demux_.consumeSocketClosed()) {
        raw_socket_ok_ = false;
        socket_drop_event_ = true;
        if (network_ok_) {
            setDropReason("socket_closed");
            setError("Raw MQTT TCP socket closed");
        }
        tdmDebugPrintln(1, "[RAW MQTT] socket closed");
    }
    if (rx_demux_.consumeProtocolError()) {
        raw_socket_ok_ = false;
        socket_drop_event_ = true;
        setDropReason("modem_rx_error");
        setError("Modem RX stream error");
        tdmDebugPrintln(1, "[RAW MQTT] modem RX stream desync/error");
    }

    rx_demux_.processMqttPackets(on_publish_, publish_ctx_);
    if (rx_demux_.consumeRxActivity()) {
        broker_rx_activity_ = true;
    }
    if (rx_demux_.takePingresp()) {
        pingresp_received_ = true;
        broker_rx_activity_ = true;
        tdmDebugPrintln(2, "[RAW MQTT] PINGRESP");
    }
}

String Eg800kModem::sendAT(const String &cmd, uint32_t timeout_ms)
{
    pumpRx();
    rx_demux_.clearATText();
    tdmDebugPrintf(2, "[EG800K] >> %s\r\n", cmd.c_str());
    MODEM_SERIAL.println(cmd);

    const uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        const size_t before = rx_demux_.atLength();
        pumpRx();
        const bool received = (rx_demux_.atLength() != before);

        if (rx_demux_.atContains("\r\nOK\r\n") ||
            rx_demux_.atContains("\nOK\r") ||
            rx_demux_.atContains("\r\nERROR\r\n") ||
            rx_demux_.atContains("+CME ERROR:")) {
            break;
        }
        if (!received) {
            delay(1);
        }
    }
    String out(rx_demux_.atText());
    if (out.length()) {
        tdmDebugPrintf(2, "[EG800K] << %s\r\n", out.c_str());
    }
    return out;
}

bool Eg800kModem::waitFor(const String &needle, uint32_t timeout_ms, String *capture)
{
    const uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        pumpRx();
        if (rx_demux_.atContains(needle.c_str())) {
            if (capture) *capture = String(rx_demux_.atText());
            tdmDebugPrintf(2, "[EG800K] << %s\r\n", rx_demux_.atText());
            return true;
        }
        if (rx_demux_.atContains("ERROR")) {
            if (capture) *capture = String(rx_demux_.atText());
            tdmDebugPrintf(2, "[EG800K] << %s\r\n", rx_demux_.atText());
            return false;
        }
        delay(1);
    }
    if (capture) *capture = String(rx_demux_.atText());
    if (rx_demux_.atLength() > 0) {
        tdmDebugPrintf(2, "[EG800K] << %s\r\n", rx_demux_.atText());
    }
    return false;
}

bool Eg800kModem::probeReady()
{
    for (uint8_t i = 0; i < 20; i++) {
        const String r = sendAT("AT", 500);
        if (r.indexOf("OK") >= 0) {
            sendAT("ATE0", 500);
            setError("");
            return true;
        }
        delay(500);
    }
    setError("EG800K not responding");
    return false;
}

bool Eg800kModem::refreshPdpIp()
{
    const String r = sendAT("AT+QIACT?", 1000);
    char parsed_ip[32] {};
    if (Eg800kIpParser::parseQiactIp(r.c_str(), parsed_ip, sizeof(parsed_ip))) {
        updateCachedIp(parsed_ip);
        return true;
    }
    network_ok_ = false;
    raw_socket_ok_ = false;
    pdp_needs_deact_ = true;
    socket_drop_event_ = true;
    setDropReason("pdp_lost");
    return false;
}

bool Eg800kModem::ensureNetwork(const char *apn)
{
    if (network_ok_) {
        if (refreshPdpIp()) {
            return true;
        }
    }

    String r = sendAT("AT+CPIN?", 1000);
    sim_ready_ = (r.indexOf("+CPIN: READY") >= 0);
    if (!sim_ready_) {
        setError("SIM not ready");
        return false;
    }

    registered_ = false;
    for (uint8_t i = 0; i < 30; i++) {
        r = sendAT("AT+CEREG?", 700);
        if (r.indexOf(",1") >= 0 || r.indexOf(",5") >= 0) {
            registered_ = true;
            break;
        }
        delay(500);
    }
    if (!registered_) {
        setError("LTE registration failed");
        return false;
    }

    // Dọn sạch PDP context cũ sau sự cố +QIURC: "pdpdeact" hoặc mất PDP theo khuyến cáo của Quectel.
    if (pdp_needs_deact_) {
        sendAT("AT+QICLOSE=0", 800);
        sendAT("AT+QIDEACT=1", 5000);
        pdp_needs_deact_ = false;
    }

    sendAT("AT+QICSGP=1,1,\"" + String(apn ? apn : "") + "\",\"\",\"\",1", 1500);
    sendAT("AT+QIACT=1", 10000);
    r = sendAT("AT+QIACT?", 1500);
    char parsed_ip[32] {};
    if (!Eg800kIpParser::parseQiactIp(r.c_str(), parsed_ip, sizeof(parsed_ip))) {
        pdp_needs_deact_ = true;
        setError("PDP activation failed");
        return false;
    }
    updateCachedIp(parsed_ip);

    network_ok_ = true;
    setError("");
    tdmDebugPrintln(1, "[MQTT] LTE/PDP ready");
    return true;
}

bool Eg800kModem::syncTime()
{
    const String r = sendAT("AT+QLTS=2", 1500);
    const uint64_t t = Eg800kTimeParser::parseQltsToUnixMs(r.c_str());
    if (t == 0) {
        setError("Network time sync failed");
        return false;
    }
    unix_base_ms_ = t;
    millis_base_ = millis();
    time_ok_ = true;
    tdmDebugPrintf(1, "[MQTT] network time synced: %llu ms\r\n", (unsigned long long)unix_base_ms_);
    return true;
}

uint64_t Eg800kModem::nowUnixMs() const
{
    if (!time_ok_) return 0;
    return unix_base_ms_ + (uint32_t)(millis() - millis_base_);
}

void Eg800kModem::refreshSignal()
{
    const String r = sendAT("AT+CSQ", 500);
    const int p = r.indexOf("+CSQ:");
    if (p < 0) return;

    int csq = 99;
    if (sscanf(r.c_str() + p, "+CSQ: %d", &csq) == 1) {
        int dbm = 0;
        if (csq >= 0 && csq <= 31) {
            dbm = -113 + 2 * csq;
        }
        if (state_mutex_ && xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
            rssi_dbm_ = dbm;
            signal_quality_csq_ = csq;
            xSemaphoreGive(state_mutex_);
        }
        tdmDebugPrintf(2, "[LTE] CSQ=%d RSSI=%d dBm\r\n", csq, dbm);
    }
}

// Mở kết nối Raw TCP trên socket 0 ở chế độ direct-push (access_mode = 1):
// UART0 vẫn giữ chế độ lệnh AT (cho phép hỏi GNSS/CSQ xen kẽ) trong khi dữ liệu TCP chiều về được đẩy tự động qua +QIURC.
bool Eg800kModem::rawTcpOpen(const char *host, uint16_t port)
{
    // Đóng triệt để client MQTT nội bộ của modem (nếu có) để chỉ duy nhất Raw TCP socket quản lý kết nối này
    sendAT("AT+QMTDISC=0", 500);
    sendAT("AT+QMTCLOSE=0", 500);
    sendAT("AT+QICLOSE=0", 800);
    rx_demux_.resetMqttStream();
    rx_demux_.clearATText();
    socket_drop_event_ = false;
    pingresp_received_ = false;
    broker_rx_activity_ = false;

    const String cmd = "AT+QIOPEN=1,0,\"TCP\",\"" + String(host ? host : "") +
                       "\"," + String(port) + ",0,1";
    tdmDebugPrintf(2, "[RAW MQTT] >> %s\r\n", cmd.c_str());
    MODEM_SERIAL.println(cmd);

    if (!waitFor("+QIOPEN: 0,0", 30000)) {
        raw_socket_ok_ = false;
        setError("Raw MQTT TCP open failed");
        return false;
    }

    raw_socket_ok_ = true;
    tdmDebugPrintln(1, "[RAW MQTT] TCP connected");
    return true;
}

// Gửi tối đa 1460 byte nhị phân (1 MSS TCP) qua socket 0:
// Bơm sạch URC đang chờ -> chỉ xóa bộ đệm text AT (giữ nguyên mqtt_ring_) -> gửi AT+QISEND -> chờ dấu '>' -> ghi mảng byte -> chờ SEND OK.
bool Eg800kModem::rawTcpSend(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (!raw_socket_ok_ || data == nullptr || len == 0 || len > 1460U) {
        return false;
    }

    pumpRx();
    if (!raw_socket_ok_) return false;
    rx_demux_.clearATText();

    MODEM_SERIAL.println("AT+QISEND=0," + String((unsigned int)len));
    if (!waitFor(">", 500)) {
        raw_send_error_++;
        raw_socket_ok_ = false;
        socket_drop_event_ = true;
        setDropReason("qisend_timeout");
        setError("Raw MQTT QISEND prompt timeout");
        return false;
    }

    rx_demux_.clearATText();
    MODEM_SERIAL.write(data, len);

    if (!waitFor("SEND OK", timeout_ms)) {
        raw_send_error_++;
        raw_socket_ok_ = false;
        socket_drop_event_ = true;
        setDropReason("qisend_fail");
        setError("Raw MQTT QISEND failed");
        return false;
    }

    raw_send_ok_++;
    return true;
}

void Eg800kModem::closeTcp()
{
    sendAT("AT+QICLOSE=0", 800);
    raw_socket_ok_ = false;
}

void Eg800kModem::disconnectForReconfigure()
{
    tdmDebugPrintln(1, "[RAW MQTT] configuration changed; reconnecting LTE/MQTT");
    sendAT("AT+QMTDISC=0", 800);
    sendAT("AT+QMTCLOSE=0", 800);
    sendAT("AT+QICLOSE=0", 800);
    raw_socket_ok_ = false;
    sendAT("AT+QIDEACT=1", 5000);
    network_ok_ = false;
    pdp_needs_deact_ = false;
    time_ok_ = false;
    registered_ = false;
    socket_drop_event_ = true;
    setDropReason("reconfigure");
    setError("Reconfiguring");
}

Eg800kModemStatus Eg800kModem::getStatus() const
{
    Eg800kModemStatus st {};
    st.simReady = sim_ready_;
    st.registered = registered_;
    st.networkOk = network_ok_;
    st.timeOk = time_ok_;
    st.rawSocketOk = raw_socket_ok_;
    st.rssiDbm = rssi_dbm_;
    st.signalQualityCsq = signal_quality_csq_;
    st.rawSendOk = raw_send_ok_;
    st.rawSendError = raw_send_error_;

    if (state_mutex_ && xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        st.rssiDbm = rssi_dbm_;
        st.signalQualityCsq = signal_quality_csq_;
        copyCStr(st.lteIp, lte_ip_);
        copyCStr(st.lastError, last_error_);
        copyCStr(st.lastDropReason, last_drop_reason_);
        xSemaphoreGive(state_mutex_);
    } else {
        copyCStr(st.lteIp, lte_ip_);
        copyCStr(st.lastError, last_error_);
        copyCStr(st.lastDropReason, last_drop_reason_);
    }
    return st;
}

#endif // ARDUINO && TDM_ENABLE_EG800K

#endif // !ARDUINO || TDM_ENABLE_EG800K
