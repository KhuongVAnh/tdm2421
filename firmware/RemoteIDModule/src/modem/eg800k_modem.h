#pragma once

#include <stddef.h>
#include <stdint.h>

#if defined(ARDUINO)
#include "core/board_config.h"
#endif

#if !defined(ARDUINO) || defined(TDM_ENABLE_EG800K)

namespace Eg800kTimeParser {
// Chuyển chuỗi phản hồi "+QLTS: \"YYYY/MM/DD,HH:MM:SS±ZZ,...\"" sang Unix epoch (ms).
uint64_t parseQltsToUnixMs(const char *response);
} // namespace Eg800kTimeParser

namespace Eg800kIpParser {
// Tách địa chỉ IP PDP hợp lệ từ phản hồi "+QIACT: 1,<state>,<type>,\"<ip>\"" của Quectel EG800K.
// Trả về true nếu context 1 đang active (state == 1) và chuỗi IP hợp lệ khác "0.0.0.0".
bool parseQiactIp(const char *response, char *out_ip, size_t out_cap);
} // namespace Eg800kIpParser

#if defined(ARDUINO) && defined(TDM_ENABLE_EG800K)

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "modem/modem_rx_demux.h"

struct Eg800kModemStatus {
    bool simReady;
    bool registered;
    bool networkOk;
    bool timeOk;
    bool rawSocketOk;
    int rssiDbm;
    int signalQualityCsq;
    char lteIp[32];
    char lastError[96];
    char lastDropReason[24];
    uint32_t rawSendOk;
    uint32_t rawSendError;
};

/*
  Driver quản lý modem Quectel EG800K trên Serial0:
    - Tách luồng AT text và URC nhị phân "+QIURC: recv" qua TDM2421ModemRxDemux
    - Khởi tạo SIM / LTE / PDP context, đồng bộ giờ mạng QLTS, đo sóng CSQ
    - Mở và truyền nhận Raw TCP socket (context 0, direct-push mode)
 */
class Eg800kModem {
public:
    void begin(TDM2421ModemRxDemux::PublishCallback on_publish, void *publish_ctx);

    void pumpRx();
    String sendAT(const String &cmd, uint32_t timeout_ms = 2000);
    bool waitFor(const String &needle, uint32_t timeout_ms, String *capture = nullptr);

    bool probeReady();
    bool ensureNetwork(const char *apn);
    bool syncTime();
    uint64_t nowUnixMs() const;
    uint64_t unixBaseMs() const { return unix_base_ms_; }
    uint32_t millisBase() const { return millis_base_; }
    bool isTimeSynced() const { return time_ok_; }

    void refreshSignal();
    bool refreshPdpIp();

    bool rawTcpOpen(const char *host, uint16_t port);
    bool rawTcpSend(const uint8_t *data, size_t len, uint32_t timeout_ms = 1000);
    void closeTcp();
    void disconnectForReconfigure();

    bool isNetworkOk() const { return network_ok_; }
    bool isSocketOk() const { return raw_socket_ok_; }

    bool takeConnack(uint8_t &out_rc) { return rx_demux_.takeConnack(out_rc); }
    bool takeSuback(uint16_t &out_pid, uint8_t &out_rc) { return rx_demux_.takeSuback(out_pid, out_rc); }
    bool takePuback(uint16_t &out_pid) { return rx_demux_.takePuback(out_pid); }
    bool takePingresp();
    bool consumeBrokerRxActivity();

    bool consumeSocketDropEvent();
    void setDropReason(const char *reason);
    void setError(const char *msg);
    void setError(const String &msg);
    Eg800kModemStatus getStatus() const;

private:
    void updateCachedIp(const char *new_ip);

    TDM2421ModemRxDemux rx_demux_ {};
    TDM2421ModemRxDemux::PublishCallback on_publish_ = nullptr;
    void *publish_ctx_ = nullptr;

    mutable SemaphoreHandle_t state_mutex_ = nullptr;
    bool sim_ready_ = false;
    bool registered_ = false;
    bool network_ok_ = false;
    bool pdp_needs_deact_ = false;
    bool time_ok_ = false;
    bool raw_socket_ok_ = false;
    bool socket_drop_event_ = false;
    bool pingresp_received_ = false;
    bool broker_rx_activity_ = false;

    int rssi_dbm_ = 0;
    int signal_quality_csq_ = 99;
    char lte_ip_[32] {};
    char last_error_[96] {};
    char last_drop_reason_[24] {};

    uint64_t unix_base_ms_ = 0;
    uint32_t millis_base_ = 0;
    uint32_t raw_send_ok_ = 0;
    uint32_t raw_send_error_ = 0;
};

extern Eg800kModem eg800k_modem;

#endif // ARDUINO && TDM_ENABLE_EG800K

#endif // !ARDUINO || TDM_ENABLE_EG800K
