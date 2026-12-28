#pragma once

/*
  Bộ giám sát & hàng đợi sự kiện chẩn đoán mạng cho TDM2421 (thuần C++11/17, không cấp phát động):
    - Theo dõi 3 loại sự kiện độc lập:
        1) BOOT      : Thiết bị vừa khởi động và kết nối mạng thành công lần đầu (kèm esp_reset_reason)
        2) OUTAGE    : Thiết bị rớt mạng/MQTT khi đang hoạt động rồi khôi phục lại (kèm mốc mất & có lại)
        3) IP_CHANGE : Modem EG800K bị đổi địa chỉ IP PDP 4G (đổi nóng khi đang bay hoặc hệ quả sau mất sóng)
    - Lưu trong mảng vòng tĩnh 12 phần tử trên RAM; gửi bằng MQTT QoS 1 + Retain = 1 trên 3 sub-topic riêng
      (.../event/boot, .../event/outage, .../event/ip) và chỉ xóa khỏi hàng đợi khi nhận đúng PUBACK.
 */

#include <stddef.h>
#include <stdint.h>

#if defined(ARDUINO)
#include "core/board_config.h"
#endif

#if !defined(ARDUINO) || defined(TDM_ENABLE_EG800K)

static constexpr size_t TDM2421_DIAG_QUEUE_CAP = 12;

enum class TDM2421DiagEventType : uint8_t {
    BOOT = 1,
    OUTAGE = 2,
    IP_CHANGE = 3,
};

struct TDM2421DiagGpsPoint {
    bool valid;
    double lat;
    double lon;
    float alt;
};

struct TDM2421DiagEvent {
    TDM2421DiagEventType type;
    uint32_t boot_id;
    uint32_t seq;
    uint32_t mono_start_ms;
    uint32_t mono_end_ms;
    uint32_t duration_ms;
    int rssi_1_dbm;
    int rssi_2_dbm;
    int csq;
    char reason[24];
    char old_ip[32];
    char new_ip[32];
    TDM2421DiagGpsPoint gps_1;
    TDM2421DiagGpsPoint gps_2;

    // Trạng thái truyền tin cậy QoS 1 của phần tử đầu hàng đợi:
    uint16_t inflight_pid;
    uint32_t last_send_mono_ms;
    bool sent_once;
};

class TDM2421NetDiag {
public:
    // Khởi tạo phiên mới với mã boot_id (từ NVS) và chuỗi lý do reset phần cứng (từ esp_reset_reason).
    void begin(uint32_t boot_id, const char *reset_reason);

    // Gọi mỗi khi phiên MQTT rơi từ trạng thái đã kết nối sang mất kết nối.
    // Nếu đang trong cùng 1 đợt mất sóng chưa khôi phục thì giữ nguyên mốc mất sóng gốc ban đầu.
    void onMqttDisconnected(uint32_t now_mono_ms,
                            const char *drop_reason,
                            int rssi_dbm,
                            const TDM2421DiagGpsPoint &gps);

    // Gọi ngay sau khi mở TCP + MQTT CONNECT thành công (và đã thử syncTime).
    // Tự động xếp sự kiện BOOT (lần đầu) hoặc OUTAGE + IP_CHANGE (các lần khôi phục tiếp theo).
    void onMqttConnected(uint32_t now_mono_ms,
                         const char *current_ip,
                         int rssi_dbm,
                         int csq,
                         const TDM2421DiagGpsPoint &gps);

    // Gọi định kỳ khi đang kết nối để phát hiện đổi IP PDP nóng (lưu sự kiện IP_CHANGE vào RAM).
    // Trả về true nếu IP thực sự đã thay đổi để tầng mạng chủ động đóng socket TCP cũ và kết nối lại.
    bool observeIpWhileConnected(uint32_t now_mono_ms,
                                 const char *current_ip,
                                 int rssi_dbm,
                                 int csq,
                                 const TDM2421DiagGpsPoint &gps);

    // Kiểm tra phần tử đầu hàng đợi đã sẵn sàng gửi (hoặc gửi lại sau retry_timeout_ms) hay chưa.
    bool hasReadyToSend(uint32_t now_mono_ms, uint32_t retry_timeout_ms = 2500U) const;

    // Sinh topic + JSON payload cho phần tử đầu hàng đợi mà chưa xóa khỏi hàng đợi.
    bool prepareFrontPublish(const char *c2_tx_topic,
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
                             bool &out_dup);

    // Đánh dấu đã đẩy gói ra TCP socket thành công, bắt đầu đếm thời gian chờ PUBACK.
    void markFrontSent(uint32_t now_mono_ms, uint16_t packet_id);

    // Xác nhận PUBACK từ Broker; nếu khớp packet_id của phần tử đầu hàng đợi thì xóa phần tử đó.
    bool onPuback(uint16_t packet_id);

    // Đặt lại trạng thái chờ PUBACK khi phiên TCP bị đứt để gửi mới ở phiên sau.
    void resetInflightOnDisconnect();

    // Tạo gói nhịp sống nhẹ (QoS 0, Retain = 0) khi không cắm FC để server phân biệt <120s vs >=120s.
    bool buildHeartbeat(const char *c2_tx_topic,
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
                        size_t out_payload_cap) const;

    // Tách mã Remote ID và ghép đường dẫn topic sự kiện p3000m/c2/<RID>/event/<subtopic>.
    static void resolveRidAndTopic(const char *c2_tx_topic,
                                   const char *uas_id,
                                   const char *device_id,
                                   const char *subtopic,
                                   char *out_rid,
                                   size_t out_rid_cap,
                                   char *out_topic,
                                   size_t out_topic_cap);

    uint32_t bootId() const { return boot_id_; }
    const char *resetReason() const { return reset_reason_; }
    const char *currentIp() const { return current_ip_; }
    size_t pendingCount() const { return count_; }
    bool isInOutage() const { return in_outage_; }
    uint32_t outageCount() const { return outage_count_; }
    uint32_t ipChangeCount() const { return ip_change_count_; }

private:
    void enqueueEvent(const TDM2421DiagEvent &ev);
    static uint64_t monoToUnixMs(uint32_t target_mono_ms, uint32_t now_mono_ms, uint64_t now_unix_ms);

    uint32_t boot_id_ = 1;
    uint32_t next_seq_ = 1;
    char reset_reason_[24] {};
    char current_ip_[32] {};

    bool ever_connected_ = false;
    bool in_outage_ = false;
    uint32_t outage_lost_mono_ms_ = 0;
    char outage_drop_reason_[24] {};
    int outage_lost_rssi_ = 0;
    TDM2421DiagGpsPoint outage_lost_gps_ {};

    uint32_t outage_count_ = 0;
    uint32_t ip_change_count_ = 0;

    TDM2421DiagEvent queue_[TDM2421_DIAG_QUEUE_CAP] {};
    size_t head_ = 0;
    size_t tail_ = 0;
    size_t count_ = 0;
};

/*
  Bộ theo dõi sống/chết (liveness) 2 chiều cho phiên MQTT trên đường truyền 4G/CGNAT:
    - Không bị đánh lừa bởi gói PUBLISH QoS 0 chiều đi (AT+QISEND báo SEND OK nhưng Broker không phản hồi).
    - Chủ động yêu cầu gửi PINGREQ khi quá RX_IDLE_PING_MS (10s) không nhận gói nào từ Broker
      HOẶC quá TX_IDLE_PING_MS (15s) không gửi gói nào lên Broker (giữ chuẩn Keep Alive 30s).
    - Nếu đã gửi PINGREQ mà quá PINGRESP_TIMEOUT_MS (5s) không nhận được PINGRESP -> coi là kết nối chết ngầm.
 */
class TDM2421MqttLiveness {
public:
    static constexpr uint16_t KEEPALIVE_SEC = 30U;
    static constexpr uint32_t RX_IDLE_PING_MS = 10000U;
    static constexpr uint32_t TX_IDLE_PING_MS = 15000U;
    static constexpr uint32_t PINGRESP_TIMEOUT_MS = 5000U;

    void reset(uint32_t now_ms)
    {
        last_tx_ms_ = now_ms;
        last_rx_ms_ = now_ms;
        ping_pending_ = false;
        ping_sent_ms_ = 0U;
    }

    void onTx(uint32_t now_ms) { last_tx_ms_ = now_ms; }
    void onBrokerRx(uint32_t now_ms) { last_rx_ms_ = now_ms; }

    void onPingSent(uint32_t now_ms)
    {
        last_tx_ms_ = now_ms;
        ping_pending_ = true;
        ping_sent_ms_ = now_ms;
    }

    void onPingResp(uint32_t now_ms)
    {
        last_rx_ms_ = now_ms;
        ping_pending_ = false;
    }

    bool isPingPending() const { return ping_pending_; }

    bool shouldSendPing(uint32_t now_ms) const
    {
        if (ping_pending_) {
            return false;
        }
        const bool rx_idle = (uint32_t)(now_ms - last_rx_ms_) >= RX_IDLE_PING_MS;
        const bool tx_idle = (uint32_t)(now_ms - last_tx_ms_) >= TX_IDLE_PING_MS;
        return rx_idle || tx_idle;
    }

    bool isPingTimedOut(uint32_t now_ms) const
    {
        return ping_pending_ && ((uint32_t)(now_ms - ping_sent_ms_) >= PINGRESP_TIMEOUT_MS);
    }

private:
    uint32_t last_tx_ms_ = 0U;
    uint32_t last_rx_ms_ = 0U;
    bool ping_pending_ = false;
    uint32_t ping_sent_ms_ = 0U;
};

#endif // !ARDUINO || TDM_ENABLE_EG800K
