#pragma once

/*
  Task nền FreeRTOS ("tdm_mqtt", stack 8192 B, priority 1) quản lý toàn bộ luồng mạng 4G:
    - Khởi động & duy trì kết nối modem Quectel EG800K (PDP context, đồng bộ giờ QLTS, socket TCP).
    - Thực hiện giao thức MQTT 3.1.1 raw qua TCP (CONNECT, SUBSCRIBE C2 RX, PUBLISH, PINGREQ).
    - Ưu tiên 1 (độ trễ thấp): Xả tức thì các frame MAVLink C2 downlink từ Ping-Pong buffer
      (mỗi frame MAVLink = 1 gói MQTT PUBLISH độc lập, ghép chung vào 1 lệnh AT+QISEND <= 1460 B).
    - Ưu tiên 2 (theo chu kỳ): Đóng gói & publish bản tin JSON Remote ID P3000M.
    - Quản lý chu kỳ đọc GNSS dự phòng trên EG800K (10s khi có GPS FC tươi, 1.5s khi mất GPS FC).
 */

#include <Arduino.h>
#include <opendroneid.h>
#include "core/board_config.h"

#if defined(TDM_ENABLE_EG800K)

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "net/tdm_net_diag.h"

class TDM2421NetWorker {
public:
    // Khởi tạo mutex, nạp cấu hình NVS, khởi tạo driver modem và tạo FreeRTOS task "tdm_mqtt".
    void begin();

    // Nhận bản chụp dữ liệu OpenDroneID mới nhất từ loop() chính (non-blocking, chờ mutex tối đa 5ms).
    void submit(const ODID_UAS_Data &uas, uint8_t wifi_channel);

    // Thông báo cho worker biết tọa độ MAVLink từ FC đang còn tươi hay đã hết hạn để điều chỉnh chu kỳ đọc GNSS.
    void setMavLocationFresh(bool fresh) { mav_location_fresh_ = fresh; }

    bool isMqttConnected() const;
    bool isC2Subscribed() const { return c2_subscribed_; }

    // Trả về chuỗi JSON trạng thái LTE/MQTT/GNSS phục vụ API /api/status trên Web UI.
    String statusJson() const;

private:
    static void taskEntry(void *arg);
    void task();

    // Callback tĩnh được gọi từ TDM2421ModemRxDemux mỗi khi nhận trọn 1 gói MQTT PUBLISH từ broker.
    static void onMqttPublishEntry(const char *topic, size_t topic_len,
                                   const uint8_t *payload, size_t payload_len, void *ctx);
    void handleMqttPublish(const char *topic, size_t topic_len,
                           const uint8_t *payload, size_t payload_len);

    void syncDropState();
    void syncBrokerLiveness();
    void checkMqttLiveness();
    void markMqttDisconnected(const char *fallback_reason);
    void drainPubacks();
    bool flushDiagEvents(const struct TDM2421Config &cfg);
    void sendIdleHeartbeatIfNeeded(const struct TDM2421Config &cfg);
    static TDM2421DiagGpsPoint captureDiagGps();
    static const char *mapResetReason(int reason_code);

    bool ensureMQTT();
    bool rawMqttConnect();
    bool rawMqttSubscribe(const char *topic, uint16_t packet_id);
    bool rawMqttPublish(const char *topic, const uint8_t *payload, size_t payload_len);
    bool flushC2Downlink(const char *topic, uint32_t &pubs, uint32_t &frames, uint32_t &bytes);
    bool publishSnapshot();

    TDM2421NetDiag net_diag_ {};

    // Bản chụp OpenDroneID chia sẻ giữa loop() và task "tdm_mqtt".
    SemaphoreHandle_t snapshot_mutex_ = nullptr;
    ODID_UAS_Data snapshot_ {};
    uint8_t snapshot_wifi_channel_ = 6;
    bool have_snapshot_ = false;

    mutable SemaphoreHandle_t pub_mutex_ = nullptr;
    uint32_t last_publish_ok_ms_ = 0;

    volatile bool mav_location_fresh_ = false;
    volatile bool mqtt_ok_ = false;
    volatile bool c2_subscribed_ = false;

    uint32_t msg_count_ = 0;
    uint16_t mqtt_msg_id_ = 1;
    TDM2421MqttLiveness mqtt_liveness_ {};
};

extern TDM2421NetWorker tdm_net_worker;

#endif // TDM_ENABLE_EG800K
