/*
  Quản lý cấu hình mạng 4G LTE, MQTT Broker và đường truyền C2 riêng của mạch TDM2421:
    - Lưu bền vững trong namespace NVS "tdmnet" (tách biệt với namespace "storage" của OpenDroneID)
    - An toàn đa luồng (bảo vệ bằng mutex FreeRTOS giữa WebServer ở loop() và task nền tdm_mqtt)
    - Hỗ trợ chỉnh nóng chu kỳ publish MQTT ngay trên RAM (setRuntimePublishIntervalMs) không cần reboot
 */
#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "core/board_config.h"

#if defined(TDM_ENABLE_EG800K)

struct TDM2421Config {
    char apn[33];                  // Tên điểm truy cập 4G của nhà mạng (ví dụ: v-internet)
    char mqtt_host[65];            // Địa chỉ IP hoặc tên miền của MQTT Broker (mặc định 103.253.20.32)
    uint16_t mqtt_port;            // Cổng TCP của MQTT Broker (mặc định 10002)
    char mqtt_user[33];            // Tài khoản đăng nhập MQTT
    char mqtt_pass[65];            // Mật khẩu đăng nhập MQTT (không bao giờ trả ngược ra REST API)
    char mqtt_client[65];          // Định danh Client ID khi kết nối tới Broker
    char mqtt_topic[97];           // Topic đẩy bản tin JSON Network Remote ID (mặc định p3000m/data)
    char device_id[33];            // Mã thiết bị phần cứng dự phòng khi chưa có Basic ID
    char uav_serial[21];           // Mã serial tùy chọn lưu trong cấu hình
    char version[17];              // Chuỗi phiên bản giao thức trong gói JSON (ví dụ: V1.0)
    char bandwidth[17];            // Chuỗi băng thông kênh phát báo lên server (ví dụ: 20MHz)
    uint32_t publish_interval_ms;  // Chu kỳ gửi bản tin JSON Remote ID (ms)
    uint32_t reconnect_interval_ms;// Thời gian chờ giữa các lần thử kết nối lại 4G/MQTT (ms)
    bool c2_enable;                // Cờ bật/tắt cầu nối điều khiển C2 hai chiều
    char c2_tx_topic[97];          // Topic chiều Downlink: FC -> ESP32 -> Broker -> QGC
    char c2_rx_topic[97];          // Topic chiều Uplink  : QGC -> Broker -> ESP32 -> FC
};

class TDM2421ConfigStore {
public:
    void begin();
    void get(TDM2421Config &out) const;
    bool save(const TDM2421Config &cfg);

    // Đổi chu kỳ publish tạm thời trong RAM (áp dụng ngay lập tức, tự quay về mặc định sau khi tắt nguồn)
    bool setRuntimePublishIntervalMs(uint32_t interval_ms);

    // Đọc và xóa cờ yêu cầu kết nối lại LTE/MQTT sau khi lưu cấu hình mới
    bool consumeReconfigureRequested();
    uint32_t bootId() const { return boot_id_; }
    String configJson() const;

    static String jsonEscape(const String &s);

private:
    void loadFromNvs();

    mutable SemaphoreHandle_t mutex_ = nullptr;
    TDM2421Config config_ {};
    uint32_t boot_id_ = 1;
    volatile bool reconfigure_requested_ = false;
};

extern TDM2421ConfigStore tdm_config;

#endif // TDM_ENABLE_EG800K
