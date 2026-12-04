/*
  Máy chủ HTTP nội bộ chạy trên Wi-Fi SoftAP (http://192.168.4.1):
    - Phục vụ Dashboard quản trị & chẩn đoán trực quan cho TDM2421 ("/", "/tdm2421").
    - Cung cấp REST API trạng thái thời gian thực (/api/status, /api/config), đổi nóng baudrate FC
      (/api/fc/baudrate), đổi tạm thời Basic ID / tần số MQTT trên RAM (/api/temp_config),
      lưu cấu hình bền vững vào NVS (/save) và cập nhật firmware OTA có kiểm tra chữ ký (/update).
    - Tương thích ngược với các tệp tĩnh nén gzip trong ROMFS (/index.html, /ajax/status.json).
 */
#pragma once

#include "core/options.h"
#include <Arduino.h>
#include "core/version.h"

class WebInterface {
public:
    void init(void);
    void update(void);

private:
    bool initialised = false;
    // Lưu 16 byte đầu tiên của file ảnh firmware upload để kiểm tra header/chữ ký OTA.
    uint8_t lead_bytes[16] {};
    uint8_t lead_len = 0;
};
