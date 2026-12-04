/*
  Định nghĩa sơ đồ chân phần cứng (Pinout) và hằng số theo từng loại mạch hỗ trợ:
    1. BOARD_TDM2421        : Mạch thực tế TDLOGY TDM2421 (ESP32-C3 + Modem 4G/GNSS Quectel EG800K)
    2. BOARD_ESP32S3_TDM2404: ESP32-S3 (DevKitC-1 / SuperMini) ghép ngoài module Quectel EG800K TDM2404
    3. BOARD_ESP32C3_DEV    : Kit phát triển ESP32-C3 phổ thông (phục vụ test rời không cần modem 4G)
 */
#pragma once

#if defined(BOARD_ESP32S3_TDM2404)
// ESP32-S3 (DevKitC-1 / SuperMini) ghép ngoài module 4G/GNSS Quectel EG800K TDM2404
#define BOARD_ID 14

// Cổng UART1 nối với Flight Controller (GPIO 6 là TX gửi xuống FC RX; GPIO 7 là RX nhận từ FC TX)
#define PIN_UART_TX 6
#define PIN_UART_RX 7

// Cổng UART2 nối với module Quectel EG800K TDM2404 (chạy thẳng 460800 bps, không dùng PEN/DTR)
#define PIN_SIM_UART_TX GPIO_NUM_10
#define PIN_SIM_UART_RX GPIO_NUM_11
#define SIM_UART_BAUD   460800
#define MODEM_SERIAL    Serial2

// LED RGB trạng thái tích hợp sẵn trên cả ESP32-S3 DevKitC-1 và ESP32-S3 SuperMini
#define WS2812_LED_PIN GPIO_NUM_48

#define TDM_ENABLE_EG800K  1
#define TDM2421_HAS_EG800K 1

#define TDM_BOARD_NAME          "ESP32S3_TDM2404"
#define TDM_DEFAULT_AP_SSID     "ESP32S3_TDM2404"
#define TDM_DEFAULT_AP_PASS     "tdm2404@123"
#define TDM_DEFAULT_MQTT_CLIENT "P3000M_ESP32S3"
#define TDM_DEFAULT_DEVICE_ID   "ESP32S3_TDM2404"

#ifndef TDM2421_ENABLE_RID
#define TDM2421_ENABLE_RID 1
#endif

#elif defined(BOARD_ESP32C3_DEV)
#define BOARD_ID 2
#define PIN_UART_TX 3
#define PIN_UART_RX 2
#define WS2812_LED_PIN GPIO_NUM_8

#elif defined(BOARD_TDM2421)
// Mạch TDLOGY TDM2421: Vi điều khiển ESP32-C3 ghép nối với modem LTE/GNSS Quectel EG800K
#define BOARD_ID 13

// Cổng UART1 nối với Flight Controller (GPIO 6 là RX nhận từ TX của FC; GPIO 7 là TX gửi xuống RX của FC)
#define PIN_UART_TX 7
#define PIN_UART_RX 6

// Cổng UART0 nối nội bộ trên PCB với modem Quectel EG800K
#define PIN_SIM_UART_TX GPIO_NUM_21
#define PIN_SIM_UART_RX GPIO_NUM_20
#define PIN_SIM_DTR     GPIO_NUM_0
#define PIN_SIM_PWR_EN  GPIO_NUM_2
#define SIM_UART_BAUD   460800
#define MODEM_SERIAL    Serial0

// LED đơn báo trạng thái hoạt động trên mạch TDM2421 (sáng ở mức HIGH khi đủ điều kiện Arm)
#define PIN_STATUS_LED GPIO_NUM_10
#define STATUS_LED_OK HIGH

#define TDM_ENABLE_EG800K  1
#define TDM2421_HAS_EG800K 1

#define TDM_BOARD_NAME          "TDM2421"
#define TDM_DEFAULT_AP_SSID     "TDM2421_Config"
#define TDM_DEFAULT_AP_PASS     "tdm2421@123"
#define TDM_DEFAULT_MQTT_CLIENT "P3000M_TDM2421"
#define TDM_DEFAULT_DEVICE_ID   "TDM2421"

// Cờ cho phép chạy đồng thời phát sóng Remote ID (Wi-Fi/BLE + JSON MQTT) bên cạnh đường truyền C2:
//   1 = Bật đầy đủ cả Remote ID và C2
//   0 = Tạm tắt phát Remote ID để ưu tiên 100% tài nguyên cho luồng điều khiển C2
#ifndef TDM2421_ENABLE_RID
#define TDM2421_ENABLE_RID 1
#endif

#else
#error "Unsupported board: expected BOARD_TDM2421, BOARD_ESP32S3_TDM2404, or BOARD_ESP32C3_DEV"
#endif
