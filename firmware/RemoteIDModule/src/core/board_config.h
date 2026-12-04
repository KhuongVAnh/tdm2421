/*
  Định nghĩa sơ đồ chân phần cứng (Pinout) và hằng số theo từng loại mạch hỗ trợ:
    1. BOARD_TDM2421    : Mạch thực tế TDLOGY TDM2421 (ESP32-C3 + Modem 4G/GNSS Quectel EG800K)
    2. BOARD_ESP32C3_DEV: Kit phát triển ESP32-C3 phổ thông (phục vụ test rời không cần modem 4G)
    3. BOARD_ESP32S3_DEV: Kit phát triển ESP32-S3 phổ thông (phục vụ test rời không cần modem 4G)
 */
#pragma once

#if defined(BOARD_ESP32S3_DEV)
#define BOARD_ID 1
#define PIN_UART_TX 18
#define PIN_UART_RX 17
#define WS2812_LED_PIN GPIO_NUM_48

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

// LED đơn báo trạng thái hoạt động trên mạch TDM2421 (sáng ở mức HIGH khi đủ điều kiện Arm)
#define PIN_STATUS_LED GPIO_NUM_10
#define STATUS_LED_OK HIGH

#define TDM2421_HAS_EG800K 1

// Cờ cho phép chạy đồng thời phát sóng Remote ID (Wi-Fi/BLE + JSON MQTT) bên cạnh đường truyền C2:
//   1 = Bật đầy đủ cả Remote ID và C2
//   0 = Tạm tắt phát Remote ID để ưu tiên 100% tài nguyên cho luồng điều khiển C2
#ifndef TDM2421_ENABLE_RID
#define TDM2421_ENABLE_RID 1
#endif

#else
#error "Unsupported board: expected BOARD_TDM2421, BOARD_ESP32C3_DEV, or BOARD_ESP32S3_DEV"
#endif
