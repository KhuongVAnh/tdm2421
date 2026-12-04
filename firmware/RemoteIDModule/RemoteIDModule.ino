/*
  Điểm vào chính của Firmware TDLOGY TDM2421 & ArduRemoteID (ESP32-C3 / ESP32-S3)
  - Chức năng 1: Cầu nối điều khiển & telemetry C2 hai chiều (MAVLink-over-MQTT qua 4G LTE)
  - Chức năng 2: Phát sóng OpenDroneID (Wi-Fi Beacon/NaN + BLE 4/5) & Network Remote ID (MQTT JSON)
  Phát hành theo giấy phép GNU GPL v2 trở lên.
 */
#include <Arduino.h>
#include <esp_ota_ops.h>
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"

#include "core/board_config.h"
#include "core/check_firmware.h"
#include "core/debug.h"
#include "core/efuse.h"
#include "core/led.h"
#include "core/options.h"
#include "core/parameters.h"
#include "mavlink/fc_mavlink.h"
#include "rid/rid_coordinator.h"
#include "http/web_interface.h"

#if defined(TDM_ENABLE_EG800K)
#include "net/tdm_net_worker.h"
#include "c2/c2_bridge.h"
#include "rid/gnss_store.h"
#endif

// Kênh MAVLink 0 trên UART1 nối trực tiếp với cổng TELEM của Flight Controller
static MAVLinkSerial mavlink1{Serial1, MAVLINK_COMM_0};
#if !defined(TDM_ENABLE_EG800K)
// Trên các kit dev không có modem 4G, cổng USB Serial được dùng làm kênh MAVLink phụ để test với SITL
static MAVLinkSerial mavlink2{Serial, MAVLINK_COMM_1};
#endif
static WebInterface webif;

void setup()
{
    // Tắt bộ phát hiện sụt áp (brownout) để tránh reset giả khi dòng đỉnh 4G/Wi-Fi tăng đột ngột lúc khởi động
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

#if defined(PIN_SIM_PWR_EN)
    // QUAN TRỌNG khi cấp nguồn ngoài qua chân VIN trên mạch TDM2421:
    // Phải kích chân cấp nguồn SIM_PWR_EN (GPIO2) lên mức HIGH ngay đầu hàm setup() — trước cả
    // khi đọc NVS, bật Wi-Fi và khởi tạo các dịch vụ khác — để ổn áp cấp cho modem EG800K kịp ổn định.
    pinMode(PIN_SIM_PWR_EN, OUTPUT);
    digitalWrite(PIN_SIM_PWR_EN, HIGH);
    delay(500);
#endif

    // Nạp bảng tham số chuẩn OpenDroneID từ phân vùng NVS "storage"
    g.init();

    led.set_state(Led::LedState::INIT);
    led.update();

    // Khởi tạo Wi-Fi SoftAP sớm nếu bật Web Dashboard (192.168.4.1)
    rid_coordinator.initWifiApIfEnabled();

    // Khởi tạo cổng Serial phục vụ in log chẩn đoán (USB CDC gốc trên TDM2421 & ESP32S3_TDM2404)
    Serial.begin(g.baudrate);
#if defined(TDM_ENABLE_EG800K)
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    // Đặt timeout ghi USB CDC = 0 ms để khi bay thực tế (không cắm cáp USB vào máy tính),
    // các lệnh in log không bao giờ bị treo chờ host đọc làm khựng luồng C2/MAVLink.
    Serial.setTxTimeoutMs(0);
#endif
    delay(50);
    tdmDebugPrintf(1, "[RID] BasicID config: valid=%s UAType=%u IDType=%u UASID='%s'\r\n",
                   g.have_basic_id_info() ? "YES" : "NO",
                   (unsigned)g.ua_type, (unsigned)g.id_type, g.uas_id);
#endif

    // UART1 giao tiếp với Flight Controller (RX buffer 4096 B tránh tràn FIFO trong lúc khởi tạo Wi-Fi/BLE)
    Serial1.setRxBufferSize(4096);
    Serial1.begin(g.baudrate, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);

#if defined(TDM_ENABLE_EG800K)
#if defined(PIN_SIM_PWR_EN)
    tdmDebugPrintf(1, "[%s] SIM power: GPIO%d = HIGH (enabled early)\r\n", TDM_BOARD_NAME, (int)PIN_SIM_PWR_EN);
#endif
#if defined(PIN_SIM_DTR)
    // Giữ chân DTR của modem EG800K ở mức HIGH để modem không tự rơi vào chế độ ngủ
    pinMode(PIN_SIM_DTR, OUTPUT);
    digitalWrite(PIN_SIM_DTR, HIGH);
    tdmDebugPrintf(1, "[%s] SIM DTR: GPIO%d = HIGH\r\n", TDM_BOARD_NAME, (int)PIN_SIM_DTR);
#endif

    // UART nối với modem Quectel EG800K ở tốc độ cao 460800 bps
    MODEM_SERIAL.setRxBufferSize(4096);
    MODEM_SERIAL.begin(SIM_UART_BAUD, SERIAL_8N1, PIN_SIM_UART_RX, PIN_SIM_UART_TX);
    tdmDebugPrintf(1, "[%s] EG800K UART started: baud=%u RX=GPIO%d TX=GPIO%d\r\n",
                   TDM_BOARD_NAME, (unsigned)SIM_UART_BAUD, (int)PIN_SIM_UART_RX, (int)PIN_SIM_UART_TX);

    // Khởi tạo kho tọa độ kép (FC + EG800K) và bộ đệm cầu nối C2 trước khi bật task nền 4G/MQTT
    tdm2421_gnss.begin();
    tdm2421_c2.begin();
    tdm_net_worker.begin();
#endif

    // Đặt toàn bộ trường dữ liệu OpenDroneID về trạng thái khởi tạo an toàn
    rid_coordinator.init();

    mavlink1.init();
#if !defined(TDM_ENABLE_EG800K)
    mavlink2.init();
#endif

    // Kiểm tra bảo mật eFuse và tính toàn vẹn chữ ký phân vùng OTA đang chạy
    set_efuses();
    CheckFirmware::check_OTA_running();

    led.set_state(Led::LedState::ARM_FAIL);
    esp_log_level_set("*", ESP_LOG_DEBUG);

    // Xác nhận firmware mới khởi động thành công để bootloader không rollback về phân vùng cũ
    esp_ota_mark_app_valid_cancel_rollback();
}

void loop()
{
    // Thực thi một chu kỳ xử lý chính: đọc/xả MAVLink FC -> chọn nguồn GPS -> cập nhật Web -> phát RID
#if defined(TDM_ENABLE_EG800K)
    rid_coordinator.step(mavlink1, nullptr, webif);
#else
    rid_coordinator.step(mavlink1, &mavlink2, webif);
#endif
}
