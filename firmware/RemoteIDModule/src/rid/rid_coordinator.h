/*
  Bộ điều phối trung tâm của nghiệp vụ OpenDroneID chạy trên vòng lặp chính loop():
    - Thu thập gói tin từ kênh MAVLink của Flight Controller vào cấu trúc chuẩn ODID_UAS_Data
    - Duy trì chốt giữ định danh (Sticky Identity Latch v7) cho BasicID, OperatorID và vị trí Pilot
    - Phân xử nguồn tọa độ tự động: Ưu tiên 1 từ FC MAVLink (<= 6.5s) -> Ưu tiên 2 dự phòng từ EG800K GNSS (<= 15s)
    - Đẩy bản chụp (snapshot) tọa độ hợp lệ sang task nền MQTT và điều nhịp phát sóng Wi-Fi NaN/Beacon + BLE 4/5
 */
#pragma once

#include <Arduino.h>
#include <opendroneid.h>
#include "mavlink/fc_mavlink.h"
#include "rid/ble_tx.h"
#include "rid/wifi_tx.h"
#include "http/web_interface.h"

extern ODID_UAS_Data UAS_data;
extern String status_reason;
extern String status_data_source;
extern bool status_mavlink_connected;
extern uint32_t status_mavlink_age_ms;

class RidCoordinator {
public:
    void initWifiApIfEnabled();
    void init();
    void step(MAVLinkSerial &mavlink1, MAVLinkSerial *mavlink2, WebInterface &webif);

private:
    void setDataFromTransport(Transport &t);
    const char *checkParse() const;
    void transmitWireless(uint32_t now_ms);

    WiFi_TX wifi_ {};
    BLE_TX ble_ {};
    uint32_t last_location_ms_ = 0;
    bool arm_check_ok_ = false;
    bool pfst_check_ok_ = true;
};

extern RidCoordinator rid_coordinator;
