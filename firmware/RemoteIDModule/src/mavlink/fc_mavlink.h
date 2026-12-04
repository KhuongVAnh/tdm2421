/*
  Giao diện UART1 MAVLink kết nối Flight Controller (trên TDM2421: RX=GPIO6, TX=GPIO7):
    - Đọc byte thô từ FC để vừa giải mã dữ liệu OpenDroneID vừa tách khung chuyển tiếp C2 Downlink.
    - Xả các gói lệnh C2 Uplink (từ QGC/GCS qua MQTT) xuống thẳng FC, giữ sạch đường TX không chèn rác ASCII/ODID.
 */
#pragma once

#include "rid/transport.h"
#include "core/parameters.h"

// Tên bản tin MAVLink hiện đang cấp tọa độ cho Remote ID:
// OPEN_DRONE_ID_LOCATION, GLOBAL_POSITION_INT, GPS_RAW_INT hoặc NONE.
const char *mavlink_location_source_name(void);

// Trạng thái kết nối với Flight Controller trên cổng Serial1.
bool mavlink_fc_connected(void);
String mavlink_fc_status_json(void);

#if defined(TDM_ENABLE_EG800K)
// Tách từng frame MAVLink v1/v2 theo header từ luồng byte MQTT C2 uplink (không lọc theo bảng CRC_EXTRA).
bool mavlink_parse_c2_uplink_byte(uint8_t c, uint8_t *out_frame, uint16_t &out_len);
#endif

class MAVLinkSerial : public Transport {
public:
    using Transport::Transport;
    MAVLinkSerial(HardwareSerial &serial, mavlink_channel_t chan);
    void init(void) override;
    void update(void) override;

private:
    HardwareSerial &serial;
    mavlink_channel_t chan;
    uint32_t last_hb_ms = 0;
    uint32_t last_hb_warn_ms = 0;
    uint32_t param_request_last_ms = 0;
    const Parameters::Param *param_next = nullptr;

    void update_receive(void);
    void update_send(void);
    void process_packet(mavlink_status_t &status, mavlink_message_t &msg);
    void mav_printf(uint8_t severity, const char *fmt, ...);
    void handle_secure_command(const mavlink_secure_command_t &pkt);
    void arm_status_send(void);
};
