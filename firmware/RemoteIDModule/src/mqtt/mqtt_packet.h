/*
  Bộ đóng gói khung nhị phân chuẩn MQTT 3.1.1 thuần C++ (độc lập với Arduino & tập lệnh AT):
    - Mã hóa độ dài biến thiên (Variable-Byte Remaining Length, tối đa 4 byte)
    - Tạo gói CONNECT (luôn bật Clean Session = 1 để broker không lưu lệnh C2 cũ)
    - Tạo gói SUBSCRIBE, PUBLISH (hỗ trợ cả QoS 0 tức thời cho C2/RID và QoS 1 + Retain cho sự kiện chẩn đoán), và PINGREQ
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

/*
  Bộ đóng gói nhị phân MQTT 3.1.1 thuần (không phụ thuộc Arduino / modem AT).
 */
namespace MqttPacket {

size_t encodeRemainingLength(uint32_t value, uint8_t *out, size_t out_cap);
size_t writeUtf8(uint8_t *out, size_t out_cap, const char *str);

size_t publishPacketSize(size_t topic_len, size_t payload_len);

size_t encodeConnect(const char *client_id,
                     const char *username,
                     const char *password,
                     uint16_t keepalive_sec,
                     uint8_t *out,
                     size_t out_cap);

size_t encodeSubscribe(const char *topic,
                       uint16_t packet_id,
                       uint8_t *out,
                       size_t out_cap);

size_t encodePublish(const char *topic,
                     const uint8_t *payload,
                     size_t payload_len,
                     uint8_t *out,
                     size_t out_cap);

// Đóng gói PUBLISH mở rộng hỗ trợ QoS 0/1, cờ Retain và cờ DUP (khi gửi lại gói QoS 1 chưa nhận PUBACK).
size_t encodePublishEx(const char *topic,
                       const uint8_t *payload,
                       size_t payload_len,
                       uint8_t qos,
                       bool retain,
                       bool dup,
                       uint16_t packet_id,
                       uint8_t *out,
                       size_t out_cap);

size_t encodePingReq(uint8_t *out, size_t out_cap);

} // namespace MqttPacket
