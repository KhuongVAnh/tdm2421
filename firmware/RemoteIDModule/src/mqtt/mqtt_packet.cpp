#include "mqtt/mqtt_packet.h"

#include <string.h>

namespace MqttPacket {

// Mã hóa trường Remaining Length theo chuẩn MQTT 3.1.1: mỗi byte mang 7 bit giá trị,
// bit thứ 8 (0x80) bật nếu vẫn còn byte độ dài tiếp theo phía sau.
size_t encodeRemainingLength(uint32_t value, uint8_t *out, size_t out_cap)
{
    if (out == nullptr) {
        return 0;
    }
    size_t n = 0;
    do {
        if (n >= out_cap) {
            return 0;
        }
        uint8_t byte = (uint8_t)(value % 128U);
        value /= 128U;
        if (value > 0U) {
            byte |= 0x80U;
        }
        out[n++] = byte;
    } while (value > 0U);
    return n;
}

size_t writeUtf8(uint8_t *out, size_t out_cap, const char *str)
{
    if (out == nullptr) {
        return 0;
    }
    if (str == nullptr) {
        str = "";
    }
    const size_t len = strlen(str);
    if (len > 65535U || out_cap < len + 2U) {
        return 0;
    }
    out[0] = (uint8_t)((len >> 8) & 0xFFU);
    out[1] = (uint8_t)(len & 0xFFU);
    memcpy(out + 2U, str, len);
    return len + 2U;
}

size_t publishPacketSize(size_t topic_len, size_t payload_len)
{
    const uint32_t remaining = (uint32_t)(2U + topic_len + payload_len);
    uint8_t rl[4];
    const size_t rl_len = encodeRemainingLength(remaining, rl, sizeof(rl));
    if (rl_len == 0U) {
        return 0;
    }
    return 1U + rl_len + (size_t)remaining;
}

size_t encodeConnect(const char *client_id,
                     const char *username,
                     const char *password,
                     uint16_t keepalive_sec,
                     uint8_t *out,
                     size_t out_cap)
{
    if (client_id == nullptr || client_id[0] == '\0' || out == nullptr) {
        return 0;
    }

    uint8_t body[256];
    size_t pos = 0;

    const uint8_t vh[] = {
        0x00, 0x04, 'M', 'Q', 'T', 'T', 0x04, 0x00,
        (uint8_t)((keepalive_sec >> 8) & 0xFFU),
        (uint8_t)(keepalive_sec & 0xFFU),
    };
    memcpy(body + pos, vh, sizeof(vh));
    pos += sizeof(vh);

    uint8_t flags = 0x02U; // Clean Session
    const bool has_user = (username != nullptr && username[0] != '\0');
    const bool has_pass = (has_user && password != nullptr && password[0] != '\0');
    if (has_user) flags |= 0x80U;
    if (has_pass) flags |= 0x40U;
    body[7] = flags;

    size_t n = writeUtf8(body + pos, sizeof(body) - pos, client_id);
    if (n == 0U) return 0;
    pos += n;

    if (has_user) {
        n = writeUtf8(body + pos, sizeof(body) - pos, username);
        if (n == 0U) return 0;
        pos += n;
    }
    if (has_pass) {
        n = writeUtf8(body + pos, sizeof(body) - pos, password);
        if (n == 0U) return 0;
        pos += n;
    }

    uint8_t rl[4];
    const size_t rl_len = encodeRemainingLength((uint32_t)pos, rl, sizeof(rl));
    if (rl_len == 0U || 1U + rl_len + pos > out_cap) {
        return 0;
    }

    out[0] = 0x10U; // CONNECT
    memcpy(out + 1U, rl, rl_len);
    memcpy(out + 1U + rl_len, body, pos);
    return 1U + rl_len + pos;
}

size_t encodeSubscribe(const char *topic,
                       uint16_t packet_id,
                       uint8_t *out,
                       size_t out_cap)
{
    if (topic == nullptr || topic[0] == '\0' || out == nullptr) {
        return 0;
    }
    const size_t topic_len = strlen(topic);
    const uint32_t remaining = (uint32_t)(2U + 2U + topic_len + 1U);

    uint8_t rl[4];
    const size_t rl_len = encodeRemainingLength(remaining, rl, sizeof(rl));
    if (rl_len == 0U || 1U + rl_len + remaining > out_cap) {
        return 0;
    }

    size_t pos = 0;
    out[pos++] = 0x82U; // SUBSCRIBE (QoS1 required in fixed header flags = 0010b)
    memcpy(out + pos, rl, rl_len);
    pos += rl_len;
    out[pos++] = (uint8_t)((packet_id >> 8) & 0xFFU);
    out[pos++] = (uint8_t)(packet_id & 0xFFU);
    out[pos++] = (uint8_t)((topic_len >> 8) & 0xFFU);
    out[pos++] = (uint8_t)(topic_len & 0xFFU);
    memcpy(out + pos, topic, topic_len);
    pos += topic_len;
    out[pos++] = 0x00U; // Requested QoS 0
    return pos;
}

size_t encodePublish(const char *topic,
                     const uint8_t *payload,
                     size_t payload_len,
                     uint8_t *out,
                     size_t out_cap)
{
    return encodePublishEx(topic, payload, payload_len, 0U, false, false, 0U, out, out_cap);
}

size_t encodePublishEx(const char *topic,
                       const uint8_t *payload,
                       size_t payload_len,
                       uint8_t qos,
                       bool retain,
                       bool dup,
                       uint16_t packet_id,
                       uint8_t *out,
                       size_t out_cap)
{
    if (topic == nullptr || topic[0] == '\0' || payload == nullptr || out == nullptr || qos > 1U) {
        return 0;
    }
    if (qos > 0U && packet_id == 0U) {
        return 0;
    }
    const size_t topic_len = strlen(topic);
    const size_t pid_bytes = (qos > 0U) ? 2U : 0U;
    const uint32_t remaining = (uint32_t)(2U + topic_len + pid_bytes + payload_len);

    uint8_t rl[4];
    const size_t rl_len = encodeRemainingLength(remaining, rl, sizeof(rl));
    if (rl_len == 0U || 1U + rl_len + remaining > out_cap) {
        return 0;
    }

    uint8_t hdr = 0x30U;
    if (qos > 0U && dup) {
        hdr |= 0x08U; // [MQTT-3.3.1-2]: DUP phải bằng 0 đối với QoS 0
    }
    hdr |= (uint8_t)((qos & 0x03U) << 1);
    if (retain) {
        hdr |= 0x01U;
    }

    size_t pos = 0;
    out[pos++] = hdr;
    memcpy(out + pos, rl, rl_len);
    pos += rl_len;
    out[pos++] = (uint8_t)((topic_len >> 8) & 0xFFU);
    out[pos++] = (uint8_t)(topic_len & 0xFFU);
    memcpy(out + pos, topic, topic_len);
    pos += topic_len;
    if (qos > 0U) {
        out[pos++] = (uint8_t)((packet_id >> 8) & 0xFFU);
        out[pos++] = (uint8_t)(packet_id & 0xFFU);
    }
    memcpy(out + pos, payload, payload_len);
    pos += payload_len;
    return pos;
}

size_t encodePingReq(uint8_t *out, size_t out_cap)
{
    if (out == nullptr || out_cap < 2U) {
        return 0;
    }
    out[0] = 0xC0U;
    out[1] = 0x00U;
    return 2U;
}

} // namespace MqttPacket
