#pragma once

#include <stddef.h>
#include <stdint.h>

// Kích thước tối đa 1 frame MAVLink v2 trên dây (header 10 + payload 255 + CRC 2 + sig 13 = 280).
static constexpr size_t TDM2421_C2_MAX_FRAME_LEN = 280;

/*
  Bộ tách khung (wire framer) MAVLink v1/v2 thuần theo header trên dây:
    - MAVLink v1 (STX 0xFE): 6B header + payload_len + 2B CRC (8..263 B)
    - MAVLink v2 (STX 0xFD): 10B header + payload_len + 2B CRC + 13B signature nếu incompat_flags & 0x01 (12..280 B)
  Không tra bảng MAVLINK_MESSAGE_CRCS và không sửa đổi/cắt bớt byte gốc, giúp chuyển tiếp
  nguyên vẹn cả các bản tin MAVLink 2 đời mới như LINK_NODE_STATUS (#8), EXTENDED_SYS_STATE (#245).
 */
class TDM2421MavlinkFramer {
public:
    void reset();
    bool feedByte(uint8_t b);
    bool isIdle() const { return state_ == State::WAIT_STX; }
    const uint8_t *frameData() const { return buf_; }
    uint16_t frameLen() const { return expected_len_; }

private:
    enum class State : uint8_t {
        WAIT_STX = 0,
        READ_LEN,
        READ_INCOMPAT,
        READ_BODY,
    };

    State state_ = State::WAIT_STX;
    bool is_v2_ = false;
    uint16_t pos_ = 0;
    uint16_t expected_len_ = 0;
    uint8_t buf_[TDM2421_C2_MAX_FRAME_LEN] {};
};
