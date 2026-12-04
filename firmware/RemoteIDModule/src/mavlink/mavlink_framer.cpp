#include "mavlink/mavlink_framer.h"

void TDM2421MavlinkFramer::reset()
{
    state_ = State::WAIT_STX;
    is_v2_ = false;
    pos_ = 0;
    expected_len_ = 0;
}

bool TDM2421MavlinkFramer::feedByte(uint8_t b)
{
    switch (state_) {
    case State::WAIT_STX:
        if (b == 0xFD || b == 0xFE) {
            is_v2_ = (b == 0xFD);
            buf_[0] = b;
            pos_ = 1;
            expected_len_ = 0;
            state_ = State::READ_LEN;
        }
        return false;

    case State::READ_LEN:
        buf_[pos_++] = b;
        if (!is_v2_) {
            expected_len_ = (uint16_t)(6U + (uint16_t)b + 2U);
            state_ = State::READ_BODY;
        } else {
            state_ = State::READ_INCOMPAT;
        }
        return false;

    case State::READ_INCOMPAT: {
        // MAVLink v2 hiện chỉ định nghĩa bit 0x01 (IFLAG_SIGNED). Nếu thấy bit lạ,
        // khả năng cao là byte 0xFD giả nằm giữa payload -> reset để tìm lại STX thật.
        if ((b & ~0x01U) != 0U) {
            reset();
            return false;
        }
        buf_[pos_++] = b;
        const uint16_t payload_len = buf_[1];
        const uint16_t sig_len = (b & 0x01U) ? 13U : 0U;
        expected_len_ = (uint16_t)(10U + payload_len + 2U + sig_len);
        if (expected_len_ > TDM2421_C2_MAX_FRAME_LEN) {
            reset();
            return false;
        }
        state_ = State::READ_BODY;
        return false;
    }

    case State::READ_BODY:
        if (pos_ >= TDM2421_C2_MAX_FRAME_LEN) {
            reset();
            return false;
        }
        buf_[pos_++] = b;
        if (pos_ >= expected_len_) {
            state_ = State::WAIT_STX;
            return true;
        }
        return false;
    }

    reset();
    return false;
}
