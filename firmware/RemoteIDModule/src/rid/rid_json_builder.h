/*
  Bộ tạo bản tin JSON chuẩn "p3000m/data" cho Network Remote ID qua MQTT:
    - Dùng chung duy nhất cấu trúc UAS_data với nhánh phát sóng Wi-Fi/BLE để đảm bảo đồng nhất định danh
    - Tự động quy đổi kênh Wi-Fi 2.4 GHz (1..14) sang tần số hiển thị (ví dụ kênh 6 -> "2.437GHz")
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <opendroneid.h>

namespace RidJsonBuilder {

void wifiChannelString(uint8_t channel, char *out, size_t out_len);

int buildP3000mPayload(const ODID_UAS_Data &uas,
                       const char *device_id,
                       const char *bandwidth,
                       const char *version,
                       uint8_t wifi_channel,
                       int rssi_dbm,
                       int signal_quality_csq,
                       uint32_t msg_cnt,
                       uint64_t unix_ts_ms,
                       char *out,
                       size_t out_cap);

} // namespace RidJsonBuilder
