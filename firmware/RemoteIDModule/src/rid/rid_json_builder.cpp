#include "rid/rid_json_builder.h"

#include <stdio.h>
#include <string.h>

namespace RidJsonBuilder {

void wifiChannelString(uint8_t channel, char *out, size_t out_len)
{
    if (out == nullptr || out_len == 0) return;
    if (channel >= 1 && channel <= 13) {
        const int mhz = 2407 + 5 * channel;
        snprintf(out, out_len, "%d.%03dGHz", mhz / 1000, mhz % 1000);
    } else if (channel == 14) {
        snprintf(out, out_len, "2.484GHz");
    } else {
        out[0] = '\0';
    }
}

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
                       size_t out_cap)
{
    if (out == nullptr || out_cap == 0) {
        return -1;
    }
    const char *safe_dev = (device_id != nullptr) ? device_id : "";
    const char *safe_bw  = (bandwidth != nullptr) ? bandwidth : "";
    const char *safe_ver = (version != nullptr) ? version : "";

    const bool have_basic_id =
        uas.BasicIDValid[0] &&
        strnlen((const char *)uas.BasicID[0].UASID, 20) > 0;

    const char *object_id = have_basic_id
        ? (const char *)uas.BasicID[0].UASID
        : safe_dev;
    const char *uas_sn = object_id;

    const char *operator_id =
        (uas.OperatorIDValid &&
         strnlen((const char *)uas.OperatorID.OperatorId, 20) > 0)
            ? (const char *)uas.OperatorID.OperatorId
            : "";

    char channel[20];
    wifiChannelString(wifi_channel, channel, sizeof(channel));

    const int n = snprintf(
        out, out_cap,
        "{\"deviceId\":\"%s\",\"msgCnt\":%lu,\"objects\":[{"
        "\"altitude\":%.2f,\"extension\":{"
        "\"bandWidth\":\"%s\",\"channel\":\"%s\",\"objectType\":30,"
        "\"pilotLat\":%.15f,\"pilotLon\":%.15f,\"uavModel\":\"\",\"uavSN\":\"%s\",\"operatorId\":\"%s\","
        "\"rssi\":%d,\"signalQuality\":%d},"
        "\"height\":%.2f,\"latitude\":%.15f,\"longitude\":%.15f,"
        "\"objectId\":\"%s\",\"speed\":%.2f,\"time\":%llu}],"
        "\"ptTime\":%llu,\"ver\":\"%s\"}",
        safe_dev,
        (unsigned long)msg_cnt,
        uas.Location.AltitudeGeo,
        safe_bw,
        channel,
        uas.SystemValid ? uas.System.OperatorLatitude : 0.0,
        uas.SystemValid ? uas.System.OperatorLongitude : 0.0,
        uas_sn,
        operator_id,
        rssi_dbm,
        signal_quality_csq,
        uas.Location.Height,
        uas.Location.Latitude,
        uas.Location.Longitude,
        object_id,
        uas.Location.SpeedHorizontal,
        (unsigned long long)unix_ts_ms,
        (unsigned long long)unix_ts_ms,
        safe_ver);

    if (n <= 0 || (size_t)n >= out_cap) {
        return -1;
    }
    return n;
}

} // namespace RidJsonBuilder
