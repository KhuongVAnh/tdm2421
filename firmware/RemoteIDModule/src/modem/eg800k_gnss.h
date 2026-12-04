#pragma once

#include <stddef.h>
#include <stdint.h>

#if defined(ARDUINO)
#include "core/board_config.h"
#endif

#if !defined(ARDUINO) || defined(TDM_ENABLE_EG800K)

struct TDM2421GNSSFix {
    bool valid;
    double latitude;
    double longitude;
    float altitude_m;
    float speed_mps;
    float course_deg;
    float hdop;
    float pdop;
    float vdop;
    uint8_t fix_type;
    uint8_t satellites;
    uint8_t satellites_used;
    bool course_valid;
    bool dop_valid;
    char utc[16];
    char date[8];
    uint32_t age_ms;
};

namespace Eg800kGnssParser {

// Giải mã phản hồi "AT+QGPSLOC=2" của Quectel EG800K (giữ nguyên các cột rỗng như COG ",,").
bool parseQgpsloc(const char *response, TDM2421GNSSFix &fix);

// Giải mã câu NMEA "$xxGSA" để lấy PDOP, HDOP, VDOP và số vệ tinh sử dụng.
bool parseGsa(const char *response, float &pdop, float &hdop, float &vdop, uint8_t &used);

} // namespace Eg800kGnssParser

#if defined(ARDUINO) && defined(TDM_ENABLE_EG800K)

class Eg800kModem;

class Eg800kGnss {
public:
    bool ensureRunning(Eg800kModem &modem);
    void refresh(Eg800kModem &modem, bool skip_dop = false);
    void refreshDop(Eg800kModem &modem);

    bool getLatestFix(TDM2421GNSSFix &out, uint32_t max_age_ms = 5000) const;
    bool isEngineRunning() const { return started_; }

private:
    bool started_ = false;
    uint32_t last_dop_ms_ = 0;
};

extern Eg800kGnss eg800k_gnss;

#endif // ARDUINO && TDM_ENABLE_EG800K

#endif // !ARDUINO || TDM_ENABLE_EG800K
