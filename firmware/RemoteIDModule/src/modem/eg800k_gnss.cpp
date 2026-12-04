#include "modem/eg800k_gnss.h"

#if !defined(ARDUINO) || defined(TDM_ENABLE_EG800K)

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(ARDUINO) && defined(TDM_ENABLE_EG800K)
#include <Arduino.h>
#include <opendroneid.h>
#include "core/debug.h"
#include "modem/eg800k_modem.h"
#include "rid/gnss_store.h"
#endif

namespace Eg800kGnssParser {

static void copyTrunc(char *dst, size_t dst_cap, const char *src)
{
    if (dst == nullptr || dst_cap == 0) return;
    if (src == nullptr) {
        dst[0] = '\0';
        return;
    }
    size_t n = strlen(src);
    if (n >= dst_cap) {
        n = dst_cap - 1U;
    }
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static void trimInPlace(char *s)
{
    if (s == nullptr) return;
    char *start = s;
    while (*start && isspace((unsigned char)*start)) {
        start++;
    }
    size_t len = strlen(start);
    while (len > 0 && isspace((unsigned char)start[len - 1])) {
        start[--len] = '\0';
    }
    if (start != s) {
        memmove(s, start, len + 1U);
    }
}

bool parseQgpsloc(const char *response, TDM2421GNSSFix &fix)
{
    if (response == nullptr) return false;
    const char *p = strstr(response, "+QGPSLOC:");
    if (p == nullptr) return false;
    p += 9;

    const char *e = strchr(p, '\n');
    size_t line_len = (e != nullptr) ? (size_t)(e - p) : strlen(p);
    char line[192];
    if (line_len >= sizeof(line)) {
        line_len = sizeof(line) - 1U;
    }
    memcpy(line, p, line_len);
    line[line_len] = '\0';
    trimInPlace(line);

    // Cấu trúc phản hồi AT+QGPSLOC=2 trên Quectel EG800K:
    //   UTC,latitude,longitude,HDOP,altitude,fix,COG,spkm,spkn,date,nsat
    // Ví dụ khi đứng yên (cột COG bị bỏ trống ",,"):
    //   030336.00,21.06777,105.81160,1.54,-10.1,3,,0.046,0.025,150926,22
    // LƯU Ý: Không được dùng strtok()/strtok_r() vì nó tự gộp nhiều dấu phẩy liên tiếp,
    // làm lệch toàn bộ các cột vận tốc / ngày / số vệ tinh phía sau. Phải tách thủ công từng dấu ','.
    char fields[11][32] {};
    size_t nf = 0;
    const char *cur = line;
    while (nf < 11U) {
        const char *comma = strchr(cur, ',');
        if (comma == nullptr) {
            copyTrunc(fields[nf], sizeof(fields[nf]), cur);
            trimInPlace(fields[nf]);
            nf++;
            break;
        }
        size_t flen = (size_t)(comma - cur);
        if (flen >= sizeof(fields[nf])) {
            flen = sizeof(fields[nf]) - 1U;
        }
        memcpy(fields[nf], cur, flen);
        fields[nf][flen] = '\0';
        trimInPlace(fields[nf]);
        nf++;
        cur = comma + 1;
    }
    if (nf != 11U) {
        return false;
    }

    if (fields[1][0] == '\0' || fields[2][0] == '\0' || fields[5][0] == '\0') {
        return false;
    }

    const double lat = strtod(fields[1], nullptr);
    const double lon = strtod(fields[2], nullptr);
    const float hdop = fields[3][0] ? strtof(fields[3], nullptr) : 99.9f;
    const float alt = fields[4][0] ? strtof(fields[4], nullptr) : 0.0f;
    const int fix_type = atoi(fields[5]);
    const float course = fields[6][0] ? strtof(fields[6], nullptr) : 0.0f;
    const float speed_kmh = fields[7][0] ? strtof(fields[7], nullptr) : 0.0f;
    int sats = fields[10][0] ? atoi(fields[10]) : 0;

    if ((fix_type != 2 && fix_type != 3) ||
        lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0 ||
        (lat == 0.0 && lon == 0.0)) {
        return false;
    }
    if (sats < 0) sats = 0;
    if (sats > 255) sats = 255;

    memset(&fix, 0, sizeof(fix));
    fix.valid = true;
    fix.latitude = lat;
    fix.longitude = lon;
    fix.altitude_m = alt;
    fix.speed_mps = speed_kmh / 3.6f;
    fix.course_deg = course;
    fix.hdop = hdop;
    fix.fix_type = (uint8_t)fix_type;
    fix.satellites = (uint8_t)sats;
    fix.course_valid = (fields[6][0] != '\0');
    fix.dop_valid = false;
    copyTrunc(fix.utc, sizeof(fix.utc), fields[0]);
    copyTrunc(fix.date, sizeof(fix.date), fields[9]);
    return true;
}

bool parseGsa(const char *response, float &pdop, float &hdop, float &vdop, uint8_t &used)
{
    if (response == nullptr) return false;
    const char *pos = response;

    while (true) {
        const char *start = strchr(pos, '$');
        if (start == nullptr) return false;
        const char *end = strchr(start, '\n');
        size_t len = (end != nullptr) ? (size_t)(end - start) : strlen(start);
        pos = (end != nullptr) ? (end + 1) : (start + len);

        char line[160];
        if (len >= sizeof(line)) len = sizeof(line) - 1U;
        memcpy(line, start, len);
        line[len] = '\0';
        trimInPlace(line);

        if (strlen(line) < 7U || strncmp(line + 3, "GSA", 3) != 0) {
            continue;
        }
        char *star = strchr(line, '*');
        if (star != nullptr) {
            *star = '\0';
        }

        char f[20][16] {};
        int nf = 0;
        const char *cur = line;
        while (nf < 20) {
            const char *cm = strchr(cur, ',');
            if (cm == nullptr) {
                copyTrunc(f[nf++], sizeof(f[0]), cur);
                break;
            }
            size_t flen = (size_t)(cm - cur);
            if (flen >= sizeof(f[0])) flen = sizeof(f[0]) - 1U;
            memcpy(f[nf], cur, flen);
            f[nf][flen] = '\0';
            nf++;
            cur = cm + 1;
        }
        if (nf < 18) continue;

        const int fixmode = atoi(f[2]);
        if (fixmode < 2) continue;

        uint8_t n = 0;
        for (int i = 3; i <= 14 && i < nf; i++) {
            if (f[i][0] != '\0') n++;
        }
        if (f[15][0] == '\0' || f[16][0] == '\0' || f[17][0] == '\0') {
            continue;
        }
        pdop = strtof(f[15], nullptr);
        hdop = strtof(f[16], nullptr);
        vdop = strtof(f[17], nullptr);
        used = n;
        return true;
    }
}

} // namespace Eg800kGnssParser

#if defined(ARDUINO) && defined(TDM_ENABLE_EG800K)

Eg800kGnss eg800k_gnss;

bool Eg800kGnss::ensureRunning(Eg800kModem &modem)
{
    String r = modem.sendAT("AT+QGPS?", 1000);
    if (r.indexOf("+QGPS: 1") >= 0) {
        started_ = true;
        (void)modem.sendAT("AT+QGPSCFG=\"nmeasrc\",1", 1000);
        tdmDebugPrintln(1, "[GNSS] EG800K GNSS already running");
        return true;
    }

    tdmDebugPrintln(1, "[GNSS] resetting EG800K GNSS engine");
    (void)modem.sendAT("AT+QGPSEND", 1200);
    delay(250);

    r = modem.sendAT("AT+QGPS=1", 2000);
    if (r.indexOf("OK") < 0) {
        tdmDebugPrintln(1, "[GNSS] AT+QGPS=1 did not return OK; verifying state");
    }

    delay(250);
    r = modem.sendAT("AT+QGPS?", 1000);
    started_ = (r.indexOf("+QGPS: 1") >= 0);
    if (started_) {
        (void)modem.sendAT("AT+QGPSCFG=\"nmeasrc\",1", 1000);
        tdmDebugPrintln(1, "[GNSS] EG800K GNSS started and verified (+QGPS: 1)");
    } else {
        tdmDebugPrintln(1, "[GNSS] EG800K GNSS unavailable/not started (+QGPS: 1 not seen)");
    }
    return started_;
}

void Eg800kGnss::refreshDop(Eg800kModem &modem)
{
    const String r = modem.sendAT("AT+QGPSGNMEA=\"GSA\"", 1000);
    float p = 0, h = 0, v = 0;
    uint8_t used = 0;
    if (!Eg800kGnssParser::parseGsa(r.c_str(), p, h, v, used)) {
        return;
    }
    const uint32_t now_ms = millis();
    last_dop_ms_ = now_ms;
    tdm2421_gnss.updateEg800kDop(p, h, v, used, now_ms);
}

void Eg800kGnss::refresh(Eg800kModem &modem, bool skip_dop)
{
    if (!started_ && !ensureRunning(modem)) {
        return;
    }

    const String r = modem.sendAT("AT+QGPSLOC=2", 900);
    TDM2421GNSSFix fix {};
    if (!Eg800kGnssParser::parseQgpsloc(r.c_str(), fix)) {
        // Mã lỗi Quectel +CME ERROR: 516 nghĩa là engine GNSS đang chạy bình thường nhưng
        // chưa chốt được tọa độ vệ tinh (chưa có fix), không phải lỗi phần cứng/mạng.
        if (r.indexOf("+CME ERROR: 516") >= 0) {
            static uint32_t last_no_fix_print = 0;
            if (millis() - last_no_fix_print >= 5000) {
                last_no_fix_print = millis();
                tdmDebugPrintln(1, "[GNSS] NO FIX (CME 516) - waiting for satellites");
            }
        } else {
            static uint32_t last_parse_print = 0;
            if (millis() - last_parse_print >= 5000) {
                last_parse_print = millis();
                tdmDebugPrintln(1, "[GNSS] QGPSLOC response has no valid fix");
            }
        }
        return;
    }

    const uint32_t now_ms = millis();
    TDM2421GnssRecord rec {};
    rec.valid = true;
    rec.latitude = fix.latitude;
    rec.longitude = fix.longitude;
    rec.altitude_msl_m = fix.altitude_m;
    rec.height_agl_m = fix.altitude_m;
    rec.height_valid = true;
    rec.speed_mps = fix.speed_mps;
    rec.speed_vertical_mps = 0.0f;
    rec.course_deg = fix.course_deg;
    rec.course_valid = fix.course_valid;
    rec.hdop = fix.hdop;
    rec.fix_type = fix.fix_type;
    rec.satellites = fix.satellites;
    rec.odid_status = ODID_STATUS_AIRBORNE;
    rec.odid_timestamp_s = 0.0f;
    snprintf(rec.utc, sizeof(rec.utc), "%s", fix.utc);
    snprintf(rec.date, sizeof(rec.date), "%s", fix.date);
    snprintf(rec.sub_source, sizeof(rec.sub_source), "EG800K");
    rec.updated_ms = now_ms;
    tdm2421_gnss.updateEg800k(rec);

    if (!skip_dop && (uint32_t)(now_ms - last_dop_ms_) >= 10000U) {
        refreshDop(modem);
    }

    static uint32_t last_print = 0;
    if (now_ms - last_print >= 5000) {
        last_print = now_ms;
        tdmDebugPrintf(2, "[GNSS] fix=%u sats=%u lat=%.7f lon=%.7f alt=%.1f speed=%.2f course=%.1f hdop=%.1f\r\n",
                       fix.fix_type, fix.satellites, fix.latitude, fix.longitude,
                       fix.altitude_m, fix.speed_mps, fix.course_deg, fix.hdop);
    }
}

bool Eg800kGnss::getLatestFix(TDM2421GNSSFix &out, uint32_t max_age_ms) const
{
    memset(&out, 0, sizeof(out));
    TDM2421GnssRecord rec {};
    if (!tdm2421_gnss.getEg800k(rec, max_age_ms, millis())) {
        return false;
    }
    out.valid = rec.valid;
    out.latitude = rec.latitude;
    out.longitude = rec.longitude;
    out.altitude_m = rec.altitude_msl_m;
    out.speed_mps = rec.speed_mps;
    out.course_deg = rec.course_deg;
    out.hdop = rec.hdop;
    out.pdop = rec.pdop;
    out.vdop = rec.vdop;
    out.fix_type = rec.fix_type;
    out.satellites = rec.satellites;
    out.satellites_used = rec.satellites_used;
    out.course_valid = rec.course_valid;
    out.dop_valid = rec.dop_valid;
    snprintf(out.utc, sizeof(out.utc), "%s", rec.utc);
    snprintf(out.date, sizeof(out.date), "%s", rec.date);
    out.age_ms = rec.age_ms;
    return true;
}

#endif // ARDUINO && TDM_ENABLE_EG800K

#endif // !ARDUINO || TDM_ENABLE_EG800K
