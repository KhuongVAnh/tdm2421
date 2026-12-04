#include "rid/rid_coordinator.h"

#include <string.h>
#include "core/board_config.h"
#include "core/debug.h"
#include "core/led.h"
#include "core/options.h"
#include "core/parameters.h"
#if defined(TDM_ENABLE_EG800K)
#include "net/tdm_net_worker.h"
#include "rid/gnss_store.h"
#endif

#define IMIN(x, y) ((x) < (y) ? (x) : (y))
#define ODID_COPY_STR(to, from) strncpy(to, (const char*)from, IMIN(sizeof(to), sizeof(from)))

ODID_UAS_Data UAS_data;
String status_reason;
String status_data_source = "BOOT";
bool status_mavlink_connected = false;
uint32_t status_mavlink_age_ms = 0;

RidCoordinator rid_coordinator;

#if defined(ENABLE_RID_FAKE_TEST)
#define RID_FAKE_TEST_MODE 1
#else
#define RID_FAKE_TEST_MODE 0
#endif

#if RID_FAKE_TEST_MODE
static constexpr int32_t FAKE_LAT = 210677783;
static constexpr int32_t FAKE_LON = 1058113251;
static constexpr float   FAKE_ALT_M = 50.0f;
static constexpr float   FAKE_SPEED_MPS = 5.0f;
static constexpr float   FAKE_HEADING_DEG = 90.0f;

static void fill_fake_test_location(void)
{
    odid_initUasData(&UAS_data);

    UAS_data.BasicID[0].UAType = ODID_UATYPE_HELICOPTER_OR_MULTIROTOR;
    UAS_data.BasicID[0].IDType = ODID_IDTYPE_SERIAL_NUMBER;
    strncpy(UAS_data.BasicID[0].UASID, "1866ASDD0000VT4", sizeof(UAS_data.BasicID[0].UASID) - 1);
    UAS_data.BasicID[0].UASID[sizeof(UAS_data.BasicID[0].UASID) - 1] = '\0';
    UAS_data.BasicIDValid[0] = 1;

    UAS_data.Location.Status = ODID_STATUS_AIRBORNE;
    UAS_data.Location.Direction = FAKE_HEADING_DEG;
    UAS_data.Location.SpeedHorizontal = FAKE_SPEED_MPS;
    UAS_data.Location.SpeedVertical = 0.0f;
    UAS_data.Location.Latitude = FAKE_LAT * 1.0e-7;
    UAS_data.Location.Longitude = FAKE_LON * 1.0e-7;
    UAS_data.Location.AltitudeBaro = FAKE_ALT_M;
    UAS_data.Location.AltitudeGeo = FAKE_ALT_M;
    UAS_data.Location.Height = FAKE_ALT_M;
    UAS_data.Location.TimeStamp = 1.0f;
    UAS_data.LocationValid = 1;
}

static void run_fake_test_mode(void)
{
    fill_fake_test_location();

    static uint32_t last_print_ms;
    const uint32_t now_ms = millis();
    if (now_ms - last_print_ms < 1000) {
        return;
    }
    last_print_ms = now_ms;

    ODID_Location_encoded encoded {};
    const int enc_result = encodeLocationMessage(&encoded, &UAS_data.Location);
    Serial.printf(
        "[RID TEST] lat=%.7f lon=%.7f alt=%.1f m speed=%.1f m/s hdg=%.1f deg encode=%s\r\n",
        UAS_data.Location.Latitude,
        UAS_data.Location.Longitude,
        UAS_data.Location.AltitudeGeo,
        UAS_data.Location.SpeedHorizontal,
        UAS_data.Location.Direction,
        enc_result == ODID_SUCCESS ? "OK" : "FAIL");
}
#endif

#if defined(TDM_ENABLE_EG800K)
static void apply_gnss_record_to_location(const TDM2421GnssRecord &rec)
{
    UAS_data.Location.Status = (ODID_status_t)rec.odid_status;
    UAS_data.Location.Direction = rec.course_valid ? rec.course_deg : 361.0f;
    UAS_data.Location.SpeedHorizontal = rec.speed_mps;
    UAS_data.Location.SpeedVertical = rec.speed_vertical_mps;
    UAS_data.Location.Latitude = rec.latitude;
    UAS_data.Location.Longitude = rec.longitude;
    UAS_data.Location.AltitudeGeo = rec.altitude_msl_m;
    UAS_data.Location.AltitudeBaro = rec.altitude_msl_m;
    UAS_data.Location.HeightType = ODID_HEIGHT_REF_OVER_TAKEOFF;
    UAS_data.Location.Height = rec.height_valid ? rec.height_agl_m : rec.altitude_msl_m;
    UAS_data.Location.TimeStamp = rec.odid_timestamp_s;
    UAS_data.LocationValid = 1;
}
#endif

void RidCoordinator::initWifiApIfEnabled()
{
    if (g.webserver_enable) {
        wifi_.init();
    }
}

void RidCoordinator::init()
{
    odid_initUasData(&UAS_data);
    pfst_check_ok_ = true;
}

const char *RidCoordinator::checkParse() const
{
    String ret = "";
    {
        ODID_Location_encoded encoded {};
        if (encodeLocationMessage(&encoded, &UAS_data.Location) != ODID_SUCCESS) {
            ret += "LOC ";
        }
    }
    {
        ODID_System_encoded encoded {};
        if (encodeSystemMessage(&encoded, &UAS_data.System) != ODID_SUCCESS) {
            ret += "SYS ";
        }
    }
    {
        ODID_BasicID_encoded encoded {};
        if (UAS_data.BasicIDValid[0] == 1 &&
            encodeBasicIDMessage(&encoded, &UAS_data.BasicID[0]) != ODID_SUCCESS) {
            ret += "ID_1 ";
        }
        memset(&encoded, 0, sizeof(encoded));
        if (UAS_data.BasicIDValid[1] == 1 &&
            encodeBasicIDMessage(&encoded, &UAS_data.BasicID[1]) != ODID_SUCCESS) {
            ret += "ID_2 ";
        }
    }
    {
        ODID_SelfID_encoded encoded {};
        if (encodeSelfIDMessage(&encoded, &UAS_data.SelfID) != ODID_SUCCESS) {
            ret += "SELF_ID ";
        }
    }
    {
        ODID_OperatorID_encoded encoded {};
        if (encodeOperatorIDMessage(&encoded, &UAS_data.OperatorID) != ODID_SUCCESS) {
            ret += "OP_ID ";
        }
    }
    if (ret.length() > 0) {
        static char return_string[50];
        memset(return_string, 0, sizeof(return_string));
        snprintf(return_string, sizeof(return_string) - 1, "bad %s data", ret.c_str());
        return return_string;
    }
    return nullptr;
}

void RidCoordinator::setDataFromTransport(Transport &t)
{
    const auto &operator_id = t.get_operator_id();
    const auto &basic_id = t.get_basic_id();
    const auto &system = t.get_system();
    const auto &self_id = t.get_self_id();
    const auto &location = t.get_location();

    odid_initUasData(&UAS_data);

    if (!g.have_basic_id_info() && !(g.options & OPTIONS_DONT_SAVE_BASIC_ID_TO_PARAMETERS)) {
        if (basic_id.ua_type != 0 &&
            basic_id.id_type != 0 &&
            strnlen((const char *)basic_id.uas_id, 20) > 0) {
            g.set_by_name_uint8("UAS_TYPE", basic_id.ua_type);
            g.set_by_name_uint8("UAS_ID_TYPE", basic_id.id_type);
            char uas_id[21] {};
            ODID_COPY_STR(uas_id, basic_id.uas_id);
            g.set_by_name_string("UAS_ID", uas_id);
        }
    }

    const bool mav_basic_id_valid =
        basic_id.ua_type != 0 &&
        basic_id.id_type != 0 &&
        strnlen((const char *)basic_id.uas_id, 20) > 0;

    if (mav_basic_id_valid) {
        UAS_data.BasicID[0].UAType = (ODID_uatype_t)basic_id.ua_type;
        UAS_data.BasicID[0].IDType = (ODID_idtype_t)basic_id.id_type;
        ODID_COPY_STR(UAS_data.BasicID[0].UASID, basic_id.uas_id);
        UAS_data.BasicIDValid[0] = 1;

        if (g.have_basic_id_2_info() &&
            strcmp((const char *)g.uas_id_2, (const char *)basic_id.uas_id) != 0) {
            UAS_data.BasicID[1].UAType = (ODID_uatype_t)g.ua_type_2;
            UAS_data.BasicID[1].IDType = (ODID_idtype_t)g.id_type_2;
            ODID_COPY_STR(UAS_data.BasicID[1].UASID, g.uas_id_2);
            UAS_data.BasicIDValid[1] = 1;
        }
    } else if (g.have_basic_id_info()) {
        UAS_data.BasicID[0].UAType = (ODID_uatype_t)g.ua_type;
        UAS_data.BasicID[0].IDType = (ODID_idtype_t)g.id_type;
        ODID_COPY_STR(UAS_data.BasicID[0].UASID, g.uas_id);
        UAS_data.BasicIDValid[0] = 1;

        if (g.have_basic_id_2_info()) {
            UAS_data.BasicID[1].UAType = (ODID_uatype_t)g.ua_type_2;
            UAS_data.BasicID[1].IDType = (ODID_idtype_t)g.id_type_2;
            ODID_COPY_STR(UAS_data.BasicID[1].UASID, g.uas_id_2);
            UAS_data.BasicIDValid[1] = 1;
        }
    }

    if (strlen(operator_id.operator_id) > 0) {
        UAS_data.OperatorID.OperatorIdType = (ODID_operatorIdType_t)operator_id.operator_id_type;
        ODID_COPY_STR(UAS_data.OperatorID.OperatorId, operator_id.operator_id);
        UAS_data.OperatorIDValid = 1;
    }

    if (strlen(self_id.description) > 0) {
        UAS_data.SelfID.DescType = (ODID_desctype_t)self_id.description_type;
        ODID_COPY_STR(UAS_data.SelfID.Desc, self_id.description);
        UAS_data.SelfIDValid = 1;
    }

    if (system.timestamp != 0) {
        UAS_data.System.OperatorLocationType = (ODID_operator_location_type_t)system.operator_location_type;
        UAS_data.System.ClassificationType = (ODID_classification_type_t)system.classification_type;
        UAS_data.System.OperatorLatitude = system.operator_latitude * 1.0e-7;
        UAS_data.System.OperatorLongitude = system.operator_longitude * 1.0e-7;
        UAS_data.System.AreaCount = system.area_count;
        UAS_data.System.AreaRadius = system.area_radius;
        UAS_data.System.AreaCeiling = system.area_ceiling;
        UAS_data.System.AreaFloor = system.area_floor;
        UAS_data.System.CategoryEU = (ODID_category_EU_t)system.category_eu;
        UAS_data.System.ClassEU = (ODID_class_EU_t)system.class_eu;
        UAS_data.System.OperatorAltitudeGeo = system.operator_altitude_geo;
        UAS_data.System.Timestamp = system.timestamp;
        UAS_data.SystemValid = 1;
    }

    if (location.timestamp != 0) {
        UAS_data.Location.Status = (ODID_status_t)location.status;
        UAS_data.Location.Direction = location.direction * 0.01;
        UAS_data.Location.SpeedHorizontal = location.speed_horizontal * 0.01;
        UAS_data.Location.SpeedVertical = location.speed_vertical * 0.01;
        UAS_data.Location.Latitude = location.latitude * 1.0e-7;
        UAS_data.Location.Longitude = location.longitude * 1.0e-7;
        UAS_data.Location.AltitudeBaro = location.altitude_barometric;
        UAS_data.Location.AltitudeGeo = location.altitude_geodetic;
        UAS_data.Location.HeightType = (ODID_Height_reference_t)location.height_reference;
        UAS_data.Location.Height = location.height;
        UAS_data.Location.HorizAccuracy = (ODID_Horizontal_accuracy_t)location.horizontal_accuracy;
        UAS_data.Location.VertAccuracy = (ODID_Vertical_accuracy_t)location.vertical_accuracy;
        UAS_data.Location.BaroAccuracy = (ODID_Vertical_accuracy_t)location.barometer_accuracy;
        UAS_data.Location.SpeedAccuracy = (ODID_Speed_accuracy_t)location.speed_accuracy;
        UAS_data.Location.TSAccuracy = (ODID_Timestamp_accuracy_t)location.timestamp_accuracy;
        UAS_data.Location.TimeStamp = location.timestamp;
        UAS_data.LocationValid = 1;
    }

    const uint32_t now_ms = millis();
    const uint32_t location_age_ms = now_ms - t.get_last_location_ms();
    const uint32_t last_location_age_ms = now_ms - last_location_ms_;
    if (location_age_ms < last_location_age_ms) {
        last_location_ms_ = t.get_last_location_ms();
    }
}

void RidCoordinator::transmitWireless(uint32_t now_ms)
{
#if !defined(TDM_ENABLE_EG800K) || TDM2421_ENABLE_RID
    static uint32_t last_update_wifi_nan_ms;
    if (g.wifi_nan_rate > 0 &&
        now_ms - last_update_wifi_nan_ms > 1000 / g.wifi_nan_rate) {
        last_update_wifi_nan_ms = now_ms;
        wifi_.transmit_nan(UAS_data);
    }

    static uint32_t last_update_wifi_beacon_ms;
    if (g.wifi_beacon_rate > 0 &&
        now_ms - last_update_wifi_beacon_ms > 1000 / g.wifi_beacon_rate) {
        last_update_wifi_beacon_ms = now_ms;
        wifi_.transmit_beacon(UAS_data);
    }

    static uint32_t last_update_bt5_ms;
    if (g.bt5_rate > 0 &&
        now_ms - last_update_bt5_ms > 1000 / g.bt5_rate) {
        last_update_bt5_ms = now_ms;
        ble_.transmit_longrange(UAS_data);
    }

    static uint32_t last_update_bt4_ms;
    const int bt4_states = UAS_data.BasicIDValid[1] ? 7 : 6;
    if (g.bt4_rate > 0 &&
        now_ms - last_update_bt4_ms > (1000.0f / bt4_states) / g.bt4_rate) {
        last_update_bt4_ms = now_ms;
        ble_.transmit_legacy(UAS_data);
    }
#else
    (void)now_ms;
#endif
}

void RidCoordinator::step(MAVLinkSerial &mavlink1, MAVLinkSerial *mavlink2, WebInterface &webif)
{
    uint32_t now_ms = millis();

#if RID_FAKE_TEST_MODE
    (void)mavlink1;
    (void)mavlink2;
    run_fake_test_mode();

    led.update();
    status_reason = "RID FAKE TEST";
    status_data_source = "FAKE_TEST";
    status_mavlink_connected = false;
    status_mavlink_age_ms = 0;

    if (g.webserver_enable) {
        webif.update();
    }
#if defined(TDM_ENABLE_EG800K)
    tdm_net_worker.submit(UAS_data, g.wifi_channel);
#endif

#else
    mavlink1.update();
    if (mavlink2 != nullptr) {
        mavlink2->update();
    }

    // BẮT BUỘC cập nhật lại now_ms SAU KHI mavlink1.update() chạy xong:
    // Vì hàm thu MAVLink đóng dấu thời gian gói mới bằng millis() tức thời; nếu lấy now_ms từ đầu hàm
    // thì phép trừ không dấu (now_ms - transport_last_location_ms) sẽ bị tràn về ~UINT32_MAX và nhảy nhầm sang EG800K 1 vòng.
    now_ms = millis();

    auto &transport = mavlink1;
    const uint32_t transport_last_location_ms = transport.get_last_location_ms();
    const uint32_t last_system_ms = transport.get_last_system_ms();
    // Giữ trễ (hysteresis) 6.5 giây cho nguồn MAVLink để tránh nhấp nháy nguồn qua lại giữa các nhịp gửi thưa của FC
    static constexpr uint32_t MAV_LOCATION_HOLD_MS = 6500;
    const uint32_t mav_location_age_ms = transport_last_location_ms == 0 ? UINT32_MAX :
                                         now_ms - transport_last_location_ms;
    const bool mav_location_fresh = (transport_last_location_ms != 0 &&
                                     mav_location_age_ms <= MAV_LOCATION_HOLD_MS);

    status_mavlink_connected = mavlink_fc_connected() || mav_location_fresh;
    status_mavlink_age_ms = transport_last_location_ms == 0 ? 0 :
                            now_ms - transport_last_location_ms;
#if defined(TDM_ENABLE_EG800K)
    tdm_net_worker.setMavLocationFresh(mav_location_fresh);
#endif

    led.update();
    status_reason = "";

    setDataFromTransport(transport);

#if defined(TDM_ENABLE_EG800K)
    // Cơ chế chốt giữ định danh MAVLink (Sticky Identity Latch v7) tách rời khỏi nguồn tọa độ:
    // Chỉ cập nhật chốt khi thực sự nhận được bản tin định danh MỚI hợp lệ từ FC. Nhờ vậy khi cáp MAVLink
    // bị lỏng hoặc FC mất GPS phải chuyển sang tọa độ dự phòng của EG800K, mã UAS_ID / OperatorID / tọa độ Pilot
    // cuối cùng vẫn được bảo toàn thay vì bị xóa trắng bởi setDataFromTransport().
    static ODID_BasicID_data last_good_mav_basic_id {};
    static ODID_OperatorID_data last_good_mav_operator_id {};
    static ODID_System_data last_good_mav_system {};
    static bool have_last_good_mav_basic_id = false;
    static bool have_last_good_mav_operator_id = false;
    static bool have_last_good_mav_system = false;
    static uint32_t latched_basic_id_ms = 0;
    static uint32_t latched_operator_id_ms = 0;
    static uint32_t latched_system_ms = 0;

    const auto &rx_basic_id = transport.get_basic_id();
    const auto &rx_operator_id = transport.get_operator_id();
    const uint32_t rx_basic_id_ms = transport.get_last_basic_id_ms();
    const uint32_t rx_operator_id_ms = transport.get_last_operator_id_ms();

    if (rx_basic_id_ms != 0 && rx_basic_id_ms != latched_basic_id_ms) {
        latched_basic_id_ms = rx_basic_id_ms;
        const bool valid =
            rx_basic_id.ua_type != 0 &&
            rx_basic_id.id_type != 0 &&
            strnlen((const char *)rx_basic_id.uas_id, 20) > 0;
        if (valid) {
            last_good_mav_basic_id.UAType = (ODID_uatype_t)rx_basic_id.ua_type;
            last_good_mav_basic_id.IDType = (ODID_idtype_t)rx_basic_id.id_type;
            ODID_COPY_STR(last_good_mav_basic_id.UASID, rx_basic_id.uas_id);
            have_last_good_mav_basic_id = true;
            tdmDebugPrintf(2, "[RID ID LATCH] BASIC_ID='%s'\r\n",
                           last_good_mav_basic_id.UASID);
        }
    }

    if (rx_operator_id_ms != 0 && rx_operator_id_ms != latched_operator_id_ms) {
        latched_operator_id_ms = rx_operator_id_ms;
        if (strnlen((const char *)rx_operator_id.operator_id, 20) > 0) {
            last_good_mav_operator_id.OperatorIdType =
                (ODID_operatorIdType_t)rx_operator_id.operator_id_type;
            ODID_COPY_STR(last_good_mav_operator_id.OperatorId,
                          rx_operator_id.operator_id);
            have_last_good_mav_operator_id = true;
            tdmDebugPrintf(2, "[RID ID LATCH] OPERATOR_ID='%s'\r\n",
                           last_good_mav_operator_id.OperatorId);
        }
    }

    if (last_system_ms != 0 && last_system_ms != latched_system_ms) {
        latched_system_ms = last_system_ms;
        if (UAS_data.SystemValid) {
            last_good_mav_system = UAS_data.System;
            have_last_good_mav_system = true;
            tdmDebugPrintf(2, "[RID ID LATCH] SYSTEM pilotLat=%.7f pilotLon=%.7f\r\n",
                           last_good_mav_system.OperatorLatitude,
                           last_good_mav_system.OperatorLongitude);
        }
    }

    if (have_last_good_mav_basic_id) {
        UAS_data.BasicID[0] = last_good_mav_basic_id;
        UAS_data.BasicIDValid[0] = 1;
    }
    if (have_last_good_mav_operator_id) {
        UAS_data.OperatorID = last_good_mav_operator_id;
        UAS_data.OperatorIDValid = 1;
    }
    if (have_last_good_mav_system) {
        UAS_data.System = last_good_mav_system;
        UAS_data.SystemValid = 1;
    }

    TDM2421GnssRecord active_rec {};
    const uint32_t fc_hold_ms = MAV_LOCATION_HOLD_MS;
    const uint32_t eg_hold_ms = 15000;

    static ODID_Location_data last_good_mav_location {};
    static bool have_last_good_mav_location = false;
    static uint32_t last_latched_transport_location_ms = 0;

    if (transport_last_location_ms != 0 &&
        transport_last_location_ms != last_latched_transport_location_ms &&
        UAS_data.LocationValid) {
        last_good_mav_location = UAS_data.Location;
        have_last_good_mav_location = true;
        last_latched_transport_location_ms = transport_last_location_ms;
    }

    const TDM2421GnssSource active_src = tdm2421_gnss.selectActive(
        active_rec, now_ms, fc_hold_ms, eg_hold_ms);

    bool selected_location_valid = false;
    uint32_t selected_location_age_ms = 0;

    if (active_src == TDM2421GnssSource::FC_MAVLINK) {
        if (strcmp(active_rec.sub_source, "OPEN_DRONE_ID_LOCATION") == 0 &&
            have_last_good_mav_location) {
            UAS_data.Location = last_good_mav_location;
        } else {
            apply_gnss_record_to_location(active_rec);
        }
        UAS_data.LocationValid = 1;
        status_data_source = "MAVLink";
        selected_location_valid = true;
        selected_location_age_ms = active_rec.age_ms;
    } else if (active_src == TDM2421GnssSource::EG800K_GNSS) {
        apply_gnss_record_to_location(active_rec);
        selected_location_valid = true;
        selected_location_age_ms = active_rec.age_ms;
        status_data_source = "EG800K_GNSS";
        status_reason = "FC GPS unavailable; using EG800K GNSS";
    } else {
        status_data_source = "NO_LOCATION";
        UAS_data.Location.Status = ODID_STATUS_REMOTE_ID_SYSTEM_FAILURE;
        UAS_data.LocationValid = 0;
        status_reason = "No fresh FC MAVLink or EG800K GNSS location";
    }
    tdm_net_worker.setMavLocationFresh(active_src == TDM2421GnssSource::FC_MAVLINK);
#else
    status_data_source = "MAVLink";
    if (!mav_location_fresh) {
        UAS_data.Location.Status = ODID_STATUS_REMOTE_ID_SYSTEM_FAILURE;
    }
    if (mav_location_fresh &&
        (last_system_ms == 0 || now_ms - last_system_ms > 5000)) {
        UAS_data.Location.Status = ODID_STATUS_REMOTE_ID_SYSTEM_FAILURE;
    }
#endif

    const char *reason = checkParse();
    transport.arm_status_check(reason);
    transport.set_parse_fail(reason);
    arm_check_ok_ = (reason == nullptr);
    if (g.options & OPTIONS_FORCE_ARM_OK) {
        arm_check_ok_ = true;
    }
    led.set_state(pfst_check_ok_ && arm_check_ok_ ? Led::LedState::ARM_OK : Led::LedState::ARM_FAIL);
    if (reason != nullptr) {
        status_reason = String(reason);
    }

    if (g.webserver_enable) {
        webif.update();
    }

#if defined(TDM_ENABLE_EG800K)
    static uint32_t last_rid_source_report_ms = 0;
    static String last_rid_source_reported = "";
    String rid_source_detail = status_data_source;
    if (mav_location_fresh) {
        rid_source_detail += "/";
        rid_source_detail += mavlink_location_source_name();
    }
    if (rid_source_detail != last_rid_source_reported ||
        now_ms - last_rid_source_report_ms >= 1000) {
        last_rid_source_report_ms = now_ms;
        last_rid_source_reported = rid_source_detail;
        tdmDebugPrintf(2, "[RID SOURCE] %s age=%lu ms valid=%u lat=%.7f lon=%.7f alt=%.1f height=%.1f speed=%.2f\r\n",
                       rid_source_detail.c_str(),
                       selected_location_valid ? (unsigned long)selected_location_age_ms : 0UL,
                       (unsigned)UAS_data.LocationValid,
                       UAS_data.Location.Latitude,
                       UAS_data.Location.Longitude,
                       UAS_data.Location.AltitudeGeo,
                       UAS_data.Location.Height,
                       UAS_data.Location.SpeedHorizontal);
    }

    // QUAN TRỌNG: Phải đẩy snapshot sang task MQTT TRƯỚC KHI nhánh bcast_powerup bên dưới tạm thời ép
    // LocationValid = 1 để phát quảng bá lúc mới bật nguồn, nhằm tuyệt đối không đẩy tọa độ rỗng (0/0, -1000m) lên server MQTT.
#if TDM2421_ENABLE_RID
    if (selected_location_valid) {
        static uint32_t last_mqtt_source_report_ms = 0;
        static String last_mqtt_source_reported = "";
        if (rid_source_detail != last_mqtt_source_reported ||
            now_ms - last_mqtt_source_report_ms >= 1000) {
            last_mqtt_source_report_ms = now_ms;
            last_mqtt_source_reported = rid_source_detail;
            tdmDebugPrintf(2, "[MQTT SOURCE] %s\r\n", rid_source_detail.c_str());
        }
        tdm_net_worker.submit(UAS_data, g.wifi_channel);
    }
#endif
#endif

#if !defined(TDM_ENABLE_EG800K) || TDM2421_ENABLE_RID
    if (g.bcast_powerup) {
        if (!UAS_data.LocationValid) {
            UAS_data.Location.Status = ODID_STATUS_REMOTE_ID_SYSTEM_FAILURE;
            UAS_data.LocationValid = 1;
        }
    } else {
#if defined(TDM_ENABLE_EG800K)
        if (!selected_location_valid) {
            delay(1);
            return;
        }
#else
        if (!mav_location_fresh) {
            delay(1);
            return;
        }
#endif
    }
#endif
#endif // RID_FAKE_TEST_MODE

    transmitWireless(now_ms);
    delay(1);
}
