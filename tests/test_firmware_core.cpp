/*
  Bộ kiểm thử đơn vị (host-native C++17 unit tests) cho các module lõi của firmware TDM2421.
  Chạy trực tiếp trên máy tính phát triển qua `make test-fw` (với cờ `-Wall -Wextra -Werror`)
  mà không cần phần cứng ESP32 hay thư viện Arduino, giúp kiểm chứng nhanh các thuật toán xử lý byte/chuỗi:
    1) TDM2421MavlinkFramer & TDM2421C2Bridge: tách khung MAVLink v1/v2 (kể cả gói #8, gói có chữ ký,
       rác ASCII đầu dòng, cờ incompat_flags giả) và cơ chế lật Ping-Pong Double Buffer.
    2) MqttPacket & TDM2421ModemRxDemux: đóng gói MQTT PUBLISH và phân tách luồng nhị phân `+QIURC: "recv"`
       xen giữa dấu nhắc `> ` và `SEND OK` của modem Quectel EG800K.
    3) Eg800kGnssParser, Eg800kTimeParser & TDM2421GnssStore: xử lý cột rỗng `,,` trong `+QGPSLOC`,
       parse `$GNGSA`, quy đổi múi giờ quarter-hour `+QLTS` sang Unix ms, và ưu tiên chọn nguồn GPS.
    4) RidJsonBuilder: đóng gói chuỗi JSON chuẩn giao thức P3000M.
 */

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

#include "c2/c2_bridge.h"
#include "mavlink/mavlink_framer.h"
#include "modem/eg800k_gnss.h"
#include "modem/eg800k_modem.h"
#include "modem/modem_rx_demux.h"
#include "mqtt/mqtt_packet.h"
#include "net/tdm_net_diag.h"
#include "rid/gnss_store.h"
#include "rid/rid_json_builder.h"

// Hàm phụ trợ tạo khung MAVLink v1 giả lập trên dây (STX 0xFE, header 6 byte + payload + CRC 2 byte).
static std::vector<uint8_t> makeMav1(uint8_t msgid, uint8_t plen, uint8_t seed)
{
    std::vector<uint8_t> pkt(6 + plen + 2);
    pkt[0] = 0xFE;
    pkt[1] = plen;
    pkt[2] = seed;
    pkt[3] = 1;
    pkt[4] = 1;
    pkt[5] = msgid;
    for (uint8_t i = 0; i < plen; ++i) {
        pkt[6 + i] = static_cast<uint8_t>(seed + i);
    }
    pkt[6 + plen] = 0xAA;
    pkt[6 + plen + 1] = 0x55;
    return pkt;
}

// Hàm phụ trợ tạo khung MAVLink v2 giả lập trên dây (STX 0xFD, header 10 byte + payload + CRC 2 byte + tùy chọn 13 byte chữ ký).
static std::vector<uint8_t> makeMav2(uint32_t msgid, uint8_t plen, bool is_signed, uint8_t seed)
{
    const uint8_t sig = is_signed ? 13 : 0;
    std::vector<uint8_t> pkt(10 + plen + 2 + sig);
    pkt[0] = 0xFD;
    pkt[1] = plen;
    pkt[2] = is_signed ? 0x01 : 0x00;
    pkt[3] = 0x00;
    pkt[4] = seed;
    pkt[5] = 1;
    pkt[6] = 1;
    pkt[7] = static_cast<uint8_t>(msgid & 0xFFU);
    pkt[8] = static_cast<uint8_t>((msgid >> 8) & 0xFFU);
    pkt[9] = static_cast<uint8_t>((msgid >> 16) & 0xFFU);
    for (uint8_t i = 0; i < plen; ++i) {
        pkt[10 + i] = static_cast<uint8_t>(seed + i);
    }
    pkt[10 + plen] = 0x12;
    pkt[10 + plen + 1] = 0x34;
    for (uint8_t i = 0; i < sig; ++i) {
        pkt[10 + plen + 2 + i] = static_cast<uint8_t>(0x80 + i);
    }
    return pkt;
}

// Kiểm thử 1: Bộ tách khung MAVLink v1/v2 không phụ thuộc CRC_EXTRA và bộ đệm đôi Ping-Pong C2.
static void testMavlinkFramerAndC2Bridge()
{
    TDM2421MavlinkFramer framer;

    const std::vector<std::vector<uint8_t>> expected = {
        makeMav2(8, 36, false, 1),    // LINK_NODE_STATUS (#8) - gói từng bị bộ header 2022 lọc nhầm
        makeMav2(33, 28, false, 2),   // GLOBAL_POSITION_INT (#33)
        makeMav2(245, 2, false, 3),   // EXTENDED_SYS_STATE (#245)
        makeMav1(0, 9, 4),            // MAVLink v1 HEARTBEAT
        makeMav2(76, 33, true, 5),    // MAVLink v2 COMMAND_LONG có gắn 13 byte chữ ký số
        makeMav2(300, 0, false, 6),   // Gói có độ dài payload = 0
    };

    // Chèn nhiễu ASCII đầu luồng + byte 0xFD giả có incompat_flags không hợp lệ (0x02) để kiểm tra khả năng tự đồng bộ lại.
    std::vector<uint8_t> stream = {'A', 'T', '\r', '\n', 0x00, 0xFD, 0x20, 0x02};
    for (const auto &p : expected) {
        stream.insert(stream.end(), p.begin(), p.end());
    }

    std::vector<std::vector<uint8_t>> decoded;
    for (uint8_t b : stream) {
        if (framer.feedByte(b)) {
            decoded.emplace_back(framer.frameData(), framer.frameData() + framer.frameLen());
        }
    }
    assert(decoded == expected);
    assert(framer.isIdle());

    TDM2421C2Bridge bridge;
    bridge.begin();
    bridge.setEnabled(true);
    for (const auto &p : expected) {
        assert(bridge.pushDownlinkFrame(p.data(), static_cast<uint16_t>(p.size()), 100));
    }
    assert(bridge.swapDownlinkForSend() > 0);
    for (const auto &p : expected) {
        assert(bridge.peekSendFrameLen() == p.size());
        uint8_t out[TDM2421_C2_MAX_FRAME_LEN] {};
        uint16_t out_len = 0;
        assert(bridge.popSendFrame(out, out_len));
        assert(out_len == p.size());
        assert(memcmp(out, p.data(), p.size()) == 0);
    }
    assert(bridge.peekSendFrameLen() == 0);
}

struct CapturedPublish {
    std::string topic;
    std::vector<uint8_t> payload;
};

static void onTestPublish(const char *topic, size_t topic_len,
                          const uint8_t *payload, size_t payload_len, void *ctx)
{
    auto *vec = static_cast<std::vector<CapturedPublish> *>(ctx);
    vec->push_back({std::string(topic, topic_len), std::vector<uint8_t>(payload, payload + payload_len)});
}

// Kiểm thử 2: Mã hóa gói MQTT 3.1.1 PUBLISH và tách kênh nhị phân URC trên modem EG800K.
static void testMqttPacketAndModemRxDemux()
{
    uint8_t pub1[256];
    const uint8_t f1[] = {0xFD, 0x04, 0x00, 0x00, 0x01, 0x01, 0x01, 0x08, 0x00, 0x00, 1, 2, 3, 4, 0xAA, 0xBB};
    const size_t n1 = MqttPacket::encodePublish("p3000m/c2/VT5/rx", f1, sizeof(f1), pub1, sizeof(pub1));
    assert(n1 > 0);
    assert(n1 == MqttPacket::publishPacketSize(strlen("p3000m/c2/VT5/rx"), sizeof(f1)));

    // Mô phỏng tình huống thực tế khó nhất trên UART0: URC `+QIURC: "recv"` mang dữ liệu nhị phân (có byte 0x00)
    // chen ngang đúng lúc modem đang trả dấu nhắc `> ` của lệnh QISEND và theo sau là `SEND OK`.
    TDM2421ModemRxDemux demux;
    demux.resetAll();

    char urc_hdr[64];
    snprintf(urc_hdr, sizeof(urc_hdr), "> \r\n+QIURC: \"recv\",0,%zu\r\n", n1);
    demux.feedBytes(reinterpret_cast<const uint8_t *>(urc_hdr), strlen(urc_hdr), 50);
    demux.feedBytes(pub1, n1, 51);
    const char *tail = "\r\nSEND OK\r\n";
    demux.feedBytes(reinterpret_cast<const uint8_t *>(tail), strlen(tail), 52);

    assert(demux.atContains(">"));
    assert(demux.atContains("SEND OK"));

    std::vector<CapturedPublish> rx_pubs;
    demux.processMqttPackets(onTestPublish, &rx_pubs);
    assert(demux.consumeRxActivity());
    assert(!demux.consumeRxActivity());
    assert(rx_pubs.size() == 1);
    assert(rx_pubs[0].topic == "p3000m/c2/VT5/rx");
    assert(rx_pubs[0].payload.size() == sizeof(f1));
    assert(memcmp(rx_pubs[0].payload.data(), f1, sizeof(f1)) == 0);

    // Kiểm tra nhận PINGRESP và URC +QIURC: "pdpdeact",1 từ EG800K.
    const char *ping_urc = "+QIURC: \"recv\",0,2\r\n";
    const uint8_t pingresp_bytes[2] = {0xD0, 0x00};
    demux.feedBytes(reinterpret_cast<const uint8_t *>(ping_urc), strlen(ping_urc), 60);
    demux.feedBytes(pingresp_bytes, sizeof(pingresp_bytes), 61);
    demux.processMqttPackets(onTestPublish, &rx_pubs);
    assert(demux.takePingresp());
    assert(!demux.takePingresp());
    assert(demux.consumeRxActivity());

    const char *pdp_deact = "\r\n+QIURC: \"pdpdeact\",1\r\n";
    demux.feedBytes(reinterpret_cast<const uint8_t *>(pdp_deact), strlen(pdp_deact), 70);
    assert(demux.consumePdpDeactivated());
    assert(!demux.consumePdpDeactivated());
    assert(!demux.consumeSocketClosed());
}

// Kiểm thử 3: Bộ giải mã chuỗi GNSS/QLTS của EG800K và cơ chế tự động chuyển nguồn dự phòng trong TDM2421GnssStore.
static void testGnssParsersAndStore()
{
    // Cột góc hướng di chuyển (COG) bị bỏ trống `,,` khi đứng yên không được làm lệch cột tốc độ, ngày và số vệ tinh.
    TDM2421GNSSFix fix {};
    const char *qgps = "\r\n+QGPSLOC: 030336.00,21.06777,105.81160,1.54,-10.1,3,,3.60,1.94,150926,22\r\nOK\r\n";
    assert(Eg800kGnssParser::parseQgpsloc(qgps, fix));
    assert(fix.valid);
    assert(fabs(fix.latitude - 21.06777) < 1e-6);
    assert(fabs(fix.longitude - 105.81160) < 1e-6);
    assert(fix.fix_type == 3);
    assert(!fix.course_valid);
    assert(fabs(fix.speed_mps - 1.0f) < 1e-3f);
    assert(fix.satellites == 22);
    assert(strcmp(fix.date, "150926") == 0);

    float pdop = 0, hdop = 0, vdop = 0;
    uint8_t used = 0;
    const char *gsa = "$GNGSA,A,3,01,03,07,08,11,,,,,,,,1.85,1.12,1.47,1*05\r\nOK\r\n";
    assert(Eg800kGnssParser::parseGsa(gsa, pdop, hdop, vdop, used));
    assert(used == 5);
    assert(fabs(pdop - 1.85f) < 1e-3f);
    assert(fabs(hdop - 1.12f) < 1e-3f);
    assert(fabs(vdop - 1.47f) < 1e-3f);

    // Chuỗi thời gian QLTS (+28 quarter-hours = +28 * 15 phút = UTC+7): 2026/12/01,07:00:00+28 tương đương 2026-12-01T00:00:00Z.
    const uint64_t ts_ms = Eg800kTimeParser::parseQltsToUnixMs("+QLTS: \"2026/12/01,07:00:00+28,0\"\r\nOK\r\n");
    assert(ts_ms == 1796083200000ULL);

    // Ưu tiên chọn nguồn tọa độ kép: FC_MAVLINK được chọn khi còn tươi (<= 6.5s), tự chuyển sang EG800K_GNSS khi FC hết hạn.
    TDM2421GnssStore store;
    store.begin();
    TDM2421GnssRecord fc {}, eg {}, active {};
    fc.valid = true; fc.latitude = 21.01; fc.longitude = 105.81; fc.updated_ms = 1000;
    eg.valid = true; eg.latitude = 21.02; eg.longitude = 105.82; eg.updated_ms = 1000;
    store.updateFc(fc);
    store.updateEg800k(eg);

    assert(store.selectActive(active, 5000, 6500, 15000) == TDM2421GnssSource::FC_MAVLINK);
    assert(fabs(active.latitude - 21.01) < 1e-6);
    assert(store.selectActive(active, 9000, 6500, 15000) == TDM2421GnssSource::EG800K_GNSS);
    assert(fabs(active.latitude - 21.02) < 1e-6);
}

// Kiểm thử 4: Bộ sinh JSON Remote ID chuẩn giao thức P3000M.
static void testRidJsonBuilder()
{
    ODID_UAS_Data uas {};
    odid_initUasData(&uas);
    strncpy(uas.BasicID[0].UASID, "1866ASDD0000VT5", sizeof(uas.BasicID[0].UASID) - 1);
    uas.BasicIDValid[0] = 1;
    uas.Location.Latitude = 21.0677783;
    uas.Location.Longitude = 105.8113251;
    uas.Location.AltitudeGeo = 50.0f;
    uas.Location.Height = 25.0f;
    uas.Location.SpeedHorizontal = 5.5f;
    uas.LocationValid = 1;

    char json[1024];
    const int n = RidJsonBuilder::buildP3000mPayload(
        uas, "TDM2421", "20MHz", "V1.0", 6, -65, 24, 42, 1796083200000ULL, json, sizeof(json));
    assert(n > 0);
    assert(strstr(json, "\"objectId\":\"1866ASDD0000VT5\"") != nullptr);
    assert(strstr(json, "\"uavSN\":\"1866ASDD0000VT5\"") != nullptr);
    assert(strstr(json, "\"channel\":\"2.437GHz\"") != nullptr);
    assert(strstr(json, "\"msgCnt\":42") != nullptr);
}

// Kiểm thử 5: QoS 1 + Retain + PUBACK, bộ đọc IP AT+QIACT? và máy trạng thái TDM2421NetDiag (BOOT / OUTAGE / IP_CHANGE / HB).
static void testNetDiagAndQos1Puback()
{
    // 5a. Đóng gói MQTT PUBLISH QoS 1, Retain = 1 (DUP=0 -> 0x33, DUP=1 -> 0x3B) và tách PUBACK qua ModemRxDemux
    uint8_t pkt[256] {};
    const char *pl = "{\"type\":\"BOOT\"}";
    const size_t n_fresh = MqttPacket::encodePublishEx(
        "p3000m/c2/VT5/event/boot", reinterpret_cast<const uint8_t *>(pl), strlen(pl),
        1U, true, false, 0x1234, pkt, sizeof(pkt));
    assert(n_fresh > 0);
    assert(pkt[0] == 0x33U); // PUBLISH | QoS1 (0x02) | Retain (0x01)

    const size_t n_dup = MqttPacket::encodePublishEx(
        "p3000m/c2/VT5/event/boot", reinterpret_cast<const uint8_t *>(pl), strlen(pl),
        1U, true, true, 0x1234, pkt, sizeof(pkt));
    assert(n_dup == n_fresh);
    assert(pkt[0] == 0x3BU); // PUBLISH | DUP (0x08) | QoS1 (0x02) | Retain (0x01)

    TDM2421ModemRxDemux demux;
    demux.resetAll();
    const char *urc = "+QIURC: \"recv\",0,4\r\n";
    const uint8_t puback_bytes[4] = {0x40, 0x02, 0x12, 0x34};
    demux.feedBytes(reinterpret_cast<const uint8_t *>(urc), strlen(urc), 10);
    demux.feedBytes(puback_bytes, sizeof(puback_bytes), 11);
    demux.processMqttPackets(nullptr, nullptr);
    uint16_t ack_pid = 0;
    assert(demux.takePuback(ack_pid));
    assert(ack_pid == 0x1234);
    assert(!demux.takePuback(ack_pid));

    // 5b. Giải mã IP PDP từ AT+QIACT?
    char ip[32] {};
    assert(Eg800kIpParser::parseQiactIp("\r\n+QIACT: 1,1,1,\"10.24.108.93\"\r\n\r\nOK\r\n", ip, sizeof(ip)));
    assert(strcmp(ip, "10.24.108.93") == 0);
    assert(!Eg800kIpParser::parseQiactIp("\r\n+QIACT: 1,0,1,\"0.0.0.0\"\r\nOK\r\n", ip, sizeof(ip)));
    assert(!Eg800kIpParser::parseQiactIp("\r\n+QIACT: 1,1,1,\"\"\r\nOK\r\n", ip, sizeof(ip)));
    assert(!Eg800kIpParser::parseQiactIp("\r\nOK\r\n", ip, sizeof(ip)));

    // 5c. Vòng đời TDM2421NetDiag: BOOT -> Mất sóng kéo theo Đổi IP (tách 2 sự kiện độc lập) -> Đổi IP nóng -> HB
    TDM2421NetDiag diag;
    diag.begin(7, "BROWNOUT");
    const TDM2421DiagGpsPoint gps_a {true, 21.0677700, 105.8116000, 45.5f};
    const TDM2421DiagGpsPoint gps_b {true, 21.0689000, 105.8129000, 62.0f};

    // Ngắt mạng trước khi kết nối lần đầu không được sinh OUTAGE giả
    diag.onMqttDisconnected(2000, "socket_closed", -99, gps_a);
    assert(diag.pendingCount() == 0);

    // Kết nối MQTT lần đầu tại mono = 8000 ms -> sinh đúng 1 sự kiện BOOT
    diag.onMqttConnected(8000, "10.24.8.9", -67, 23, gps_a);
    assert(diag.pendingCount() == 1);
    assert(diag.hasReadyToSend(8000));

    char topic[128] {};
    char payload[640] {};
    uint16_t used_pid = 0;
    bool dup = false;
    const uint64_t base_unix_ms = 1796083208000ULL; // tại mono = 8000 => boot_ts_ms = 1796083200000
    assert(diag.prepareFrontPublish(
        "p3000m/c2/1866ASDD0000VT5/tx", "1866ASDD0000VT5", "TDM2421",
        8000, base_unix_ms, 101, topic, sizeof(topic), payload, sizeof(payload), used_pid, dup));
    assert(strcmp(topic, "p3000m/c2/1866ASDD0000VT5/event/boot") == 0);
    assert(used_pid == 101 && !dup);
    assert(strstr(payload, "\"type\":\"BOOT\"") != nullptr);
    assert(strstr(payload, "\"boot_id\":7") != nullptr);
    assert(strstr(payload, "\"seq\":1") != nullptr);
    assert(strstr(payload, "\"reset_reason\":\"BROWNOUT\"") != nullptr);
    assert(strstr(payload, "\"boot_ts_ms\":1796083200000") != nullptr);
    assert(strstr(payload, "\"connected_ts_ms\":1796083208000") != nullptr);
    assert(strstr(payload, "\"ip\":\"10.24.8.9\"") != nullptr);

    diag.markFrontSent(8000, used_pid);
    assert(!diag.hasReadyToSend(9000));   // Chưa quá timeout 2500ms
    assert(diag.hasReadyToSend(10600));   // Quá 2500ms chưa có PUBACK -> cho phép retry với DUP=1
    assert(diag.prepareFrontPublish(
        "p3000m/c2/1866ASDD0000VT5/tx", "1866ASDD0000VT5", "TDM2421",
        10600, base_unix_ms + 2600ULL, 102, topic, sizeof(topic), payload, sizeof(payload), used_pid, dup));
    assert(used_pid == 101 && dup);       // Giữ nguyên packet_id cũ khi phát lại QoS 1
    assert(!diag.onPuback(999));          // Sai packet_id -> không xóa
    assert(diag.onPuback(101));           // Đúng packet_id -> xóa khỏi hàng đợi
    assert(diag.pendingCount() == 0);

    // Rớt sóng tại mono = 20000 ms; thử reconnect lỗi lúc 25000 ms không được ghi đè mốc mất sóng gốc 20000 ms
    diag.onMqttDisconnected(20000, "socket_closed", -105, gps_a);
    diag.onMqttDisconnected(25000, "qisend_fail", -109, gps_a);
    assert(diag.isInOutage());

    // Có sóng lại lúc mono = 26340 ms và bị đổi sang IP mới "10.91.2.14" -> phải sinh 2 sự kiện độc lập (OUTAGE + IP_CHANGE)
    diag.onMqttConnected(26340, "10.91.2.14", -79, 17, gps_b);
    assert(!diag.isInOutage());
    assert(diag.pendingCount() == 2);
    assert(diag.outageCount() == 1);
    assert(diag.ipChangeCount() == 1);

    const uint64_t rec_unix_ms = 1796083226340ULL;
    assert(diag.prepareFrontPublish(
        "p3000m/c2/1866ASDD0000VT5/tx", "1866ASDD0000VT5", "TDM2421",
        26340, rec_unix_ms, 201, topic, sizeof(topic), payload, sizeof(payload), used_pid, dup));
    assert(strcmp(topic, "p3000m/c2/1866ASDD0000VT5/event/outage") == 0);
    assert(strstr(payload, "\"type\":\"OUTAGE\"") != nullptr);
    assert(strstr(payload, "\"seq\":2") != nullptr);
    assert(strstr(payload, "\"drop_reason\":\"socket_closed\"") != nullptr);
    assert(strstr(payload, "\"lost_ts_ms\":1796083220000") != nullptr);
    assert(strstr(payload, "\"recovered_ts_ms\":1796083226340") != nullptr);
    assert(strstr(payload, "\"duration_ms\":6340") != nullptr);
    diag.markFrontSent(26340, 201);
    assert(diag.onPuback(201));

    // Sự kiện thứ 2 trong hàng đợi phải là IP_CHANGE độc lập (cause = after_outage)
    assert(diag.prepareFrontPublish(
        "p3000m/c2/1866ASDD0000VT5/tx", "1866ASDD0000VT5", "TDM2421",
        26350, rec_unix_ms + 10ULL, 202, topic, sizeof(topic), payload, sizeof(payload), used_pid, dup));
    assert(strcmp(topic, "p3000m/c2/1866ASDD0000VT5/event/ip") == 0);
    assert(strstr(payload, "\"type\":\"IP_CHANGE\"") != nullptr);
    assert(strstr(payload, "\"seq\":3") != nullptr);
    assert(strstr(payload, "\"cause\":\"after_outage\"") != nullptr);
    assert(strstr(payload, "\"old_ip\":\"10.24.8.9\"") != nullptr);
    assert(strstr(payload, "\"new_ip\":\"10.91.2.14\"") != nullptr);
    diag.markFrontSent(26350, 202);
    assert(diag.onPuback(202));
    assert(diag.pendingCount() == 0);

    // Đổi IP nóng khi đang bay bình thường -> phải trả true để tầng mạng đóng TCP cũ và nối lại trên IP mới
    assert(!diag.observeIpWhileConnected(40000, "10.91.2.14", -75, 19, gps_b));
    assert(diag.pendingCount() == 0); // Cùng IP -> không sinh sự kiện
    assert(diag.observeIpWhileConnected(40010, "10.99.0.5", -73, 20, gps_b));
    assert(diag.pendingCount() == 1);
    assert(diag.ipChangeCount() == 2);

    // Sau khi đóng TCP cũ và mở lại trên IP mới, hàng đợi không sinh trùng IP_CHANGE mà bổ sung đúng 1 sự kiện OUTAGE
    diag.onMqttDisconnected(40015, "ip_changed", -73, gps_b);
    diag.onMqttConnected(41215, "10.99.0.5", -72, 20, gps_b);
    assert(diag.ipChangeCount() == 2);
    assert(diag.outageCount() == 2);
    assert(diag.pendingCount() == 2);

    assert(diag.prepareFrontPublish(
        "p3000m/c2/1866ASDD0000VT5/tx", "1866ASDD0000VT5", "TDM2421",
        41215, 1796083241215ULL, 203, topic, sizeof(topic), payload, sizeof(payload), used_pid, dup));
    assert(strcmp(topic, "p3000m/c2/1866ASDD0000VT5/event/ip") == 0);
    assert(strstr(payload, "\"cause\":\"live_change\"") != nullptr);
    assert(strstr(payload, "\"old_ip\":\"10.91.2.14\"") != nullptr);
    assert(strstr(payload, "\"new_ip\":\"10.99.0.5\"") != nullptr);
    diag.markFrontSent(41215, 203);
    assert(diag.onPuback(203));

    assert(diag.prepareFrontPublish(
        "p3000m/c2/1866ASDD0000VT5/tx", "1866ASDD0000VT5", "TDM2421",
        41220, 1796083241220ULL, 204, topic, sizeof(topic), payload, sizeof(payload), used_pid, dup));
    assert(strcmp(topic, "p3000m/c2/1866ASDD0000VT5/event/outage") == 0);
    assert(strstr(payload, "\"drop_reason\":\"ip_changed\"") != nullptr);
    assert(strstr(payload, "\"duration_ms\":1200") != nullptr);
    diag.markFrontSent(41220, 204);
    assert(diag.onPuback(204));
    assert(diag.pendingCount() == 0);

    // Gói Heartbeat nhẹ khi không cắm FC
    assert(diag.buildHeartbeat(
        "p3000m/c2/1866ASDD0000VT5/tx", "1866ASDD0000VT5", "TDM2421",
        50000, 1796083250000ULL, "10.99.0.5", -71, 21,
        topic, sizeof(topic), payload, sizeof(payload)));
    assert(strcmp(topic, "p3000m/c2/1866ASDD0000VT5/event/hb") == 0);
    assert(strstr(payload, "\"type\":\"HB\"") != nullptr);
}

// Kiểm thử 6: Bộ giám sát liveness 2 chiều MQTT (PINGREQ / PINGRESP timeout & tràn uint32_t).
static void testMqttLiveness()
{
    TDM2421MqttLiveness lv;
    lv.reset(1000U);

    // Đang bay gửi PUBLISH QoS 0 liên tục (100ms/lần) nhưng không có RX từ Broker:
    // TX không được phép ngăn cản việc gửi PINGREQ sau 10s.
    for (uint32_t t = 1100U; t < 11000U; t += 100U) {
        lv.onTx(t);
        assert(!lv.shouldSendPing(t));
    }
    assert(lv.shouldSendPing(11000U));

    // Đã gửi PINGREQ và nhận được PINGRESP trong hạn 5s -> không timeout.
    lv.onPingSent(11000U);
    assert(lv.isPingPending());
    assert(!lv.shouldSendPing(12000U));
    assert(!lv.isPingTimedOut(15999U));
    lv.onPingResp(11250U);
    assert(!lv.isPingPending());
    assert(!lv.isPingTimedOut(20000U));

    // Mất đường truyền ngầm: gửi PINGREQ nhưng Broker im lặng quá 5s -> phải báo timeout.
    assert(lv.shouldSendPing(21250U));
    lv.onPingSent(21250U);
    assert(!lv.isPingTimedOut(26249U));
    assert(lv.isPingTimedOut(26250U));

    // Trường hợp chỉ có RX từ Broker nhưng ESP32 không gửi gì -> sau 15s phải gửi PINGREQ để giữ Keep Alive 30s.
    lv.reset(50000U);
    for (uint32_t t = 51000U; t < 65000U; t += 1000U) {
        lv.onBrokerRx(t);
        assert(!lv.shouldSendPing(t));
    }
    lv.onBrokerRx(64900U);
    assert(lv.shouldSendPing(65000U));

    // An toàn tràn bộ đếm millis() 32-bit (từ gần 0xFFFFFFFF quay về 0).
    const uint32_t near_wrap = 0xFFFFF000U;
    lv.reset(near_wrap);
    assert(!lv.shouldSendPing(near_wrap + 9999U));
    assert(lv.shouldSendPing(near_wrap + 10000U));
    lv.onPingSent(near_wrap + 10000U);
    assert(!lv.isPingTimedOut(near_wrap + 14999U));
    assert(lv.isPingTimedOut(near_wrap + 15000U));
}

int main()
{
    testMavlinkFramerAndC2Bridge();
    testMqttPacketAndModemRxDemux();
    testGnssParsersAndStore();
    testRidJsonBuilder();
    testNetDiagAndQos1Puback();
    testMqttLiveness();
    printf("ALL FIRMWARE CORE UNIT TESTS PASSED\n");
    return 0;
}
