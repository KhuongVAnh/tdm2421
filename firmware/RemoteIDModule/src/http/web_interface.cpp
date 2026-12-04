#include "http/web_interface.h"

#include <WiFi.h>
#include <WiFiClient.h>
#include <WebServer.h>
#include <WiFiAP.h>
#include <ESPmDNS.h>
#include <Update.h>
#include "core/check_firmware.h"
#include "core/parameters.h"
#include "rid/status.h"
#include "third_party/romfs.h"

#if defined(TDM_ENABLE_EG800K)
#include <esp_timer.h>
#include <opendroneid.h>
#include "net/tdm_net_worker.h"
#include "c2/c2_bridge.h"
#include "core/debug.h"
#include "core/tdm_config.h"
#include "mavlink/fc_mavlink.h"
#include "http/tdm_dashboard_html.h"
#endif

static WebServer server(80);

static String jsonEscape(String s)
{
    s.replace("\\", "\\\\");
    s.replace("\"", "\\\"");
    s.replace("\n", "\\n");
    s.replace("\r", "");
    return s;
}

// Bộ xử lý phục vụ các tệp giao diện web tĩnh của ArduRemoteID gốc được nhúng sẵn dạng nén gzip trong ROMFS.
// Trên TDM2421, đường dẫn gốc "/" được nhường cho TDM2421 Dashboard, còn giao diện cũ vẫn truy cập được qua "/index.html".
class ROMFS_Handler : public RequestHandler {
    bool canHandle(HTTPMethod method, String uri) override
    {
        (void)method;
#if defined(TDM_ENABLE_EG800K)
        if (uri == "/") {
            return false;
        }
#else
        if (uri == "/") {
            uri = "/index.html";
        }
#endif
        uri = "web" + uri;
        return ROMFS::exists(uri.c_str());
    }

    bool handle(WebServer &srv, HTTPMethod requestMethod, String requestUri) override
    {
        (void)requestMethod;
        if (requestUri == "/") {
            requestUri = "/index.html";
        }
        String uri = "web" + requestUri;
        Serial.printf("handle: '%s'\r\n", requestUri.c_str());

        const char *content_type = "text/html";
        const struct {
            const char *extension;
            const char *content_type;
        } extensions[] = {
            { ".js",  "text/javascript" },
            { ".jpg", "image/jpeg" },
            { ".png", "image/png" },
            { ".css", "text/css" },
        };
        for (const auto &e : extensions) {
            if (uri.endsWith(e.extension)) {
                content_type = e.content_type;
                break;
            }
        }

        auto *f = ROMFS::find_stream(uri.c_str());
        if (f != nullptr) {
            srv.sendHeader("Content-Encoding", "gzip");
            srv.streamFile(*f, content_type);
            delete f;
            return true;
        }
        return false;
    }
} ROMFS_Handler;

class AJAX_Handler : public RequestHandler {
    bool canHandle(HTTPMethod method, String uri) override
    {
        (void)method;
        return uri == "/ajax/status.json";
    }

    bool handle(WebServer &srv, HTTPMethod requestMethod, String requestUri) override
    {
        (void)requestMethod;
        if (requestUri != "/ajax/status.json") {
            return false;
        }
        srv.send(200, "application/json", status_json());
        return true;
    }
} AJAX_Handler;

#if defined(TDM_ENABLE_EG800K)
// Đăng ký toàn bộ các endpoint HTTP chuyên biệt cho phần cứng TDM2421.
static void setupTDM2421Routes()
{
    // Trang Dashboard điều khiển và giám sát hợp nhất.
    server.on("/", HTTP_GET, []() {
        server.send(200, "text/html", renderTdmDashboardHtml());
    });
    server.on("/tdm2421", HTTP_GET, []() {
        server.send(200, "text/html", renderTdmDashboardHtml());
    });

    // API đọc cấu hình hiện hành (không bao giờ trả mật khẩu Wi-Fi hay mật khẩu MQTT ra JSON).
    server.on("/api/config", HTTP_GET, []() {
        String s = "{";
        s += "\"apSsid\":\"" + jsonEscape(g.wifi_ssid) + "\",";
        s += "\"apChannel\":" + String(g.wifi_channel) + ",";
        s += "\"fcBaudrate\":" + String((unsigned long)g.baudrate) + ",";
        s += "\"mqtt\":" + tdm_config.configJson();
        s += "}";
        server.send(200, "application/json", s);
    });

    // API tổng hợp trạng thái thời gian thực (poll 1 Hz từ trình duyệt):
    // Gộp chung trạng thái LTE/MQTT/GNSS, Remote ID, UART1 FC, cầu nối C2 và Wi-Fi SoftAP.
    server.on("/api/status", HTTP_GET, []() {
        const uint64_t uptime_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
        char up_buf[24] {};
        snprintf(up_buf, sizeof(up_buf), "%llu", (unsigned long long)uptime_ms);

        String s;
        s.reserve(4096);
        s = "{";
        s += "\"uptimeMs\":";
        s += up_buf;
        s += ",";
        s += "\"tdm\":" + tdm_net_worker.statusJson() + ",";
        s += "\"rid\":" + status_json() + ",";
        s += "\"fc\":" + mavlink_fc_status_json() + ",";
        s += "\"c2\":" + tdm2421_c2.statusJson(tdm_net_worker.isC2Subscribed()) + ",";
        s += "\"ap\":{";
        s += "\"ssid\":\"" + jsonEscape(g.wifi_ssid) + "\",";
        s += "\"ip\":\"" + WiFi.softAPIP().toString() + "\",";
        s += "\"clients\":" + String(WiFi.softAPgetStationNum()) + ",";
        s += "\"channel\":" + String(g.wifi_channel);
        s += "}}";
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "application/json", s);
    });

    // API đổi nóng tốc độ baudrate cổng UART1 giao tiếp Flight Controller:
    // Vừa lưu bền vững vào NVS ("BAUDRATE") vừa gọi Serial1.updateBaudRate() áp dụng ngay lập tức không cần reboot.
    server.on("/api/fc/baudrate", HTTP_POST, []() {
        const uint32_t baud = server.hasArg("baud") ? (uint32_t)server.arg("baud").toInt() : 0;
        static const uint32_t valid_bauds[] = {9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};
        bool valid = false;
        for (uint32_t b : valid_bauds) {
            if (baud == b) {
                valid = true;
                break;
            }
        }
        server.sendHeader("Cache-Control", "no-store");
        if (!valid) {
            server.send(400, "application/json", "{\"ok\":false,\"error\":\"Baudrate khong hop le\"}");
            return;
        }
        char buf[16] {};
        snprintf(buf, sizeof(buf), "%lu", (unsigned long)baud);
        if (!g.set_by_name_string("BAUDRATE", buf)) {
            server.send(500, "application/json", "{\"ok\":false,\"error\":\"Khong luu duoc BAUDRATE vao NVS\"}");
            return;
        }
        Serial1.updateBaudRate(baud);
        tdmDebugPrintf(1, "[FC UART] baudrate updated to %lu bps\r\n", (unsigned long)baud);
        server.send(200, "application/json", String("{\"ok\":true,\"baud\":") + String((unsigned long)baud) + "}");
    });

    // API thay đổi tạm thời trên RAM (không ghi vào Flash NVS, tự quay về mặc định sau khi tắt nguồn/reboot):
    // Cho phép đổi nhanh mã định danh Basic ID và tần số gửi JSON MQTT (1..30 Hz) ngay khi đang bay thử nghiệm.
    server.on("/api/temp_config", HTTP_POST, []() {
        String bid = server.hasArg("basic_id") ? server.arg("basic_id") : String();
        bid.trim();
        const int hz = server.hasArg("mqtt_hz") ? server.arg("mqtt_hz").toInt() : 0;

        server.sendHeader("Cache-Control", "no-store");
        if (bid.length() == 0 || bid.length() > 20) {
            server.send(400, "application/json", "{\"ok\":false,\"error\":\"Remote ID phai tu 1 den 20 ky tu\"}");
            return;
        }
        if (hz < 1 || hz > 30) {
            server.send(400, "application/json", "{\"ok\":false,\"error\":\"Tan so MQTT phai tu 1 den 30 Hz\"}");
            return;
        }

        const uint32_t interval_ms = (1000U + ((uint32_t)hz / 2U)) / (uint32_t)hz;
        if (!tdm_config.setRuntimePublishIntervalMs(interval_ms)) {
            server.send(500, "application/json", "{\"ok\":false,\"error\":\"Khong cap nhat duoc tan so MQTT\"}");
            return;
        }

        memset(g.uas_id, 0, sizeof(g.uas_id));
        strncpy(g.uas_id, bid.c_str(), sizeof(g.uas_id) - 1);
        if (g.ua_type == 0) {
            g.ua_type = ODID_UATYPE_HELICOPTER_OR_MULTIROTOR;
        }
        if (g.id_type == 0) {
            g.id_type = ODID_IDTYPE_SERIAL_NUMBER;
        }

        tdmDebugPrintf(1, "[TEMP CFG] basicId='%s' mqttHz=%d interval=%lu ms (RAM only)\r\n",
                       g.uas_id, hz, (unsigned long)interval_ms);

        String resp = "{\"ok\":true,\"basicId\":\"";
        resp += jsonEscape(g.uas_id);
        resp += "\",\"mqttHz\":";
        resp += String(hz);
        resp += ",\"publishIntervalMs\":";
        resp += String(interval_ms);
        resp += "}";
        server.send(200, "application/json", resp);
    });
    // Lưu toàn bộ cấu hình Wi-Fi AP + LTE/MQTT/C2 bền vững vào NVS ("tdmnet" & "storage") rồi khởi động lại mạch.
    // Mật khẩu bỏ trống trên form sẽ giữ nguyên mật khẩu cũ đang lưu trong NVS.
    server.on("/save", HTTP_POST, []() {
        TDM2421Config cfg {};
        tdm_config.get(cfg);

        auto argToBuf = [](const String &name, char *dst, size_t len, bool allow_empty = true) {
            if (!server.hasArg(name)) return;
            String v = server.arg(name);
            v.trim();
            if (!allow_empty && v.length() == 0) return;
            memset(dst, 0, len);
            v.substring(0, len - 1).toCharArray(dst, len);
        };

        argToBuf("apn", cfg.apn, sizeof(cfg.apn), false);
        argToBuf("host", cfg.mqtt_host, sizeof(cfg.mqtt_host), false);
        argToBuf("user", cfg.mqtt_user, sizeof(cfg.mqtt_user), true);
        if (server.hasArg("pass") && server.arg("pass").length() > 0) {
            argToBuf("pass", cfg.mqtt_pass, sizeof(cfg.mqtt_pass), true);
        }
        argToBuf("client", cfg.mqtt_client, sizeof(cfg.mqtt_client), false);
        argToBuf("topic", cfg.mqtt_topic, sizeof(cfg.mqtt_topic), false);
        argToBuf("device", cfg.device_id, sizeof(cfg.device_id), false);
        argToBuf("version", cfg.version, sizeof(cfg.version), false);
        argToBuf("bandwidth", cfg.bandwidth, sizeof(cfg.bandwidth), false);
        argToBuf("c2_tx_topic", cfg.c2_tx_topic, sizeof(cfg.c2_tx_topic), false);
        argToBuf("c2_rx_topic", cfg.c2_rx_topic, sizeof(cfg.c2_rx_topic), false);

        if (server.hasArg("c2_enable")) cfg.c2_enable = (server.arg("c2_enable").toInt() != 0);
        if (server.hasArg("port")) cfg.mqtt_port = (uint16_t)server.arg("port").toInt();
        if (server.hasArg("pub_ms")) cfg.publish_interval_ms = (uint32_t)server.arg("pub_ms").toInt();
        if (server.hasArg("recon_ms")) cfg.reconnect_interval_ms = (uint32_t)server.arg("recon_ms").toInt();

        String ap_ssid = server.hasArg("ap_ssid") ? server.arg("ap_ssid") : String(g.wifi_ssid);
        ap_ssid.trim();
        const int ap_channel = server.hasArg("ap_channel") ? server.arg("ap_channel").toInt() : g.wifi_channel;
        const String ap_pass = server.hasArg("ap_pass") ? server.arg("ap_pass") : String();

        if (ap_ssid.length() == 0 || ap_ssid.length() > 20 || ap_channel < 1 || ap_channel > 13 ||
            (ap_pass.length() > 0 && (ap_pass.length() < 8 || ap_pass.length() > 20))) {
            server.send(400, "text/plain", "Invalid Wi-Fi AP configuration");
            return;
        }
        if (!tdm_config.save(cfg)) {
            server.send(400, "text/plain", "Invalid or unsaved LTE/MQTT configuration");
            return;
        }

        g.set_by_name_string("WIFI_SSID", ap_ssid.c_str());
        g.set_by_name_uint8("WIFI_CHANNEL", (uint8_t)ap_channel);
        if (ap_pass.length() > 0) {
            g.set_by_name_string("WIFI_PASSWORD", ap_pass.c_str());
        }

        server.send(200, "text/html",
                    "<!doctype html><meta name='viewport' content='width=device-width,initial-scale=1'>"
                    "<h2>Configuration saved</h2><p>" TDM_BOARD_NAME " is rebooting. Reconnect to the configured Wi-Fi AP, then open <b>http://192.168.4.1</b>.</p>");
        delay(800);
        ESP.restart();
    });
}
#endif

void WebInterface::init(void)
{
    Serial.printf("WAP start %s %s\r\n", g.wifi_ssid, g.wifi_password);
    const IPAddress myIP = WiFi.softAPIP();
    Serial.printf("WAP IP %s\r\n", myIP.toString().c_str());

#if defined(TDM_ENABLE_EG800K)
    setupTDM2421Routes();
#endif

    server.addHandler(&AJAX_Handler);
    server.addHandler(&ROMFS_Handler);

    // Endpoint nạp firmware OTA qua HTTP multipart upload:
    // Ghi ảnh mới vào phân vùng OTA kế tiếp, đệm thêm vùng 0xFF và xác thực qua CheckFirmware::check_OTA_next()
    // (bao gồm kiểm tra chữ ký Monocypher nếu bật PUBLIC_KEY) trước khi cho phép kích hoạt phân vùng boot mới.
    server.on("/update", HTTP_POST, []() {
        if (Update.hasError()) {
            server.sendHeader("Connection", "close");
            server.send(500, "text/plain", "FAIL");
            Serial.printf("Update Failed: Update function has errors\r\n");
            delay(5000);
        } else {
            server.sendHeader("Connection", "close");
            server.send(200, "text/plain", "OK");
            Serial.printf("Update Success: \r\nRebooting...\r\n");
            delay(1000);
            ESP.restart();
        }
    }, [this]() {
        HTTPUpload &upload = server.upload();
        static const esp_partition_t *partition_new_firmware = esp_ota_get_next_update_partition(NULL);
        if (upload.status == UPLOAD_FILE_START) {
            Serial.printf("Update: %s\r\n", upload.filename.c_str());
            lead_len = 0;
            if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                Update.printError(Serial);
            }
        } else if (upload.status == UPLOAD_FILE_WRITE) {
            if (lead_len < sizeof(lead_bytes)) {
                uint32_t n = sizeof(lead_bytes) - lead_len;
                if (n > upload.currentSize) n = upload.currentSize;
                memcpy(&lead_bytes[lead_len], upload.buf, n);
                lead_len += n;
            }
            if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
                Update.printError(Serial);
            }
        } else if (upload.status == UPLOAD_FILE_END) {
            uint32_t extra = SPI_FLASH_SEC_SIZE + 1;
            while (extra--) {
                uint8_t ff = 0xff;
                Update.write(&ff, 1);
            }
            if (!CheckFirmware::check_OTA_next(partition_new_firmware, lead_bytes, lead_len)) {
                Serial.printf("Update Failed: firmware checks have errors\r\n");
                server.sendHeader("Connection", "close");
                server.send(500, "text/plain", "FAIL");
                delay(5000);
            } else if (Update.end(true)) {
                Serial.printf("Update Success: %u\r\nRebooting...\r\n", upload.totalSize);
                server.sendHeader("Connection", "close");
                server.send(200, "text/plain", "OK");
            } else {
                Update.printError(Serial);
                Serial.printf("Update Failed: Update.end function has errors\r\n");
                server.sendHeader("Connection", "close");
                server.send(500, "text/plain", "FAIL");
                delay(5000);
            }
        }
    });
    Serial.printf("WAP started\r\n");
    server.begin();
}

void WebInterface::update()
{
    if (!initialised) {
        init();
        initialised = true;
    }
    server.handleClient();
}
