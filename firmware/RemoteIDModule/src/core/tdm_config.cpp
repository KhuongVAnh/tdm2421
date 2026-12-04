#include "core/tdm_config.h"

#if defined(TDM_ENABLE_EG800K)

#include <Preferences.h>
#include <string.h>
#include "c2/c2_bridge.h"
#include "core/debug.h"
#include "core/parameters.h"

static const char *DEFAULT_APN          = "v-internet";
static const char *DEFAULT_MQTT_HOST    = "103.253.20.32";
static const uint16_t DEFAULT_MQTT_PORT = 10002;
static const char *DEFAULT_MQTT_USER    = "pilot";
static const char *DEFAULT_MQTT_PASS    = "pilot123";
static const char *DEFAULT_MQTT_CLIENT  = TDM_DEFAULT_MQTT_CLIENT;
static const char *DEFAULT_MQTT_TOPIC   = "p3000m/data";
static const char *DEFAULT_DEVICE_ID    = TDM_DEFAULT_DEVICE_ID;
static const char *DEFAULT_VERSION      = "V1.0";
static const char *DEFAULT_BANDWIDTH    = "20MHz";
static const bool DEFAULT_C2_ENABLE     = true;
static const char *DEFAULT_C2_TX_TOPIC  = "p3000m/c2/1866ASDD0000VT5/tx";
static const char *DEFAULT_C2_RX_TOPIC  = "p3000m/c2/1866ASDD0000VT5/rx";

#ifndef TDM2421_MQTT_HZ
#define TDM2421_MQTT_HZ 10
#endif
#if TDM2421_MQTT_HZ < 0 || TDM2421_MQTT_HZ > 30
#error "TDM2421_MQTT_HZ must be 0 (NVS/Web) or 1..30 Hz"
#endif

#if TDM2421_MQTT_HZ > 0
static const uint32_t BUILD_PUBLISH_INTERVAL_MS =
    (1000U + (TDM2421_MQTT_HZ / 2U)) / TDM2421_MQTT_HZ;
static const uint32_t DEFAULT_PUBLISH_INTERVAL_MS = BUILD_PUBLISH_INTERVAL_MS;
#else
static const uint32_t DEFAULT_PUBLISH_INTERVAL_MS = 100;
#endif

static const uint32_t MIN_PUBLISH_INTERVAL_MS = 33;
static const uint32_t DEFAULT_RECONNECT_INTERVAL_MS = 5000;

TDM2421ConfigStore tdm_config;

template <size_t N>
static void copyString(char (&dst)[N], const String &src)
{
    memset(dst, 0, N);
    src.substring(0, N - 1).toCharArray(dst, N);
}

template <size_t N>
static void copyCString(char (&dst)[N], const char *src)
{
    memset(dst, 0, N);
    if (src != nullptr) {
        strncpy(dst, src, N - 1);
    }
}

void TDM2421ConfigStore::begin()
{
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutex();
    }
    loadFromNvs();
}

void TDM2421ConfigStore::loadFromNvs()
{
    TDM2421Config cfg {};
    copyCString(cfg.apn, DEFAULT_APN);
    copyCString(cfg.mqtt_host, DEFAULT_MQTT_HOST);
    cfg.mqtt_port = DEFAULT_MQTT_PORT;
    copyCString(cfg.mqtt_user, DEFAULT_MQTT_USER);
    copyCString(cfg.mqtt_pass, DEFAULT_MQTT_PASS);
    copyCString(cfg.mqtt_client, DEFAULT_MQTT_CLIENT);
    copyCString(cfg.mqtt_topic, DEFAULT_MQTT_TOPIC);
    copyCString(cfg.device_id, DEFAULT_DEVICE_ID);
    cfg.uav_serial[0] = '\0';
    copyCString(cfg.version, DEFAULT_VERSION);
    copyCString(cfg.bandwidth, DEFAULT_BANDWIDTH);
    cfg.publish_interval_ms = DEFAULT_PUBLISH_INTERVAL_MS;
    cfg.reconnect_interval_ms = DEFAULT_RECONNECT_INTERVAL_MS;
    cfg.c2_enable = DEFAULT_C2_ENABLE;
    const char *init_rid = (g.uas_id[0] != '\0') ? g.uas_id : DEFAULT_DEVICE_ID;
    snprintf(cfg.c2_tx_topic, sizeof(cfg.c2_tx_topic), "p3000m/c2/%s/tx", init_rid);
    snprintf(cfg.c2_rx_topic, sizeof(cfg.c2_rx_topic), "p3000m/c2/%s/rx", init_rid);

    Preferences prefs;
    if (prefs.begin("tdmnet", false)) {
        // Tăng bộ đếm phiên khởi động bền vững 1 lần duy nhất lúc boot (trước khi bay) để gắn mã boot_id
        // duy nhất cho mọi sự kiện chẩn đoán BOOT / OUTAGE / IP_CHANGE của phiên hoạt động này.
        boot_id_ = prefs.getUInt("boot_cnt", 0U) + 1U;
        if (boot_id_ == 0U) {
            boot_id_ = 1U;
        }
        prefs.putUInt("boot_cnt", boot_id_);

        copyString(cfg.apn, prefs.getString("apn", cfg.apn));
        copyString(cfg.mqtt_host, prefs.getString("host", cfg.mqtt_host));
        cfg.mqtt_port = prefs.getUShort("port", cfg.mqtt_port);

        // Tự động di chuyển cấu hình MQTT Broker mặc định cũ ("171.251.89.98:8903") lưu trong NVS
        // sang máy chủ mới ("103.253.20.32:10002") khi nạp firmware mới không xóa NVS.
        if (strcmp(cfg.mqtt_host, "171.251.89.98") == 0) {
            copyCString(cfg.mqtt_host, DEFAULT_MQTT_HOST);
            cfg.mqtt_port = DEFAULT_MQTT_PORT;
        }
        copyString(cfg.mqtt_user, prefs.getString("user", cfg.mqtt_user));
        copyString(cfg.mqtt_pass, prefs.getString("pass", cfg.mqtt_pass));
        copyString(cfg.mqtt_client, prefs.getString("client", cfg.mqtt_client));
        copyString(cfg.mqtt_topic, prefs.getString("topic", cfg.mqtt_topic));
        copyString(cfg.device_id, prefs.getString("device", cfg.device_id));
        copyString(cfg.uav_serial, prefs.getString("uavserial", cfg.uav_serial));
        copyString(cfg.version, prefs.getString("version", cfg.version));
        copyString(cfg.bandwidth, prefs.getString("bandwidth", cfg.bandwidth));
        cfg.publish_interval_ms = prefs.getUInt("pub_ms", cfg.publish_interval_ms);
        cfg.reconnect_interval_ms = prefs.getUInt("recon_ms", cfg.reconnect_interval_ms);
        cfg.c2_enable = prefs.getBool("c2_en", cfg.c2_enable);
        copyString(cfg.c2_tx_topic, prefs.getString("c2_tx", cfg.c2_tx_topic));
        copyString(cfg.c2_rx_topic, prefs.getString("c2_rx", cfg.c2_rx_topic));

        // Tự động nâng cấp cấu hình topic C2 kiểu cũ ("p3000m/c2/tx", "p3000m/c2/rx") sang
        // cấu trúc phân tách theo mã Remote ID ("p3000m/c2/<UAS_ID>/tx") để nhiều UAV chạy chung 1 broker.
        const char *rid = (g.uas_id[0] != '\0') ? g.uas_id :
                          (cfg.device_id[0] != '\0' ? cfg.device_id : DEFAULT_DEVICE_ID);
        if (cfg.c2_tx_topic[0] == '\0' || strcmp(cfg.c2_tx_topic, "p3000m/c2/tx") == 0) {
            snprintf(cfg.c2_tx_topic, sizeof(cfg.c2_tx_topic), "p3000m/c2/%s/tx", rid);
        }
        if (cfg.c2_rx_topic[0] == '\0' || strcmp(cfg.c2_rx_topic, "p3000m/c2/rx") == 0) {
            snprintf(cfg.c2_rx_topic, sizeof(cfg.c2_rx_topic), "p3000m/c2/%s/rx", rid);
        }

        // Ghi lại đầy đủ các khóa để khởi tạo namespace "tdmnet" hoàn chỉnh ngay từ lần boot đầu tiên.
        prefs.putString("apn", cfg.apn);
        prefs.putString("host", cfg.mqtt_host);
        prefs.putUShort("port", cfg.mqtt_port);
        prefs.putString("user", cfg.mqtt_user);
        prefs.putString("pass", cfg.mqtt_pass);
        prefs.putString("client", cfg.mqtt_client);
        prefs.putString("topic", cfg.mqtt_topic);
        prefs.putString("device", cfg.device_id);
        prefs.putString("uavserial", cfg.uav_serial);
        prefs.putString("version", cfg.version);
        prefs.putString("bandwidth", cfg.bandwidth);
        prefs.putUInt("pub_ms", cfg.publish_interval_ms);
        prefs.putUInt("recon_ms", cfg.reconnect_interval_ms);
        prefs.putBool("c2_en", cfg.c2_enable);
        prefs.putString("c2_tx", cfg.c2_tx_topic);
        prefs.putString("c2_rx", cfg.c2_rx_topic);
        prefs.end();
    }

    if (cfg.mqtt_port == 0) cfg.mqtt_port = DEFAULT_MQTT_PORT;
#if TDM2421_MQTT_HZ > 0
    cfg.publish_interval_ms = BUILD_PUBLISH_INTERVAL_MS;
#else
    if (cfg.publish_interval_ms < MIN_PUBLISH_INTERVAL_MS) {
        cfg.publish_interval_ms = DEFAULT_PUBLISH_INTERVAL_MS;
    }
#endif
    if (cfg.reconnect_interval_ms < 1000) cfg.reconnect_interval_ms = DEFAULT_RECONNECT_INTERVAL_MS;
    if (cfg.c2_tx_topic[0] == '\0') copyCString(cfg.c2_tx_topic, DEFAULT_C2_TX_TOPIC);
    if (cfg.c2_rx_topic[0] == '\0') copyCString(cfg.c2_rx_topic, DEFAULT_C2_RX_TOPIC);
    tdm2421_c2.setEnabled(cfg.c2_enable);

#if TDM2421_MQTT_HZ > 0
    tdmDebugPrintf(1, "[MQTT CONFIG] build rate=%u Hz interval=%lu ms (overrides NVS/Web)\r\n",
                   (unsigned)TDM2421_MQTT_HZ,
                   (unsigned long)cfg.publish_interval_ms);
#else
    tdmDebugPrintf(1, "[MQTT CONFIG] NVS/Web rate control interval=%lu ms\r\n",
                   (unsigned long)cfg.publish_interval_ms);
#endif
    tdmDebugPrintf(1, "[C2 CONFIG] RID=%s mode=immediate per-frame MQTT publish\r\n",
                   TDM2421_ENABLE_RID ? "ON" : "OFF");

    if (mutex_ && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        memcpy(&config_, &cfg, sizeof(config_));
        xSemaphoreGive(mutex_);
    } else {
        memcpy(&config_, &cfg, sizeof(config_));
    }
}

void TDM2421ConfigStore::get(TDM2421Config &out) const
{
    memset(&out, 0, sizeof(out));
    if (mutex_ && xSemaphoreTake(mutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        memcpy(&out, &config_, sizeof(out));
        xSemaphoreGive(mutex_);
    } else {
        memcpy(&out, &config_, sizeof(out));
    }
}

bool TDM2421ConfigStore::save(const TDM2421Config &cfg)
{
    TDM2421Config effective = cfg;
#if TDM2421_MQTT_HZ > 0
    effective.publish_interval_ms = BUILD_PUBLISH_INTERVAL_MS;
#endif

    if (effective.apn[0] == '\0' || effective.mqtt_host[0] == '\0' || effective.mqtt_port == 0 ||
        effective.mqtt_client[0] == '\0' || effective.mqtt_topic[0] == '\0' ||
        effective.device_id[0] == '\0' || effective.publish_interval_ms < MIN_PUBLISH_INTERVAL_MS ||
        effective.publish_interval_ms > 60000 || effective.reconnect_interval_ms < 1000 ||
        effective.reconnect_interval_ms > 300000) {
        return false;
    }
    if (effective.c2_enable) {
        if (effective.c2_tx_topic[0] == '\0' || effective.c2_rx_topic[0] == '\0' ||
            strcmp(effective.c2_tx_topic, effective.c2_rx_topic) == 0) {
            return false;
        }
    }

    Preferences prefs;
    if (!prefs.begin("tdmnet", false)) {
        return false;
    }
    prefs.putString("apn", effective.apn);
    prefs.putString("host", effective.mqtt_host);
    prefs.putUShort("port", effective.mqtt_port);
    prefs.putString("user", effective.mqtt_user);
    prefs.putString("pass", effective.mqtt_pass);
    prefs.putString("client", effective.mqtt_client);
    prefs.putString("topic", effective.mqtt_topic);
    prefs.putString("device", effective.device_id);
    prefs.putString("uavserial", effective.uav_serial);
    prefs.putString("version", effective.version);
    prefs.putString("bandwidth", effective.bandwidth);
    prefs.putUInt("pub_ms", effective.publish_interval_ms);
    prefs.putUInt("recon_ms", effective.reconnect_interval_ms);
    prefs.putBool("c2_en", effective.c2_enable);
    prefs.putString("c2_tx", effective.c2_tx_topic);
    prefs.putString("c2_rx", effective.c2_rx_topic);
    prefs.end();

    if (mutex_ && xSemaphoreTake(mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
        memcpy(&config_, &effective, sizeof(config_));
        xSemaphoreGive(mutex_);
    } else {
        return false;
    }

    tdm2421_c2.setEnabled(effective.c2_enable);
    reconfigure_requested_ = true;
    return true;
}

bool TDM2421ConfigStore::setRuntimePublishIntervalMs(uint32_t interval_ms)
{
    if (interval_ms < MIN_PUBLISH_INTERVAL_MS || interval_ms > 60000U) {
        return false;
    }
    if (mutex_ && xSemaphoreTake(mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
        config_.publish_interval_ms = interval_ms;
        xSemaphoreGive(mutex_);
        return true;
    }
    return false;
}

bool TDM2421ConfigStore::consumeReconfigureRequested()
{
    if (!reconfigure_requested_) {
        return false;
    }
    reconfigure_requested_ = false;
    return true;
}

String TDM2421ConfigStore::jsonEscape(const String &s)
{
    String out;
    out.reserve(s.length() + 8);
    for (size_t i = 0; i < s.length(); i++) {
        const char c = s[i];
        if (c == '\\' || c == '"') {
            out += '\\';
            out += c;
        } else if (c == '\n') {
            out += "\\n";
        } else if (c != '\r') {
            out += c;
        }
    }
    return out;
}

String TDM2421ConfigStore::configJson() const
{
    TDM2421Config cfg {};
    get(cfg);
    String s = "{";
    s += "\"apn\":\"" + jsonEscape(cfg.apn) + "\",";
    s += "\"mqttHost\":\"" + jsonEscape(cfg.mqtt_host) + "\",";
    s += "\"mqttPort\":" + String(cfg.mqtt_port) + ",";
    s += "\"mqttUser\":\"" + jsonEscape(cfg.mqtt_user) + "\",";
    s += "\"mqttClient\":\"" + jsonEscape(cfg.mqtt_client) + "\",";
    s += "\"mqttTopic\":\"" + jsonEscape(cfg.mqtt_topic) + "\",";
    s += "\"deviceId\":\"" + jsonEscape(cfg.device_id) + "\",";
    s += "\"uavSerial\":\"" + jsonEscape(cfg.uav_serial) + "\",";
    s += "\"version\":\"" + jsonEscape(cfg.version) + "\",";
    s += "\"bandwidth\":\"" + jsonEscape(cfg.bandwidth) + "\",";
    s += "\"publishIntervalMs\":" + String(cfg.publish_interval_ms) + ",";
    s += "\"reconnectIntervalMs\":" + String(cfg.reconnect_interval_ms) + ",";
    s += "\"c2Enable\":" + String(cfg.c2_enable ? "true" : "false") + ",";
    s += "\"c2TxTopic\":\"" + jsonEscape(cfg.c2_tx_topic) + "\",";
    s += "\"c2RxTopic\":\"" + jsonEscape(cfg.c2_rx_topic) + "\",";
    s += "\"passwordStored\":" + String(strlen(cfg.mqtt_pass) > 0 ? "true" : "false");
    s += "}";
    return s;
}

#endif // TDM_ENABLE_EG800K
