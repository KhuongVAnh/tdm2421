/*
  Quản lý bảng tham số cấu hình chuẩn OpenDroneID lưu bền vững trong phân vùng NVS ("storage"):
    - Định danh UAS (UAS_ID, UAS_TYPE, UAS_ID_TYPE), tốc độ baud UART1 (BAUDRATE)
    - Cấu hình phát sóng Wi-Fi AP / Beacon / NaN và Bluetooth 4 / 5
    - Khóa công khai xác thực chữ ký cập nhật OTA & lệnh bảo mật
 */
#pragma once

#include <stdint.h>
#include "core/board_config.h"

#define MAX_PUBLIC_KEYS 5
#define PUBLIC_KEY_LEN 32
#define PARAM_NAME_MAX_LEN 16

#define PARAM_FLAG_NONE 0
#define PARAM_FLAG_PASSWORD (1U << 0)
#define PARAM_FLAG_HIDDEN (1U << 1)

class Parameters {
public:
    int8_t lock_level;
    uint8_t bcast_powerup;
    uint32_t baudrate = 57600;

#if defined(BOARD_TDM2421)
    // Giá trị định danh mặc định của TDM2421 khi chưa nhận được gói BASIC_ID từ Flight Controller
    uint8_t ua_type = 2;       // 2 = Helicopter / Multirotor
    uint8_t id_type = 1;       // 1 = Serial Number (chuẩn ANSI/CTA-2063-A)
    char uas_id[21] = "1866ASDD0000VT5";
#else
    uint8_t ua_type;
    uint8_t id_type;
    char uas_id[21] = "";
#endif

    uint8_t ua_type_2 = 0;
    uint8_t id_type_2 = 0;
    char uas_id_2[21] = "";
    float wifi_nan_rate;
    float wifi_beacon_rate;
    float wifi_power;
    float bt4_rate;
    float bt4_power;
    float bt5_rate;
    float bt5_power;
    uint8_t done_init;
    uint8_t webserver_enable;
    uint8_t mavlink_sysid;
#if defined(BOARD_TDM2421)
    // TDM2421 dùng chung giao diện Wi-Fi SoftAP cho cả Web Dashboard cấu hình cục bộ (192.168.4.1)
    // và khung phát sóng OpenDroneID Vendor IE Beacon.
    char wifi_ssid[21] = "TDM2421_Config";
    char wifi_password[21] = "tdm2421@123";
#else
    char wifi_ssid[21] = "";
    char wifi_password[21] = "ArduRemoteID";
#endif
    uint8_t wifi_channel = 6;
    uint8_t to_factory_defaults = 0;
    uint8_t options;
    struct {
        char b64_key[64];
    } public_keys[MAX_PUBLIC_KEYS];

    enum class ParamType {
        NONE = 0,
        UINT8 = 1,
        UINT32 = 2,
        FLOAT = 3,
        CHAR20 = 4,
        CHAR64 = 5,
        INT8 = 6,
    };

    // Mô tả metadata của từng tham số trong bảng ánh xạ sang khóa NVS
    struct Param {
        char name[PARAM_NAME_MAX_LEN + 1];
        ParamType ptype;
        const void *ptr;
        float default_value;
        float min_value;
        float max_value;
        uint16_t flags;
        uint8_t min_len;
        void set_float(float v) const;
        void set_uint8(uint8_t v) const;
        void set_int8(int8_t v) const;
        void set_uint32(uint32_t v) const;
        void set_char20(const char *v) const;
        void set_char64(const char *v) const;
        uint8_t get_uint8() const;
        int8_t get_int8() const;
        uint32_t get_uint32() const;
        float get_float() const;
        const char *get_char20() const;
        const char *get_char64() const;
        bool get_as_float(float &v) const;
        void set_as_float(float v) const;
    };
    static const struct Param params[];

    static const Param *find(const char *name);
    static const Param *find_by_index(uint16_t idx);
    static const Param *find_by_index_float(uint16_t idx);

    // Khởi tạo NVS, nạp giá trị mặc định rồi ghi đè bằng giá trị đã lưu trong Flash
    void init(void);

    bool have_basic_id_info(void) const;
    bool have_basic_id_2_info(void) const;

    bool set_by_name_uint8(const char *name, uint8_t v);
    bool set_by_name_int8(const char *name, int8_t v);
    bool set_by_name_char64(const char *name, const char *s);
    bool set_by_name_string(const char *name, const char *s);

    bool get_public_key(uint8_t i, uint8_t key[32]) const;
    bool set_public_key(uint8_t i, const uint8_t key[32]);
    bool remove_public_key(uint8_t i);
    bool no_public_keys(void) const;

    static uint16_t param_count_float(void);
    static int16_t param_index_float(const Param *p);

private:
    void load_defaults(void);
};

// Các bit cờ tùy chọn trong tham số OPTIONS
#define OPTIONS_FORCE_ARM_OK (1U << 0)
#define OPTIONS_DONT_SAVE_BASIC_ID_TO_PARAMETERS (1U << 1)
#define OPTIONS_PRINT_RID_MAVLINK (1U << 2)

extern Parameters g;
