# TDLOGY TDM2421 — Remote ID & MAVLink-over-MQTT C2 System

Hệ thống tích hợp **Broadcast/Network OpenDroneID** và **Cầu nối điều khiển C2 hai chiều (MAVLink-over-MQTT 4G LTE)** trên phần cứng **TDLOGY TDM2421** (`ESP32-C3` + modem `Quectel EG800K`) và **ESP32-S3** (`DevKitC-1` / `SuperMini` ghép ngoài module `Quectel EG800K TDM2404`), đồng thời hỗ trợ biên dịch thử nghiệm trên kit `ESP32C3_DEV`.

## Cấu trúc thư mục

```text
.
├── Makefile                        # Lệnh build, nạp firmware, chạy test và cầu nối C2
├── firmware/
│   ├── RemoteIDModule/             # Firmware ESP32 (Arduino CLI)
│   │   ├── RemoteIDModule.ino      # Điểm vào setup() / loop()
│   │   ├── web/                    # Tài nguyên giao diện web tĩnh (HTML/CSS/JS) nhúng vào ROMFS
│   │   └── src/
│   │       ├── core/               # Cấu hình chân phần cứng, tham số NVS, LED, OTA, debug
│   │       ├── mavlink/            # Giao tiếp UART1 với FC & bộ tách khung MAVLink v1/v2 thuần
│   │       ├── c2/                 # Ping-Pong Double Buffer (Downlink) & Uplink Queue
│   │       ├── mqtt/               # Bộ đóng gói khung nhị phân MQTT 3.1.1 thuần
│   │       ├── modem/              # Driver Quectel EG800K (AT, LTE/PDP, Raw TCP, GNSS, Demux)
│   │       ├── rid/                # OpenDroneID, Sticky Latch, chọn nguồn GPS, WiFi/BLE TX, JSON
│   │       ├── net/                # FreeRTOS worker điều phối luồng mạng 4G (C2 + Network RID)
│   │       ├── http/               # HTTP Server nội bộ (http://192.168.4.1), REST API & Dashboard
│   │       └── third_party/        # Monocypher, ROMFS, uzlib/tinf
│   ├── libraries/mavlink2/         # Thư viện header MAVLink v2
│   └── modules/                    # opendroneid-core-c & XML định nghĩa MAVLink
├── apps/
│   └── c2_qt_bridge/               # Ứng dụng Desktop Qt6 kết nối MQTT <-> QGroundControl (TCP 5760)
├── tools/
│   ├── c2_mqtt_tcp_bridge.py       # Cầu nối CLI Python 3 (không cần thư viện ngoài)
│   └── secure_command.py           # Công cụ gửi lệnh bảo mật OpenDroneID
├── scripts/                        # Script sinh header MAVLink, ROMFS, ký số firmware
├── tests/                          # Bộ Unit Test C++ chạy trên máy tính cho các module lõi firmware
└── docs/                           # Hướng dẫn cài đặt môi trường & ghi chú kỹ thuật
```

## Lệnh nhanh (từ thư mục gốc)

```bash
# 1. Build firmware cho TDM2421 hoặc ESP32-S3 + TDM2404 (mặc định MQTT_HZ=5 RID_ENABLE=1 DEBUG_LEVEL=1)
make build
make build-s3

# Tuỳ chỉnh tần số JSON Remote ID hoặc tắt tạm RID để chỉ chạy C2:
make build MQTT_HZ=10 RID_ENABLE=1
make build-s3 RID_ENABLE=0

# 2. Nạp firmware vào mạch qua cáp USB
make flash
make flash-s3

# 3. Chạy toàn bộ Unit Test (Firmware Core C++ + Qt6 C2 Bridge)
make test

# 4. Chạy cầu nối CLI Python cho QGroundControl (TCP 127.0.0.1:5760)
make bridge REMOTE_ID=1866ASDD0000VT5

# 5. Build ứng dụng giao diện Qt6 C2 Bridge
make qt-build
```

Chi tiết cài đặt môi trường xem thêm tại [docs/BUILDING.md](docs/BUILDING.md).
