# Hướng dẫn cài đặt môi trường Build Firmware

## 1. Cài đặt công cụ Python & `arduino-cli`

Từ thư mục gốc của repo:

```bash
./scripts/install_build_env.sh
```

## 2. Cài đặt core ESP32 và sinh lại header MAVLink

```bash
make -C firmware/RemoteIDModule setup
make -C firmware/RemoteIDModule headers
```

> Lưu ý: Repo đã truyền trực tiếp đường dẫn thư viện nội bộ (`mavlink2`, `libopendroneid`) qua cờ `--library` của `arduino-cli`, không cần tạo symlink thủ công vào `~/Arduino/libraries/`.

## 3. Biên dịch Firmware

```bash
# Build cho TDLOGY TDM2421
make build

# Build cho ESP32-S3 (DevKitC-1 / SuperMini) + TDM2404
make build-s3

# Build cho cả 3 target (TDM2421, ESP32S3_TDM2404, ESP32C3_DEV)
make build-all
```

File ảnh nhị phân sau khi build nằm tại:
- `firmware/RemoteIDModule/ArduRemoteID-TDM2421.bin` / `ArduRemoteID_TDM2421_OTA.bin`
- `firmware/RemoteIDModule/ArduRemoteID-ESP32S3_TDM2404.bin` / `ArduRemoteID_ESP32S3_TDM2404_OTA.bin` (chạy chung cho cả ESP32-S3 DevKitC-1 cổng `USB` và ESP32-S3 SuperMini; FC UART1 `TX=GPIO6, RX=GPIO7`; TDM2404 UART2 `TX=GPIO10, RX=GPIO11` ở `460800 bps`)
