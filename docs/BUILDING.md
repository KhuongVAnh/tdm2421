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

# Build cho cả 3 target (TDM2421, ESP32C3_DEV, ESP32S3_DEV)
make build-all
```

File ảnh nhị phân sau khi build nằm tại:
- `firmware/RemoteIDModule/ArduRemoteID-TDM2421.bin` (nạp toàn bộ flash tại địa chỉ `0x0`)
- `firmware/RemoteIDModule/ArduRemoteID_TDM2421_OTA.bin` (nạp qua Web OTA hoặc địa chỉ `0x10000`)
