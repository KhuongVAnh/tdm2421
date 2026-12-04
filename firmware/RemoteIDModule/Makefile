# ==============================================================================
# Makefile biên dịch Firmware ESP32 (TDM2421 & Kit Dev ESP32-C3 / ESP32-S3)
# ==============================================================================

REPO_ROOT := $(abspath ../..)
ARDUINO_HOME := $(HOME)/.arduino15
ESP32_VER := 2.0.3
ESP32_TOOLS := $(ARDUINO_HOME)/packages/esp32/hardware/esp32/$(ESP32_VER)/tools
ESPTOOL := $(ESP32_TOOLS)/esptool.py

# Đường dẫn công cụ & thư viện nội bộ (truyền trực tiếp qua --library, không cần symlink toàn cục)
ARDUINO_CLI := $(REPO_ROOT)/bin/arduino-cli
SCRIPTS_DIR := $(REPO_ROOT)/scripts
LIB_MAVLINK := $(REPO_ROOT)/firmware/libraries/mavlink2
LIB_ODID := $(REPO_ROOT)/firmware/modules/opendroneid-core-c/libopendroneid
BUILD_DIR := $(REPO_ROOT)/firmware/build

ESP32_FQBN = esp32:esp32:$(CHIP)
SERDEV := $(wildcard /dev/serial/by-id/usb-Espressif_*)
APP_PARTITION_SIZE = 2031616

export PATH := $(HOME)/.local/bin:$(PATH)

# Cấu hình lúc biên dịch cho mạch TDLOGY TDM2421:
#   MQTT_HZ=1..30 : Cố định tần số gửi JSON Remote ID (ghi đè NVS/Web); 0 = dùng pub_ms từ NVS/Web
#   RID_ENABLE=1  : Bật phát sóng Wi-Fi/BLE Remote ID + MQTT JSON chạy song song với C2
#   DEBUG_LEVEL   : 0 = Tắt log định kỳ; 1 = Trạng thái 1Hz; 2 = In chi tiết AT/MAVLink/GNSS
MQTT_HZ ?= 5
RID_ENABLE ?= 1
DEBUG_LEVEL ?= 1

SRC_FILES := $(shell find src -type f \( -name '*.cpp' -o -name '*.h' \))
ROMFS_ASSETS := web/*.html web/js/*.js web/styles/*.css web/images/*.jpg web/images/*.png public_keys/*.dat

.PHONY: tdm2421 esp32s3 all headers gitversion setup boards checkdev clean esp32c3dev tdm2421-test esp32s3-test esp32c3dev-test

# Luôn dùng -B cho target tdm2421 và esp32s3 để đảm bảo đổi cờ MQTT_HZ/RID_ENABLE/DEBUG_LEVEL sẽ build lại sạch
tdm2421:
	$(MAKE) -B ArduRemoteID-TDM2421.bin MQTT_HZ=$(MQTT_HZ) RID_ENABLE=$(RID_ENABLE) DEBUG_LEVEL=$(DEBUG_LEVEL)

esp32s3:
	$(MAKE) -B ArduRemoteID-ESP32S3_TDM2404.bin MQTT_HZ=$(MQTT_HZ) RID_ENABLE=$(RID_ENABLE) DEBUG_LEVEL=$(DEBUG_LEVEL)

all: tdm2421 esp32s3 esp32c3dev

esp32c3dev: CHIP=esp32c3
esp32c3dev: ArduRemoteID-ESP32C3_DEV.bin

# TDM2421 dùng ESP32-C3 USB CDC gốc để debug, bắt buộc chế độ Flash DIO để không lỗi đọc NVS
ArduRemoteID-TDM2421.bin: CHIP=esp32c3
ArduRemoteID-TDM2421.bin: ESP32_FQBN=esp32:esp32:esp32c3:CDCOnBoot=cdc,FlashMode=dio,PartitionScheme=min_spiffs
ArduRemoteID-TDM2421.bin: EXTRA_BUILD_FLAGS=-DARDUINO_USB_MODE=1 -DARDUINO_USB_CDC_ON_BOOT=1 -DTDM2421_MQTT_HZ=$(MQTT_HZ) -DTDM2421_ENABLE_RID=$(RID_ENABLE) -DTDM2421_DEBUG_LEVEL=$(DEBUG_LEVEL)
ArduRemoteID-TDM2421.bin: APP_PARTITION_SIZE=1966080

# ESP32-S3 (DevKitC-1 & SuperMini) + TDM2404 dùng USB Native CDC, Flash DIO 4MB (tương thích 4MB/8MB/16MB)
ArduRemoteID-ESP32S3_TDM2404.bin: CHIP=esp32s3
ArduRemoteID-ESP32S3_TDM2404.bin: ESP32_FQBN=esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashMode=dio,FlashSize=4M,PartitionScheme=min_spiffs
ArduRemoteID-ESP32S3_TDM2404.bin: EXTRA_BUILD_FLAGS=-DARDUINO_USB_MODE=1 -DARDUINO_USB_CDC_ON_BOOT=1 -DTDM2421_MQTT_HZ=$(MQTT_HZ) -DTDM2421_ENABLE_RID=$(RID_ENABLE) -DTDM2421_DEBUG_LEVEL=$(DEBUG_LEVEL)
ArduRemoteID-ESP32S3_TDM2404.bin: APP_PARTITION_SIZE=1966080

# Cài đặt core ESP32 2.0.3 và thư viện LED NeoPixel cho môi trường mới
setup:
	@echo "Installing ESP32 support"
	$(ARDUINO_CLI) core update-index --config-file arduino-cli.yaml
	$(ARDUINO_CLI) core install esp32:esp32@$(ESP32_VER)
	$(ARDUINO_CLI) lib install "Adafruit NeoPixel"

# Ghi mã băm commit hiện tại vào src/core/git-version.h
gitversion:
	@$(SCRIPTS_DIR)/git-version.sh src/core/git-version.h

# Sinh lại bộ header C MAVLink v2 từ file XML gốc
headers: gitversion
	@$(SCRIPTS_DIR)/regen_headers.sh

# Nén gzip tài sản giao diện web cổ điển & khóa công khai vào mảng C tĩnh trong ROMFS
src/third_party/romfs_files.h: $(ROMFS_ASSETS)
	@$(SCRIPTS_DIR)/make_romfs.py src/third_party/romfs_files.h $(ROMFS_ASSETS)

# Biên dịch sketch bằng thư mục tạm riêng ngoài sketch (firmware/build/BOARD) và trộn thành file nhị phân full-flash 4MB
ArduRemoteID-%.bin: gitversion RemoteIDModule.ino $(SRC_FILES) src/third_party/romfs_files.h
	@echo "Building $* on $(CHIP)"
	@rm -rf $(BUILD_DIR)/$*
	@$(ARDUINO_CLI) compile \
		-b $(ESP32_FQBN) \
		--build-path $(BUILD_DIR)/$* \
		--library $(LIB_MAVLINK) \
		--library $(LIB_ODID) \
		--build-property build.extra_flags="-I$(BUILD_DIR)/$*/sketch/src -DBOARD_$* -DESP32 $(EXTRA_BUILD_FLAGS)" \
		--build-property upload.maximum_size=$(APP_PARTITION_SIZE)
	@cp $(BUILD_DIR)/$*/RemoteIDModule.ino.bin ArduRemoteID_$*_OTA.bin
	@echo "Merging $*"
	@python3 $(ESPTOOL) --chip $(CHIP) merge_bin -o ArduRemoteID-$*.bin --flash_size 4MB \
		0x0 $(BUILD_DIR)/$*/RemoteIDModule.ino.bootloader.bin \
		0x8000 $(BUILD_DIR)/$*/RemoteIDModule.ino.partitions.bin \
		0xe000 $(ESP32_TOOLS)/partitions/boot_app0.bin \
		0x10000 $(BUILD_DIR)/$*/RemoteIDModule.ino.bin

boards:
	@$(ARDUINO_CLI) board list

checkdev:
	@[ "${SERDEV}" ] && echo "Using device $(SERDEV)" || ( echo "Failed to find serial device"; exit 1 )

upload-%: checkdev
	@echo "Flashing ArduRemoteID-$*.bin"
	@python3 $(ESPTOOL) --port $(SERDEV) write_flash 0x0 ArduRemoteID-$*.bin

uploadota-%: checkdev
	@echo "Flashing ArduRemoteID-$*_OTA.bin"
	@python3 $(ESPTOOL) --port $(SERDEV) write_flash 0x10000 ArduRemoteID_$*_OTA.bin

upload: upload-TDM2421

clean:
	rm -rf *.bin $(BUILD_DIR) build-* src/third_party/romfs_files.h src/core/git-version.h

# Các bản build phát tọa độ giả lập cố định (phục vụ kiểm thử bàn máy khi chưa nối FC/GPS)
esp32s3-test:
	$(MAKE) -B ArduRemoteID-ESP32S3_TDM2404.bin CHIP=esp32s3 MQTT_HZ=$(MQTT_HZ) DEBUG_LEVEL=$(DEBUG_LEVEL) \
		EXTRA_BUILD_FLAGS="-DARDUINO_USB_MODE=1 -DARDUINO_USB_CDC_ON_BOOT=1 -DTDM2421_MQTT_HZ=$(MQTT_HZ) -DTDM2421_ENABLE_RID=1 -DTDM2421_DEBUG_LEVEL=$(DEBUG_LEVEL) -DENABLE_RID_FAKE_TEST"

esp32c3dev-test:
	$(MAKE) -B ArduRemoteID-ESP32C3_DEV.bin CHIP=esp32c3 EXTRA_BUILD_FLAGS="-DENABLE_RID_FAKE_TEST"

tdm2421-test:
	$(MAKE) -B ArduRemoteID-TDM2421.bin CHIP=esp32c3 MQTT_HZ=$(MQTT_HZ) DEBUG_LEVEL=$(DEBUG_LEVEL) \
		EXTRA_BUILD_FLAGS="-DARDUINO_USB_MODE=1 -DARDUINO_USB_CDC_ON_BOOT=1 -DTDM2421_MQTT_HZ=$(MQTT_HZ) -DTDM2421_ENABLE_RID=1 -DTDM2421_DEBUG_LEVEL=$(DEBUG_LEVEL) -DENABLE_RID_FAKE_TEST"
