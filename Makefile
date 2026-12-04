# ==============================================================================
# Makefile gốc điều phối toàn bộ Monorepo TDM2421 (Firmware + Qt App + Tests)
# ==============================================================================

# Tham số mặc định khi biên dịch firmware cho mạch TDM2421:
#   MQTT_HZ     : Tần số gửi bản tin JSON Remote ID lên MQTT (1..30 Hz, 0 = dùng NVS/Web)
#   RID_ENABLE  : 1 = Chạy song song Remote ID + C2; 0 = Tắt tạm RID để dồn tài nguyên cho C2
#   DEBUG_LEVEL : 0 = Tắt log định kỳ, 1 = Log trạng thái 1Hz, 2 = Log chi tiết AT/MAVLink/GNSS
#   REMOTE_ID   : Mã UAS ID dùng khi chạy nhanh cầu nối CLI Python (make bridge)
MQTT_HZ ?= 5
RID_ENABLE ?= 1
DEBUG_LEVEL ?= 1
REMOTE_ID ?= 1866ASDD0000VT5

.PHONY: help build build-s3 build-all flash flash-ota flash-s3 flash-s3-ota test test-fw test-qt qt-build bridge clean

help:
	@echo "Các lệnh hỗ trợ:"
	@echo "  make build        - Build firmware TDM2421 (MQTT_HZ=$(MQTT_HZ) RID_ENABLE=$(RID_ENABLE) DEBUG_LEVEL=$(DEBUG_LEVEL))"
	@echo "  make build-s3     - Build firmware ESP32-S3 + TDM2404 (MQTT_HZ=$(MQTT_HZ) RID_ENABLE=$(RID_ENABLE) DEBUG_LEVEL=$(DEBUG_LEVEL))"
	@echo "  make build-all    - Build cả 3 target: TDM2421, ESP32S3_TDM2404, ESP32C3_DEV"
	@echo "  make flash        - Nạp toàn bộ image TDM2421 (offset 0x0) qua cáp USB"
	@echo "  make flash-ota    - Nạp phân vùng app OTA TDM2421 (offset 0x10000) qua cáp USB"
	@echo "  make flash-s3     - Nạp toàn bộ image ESP32S3_TDM2404 (offset 0x0) qua cáp USB Native"
	@echo "  make flash-s3-ota - Nạp phân vùng app OTA ESP32S3_TDM2404 (offset 0x10000) qua cáp USB Native"
	@echo "  make test         - Chạy toàn bộ Unit Test (Firmware C++ trên PC + Qt6 C2 Bridge)"
	@echo "  make qt-build     - Biên dịch ứng dụng giao diện Qt6 C2 Bridge (apps/c2_qt_bridge)"
	@echo "  make bridge       - Chạy script cầu nối CLI Python cho QGC (REMOTE_ID=$(REMOTE_ID))"
	@echo "  make clean        - Dọn dẹp toàn bộ file tạm sau khi build/test"

# Biên dịch riêng firmware cho phần cứng TDLOGY TDM2421
build:
	$(MAKE) -C firmware/RemoteIDModule tdm2421 MQTT_HZ=$(MQTT_HZ) RID_ENABLE=$(RID_ENABLE) DEBUG_LEVEL=$(DEBUG_LEVEL)

# Biên dịch firmware cho ESP32-S3 (DevKitC-1 / SuperMini) ghép ngoài module Quectel EG800K TDM2404
build-s3:
	$(MAKE) -C firmware/RemoteIDModule esp32s3 MQTT_HZ=$(MQTT_HZ) RID_ENABLE=$(RID_ENABLE) DEBUG_LEVEL=$(DEBUG_LEVEL)

# Biên dịch kiểm tra cả 3 board được hỗ trợ (TDM2421 + ESP32S3_TDM2404 + ESP32C3_DEV)
build-all:
	$(MAKE) -C firmware/RemoteIDModule all MQTT_HZ=$(MQTT_HZ) RID_ENABLE=$(RID_ENABLE) DEBUG_LEVEL=$(DEBUG_LEVEL)

# Nạp full flash (bootloader + partition + boot_app0 + firmware) xuống TDM2421
flash:
	$(MAKE) -C firmware/RemoteIDModule upload-TDM2421

# Nạp nhanh riêng phân vùng ứng dụng vào địa chỉ 0x10000 (giữ nguyên bootloader/NVS)
flash-ota:
	$(MAKE) -C firmware/RemoteIDModule uploadota-TDM2421

# Nạp full flash xuống ESP32-S3 + TDM2404 (qua cổng USB Native)
flash-s3:
	$(MAKE) -C firmware/RemoteIDModule upload-ESP32S3_TDM2404

# Nạp nhanh phân vùng app OTA xuống ESP32-S3 + TDM2404 (offset 0x10000)
flash-s3-ota:
	$(MAKE) -C firmware/RemoteIDModule uploadota-ESP32S3_TDM2404

# Chạy bộ Unit Test C++ kiểm tra các module lõi của firmware ngay trên máy tính
test-fw:
	$(MAKE) -C tests test

# Biên dịch ứng dụng Desktop Qt6 kết nối MQTT <-> QGroundControl
qt-build:
	cmake -S apps/c2_qt_bridge -B apps/c2_qt_bridge/build -DCMAKE_BUILD_TYPE=Release
	cmake --build apps/c2_qt_bridge/build --parallel

# Chạy Unit Test của bộ giải mã MQTT trong ứng dụng Qt6
test-qt: qt-build
	ctest --test-dir apps/c2_qt_bridge/build --output-on-failure

# Chạy tổng hợp cả 2 bộ Unit Test
test: test-fw test-qt

# Khởi chạy cầu nối CLI Python 3 (mở cổng TCP 5760 cho QGC kết nối vào)
bridge:
	python3 tools/c2_mqtt_tcp_bridge.py --remote-id $(REMOTE_ID)

clean:
	$(MAKE) -C firmware/RemoteIDModule clean
	$(MAKE) -C tests clean
	rm -rf apps/c2_qt_bridge/build
