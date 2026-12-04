# Đặc tả Kiến trúc: Giám sát Sự kiện Reboot, Mất sóng 4G và Đổi IP cho TDM2421 & `mqtt_tracker`

**Ngày:** 2026-12-03  
**Phạm vi:** Firmware ESP32 (`firmware/RemoteIDModule/`) + Server giám sát VPS (`mqtt_tracker/`)

---

## 1. Mục tiêu & Yêu cầu cốt lõi
1. **Phát hiện Reboot chính xác (phân biệt với Kết thúc chuyến bay):**
   - Đọc thanh ghi phần cứng khối RTC của ESP32-C3 thông qua `esp_reset_reason()` (`POWERON`, `BROWNOUT`, `PANIC`, `TASK_WDT`, `INT_WDT`, `WDT`, `SW_RESET`, `DEEPSLEEP`, `UNKNOWN`) kết hợp bộ đếm `boot_id` tăng dần lưu trong NVS `"tdmnet"` (`boot_cnt`).
   - Dựa trên ngưỡng nghỉ kết thúc chuyến `FLIGHT_END_TIMEOUT_SEC` (`120s`) và `reset_reason`:
     - Nếu thiết bị đã nghỉ `>= 120s` (`FLIGHT_ENDED` / `OFFLINE` / lần đầu xuất hiện) **và** `reset_reason == "POWERON"` -> Ghi nhận là **Khởi động đầu chuyến (`FLIGHT_BOOT`)**, không đếm vào lỗi `REBOOT`.
     - Nếu tắt-bật lại trong vòng `< 120s` (đang trong phiên active, kể cả khi test rời không cắm FC) **hoặc** `reset_reason != "POWERON"` -> Ghi nhận là sự cố **`REBOOT (<reset_reason>)`** và cộng `+1` vào bộ đếm `Reboot`.
2. **Phát hiện Mất sóng -> Có sóng lại (`OUTAGE` / `SIGNAL_LOSS`):**
   - Sau khi đã kết nối MQTT lần đầu trong phiên boot, hễ đứt kết nối (`socket_closed`, `modem_rx_error`, `qisend_timeout`, `qisend_fail`, `pdp_lost`), ESP32 chốt ngay `lost_mono_ms = millis()`, `rssi_lost_dbm`, và tọa độ GPS lúc mất.
   - Ngay khi khôi phục kết nối MQTT (sau `syncTime()`), ESP32 quy đổi ngược mốc thời gian thực `lost_ts_ms = now_unix_ms - (rec_mono_ms - lost_mono_ms)` và đẩy gói báo cáo `OUTAGE`.
3. **Phát hiện Đổi IP PDP 4G (`IP_CHANGE`):**
   - Luôn đọc lại địa chỉ IP trong phản hồi `AT+QIACT?` cả lúc kết nối mạng lẫn định kỳ mỗi `10s`.
   - Khi `old_ip` khác rỗng và `new_ip != old_ip`, luôn phát sinh **một dòng sự kiện `IP_CHANGE` độc lập** (`cause = "after_outage"` hoặc `"live_change"`), không gộp mất vào dòng `OUTAGE`.

---

## 2. Giao thức MQTT giữa ESP32 và `mqtt_tracker`

| Sub-topic | QoS | Retain | Mô tả |
| :--- | :---: | :---: | :--- |
| `p3000m/c2/<RID>/event/boot` | `1` | `1` | Báo cáo khởi động (`boot_id`, `seq`, `reset_reason`, `boot_ts_ms`, `connected_ts_ms`, `boot_to_net_ms`, `ip`, `rssi_dbm`, `csq`, `gps`) |
| `p3000m/c2/<RID>/event/outage` | `1` | `1` | Báo cáo khôi phục sau mất mạng (`boot_id`, `seq`, `drop_reason`, `lost_ts_ms`, `recovered_ts_ms`, `duration_ms`, `rssi_lost_dbm`, `rssi_rec_dbm`, `gps_lost`, `gps_rec`) |
| `p3000m/c2/<RID>/event/ip` | `1` | `1` | Báo cáo đổi IP PDP 4G (`boot_id`, `seq`, `ts_ms`, `old_ip`, `new_ip`, `cause`, `rssi_dbm`, `gps`) |
| `p3000m/c2/<RID>/event/hb` | `0` | `0` | Nhịp sống nhẹ mỗi `10s` **chỉ gửi khi luồng C2 TX đang nghỉ** (phục vụ test rời không cắm FC, đồng thời thay cho `PINGREQ`) |

- **Độ tin cậy phía ESP32:** Hàng đợi vòng tĩnh 12 sự kiện trên RAM (`TDM2421NetDiag`), chỉ `pop` khi nhận được `PUBACK` khớp `packet_id` từ Broker.
- **Chống trùng phía `mqtt_tracker`:** Khóa `UNIQUE(remote_id, boot_id, seq)` trong SQLite đảm bảo gói `retain=1` hoặc gói gửi lại `QoS 1` không bao giờ bị ghi lặp.

---

## 3. Lưu trữ & Hợp nhất trên `mqtt_tracker`
- **Loại bỏ đoán mò `REBOOT_SUSPECT` theo ngưỡng 5 giây**: Khoảng lặng C2 thuần túy chỉ phân loại `MICRO_GAP` (`<1s`) hoặc `OUTAGE` (`>=1s`), và được nâng cấp chính xác lên `REBOOT` hoặc `SIGNAL_LOSS` khi khớp với báo cáo từ ESP32.
- **Timeline hợp nhất (`/api/events`, `/api/export.csv`):** Trả về dòng thời gian thống nhất gồm cả các sự kiện gián đoạn (`REBOOT`, `SIGNAL_LOSS`, `OUTAGE`, `MICRO_GAP`) và các sự kiện độc lập (`FLIGHT_BOOT`, `IP_CHANGE`), hỗ trợ lọc theo `event_kind` / `severity`, xem trên biểu đồ và xuất CSV.
