#pragma once

/*
  Giao diện HTML/CSS/JS một trang (Single-Page Dashboard) cho TDM2421:
    - Render trực tiếp từ cấu hình hiện tại và cấp phát trước bộ đệm (h.reserve(28000)) để tránh phân mảnh heap.
    - Trình duyệt tự động gọi `/api/status` mỗi 1 giây để cập nhật đồng hồ Uptime, trạng thái SIM/LTE/GNSS,
      MQTT, OpenDroneID, cổng UART1 Flight Controller và thống kê cầu nối C2.
 */

#include "core/board_config.h"

#if defined(TDM_ENABLE_EG800K)

#include <Arduino.h>
#include <esp_timer.h>
#include "core/parameters.h"
#include "core/tdm_config.h"

// Mã hóa các ký tự đặc biệt HTML để hiển thị an toàn giá trị cấu hình trong thuộc tính input value='...'.
static inline String htmlEscape(String s)
{
    s.replace("&", "&amp;");
    s.replace("\"", "&quot;");
    s.replace("<", "&lt;");
    s.replace(">", "&gt;");
    return s;
}

static inline String renderTdmDashboardHtml()
{
    TDM2421Config cfg {};
    tdm_config.get(cfg);

    String h;
    h.reserve(29500);
    h += F("<!doctype html><html><head><meta charset='utf-8'>");
    h += F("<meta name='viewport' content='width=device-width,initial-scale=1'>");
    h += F("<title>" TDM_BOARD_NAME " Control</title><style>");
    h += F("body{font-family:Arial,sans-serif;margin:0;background:#f3f5f7;color:#18212b}"
           ".top{background:#172b4d;color:white;padding:16px 20px;display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:12px}.top h1{margin:0;font-size:24px}"
           ".uptime-box{background:#0f1d36;border:1px solid #3b5998;border-radius:8px;padding:8px 14px;text-align:right;min-width:136px}"
           ".uptime-lbl{font-size:11px;text-transform:uppercase;letter-spacing:.4px;color:#93c5fd}"
           ".uptime-val{font-family:monospace;font-size:22px;font-weight:bold;line-height:1.2;color:#ffffff}"
           ".uptime-sub{font-size:11px;color:#cbd5e1;margin-top:2px}"
           ".wrap{max-width:980px;margin:auto;padding:16px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:14px}"
           ".card{background:white;border-radius:10px;padding:16px;box-shadow:0 1px 5px #0002;margin-bottom:14px}"
           ".row{display:flex;justify-content:space-between;gap:12px;border-bottom:1px solid #eee;padding:7px 0}.row:last-child{border:0}"
           ".v{font-family:monospace;text-align:right;word-break:break-all}.ok{color:#16803a;font-weight:bold}.bad{color:#b42318;font-weight:bold}"
           "label{display:block;font-weight:bold;margin-top:10px}input,select{width:100%;box-sizing:border-box;padding:9px;border:1px solid #bbb;border-radius:6px}"
           "button{margin-top:16px;padding:10px 18px;border:0;border-radius:7px;background:#1769aa;color:white;font-weight:bold;cursor:pointer}"
           "button:disabled{opacity:0.6;cursor:wait}"
           ".btn-sec{background:#0f766e}.btn-row{display:flex;gap:10px;flex-wrap:wrap;align-items:center}"
           "pre.gpsbox{background:#0f172a;color:#e2e8f0;padding:10px;border-radius:6px;font-size:12px;overflow:auto;max-height:220px;white-space:pre-wrap;margin-top:10px}"
           ".note{font-size:13px;color:#59636e}.nav a{color:#dbeafe;margin-right:15px}.two{display:grid;grid-template-columns:1fr 1fr;gap:12px}"
           "@media(max-width:650px){.two{grid-template-columns:1fr}}"
           "</style></head><body>");

    const uint64_t boot_sec = (uint64_t)(esp_timer_get_time() / 1000000ULL);
    char init_uptime[24] {};
    snprintf(init_uptime, sizeof(init_uptime), "%02llu:%02llu",
             (unsigned long long)(boot_sec / 60ULL),
             (unsigned long long)(boot_sec % 60ULL));
    h += F("<div class='top'><div><h1>" TDM_BOARD_NAME " Local Dashboard</h1><div class='nav'><a href='/'>Status & Config</a><a href='/index.html'>ArduRemoteID Legacy</a><a href='/api/status'>JSON API</a></div></div>");
    h += F("<div class='uptime-box'><div class='uptime-lbl'>Uptime (từ lúc boot)</div><div class='uptime-val' id='uptime_clk'>");
    h += init_uptime;
    h += F("</div><div class='uptime-sub'>phút : giây</div></div></div>");
    h += F("<div class='wrap'><div class='grid'>");

    h += F("<div class='card'><h3>Wi-Fi AP</h3>"
           "<div class='row'><span>SSID</span><span class='v' id='ap_ssid'></span></div>"
           "<div class='row'><span>IP</span><span class='v' id='ap_ip'></span></div>"
           "<div class='row'><span>Clients</span><span class='v' id='ap_clients'></span></div>"
           "<div class='row'><span>Channel</span><span class='v' id='ap_channel'></span></div></div>");

    h += F("<div class='card'><h3>EG800K / LTE</h3>"
           "<div class='row'><span>SIM</span><span class='v' id='sim'></span></div>"
           "<div class='row'><span>LTE registration</span><span class='v' id='lte_reg'></span></div>"
           "<div class='row'><span>PDP</span><span class='v' id='pdp'></span></div>"
           "<div class='row'><span>LTE IP</span><span class='v' id='lte_ip'></span></div>"
           "<div class='row'><span>RSSI</span><span class='v' id='rssi'></span></div>"
           "<div class='row'><span>GNSS engine</span><span class='v' id='gnss_engine'></span></div>"
           "<div class='row'><span>Location valid</span><span class='v' id='gnss'></span></div>"
           "<div class='row'><span>Fix status</span><span class='v' id='gnss_fix'></span></div>"
           "<div class='row'><span>Satellites reported</span><span class='v' id='gnss_sat'></span></div>"
           "<div class='row'><span>Satellites used (GSA)</span><span class='v' id='gnss_used'></span></div>"
           "<div class='row'><span>HDOP</span><span class='v' id='gnss_hdop'></span></div>"
           "<div class='row'><span>VDOP</span><span class='v' id='gnss_vdop'></span></div>"
           "<div class='row'><span>PDOP</span><span class='v' id='gnss_pdop'></span></div>"
           "<div class='row'><span>GNSS UTC</span><span class='v' id='gnss_utc'></span></div>"
           "<div class='row'><span>GNSS date</span><span class='v' id='gnss_date'></span></div>"
           "<div class='row'><span>Fix age</span><span class='v' id='gnss_age'></span></div>"
           "<div class='row'><span>GNSS latitude</span><span class='v' id='gnss_lat'></span></div>"
           "<div class='row'><span>GNSS longitude</span><span class='v' id='gnss_lon'></span></div>"
           "<div class='row'><span>GNSS altitude</span><span class='v' id='gnss_alt'></span></div>"
           "<div class='row'><span>GNSS speed</span><span class='v' id='gnss_speed'></span></div>"
           "<div class='row'><span>GNSS course</span><span class='v' id='gnss_course'></span></div></div>");

    h += F("<div class='card'><h3>MQTT</h3>"
           "<div class='row'><span>Connected</span><span class='v' id='mqtt'></span></div>"
           "<div class='row'><span>Broker</span><span class='v' id='broker'></span></div>"
           "<div class='row'><span>Topic</span><span class='v' id='topic'></span></div>"
           "<div class='row'><span>Publish rate</span><span class='v' id='mqtt_rate'></span></div>"
           "<div class='row'><span>Published</span><span class='v' id='msgcnt'></span></div>"
           "<div class='row'><span>Last publish age</span><span class='v' id='pubage'></span></div>"
           "<div class='row'><span>Boot ID / Reset</span><span class='v' id='diag_boot'></span></div>"
           "<div class='row'><span>4G Outages / IP changes</span><span class='v' id='diag_cnt'></span></div>"
           "<div class='row'><span>Event queue (QoS 1)</span><span class='v' id='diag_q'></span></div>"
           "<div class='row'><span>Last error</span><span class='v' id='err'></span></div></div>");

    h += F("<div class='card'><h3>UAV / MAVLink / Remote ID</h3>"
           "<div class='row'><span>Data source</span><span class='v' id='source'></span></div>"
           "<div class='row'><span>MAVLink</span><span class='v' id='mav'></span></div>"
           "<div class='row'><span>Object ID</span><span class='v' id='object_id'></span></div>"
           "<div class='row'><span>Basic ID / UAS ID</span><span class='v' id='basic_id'></span></div>"
           "<div class='row'><span>Basic ID type</span><span class='v' id='basic_type'></span></div>"
           "<div class='row'><span>Basic ID source</span><span class='v' id='basic_source'></span></div>"
           "<div class='row'><span>UAV Serial</span><span class='v' id='uav_serial'></span></div>"
           "<div class='row'><span>Device ID</span><span class='v' id='device_id'></span></div>"
           "<div class='row'><span>Latitude</span><span class='v' id='lat'></span></div>"
           "<div class='row'><span>Longitude</span><span class='v' id='lon'></span></div>"
           "<div class='row'><span>Altitude Geo</span><span class='v' id='alt'></span></div>"
           "<div class='row'><span>Speed</span><span class='v' id='speed'></span></div>"
           "<div class='row'><span>Heading</span><span class='v' id='hdg'></span></div></div></div>");

    h += F("<div class='card'><h3>Kết nối Flight Controller (UART1 - GPIO 6/7)</h3>"
           "<div class='two'><div>"
           "<div class='row'><span>Trạng thái kết nối FC</span><span class='v' id='fc_conn'></span></div>"
           "<div class='row'><span>MAVLink Heartbeat</span><span class='v' id='fc_hb'></span></div>"
           "<div class='row'><span>FC System / Comp ID</span><span class='v' id='fc_ids'></span></div>"
           "<div class='row'><span>Tuổi gói Heartbeat</span><span class='v' id='fc_hb_age'></span></div>"
           "</div><div>"
           "<div class='row'><span>Baudrate đang chạy</span><span class='v' id='fc_baud_cur'></span></div>"
           "<div class='row'><span>Nguồn tọa độ</span><span class='v' id='fc_loc_src'></span></div>"
           "<div class='row'><span>Gói MAVLink đã nhận</span><span class='v' id='fc_rx_frames'></span></div>"
           "<div class='row'><span>Dung lượng UART1 RX</span><span class='v' id='fc_rx_bytes'></span></div>"
           "</div></div>"
           "<div class='two' style='margin-top:12px;align-items:end'><div>"
           "<label>Baudrate UART1 giao tiếp FC (bps)</label>"
           "<select id='fc_baud_sel'>");
    static const uint32_t baud_opts[] = {9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};
    for (uint32_t b : baud_opts) {
        h += String("<option value='") + String(b) + "'" + (g.baudrate == b ? " selected" : "") + ">" + String(b) + " bps</option>";
    }
    h += F("</select></div>"
           "<div class='btn-row'>"
           "<button type='button' onclick='applyFcBaudrate()'>Áp dụng Baudrate</button>"
           "</div></div>"
           "<p class='note' id='fc_msg'>Lưu vào NVS (BAUDRATE) và áp dụng ngay cho UART1 (GPIO 6 RX / GPIO 7 TX) không cần reboot.</p></div>");

    h += F("<div class='card'><h3>Đường truyền C2 (MAVLink-over-MQTT)</h3>"
           "<div class='two'><div>"
           "<div class='row'><span>Trạng thái C2</span><span class='v' id='c2_en'></span></div>"
           "<div class='row'><span>Subscribe RX Topic</span><span class='v' id='c2_sub'></span></div>"
           "<div class='row'><span>Topic TX (FC -> GCS)</span><span class='v' id='c2_tx_t'></span></div>"
           "<div class='row'><span>Topic RX (GCS -> FC)</span><span class='v' id='c2_rx_t'></span></div>"
           "</div><div>"
           "<div class='row'><span>Downlink (FC -> MQTT)</span><span class='v' id='c2_tx_stat'></span></div>"
           "<div class='row'><span>Uplink (MQTT -> FC)</span><span class='v' id='c2_rx_stat'></span></div>"
           "<div class='row'><span>Drop / Lỗi khung</span><span class='v' id='c2_err_stat'></span></div>"
           "</div></div></div>");

    const uint32_t cur_mqtt_hz = (cfg.publish_interval_ms > 0U)
        ? ((1000U + (cfg.publish_interval_ms / 2U)) / cfg.publish_interval_ms)
        : 10U;
    h += F("<div class='card'><h3>Cấu hình tạm thời (Chạy ngay - Tự reset khi khởi động lại)</h3>"
           "<div class='two'>"
           "<div class='row'><span>Remote ID đang phát</span><span class='v' id='temp_cur_id'></span></div>"
           "<div class='row'><span>Tần số MQTT đang chạy</span><span class='v' id='temp_cur_rate'></span></div>"
           "</div>"
           "<div class='two' style='margin-top:8px'><div>"
           "<label>Remote ID mới (Basic ID, tối đa 20 ký tự)</label>"
           "<input id='temp_basic_id' maxlength='20' value='");
    h += htmlEscape(g.uas_id);
    h += F("'></div><div>"
           "<label>Tần số publish MQTT mới (1 - 30 Hz)</label>"
           "<input id='temp_mqtt_hz' type='number' min='1' max='30' step='1' value='");
    h += String(cur_mqtt_hz);
    h += F("'></div></div>"
           "<button type='button' onclick='applyTempConfig()'>Áp dụng ngay (Không reboot)</button>"
           "<p class='note' id='temp_cfg_msg'>Chỉ lưu tạm trên RAM: áp dụng ngay lập tức cho Wi-Fi/BLE/MQTT mà không mất kết nối; lần khởi động sau tự quay về mặc định.</p></div>");

    h += F("<div class='card'><h2>Configuration</h2><form method='POST' action='/save'>");
    h += F("<h3>Wi-Fi AP</h3><div class='two'><div><label>SSID</label><input name='ap_ssid' maxlength='20' value='");
    h += htmlEscape(g.wifi_ssid);
    h += F("'></div><div><label>Wi-Fi channel</label><input name='ap_channel' type='number' min='1' max='13' value='");
    h += String(g.wifi_channel);
    h += F("'></div></div><label>New AP password</label><input name='ap_pass' type='password' minlength='8' maxlength='20' placeholder='Leave blank to keep current password'>");

    h += F("<h3>LTE / MQTT</h3><div class='two'><div><label>APN</label><input name='apn' maxlength='32' value='");
    h += htmlEscape(cfg.apn);
    h += F("'></div><div><label>Publish interval (ms)</label><input name='pub_ms' type='number' min='100' max='60000' value='");
    h += String(cfg.publish_interval_ms);
    h += F("'></div></div><div class='two'><div><label>MQTT host</label><input name='host' maxlength='64' value='");
    h += htmlEscape(cfg.mqtt_host);
    h += F("'></div><div><label>MQTT port</label><input name='port' type='number' min='1' max='65535' value='");
    h += String(cfg.mqtt_port);
    h += F("'></div></div><div class='two'><div><label>Username</label><input name='user' maxlength='32' value='");
    h += htmlEscape(cfg.mqtt_user);
    h += F("'></div><div><label>New MQTT password</label><input name='pass' type='password' maxlength='64' placeholder='Leave blank to keep current password'></div></div>");
    h += F("<label>Client ID</label><input name='client' maxlength='64' value='");
    h += htmlEscape(cfg.mqtt_client);
    h += F("'><label>Topic</label><input name='topic' maxlength='96' value='");
    h += htmlEscape(cfg.mqtt_topic);
    h += F("'><div class='two'><div><label>Device ID</label><input name='device' maxlength='32' value='");
    h += htmlEscape(cfg.device_id);
    h += F("'></div><div><label>Reconnect interval (ms)</label><input name='recon_ms' type='number' min='1000' max='300000' value='");
    h += String(cfg.reconnect_interval_ms);
    h += F("'></div></div><div class='two'><div><label>Version</label><input name='version' maxlength='16' value='");
    h += htmlEscape(cfg.version);
    h += F("'></div><div><label>Bandwidth text</label><input name='bandwidth' maxlength='16' value='");
    h += htmlEscape(cfg.bandwidth);
    h += F("'></div></div><h3>C2 Link (MAVLink-over-MQTT)</h3><div><label>C2 Bridge</label><select name='c2_enable'>");
    h += String("<option value='1'") + (cfg.c2_enable ? " selected" : "") + ">Bật (Enabled)</option>";
    h += String("<option value='0'") + (!cfg.c2_enable ? " selected" : "") + ">Tắt (Disabled)</option>";
    h += F("</select></div><div class='two'><div><label>C2 TX Topic (FC -> GCS)</label><input name='c2_tx_topic' maxlength='96' value='");
    h += htmlEscape(cfg.c2_tx_topic);
    h += F("'></div><div><label>C2 RX Topic (GCS -> FC)</label><input name='c2_rx_topic' maxlength='96' value='");
    h += htmlEscape(cfg.c2_rx_topic);
    h += F("'></div></div><button type='submit'>SAVE & REBOOT</button>"
           "<p class='note'>Passwords are stored in ESP32 NVS and are never returned by the JSON API. Saving restarts the board so Wi-Fi and LTE/MQTT settings are applied cleanly.</p></form></div>");

    h += F("<div class='card'><h3>Notes</h3><p class='note'>The ESP32-C3 AP is also the Wi-Fi interface used by the OpenDroneID beacon/vendor IE. The EG800K continues to provide LTE/MQTT over UART0; this page does not route Internet traffic to connected Wi-Fi clients.</p></div></div>");

    h += F("<script>function yn(v){return v?'<span class=ok>YES</span>':'<span class=bad>NO</span>';}"
           "function set(id,v){document.getElementById(id).innerHTML=(v===undefined||v===null||v==='')?'-':v;}"
           "function fmtUptime(ms){let s=Math.floor((ms||0)/1000);let m=Math.floor(s/60),r=s%60;return String(m).padStart(2,'0')+':'+String(r).padStart(2,'0');}"
           "async function poll(){try{let r=await fetch('/api/status',{cache:'no-store'});let j=await r.json();let t=j.tdm||{},q=j.rid||{},a=j.ap||{};"
           "if(j.uptimeMs!==undefined){document.getElementById('uptime_clk').textContent=fmtUptime(j.uptimeMs);}"
           "set('ap_ssid',a.ssid);set('ap_ip',a.ip);set('ap_clients',a.clients);set('ap_channel',a.channel);"
           "set('sim',yn(t.simReady));set('lte_reg',yn(t.lteRegistered));set('pdp',yn(t.pdpActive));set('lte_ip',t.lteIp);set('rssi',t.rssiDbm? t.rssiDbm+' dBm':'-');set('gnss_engine',yn(t.gnssEngineRunning));set('gnss',yn(t.gnssValid));set('gnss_fix',t.gnssFixText);set('gnss_sat',t.gnssSatellites);set('gnss_used',t.gnssDopValid?t.gnssSatellitesUsed:'N/A');set('gnss_hdop',t.gnssHdop);set('gnss_vdop',t.gnssDopValid?t.gnssVdop:'N/A');set('gnss_pdop',t.gnssDopValid?t.gnssPdop:'N/A');set('gnss_utc',t.gnssUtc);set('gnss_date',t.gnssDate);set('gnss_age',t.gnssAgeMs+' ms');set('gnss_lat',t.gnssLat);set('gnss_lon',t.gnssLon);set('gnss_alt',t.gnssAlt+' m');set('gnss_speed',t.gnssSpeed+' m/s');set('gnss_course',t.gnssCourseValid?t.gnssCourse+' deg':'N/A');"
           "let rateTxt=t.publishIntervalMs?(Math.round(1000/t.publishIntervalMs)+' Hz ('+t.publishIntervalMs+' ms)'):'-';"
           "set('mqtt',yn(t.mqttConnected));set('broker',t.broker);set('topic',t.topic);set('mqtt_rate',rateTxt);set('msgcnt',t.msgCnt);set('pubage',t.lastPublishAgeMs? t.lastPublishAgeMs+' ms':'-');set('diag_boot',t.bootId?('#'+t.bootId+' ('+(t.resetReason||'UNKNOWN')+')'):'-');set('diag_cnt',(t.outageCount||0)+' outages / '+(t.ipChangeCount||0)+' IP');set('diag_q',t.diagPending!==undefined?(t.diagPending+' pending'):'-');set('err',t.lastError);"
           "set('source',q['STATUS:DATA_SOURCE']);set('mav',q['MAVLINK:Connected']);let bid=q['BASICID:UASID']||'';set('basic_id',bid||'N/A');set('basic_type',q['BASICID:IDType']||'N/A');set('basic_source',bid?'OpenDroneID Basic ID':'Device ID fallback');set('device_id',t.deviceId);set('uav_serial',t.uavSerial||bid||t.deviceId);set('object_id',bid||t.deviceId);set('lat',q['LOCATION:Latitude']);set('lon',q['LOCATION:Longitude']);set('alt',q['LOCATION:AltitudeGeo']+' m');set('speed',q['LOCATION:SpeedHorizontal']+' m/s');set('hdg',q['LOCATION:Direction']+' deg');"
           "set('temp_cur_id',bid||'N/A');set('temp_cur_rate',rateTxt);"
           "let fc=j.fc||{};"
           "set('fc_conn',fc.connected?'<span class=ok>ĐÃ KẾT NỐI</span>':'<span class=bad>CHƯA KẾT NỐI</span>');"
           "set('fc_hb',fc.heartbeatConnected?'<span class=ok>CÓ</span>':'<span class=bad>KHÔNG</span>');"
           "set('fc_ids',fc.sysid?(fc.sysid+':'+fc.compid):'-');"
           "set('fc_hb_age',fc.heartbeatAgeMs?fc.heartbeatAgeMs+' ms':'-');"
           "set('fc_baud_cur',fc.baudrate?(fc.baudrate+' bps'):'-');"
           "set('fc_loc_src',fc.locationSource||'-');"
           "set('fc_rx_frames',fc.rxFrames!==undefined?fc.rxFrames:'-');"
           "set('fc_rx_bytes',fc.rxBytes!==undefined?(fc.rxBytes+' B'):'-');"
           "let c2=j.c2||{};"
           "set('c2_en',c2.enabled?'<span class=ok>BẬT</span>':'<span class=bad>TẮT</span>');"
           "set('c2_sub',c2.subscribed?'<span class=ok>ĐÃ SUBSCRIBE</span>':'<span class=bad>CHƯA</span>');"
           "set('c2_tx_t',t.c2TxTopic);set('c2_rx_t',t.c2RxTopic);"
           "set('c2_tx_stat',c2.txFrames!==undefined?(c2.txFrames+' f / '+c2.txBytes+' B'):'-');"
           "set('c2_rx_stat',c2.rxFrames!==undefined?(c2.rxFrames+' f / '+c2.rxBytes+' B'):'-');"
           "set('c2_err_stat',c2.txDropped!==undefined?('TXdrop='+c2.txDropped+' RXdrop='+c2.rxDropped+' Invalid='+c2.rxInvalid):'-');"
           "}catch(e){set('err','dashboard poll failed');}}"
           "async function applyFcBaudrate(){let baud=document.getElementById('fc_baud_sel').value;set('fc_msg','Đang đổi baudrate UART1 sang '+baud+' bps...');"
           "try{let r=await fetch('/api/fc/baudrate?baud='+encodeURIComponent(baud),{method:'POST'});let j=await r.json();"
           "set('fc_msg',j.ok?('Đã áp dụng ngay baudrate '+j.baud+' bps và lưu NVS.'):('Lỗi: '+(j.error||'Baudrate không hợp lệ')));poll();}catch(e){set('fc_msg','Không gửi được yêu cầu đổi baudrate.');}}"
           "async function applyTempConfig(){"
           "let bid=document.getElementById('temp_basic_id').value.trim();"
           "let hz=document.getElementById('temp_mqtt_hz').value.trim();"
           "set('temp_cfg_msg','Đang áp dụng cấu hình tạm thời...');"
           "try{let body=new URLSearchParams({basic_id:bid,mqtt_hz:hz});"
           "let r=await fetch('/api/temp_config',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body.toString()});"
           "let j=await r.json();"
           "set('temp_cfg_msg',j.ok?('Đã áp dụng ngay (không reboot): ID='+j.basicId+', MQTT='+j.mqttHz+' Hz ('+j.publishIntervalMs+' ms). Tự reset về mặc định khi khởi động lại.'):('Lỗi: '+(j.error||'Thông số không hợp lệ')));"
           "poll();}catch(e){set('temp_cfg_msg','Không gửi được yêu cầu áp dụng tạm thời.');}}"
           "poll();setInterval(poll,1000);</script></body></html>");
    return h;
}

#endif // TDM_ENABLE_EG800K
