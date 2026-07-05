#include "dashboard_server.h"
#include "telemetry.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "cJSON.h"
#include "tools/tool_robot.h"
#include "sensors/imu_mpu6886.h"
#include <string.h>

static const char *TAG = "dash_srv";
static httpd_handle_t s_server = NULL;

/* ---- /telemetry エンドポイント ------------------------------------------ *
 * ブラウザが 300ms ごと fetch() でポーリングし JSON を受け取る。            *
 * 以前の httpd_ws_send_frame_async ブロードキャスト方式を廃止。             *
 * IMU 読み取りもここで行う（タイマーコールバック不要）。                     *
 * ------------------------------------------------------------------------- */
static esp_err_t telemetry_handler(httpd_req_t *req)
{
    if (imu_mpu6886_is_ready()) {
        imu_data_t imu;
        if (imu_mpu6886_read(&imu) == ESP_OK) {
            telemetry_set_imu(imu.ax, imu.ay, imu.az,
                              imu.gx, imu.gy, imu.gz);
        }
    }

    static char buf[512];
    int len = telemetry_to_json(buf, sizeof(buf));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, len > 0 ? len : 0);
}

/* ---- WebSocket ハンドラ（コマンド受信専用） ------------------------------ */
static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "WS connected fd=%d", httpd_req_to_sockfd(req));
        return ESP_OK;
    }

    httpd_ws_frame_t pkt = {.type = HTTPD_WS_TYPE_TEXT};
    esp_err_t ret = httpd_ws_recv_frame(req, &pkt, 0);
    if (ret != ESP_OK) return ret;
    if (pkt.len == 0) return ESP_OK;

    uint8_t *buf = calloc(1, pkt.len + 1);
    if (!buf) return ESP_ERR_NO_MEM;
    pkt.payload = buf;
    ret = httpd_ws_recv_frame(req, &pkt, pkt.len);
    if (ret != ESP_OK) { free(buf); return ret; }

    char out[128] = {0};
    cJSON *root = cJSON_Parse((char *)buf);
    free(buf);

    if (root) {
        cJSON *cmd_j = cJSON_GetObjectItem(root, "cmd");
        if (cJSON_IsString(cmd_j)) {
            const char *cmd = cmd_j->valuestring;
            if (strcmp(cmd, "drive") == 0) {
                cJSON *spd = cJSON_GetObjectItem(root, "speed");
                cJSON *str = cJSON_GetObjectItem(root, "steer");
                int speed = cJSON_IsNumber(spd) ? (int)spd->valuedouble : 0;
                int steer = cJSON_IsNumber(str) ? (int)str->valuedouble : 0;
                char inp[64];
                snprintf(inp, sizeof(inp), "{\"speed\":%d,\"steer\":%d}", speed, steer);
                tool_motor_drive_execute(inp, out, sizeof(out));
            } else if (strcmp(cmd, "stop") == 0) {
                tool_motor_stop_execute(NULL, out, sizeof(out));
            } else if (strcmp(cmd, "claw_open") == 0) {
                tool_claw_open_execute(NULL, out, sizeof(out));
            } else if (strcmp(cmd, "claw_close") == 0) {
                tool_claw_close_execute(NULL, out, sizeof(out));
            } else if (strcmp(cmd, "servo_park") == 0) {
                tool_robot_servo_emergency_park();
                snprintf(out, sizeof(out), "servo parked at 90 deg");
            }
            ESP_LOGI(TAG, "RC cmd=%s → %s", cmd, out);
        }
        cJSON_Delete(root);
    }
    return ESP_OK;
}

/* ---- HTML ダッシュボード ------------------------------------------------- */
static const char DASHBOARD_HTML[] =
"<!DOCTYPE html><html lang='ja'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>MimiClaw Dashboard</title>"
"<style>"
"*{box-sizing:border-box;margin:0;padding:0}"
"body{font-family:monospace;background:#0d1117;color:#c9d1d9;padding:12px;font-size:13px}"
"h1{color:#58a6ff;font-size:18px;margin-bottom:12px}"
".grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}"
".panel{background:#161b22;border:1px solid #30363d;border-radius:8px;padding:12px}"
".panel h3{color:#f78166;font-size:11px;text-transform:uppercase;letter-spacing:.08em;margin-bottom:8px}"
".row{display:flex;justify-content:space-between;padding:4px 0;border-bottom:1px solid #21262d}"
".row:last-child{border-bottom:none}"
".lbl{color:#8b949e}.val{color:#3fb950;font-weight:bold}"
".cam-outer{overflow:hidden;display:flex;justify-content:center;align-items:center;"
"background:#000;border-radius:4px;min-height:120px;max-height:240px}"
"#cam-img{max-width:100%;max-height:240px;width:auto;display:block}"
".cam-bar{display:flex;align-items:center;gap:8px;margin-top:8px}"
"button{padding:6px 14px;border:none;border-radius:5px;cursor:pointer;font-size:12px;font-family:monospace}"
"#cam-btn{background:#238636;color:#fff}#cam-btn.off{background:#484f58}"
".rc-pad{display:grid;grid-template-columns:repeat(3,64px);gap:6px;justify-content:center;margin-bottom:10px}"
".rc-btn{width:64px;height:64px;font-size:24px;background:#21262d;color:#c9d1d9;"
"border:1px solid #30363d;border-radius:10px;cursor:pointer;padding:0;"
"user-select:none;-webkit-user-select:none;touch-action:manipulation}"
".rc-btn:active,.rc-btn.pressed{background:#1f6feb;color:#fff;border-color:#388bfd}"
".rc-stop{font-size:16px}"
".claw-row{display:flex;gap:10px;justify-content:center}"
".claw-btn{width:100px;height:48px;font-size:13px;background:#21262d;"
"border:1px solid #30363d;border-radius:8px;color:#c9d1d9}"
".claw-btn:active{background:#388bfd;color:#fff}"
"#ws-dot{width:9px;height:9px;border-radius:50%;background:#484f58;display:inline-block}"
"#ws-dot.ok{background:#3fb950}#ws-dot.err{background:#f78166}"
".msg-box{background:#0d1117;border-radius:4px;padding:6px;min-height:28px;"
"font-size:11px;color:#8b949e;word-break:break-all;margin-top:4px}"
".msg-lbl{font-size:10px;color:#484f58;margin-top:6px}"
"</style></head><body>"
"<h1>🤖 MimiClaw Dashboard "
"<span id='ws-dot'></span> "
"<span id='ws-txt' style='font-size:11px;color:#8b949e'>Connecting...</span></h1>"
"<div style='font-size:10px;color:#484f58;margin-top:-8px;margin-bottom:10px'>"
"Build: " __DATE__ " " __TIME__
"</div>"
"<div class='grid'>"

// ---- カメラ ----
"<div class='panel' style='grid-row:span 2'>"
"<h3>📷 Camera <span style='color:#8b949e;font-size:10px'>（port 81）</span></h3>"
"<div class='cam-outer'><img id='cam-img' src='' alt=''></div>"
"<div class='cam-bar'>"
"<button id='cam-btn' onclick='toggleCam()'>▶ Camera ON</button>"
"<span id='cam-st' style='font-size:11px;color:#8b949e'>Stopped</span>"
"</div></div>"

// ---- アクチュエータ ----
"<div class='panel'><h3>⚙️ Actuators</h3>"
"<div class='row'><span class='lbl'>Motor L</span><span class='val' id='ml'>---</span></div>"
"<div class='row'><span class='lbl'>Motor R</span><span class='val' id='mr'>---</span></div>"
"<div class='row'><span class='lbl'>Claw</span><span class='val' id='claw'>---</span></div>"
"</div>"

// ---- センサ ----
"<div class='panel'><h3>📡 Sensors</h3>"
"<div class='row'><span class='lbl'>WiFi RSSI</span><span class='val' id='rssi'>--- dBm</span></div>"
"<div class='row'><span class='lbl'>Heap Free</span><span class='val' id='heap'>--- KB</span></div>"
"<div class='row'><span class='lbl'>Last Tool</span><span class='val' id='tool'>---</span></div>"
"</div>"

// ---- IMU ----
"<div class='panel' style='grid-column:span 2'><h3>🧭 IMU (MPU6886)</h3>"
"<div id='imu-na' style='color:#484f58;font-size:11px'>Sensor not found</div>"
"<div id='imu-data' style='display:none;grid-template-columns:1fr 1fr;gap:0 16px'>"
"<div><div style='font-size:10px;color:#484f58;margin-bottom:4px'>Accelerometer [g]</div>"
"<div class='row'><span class='lbl'>X</span><span class='val' id='iax'>---</span></div>"
"<div class='row'><span class='lbl'>Y</span><span class='val' id='iay'>---</span></div>"
"<div class='row'><span class='lbl'>Z</span><span class='val' id='iaz'>---</span></div></div>"
"<div><div style='font-size:10px;color:#484f58;margin-bottom:4px'>Gyroscope [deg/s]</div>"
"<div class='row'><span class='lbl'>X</span><span class='val' id='igx'>---</span></div>"
"<div class='row'><span class='lbl'>Y</span><span class='val' id='igy'>---</span></div>"
"<div class='row'><span class='lbl'>Z</span><span class='val' id='igz'>---</span></div>"
"</div></div></div>"

// ---- リモートコントロール ----
"<div class='panel' style='grid-column:span 2'><h3>🎮 Remote Control</h3>"
"<div class='rc-pad'>"
"<div></div>"
"<button class='rc-btn' onmousedown='drive(60,0)' onmouseup='snd_stop()'"
" ontouchstart='drive(60,0)' ontouchend='snd_stop()'>▲</button>"
"<div></div>"
"<button class='rc-btn' onmousedown='drive(0,-60)' onmouseup='snd_stop()'"
" ontouchstart='drive(0,-60)' ontouchend='snd_stop()'>◄</button>"
"<button class='rc-btn rc-stop' onclick='snd_stop()'>⬛</button>"
"<button class='rc-btn' onmousedown='drive(0,60)' onmouseup='snd_stop()'"
" ontouchstart='drive(0,60)' ontouchend='snd_stop()'>►</button>"
"<div></div>"
"<button class='rc-btn' onmousedown='drive(-60,0)' onmouseup='snd_stop()'"
" ontouchstart='drive(-60,0)' ontouchend='snd_stop()'>▼</button>"
"<div></div>"
"</div>"
"<div class='claw-row'>"
"<button class='claw-btn' onclick=\"sendCmd({cmd:'claw_open'})\">🫳 Claw Open</button>"
"<button class='claw-btn' onclick=\"sendCmd({cmd:'claw_close'})\">✊ Claw Close</button>"
"<button class='claw-btn' style='background:#b91c1c;color:#fff'"
" onclick=\"sendCmd({cmd:'servo_park'})\">⚠️ Servo Park</button>"
"</div>"
"<div style='font-size:10px;color:#484f58;margin-top:6px;text-align:center'>"
"Space: 緊急停止 / ⚠️ Servo Park: サーボを90°ニュートラルに移動</div>"
"</div>"

// ---- メッセージ ----
"<div class='panel' style='grid-column:span 2'><h3>💬 Telegram</h3>"
"<div style='display:grid;grid-template-columns:1fr 1fr;gap:12px'>"
"<div><div class='msg-lbl'>← Received</div><div class='msg-box' id='min'>---</div></div>"
"<div><div class='msg-lbl'>→ Sent</div><div class='msg-box' id='mout'>---</div></div>"
"</div></div>"
"</div>" // grid

/* ---- JavaScript ----
 * テレメトリ: HTTP GET /telemetry を 300ms ごとにポーリング（確実に動作）
 * コマンド送信: WebSocket（drive/stop/claw/servo_park）
 * WS はコマンド送信専用 — onmessage は使わない
 */
"<script>"
"const IP=location.hostname;"
"let camOn=false,ws=null;"
"function $(id){return document.getElementById(id)}"
"function setText(id,v){const e=$(id);if(e&&v!==undefined)e.textContent=v}"

// カメラ
"function toggleCam(){"
"camOn=!camOn;"
"const img=$('cam-img'),btn=$('cam-btn'),st=$('cam-st');"
"if(camOn){img.src='http://'+IP+':81/stream?t='+Date.now();"
"btn.textContent='⏹ Camera OFF';btn.className='off';st.textContent='Streaming…';}"
"else{img.src='';btn.textContent='▶ Camera ON';btn.className='';st.textContent='Stopped';}}"

// テレメトリ UI 更新
"function updateUI(d){"
"setText('ml',   d.motor_l!==undefined?d.motor_l:'---');"
"setText('mr',   d.motor_r!==undefined?d.motor_r:'---');"
"setText('claw', d.claw_angle===0?'Detached':d.claw_angle+'°');"
"setText('rssi', d.rssi+' dBm');"
"setText('heap', d.heap_free?Math.round(d.heap_free/1024)+' KB':'---');"
"setText('tool', d.last_tool||'---');"
"if(d.msg_in) setText('min',d.msg_in);"
"if(d.msg_out)setText('mout',d.msg_out);"
"if(d.imu_ok){"
"$('imu-na').style.display='none';"
"$('imu-data').style.display='grid';"
"setText('iax',typeof d.imu_ax==='number'?d.imu_ax.toFixed(2):'---');"
"setText('iay',typeof d.imu_ay==='number'?d.imu_ay.toFixed(2):'---');"
"setText('iaz',typeof d.imu_az==='number'?d.imu_az.toFixed(2):'---');"
"setText('igx',typeof d.imu_gx==='number'?d.imu_gx.toFixed(1):'---');"
"setText('igy',typeof d.imu_gy==='number'?d.imu_gy.toFixed(1):'---');"
"setText('igz',typeof d.imu_gz==='number'?d.imu_gz.toFixed(1):'---');"
"}}"

// /telemetry HTTP ポーリング (300ms)
"async function pollTelemetry(){"
"try{const r=await fetch('/telemetry');"
"if(r.ok)updateUI(await r.json());"
"}catch(e){}}"
"setInterval(pollTelemetry,300);"
"pollTelemetry();" // 初回即時

// RC コマンド (WebSocket 送信)
"function sendCmd(o){if(ws&&ws.readyState===1)ws.send(JSON.stringify(o));}"
"function drive(s,t){sendCmd({cmd:'drive',speed:s,steer:t});}"
"function snd_stop(){sendCmd({cmd:'stop'});}"
"document.addEventListener('keydown',e=>{if(e.key===' ')snd_stop();});"

// WS 接続（コマンド送信専用）
"function connect(){"
"ws=new WebSocket('ws://'+IP+'/ws');"
"ws.onopen=()=>{$('ws-dot').className='ok';$('ws-txt').textContent='Connected';};"
"ws.onclose=()=>{$('ws-dot').className='err';"
"$('ws-txt').textContent='Reconnecting…';setTimeout(connect,2000);};"
"}"
"connect();"
"</script></body></html>";

/* ---- HTML ハンドラ ------------------------------------------------------- */
static esp_err_t html_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, DASHBOARD_HTML, HTTPD_RESP_USE_STRLEN);
}

/* ---- サーバ起動・停止 ----------------------------------------------------- */
esp_err_t dashboard_server_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port      = 80;
    cfg.ctrl_port        = 32780;
    cfg.max_open_sockets = 6;   // HTML(1) + /telemetry polling(1) + WS(1) + 余裕
    cfg.lru_purge_enable = true;

    esp_err_t ret = httpd_start(&s_server, &cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Dashboard httpd_start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    httpd_uri_t html_uri  = {.uri="/",          .method=HTTP_GET, .handler=html_handler};
    httpd_uri_t telem_uri = {.uri="/telemetry", .method=HTTP_GET, .handler=telemetry_handler};
    httpd_uri_t ws_uri    = {.uri="/ws",         .method=HTTP_GET, .handler=ws_handler,
                              .is_websocket=true};

    httpd_register_uri_handler(s_server, &html_uri);
    httpd_register_uri_handler(s_server, &telem_uri);
    httpd_register_uri_handler(s_server, &ws_uri);

    ESP_LOGI(TAG, "Dashboard server started on port 80");
    return ESP_OK;
}

void dashboard_server_stop(void)
{
    if (s_server) { httpd_stop(s_server); s_server = NULL; }
}
