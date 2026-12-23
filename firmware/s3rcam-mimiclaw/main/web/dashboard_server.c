#include "dashboard_server.h"
#include "telemetry.h"
#include "sensors/imu_mpu6886.h"
#include "tools/tool_robot.h"
#include "cam_stream_server.h"
#include "rc_server.h"
#include "camera/camera_driver.h"
#include "vision/course_preview.h"
#include "bus/message_bus.h"
#include "mimi_config.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "cJSON.h"

static const char *TAG = "dash_srv";

static httpd_handle_t s_server = NULL;

/* ------------------------------------------------------------------ */
/* 埋め込み HTML                                                        */
/* ------------------------------------------------------------------ */
static const char DASHBOARD_HTML[] =
"<!DOCTYPE html><html lang='ja'><head>"
"<meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>DMC AI-Mobility Challenge #1</title>"
"<style>"
":root{--bg:#0d1117;--card:#161b22;--card2:#1c2330;--bd:#2a3340;--tx:#e6edf3;"
"--mut:#8b949e;--acc:#3fb0ff;--val:#7ee787;--warn:#e3b341;--crit:#f85149;--ok:#3fb950}"
"*{box-sizing:border-box;margin:0;padding:0}"
"html,body{height:100%}"
"body{font-family:-apple-system,'Segoe UI',Roboto,sans-serif;background:var(--bg);"
"color:var(--tx);font-size:15px;padding:10px;max-width:1600px;margin:0 auto}"
/* ヘッダー */
".top{display:flex;align-items:center;gap:14px;margin-bottom:10px;flex-wrap:wrap}"
".top h1{font-size:1.35em;font-weight:700;letter-spacing:.5px;color:#fff;display:flex;align-items:center;gap:8px}"
".top h1 .dot{width:10px;height:10px;border-radius:50%;background:var(--crit);box-shadow:0 0 8px var(--crit)}"
".top h1 .dot.on{background:var(--ok);box-shadow:0 0 8px var(--ok)}"
".spacer{flex:1}"
".meta{font-size:.72em;color:var(--mut);text-align:right;line-height:1.4}"
/* バッテリー大表示 */
".bat{display:flex;align-items:center;gap:10px;background:var(--card);border:1px solid var(--bd);"
"border-radius:12px;padding:8px 16px}"
".bat .ico{font-size:1.6em}"
".bat .v{font-size:1.9em;font-weight:700;font-variant-numeric:tabular-nums;line-height:1}"
".bat .sub{font-size:.7em;color:var(--mut);margin-top:2px}"
".bat.ok .v{color:var(--ok)} .bat.warn .v{color:var(--warn)} .bat.crit .v{color:var(--crit)}"
".bat.na .v{color:var(--mut);font-size:1.3em}"
".bat.crit{border-color:var(--crit);animation:pulse 1s infinite}"
"@keyframes pulse{50%{background:#2a1416}}"
/* レイアウト */
".wrap{display:grid;grid-template-columns:1.3fr 1fr;gap:12px;align-items:start}"
"@media(max-width:900px){.wrap{grid-template-columns:1fr}}"
".col{display:flex;flex-direction:column;gap:12px}"
".card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:12px 14px}"
".card>h2{font-size:.82em;text-transform:uppercase;letter-spacing:1px;color:var(--acc);"
"margin-bottom:8px;display:flex;align-items:center;gap:8px}"
".card>h2 .r{margin-left:auto;font-size:1em;color:var(--mut);text-transform:none;letter-spacing:0}"
/* データ行 */
".rows{display:grid;grid-template-columns:1fr 1fr;gap:2px 18px}"
".row{display:flex;justify-content:space-between;font-size:.9em;padding:3px 0;border-bottom:1px solid #1e2530}"
".row>span:first-child{color:var(--mut)}"
".val{color:var(--val);font-variant-numeric:tabular-nums;font-family:ui-monospace,monospace}"
/* カメラ */
".cam-wrap{width:100%;aspect-ratio:4/3;background:#000;border-radius:8px;overflow:hidden;position:relative}"
".cam-wrap img{width:100%;height:100%;object-fit:contain;display:block}"
".cam-off{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:#444;font-size:1.1em}"
".cam-row{display:flex;align-items:center;gap:8px;margin-top:8px;font-size:.9em}"
".cam-row>span:first-child{min-width:4.5em;color:var(--mut)}"
".szb{flex:1;padding:8px 0;background:var(--card2);border:1px solid var(--bd);color:var(--acc);"
"border-radius:7px;cursor:pointer;font-size:.9em}"
".szb.active{background:var(--acc);border-color:var(--acc);color:#04121f;font-weight:700}"
"input[type=range]{flex:1;accent-color:var(--acc);height:22px}"
/* ボタン全般 */
".btn{padding:11px 0;background:var(--card2);border:1px solid var(--bd);color:var(--tx);"
"border-radius:8px;cursor:pointer;font-size:.95em;font-family:inherit}"
".btn:active{filter:brightness(1.3)}"
".btn.big{width:100%;padding:15px 0;font-size:1.1em;font-weight:700}"
".btn.on{background:var(--ok);border-color:var(--ok);color:#04121f}"
".btn.amber{color:var(--warn)} .btn.amber.on{background:var(--warn);color:#1a1400}"
".btn.off-warn{background:var(--crit);border-color:var(--crit);color:#1a0000}"
".brow{display:flex;gap:8px;margin-top:8px}"
".brow .btn{flex:1}"
/* RC パッド */
".rc{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;max-width:230px;margin:0 auto}"
".rc button{aspect-ratio:1;background:var(--card2);border:1px solid var(--bd);color:var(--acc);"
"font-size:1.5em;border-radius:9px;cursor:pointer;touch-action:manipulation}"
".rc button:active,.rc button.pressed{background:var(--acc);color:#04121f}"
".rc .blank{visibility:hidden}"
".hint{font-size:.72em;color:#6b7684;margin-top:6px}"
".stat{font-size:.9em;color:var(--val);margin-top:8px;text-align:center;font-family:ui-monospace,monospace}"
"</style>"
"</head><body>"
/* ===== ヘッダー（タイトル＋大きな電池表示＋メタ情報） ===== */
"<div class='top'>"
"<h1><span class='dot' id='ws-dot'></span>DMC AI-Mobility Challenge #1</h1>"
"<b id='rname' style='font-family:ui-monospace,monospace;color:var(--acc)'></b>"
"<div class='bat na' id='bat-box'><span class='ico'>&#128267;</span>"
"<div><div class='v' id='bat'>-- V</div><div class='sub' id='bat-sub'>battery</div></div></div>"
"<div class='spacer'></div>"
"<a href='/rc' style='color:var(--acc);font-size:.85em;margin-right:12px'>&#128241; スマホRC</a>"
"<div class='meta'>RSSI <span id='rssi'>--</span> &nbsp; Heap <span id='heap'>--</span>"
"<br>build " __DATE__ " " __TIME__ "</div>"
"</div>"

"<div class='wrap'>"

/* ===== 左カラム: カメラ ===== */
"<div class='col'>"
"<div class='card'>"
"<h2>Camera <span class='r' id='cam-fps'>---</span></h2>"
"<div class='cam-wrap'><img id='cam-img' src='' crossorigin='anonymous' onerror='camErr()'>"
"<div class='cam-off' id='cam-off'>&#128247; Camera OFF</div></div>"
"<div class='cam-row'>"
"<button class='btn on' id='cam-btn' onclick='toggleCam()' style='flex:1'>Camera ON</button>"
"</div>"
"<div class='cam-row'><span>解像度</span>"
"<button class='szb' data-sz='qvga' onclick=\"setSize('qvga')\" title='320x240 画角100% 実測25fps'>QVGA</button>"
"<button class='szb' data-sz='cif' onclick=\"setSize('cif')\" title='400x296 画角94%(広め) 実測19fps'>CIF</button>"
"<button class='szb' data-sz='hvga' onclick=\"setSize('hvga')\" title='480x320 中央クロップ(画角75%x67%) 実測20fps'>HVGA</button>"
"<button class='szb' data-sz='vga' onclick=\"setSize('vga')\" title='640x480 画角100% 実測11fps ソフトJPEGエンコード律速'>VGA</button>"
"</div>"
"<div class='cam-row'><span>画質</span>"
"<input type='range' id='q-slider' min='8' max='40' value='25' oninput='setQ(this.value)'>"
"<span id='q-val' style='min-width:5.5em;text-align:right'>25 (中)</span>"
"</div>"
"<div class='hint'>※数値が小さいほど高画質（フレームは大きくFPSは下がる）</div>"
"</div>"
"</div>"

/* ===== 右カラム: 走行制御・RC・センサー ===== */
"<div class='col'>"

/* ライントレース走行 */
"<div class='card'>"
"<h2>ライントレース走行</h2>"
"<button class='btn big' id='lf-btn' onclick='toggleLF()'>ライントレース走行: OFF</button>"
"<div class='stat' id='lineoff'>横ずれ: ---</div>"
"<div class='cam-row'><span>左PWM</span>"
"<input type='range' id='lfl' min='0' max='100' value='60' oninput='setLFB()'>"
"<span id='lfl-v' style='min-width:2.2em;text-align:right'>60</span></div>"
"<div class='cam-row'><span>右PWM</span>"
"<input type='range' id='lfr' min='0' max='100' value='60' oninput='setLFB()'>"
"<span id='lfr-v' style='min-width:2.2em;text-align:right'>60</span></div>"
"<div class='cam-row'><span>操舵ゲイン</span>"
"<input type='range' id='lfkp' min='4' max='40' value='20' oninput='setLFB()'>"
"<span id='lfkp-v' style='min-width:2.2em;text-align:right'>20</span></div>"
"<button class='btn amber' id='pv-btn' onclick='togglePV()' style='width:100%;margin-top:8px'>"
"カメラ先読み速度調整: OFF</button>"
"<div class='hint'>※直進は左右PWM差で調整。急カーブが曲がれない時は操舵ゲインを上げる</div>"
"</div>"

/* RC操作 */
"<div class='card'>"
"<h2>RC操作</h2>"
"<div class='rc'>"
"<div class='blank'></div>"
"<button onpointerdown=\"rc('fwd')\" onpointerup=\"rc('stop')\">&#9650;</button>"
"<div class='blank'></div>"
"<button onpointerdown=\"rc('left')\" onpointerup=\"rc('stop')\">&#9664;</button>"
"<button onclick=\"rc('stop')\">&#9632;</button>"
"<button onpointerdown=\"rc('right')\" onpointerup=\"rc('stop')\">&#9654;</button>"
"<div class='blank'></div>"
"<button onpointerdown=\"rc('back')\" onpointerup=\"rc('stop')\">&#9660;</button>"
"<div class='blank'></div>"
"</div>"
"<div class='brow'>"
"<button class='btn' onclick=\"sendWs({cmd:'claw',action:'open'})\">Claw OPEN</button>"
"<button class='btn' onclick=\"sendWs({cmd:'servo_park'})\">Park</button>"
"<button class='btn' onclick=\"sendWs({cmd:'claw',action:'close'})\">Claw CLOSE</button>"
"</div>"
/* クロー開閉角度の設定 */
"<div class='cam-row'><span>Open角</span>"
"<input type='range' id='cao' min='20' max='160' value='30' oninput='setClaw()'>"
"<span id='cao-v' style='min-width:2.5em;text-align:right'>30°</span></div>"
"<div class='cam-row'><span>Close角</span>"
"<input type='range' id='cac' min='20' max='165' value='155' oninput='setClaw()'>"
"<span id='cac-v' style='min-width:2.5em;text-align:right'>155°</span></div>"
"</div>"

/* 安全ガード（ToF障害物停止） */
"<div class='card'>"
"<h2>安全ガード（ToF障害物停止）</h2>"
"<button class='btn big' id='guard-btn' onclick='toggleGuard()'>ガード: ON</button>"
"<div class='cam-row'><span>停止距離(mm)</span>"
"<input type='range' id='guarddm' min='30' max='500' value='90' oninput='setGuardDist()'>"
"<span id='guarddm-v' style='min-width:3em;text-align:right'>90mm</span></div>"
"<div class='hint'>※無効化すると前進中の障害物衝突を防げなくなります。電源を入れ直すと自動的にON・90mmに戻ります</div>"
"</div>"

/* センサー */
"<div class='card'>"
"<h2>センサー <span class='r' id='tool'>---</span></h2>"
"<div class='rows'>"
"<div class='row'><span>Motor</span><span class='val' id='motor'>--</span></div>"
"<div class='row'><span>Claw</span><span class='val' id='claw'>--</span></div>"
"<div class='row'><span>ToF下</span><span class='val' id='tof' "
"title='下段(VL53L1X/ピンポン玉が見える高さ)  数値=距離 / ***=対象なし(正常) / ---=センサー検出不可'>--</span></div>"
"<div class='row'><span>ToF上</span><span class='val' id='tof2' "
"title='上段(VL53L0X/玉より高い障害物用)  数値=距離 / ***=対象なし(正常) / ---=センサー検出不可'>--</span></div>"
"<div class='row'><span>ax</span><span class='val' id='ax'>--</span></div>"
"<div class='row'><span>ay</span><span class='val' id='ay'>--</span></div>"
"<div class='row'><span>az</span><span class='val' id='az'>--</span></div>"
"<div class='row'><span>gx</span><span class='val' id='gx'>--</span></div>"
"<div class='row'><span>gy</span><span class='val' id='gy'>--</span></div>"
"<div class='row'><span>gz</span><span class='val' id='gz'>--</span></div>"
"</div>"
"<div class='row'><span>Line H1-H4</span><span class='val' id='line'>--</span></div>"
"</div>"

/* ロギング（センサCSV＋録画） */
"<div class='card'>"
"<h2>ロギング <span class='r' id='rec-stat'>OFF</span></h2>"
"<button class='btn big' id='rec-btn' onclick='toggleRec()'>記録: OFF</button>"
"<div class='hint'>ONでセンサCSV＋（カメラON時は）映像webmをブラウザに記録。"
"OFFにすると自動ダウンロード。デフォルトOFF。</div>"
"</div>"

"</div>"  /* end right col */
"</div>"  /* end .wrap */

"<script>"
/* WebSocket */
"var ws=null,wsReady=false;"
"function wsDot(on){var d=document.getElementById('ws-dot');if(d)d.className='dot'+(on?' on':'');}"
"function openWs(){"
"  ws=new WebSocket('ws://'+location.hostname+'/ws');"
"  ws.onopen=function(){wsReady=true;wsDot(1);};"
"  ws.onclose=function(){wsReady=false;wsDot(0);setTimeout(openWs,2000);};"
"}"
"openWs();"
/* ロボットの名前（複数台を同じWiFiで使うときの見分け用） */
"function loadName(){fetch('/rcstat',{cache:'no-store'}).then(function(r){return r.json();}).then(function(s){"
"  document.getElementById('rname').textContent=s.name;document.title=s.name;"
"}).catch(function(){setTimeout(loadName,3000);});}"
"loadName();"
"function sendWs(o){if(wsReady)ws.send(JSON.stringify(o));}"
"function rc(d){if(d==='stop')sendWs({cmd:'stop'});else sendWs({cmd:'drive',speed:70,dir:d});}"
/* ライントレース走行 ON/OFF。状態は /telemetry の linefollow で同期（自動OFFも反映） */
"var lfState=false;"
"function toggleLF(){sendWs({cmd:'linefollow',on:!lfState});}"
"function updLF(v){lfState=!!v;var b=document.getElementById('lf-btn');if(b){"
"  b.textContent='ライントレース走行: '+(lfState?'ON':'OFF');"
"  b.className='btn big'+(lfState?' on':'');}}"
/* カメラ先読み速度調整 */
"var pvState=false;"
"function togglePV(){sendWs({cmd:'preview',on:!pvState});}"
"function updPV(v,s){pvState=!!v;var b=document.getElementById('pv-btn');if(b){"
"  b.textContent='カメラ先読み速度調整: '+(pvState?('ON  速度'+s+'%'):'OFF');"
"  b.className='btn amber'+(pvState?' on':'');}}"
/* 安全ガード（ToF障害物停止）ON/OFF・停止距離。無効化は誤操作防止のため確認ダイアログを出す */
"var guardState=true,guardDist=90;"
"function toggleGuard(){"
"  if(guardState&&!confirm('安全ガードを無効化します。前進中に障害物へ衝突する恐れがあります。よろしいですか？'))return;"
"  sendWs({cmd:'guard',enabled:!guardState,d_min:guardDist});}"
"function setGuardDist(){var v=+document.getElementById('guarddm').value;"
"  document.getElementById('guarddm-v').textContent=v+'mm';"
"  clearTimeout(guardTimer);guardTimer=setTimeout(function(){"
"    sendWs({cmd:'guard',enabled:guardState,d_min:v});},200);}"
"var guardTimer;"
"function updGuard(en,dm){guardState=!!en;guardDist=dm;"
"  var b=document.getElementById('guard-btn');if(b){"
"    b.textContent='ガード: '+(guardState?'ON':'OFF (無効)');"
"    b.className='btn big'+(guardState?' on':' off-warn');}"
"  var s=document.getElementById('guarddm');if(s&&document.activeElement!==s)s.value=dm;"
"  var sv=document.getElementById('guarddm-v');if(sv)sv.textContent=dm+'mm';}"
/* バッテリー電圧表示（セル数を自動判定し1セル電圧で色分け） */
"function updBat(mv){var box=document.getElementById('bat-box');"
"  if(mv==null||mv<0){set('bat','-- V');set('bat-sub','監視なし');box.className='bat na';return;}"
"  var v=mv/1000,cells=Math.max(1,Math.round(v/3.7)),pc=v/cells;"
"  var cls=pc>=3.7?'ok':pc>=3.5?'warn':'crit';"
"  set('bat',v.toFixed(2)+'V');set('bat-sub',cells+'S  '+pc.toFixed(2)+'V/セル');"
"  box.className='bat '+cls;}"
/* ベースPWM左右独立スライダー */
"var lfbTimer=null;"
"function setLFB(){"
"  var l=+document.getElementById('lfl').value,r=+document.getElementById('lfr').value,k=+document.getElementById('lfkp').value;"
"  set('lfl-v',l);set('lfr-v',r);set('lfkp-v',k);"
"  clearTimeout(lfbTimer);lfbTimer=setTimeout(function(){sendWs({cmd:'lfbase',l:l,r:r,kp:k});},120);"
"}"
/* 起動時に firmware の値をスライダーへ1回だけ反映 */
"var lfbInit=false;"
"function initLFB(l,r,k){if(lfbInit)return;lfbInit=true;"
"  var el=document.getElementById('lfl'),er=document.getElementById('lfr'),ek=document.getElementById('lfkp');"
"  if(el){el.value=l;set('lfl-v',l);}if(er){er.value=r;set('lfr-v',r);}"
"  if(ek&&k!=null){ek.value=k;set('lfkp-v',k);}}"
/* クロー開閉角度 */
"var clawTimer=null;"
"function setClaw(){var o=+document.getElementById('cao').value,c=+document.getElementById('cac').value;"
"  set('cao-v',o+'°');set('cac-v',c+'°');"
"  clearTimeout(clawTimer);clawTimer=setTimeout(function(){sendWs({cmd:'clawcfg',open:o,close:c});},150);}"
"var clawInit=false;"
"function initClaw(o,c){if(clawInit)return;clawInit=true;"
"  var eo=document.getElementById('cao'),ec=document.getElementById('cac');"
"  if(eo&&o!=null){eo.value=o;set('cao-v',o+'°');}if(ec&&c!=null){ec.value=c;set('cac-v',c+'°');}}"
/* ===== ロギング（センサCSV＋映像webm、全てブラウザ側） ===== */
"var recOn=false,recRows=[],mediaRec=null,recChunks=[],recCanvas=null,recDrawT=null;"
"function ts2(){return new Date().toISOString().replace(/[:.]/g,'-').slice(0,19);}"
"function dlBlob(b,name){var a=document.createElement('a');a.href=URL.createObjectURL(b);a.download=name;"
"  document.body.appendChild(a);a.click();document.body.removeChild(a);"
"  setTimeout(function(){URL.revokeObjectURL(a.href);},2000);}"
"function startVideo(){try{var img=document.getElementById('cam-img');"
"  recCanvas=document.createElement('canvas');var cx=recCanvas.getContext('2d');"
"  recCanvas.width=img.naturalWidth||640;recCanvas.height=img.naturalHeight||480;"
"  recDrawT=setInterval(function(){try{if(img.naturalWidth){recCanvas.width=img.naturalWidth;"
"    recCanvas.height=img.naturalHeight;cx.drawImage(img,0,0);}}catch(e){}},66);"
"  var st=recCanvas.captureStream(15);recChunks=[];"
"  try{mediaRec=new MediaRecorder(st,{mimeType:'video/webm'});}catch(e){mediaRec=new MediaRecorder(st);}"
"  mediaRec.ondataavailable=function(e){if(e.data&&e.data.size>0)recChunks.push(e.data);};"
"  mediaRec.onstop=function(){if(recChunks.length)dlBlob(new Blob(recChunks,{type:'video/webm'}),'video_'+ts2()+'.webm');};"
"  mediaRec.start(1000);}catch(e){console.log('video rec unavailable',e);mediaRec=null;}}"
"function stopVideo(){if(recDrawT){clearInterval(recDrawT);recDrawT=null;}"
"  if(mediaRec&&mediaRec.state!=='inactive'){try{mediaRec.stop();}catch(e){}}mediaRec=null;}"
"function toggleRec(){if(recOn){"
"    recOn=false;"
"    if(recRows.length>1)dlBlob(new Blob([recRows.join('\\n')],{type:'text/csv'}),'sensorlog_'+ts2()+'.csv');"
"    stopVideo();"
"  }else{"
"    recOn=true;recRows=['t_ms,motor_l,motor_r,claw,tof_mm,tof2_mm,chain_tof_mm,vbat_mv,H1,H2,H3,H4,lineoff,cam_fps,rssi,ax,ay,az,gx,gy,gz,linefollow,pvs'];"
"    if(camOn)startVideo();"
"  }"
"  var b=document.getElementById('rec-btn'),s=document.getElementById('rec-stat');"
"  b.textContent='記録: '+(recOn?'ON（記録中…）':'OFF');b.className='btn big'+(recOn?' on':'');"
"  if(s)s.textContent=recOn?'REC':'OFF';}"
"var recT0=0;"
"function recLog(d){if(!recOn)return;if(!recT0)recT0=Date.now();"
"  var L=d.line||[-1,-1,-1,-1];var off='';"
"  if(L[0]>=0){var H=[L[3],L[2],L[1],L[0]],pos=[-3,-1,1,3],sw=0,sp=0;"
"    for(var i=0;i<4;i++){var w=Math.max(0,100-H[i]);sw+=w;sp+=w*pos[i];}off=sw>30?(-sp/sw).toFixed(2):'';}"
"  var r=[Date.now()-recT0,d.motor_l,d.motor_r,d.claw_angle,d.tof_mm,d.tof2_mm,d.chain_tof_mm,d.vbat_mv,"
"    L[3],L[2],L[1],L[0],off,(d.cam_fps!=null?d.cam_fps.toFixed(1):''),d.rssi,"
"    (d.ax!=null?d.ax.toFixed(3):''),(d.ay!=null?d.ay.toFixed(3):''),(d.az!=null?d.az.toFixed(3):''),"
"    (d.gx!=null?d.gx.toFixed(1):''),(d.gy!=null?d.gy.toFixed(1):''),(d.gz!=null?d.gz.toFixed(1):''),"
"    d.linefollow,d.pvs];recRows.push(r.join(','));}"

/* テレメトリ 300ms ポーリング
 * JSON キーは telemetry_to_json() の出力に合わせる:
 *   motor_l, motor_r, claw_angle, tof_mm, rssi, heap_free, last_tool
 *   + IMU拡張: ax, ay, az, gx, gy, gz */
"function set(id,v){var e=document.getElementById(id);if(e)e.textContent=v;}"
"async function poll(){"
"  try{"
"    var r=await fetch('/telemetry');if(!r.ok)return;var d=await r.json();"
"    set('rssi',d.rssi+'dBm');"
"    set('heap',Math.round(d.heap_free/1024)+'KB');"
"    if(d.vbat_mv!=null)updBat(d.vbat_mv);"
"    set('motor','L:'+d.motor_l+' R:'+d.motor_r);"
"    set('claw',d.claw_angle+'°');"
/* ToF表示: 数値=実測距離 / '***'=センサーは動作中だが対象なし / '---'=センサー検出不可 */
"    set('tof',d.tof_mm>=0?d.tof_mm+'mm':(d.tof_mm==-2?'***':'---'));"
"    set('tof2',d.tof2_mm>=0?d.tof2_mm+'mm':(d.tof2_mm==-2?'***':'---'));"
/* ライン4ch: d.line=[ch0,ch1,ch2,ch3]=[H4,H3,H2,H1] → H1-H4(左→右)に並べ替え。
 * 黒線=低値(10-15)/白=高値(100-110)。darkness=max(0,100-val)を重みに加重重心でライン位置を求め、
 * 符号反転して「ロボットの横ずれ」にする。
 * 位置: H1=-3(左) H2=-1 H3=+1 H4=+3(右)。
 * ロボットが右にずれる=ラインは左センサ側→重心は負→反転して正=「右にずれ」。 */
"    if(d.line){var L=d.line;"
"      if(L[0]<0){set('line','---');set('lineoff','横ずれ: ---');}"
"      else{var H=[L[3],L[2],L[1],L[0]];"
"        set('line','H1:'+H[0]+' H2:'+H[1]+' H3:'+H[2]+' H4:'+H[3]);"
"        var pos=[-3,-1,1,3],sw=0,swp=0;"
"        for(var i=0;i<4;i++){var w=Math.max(0,100-H[i]);sw+=w;swp+=w*pos[i];}"
"        if(sw>30){var o=-swp/sw;set('lineoff','横ずれ: '+o.toFixed(2)+(o>0.3?' (右にずれ)':o<-0.3?' (左にずれ)':' (中央)'));}"
"        else set('lineoff','横ずれ: ライン無し');}"
"    }"
"    set('tool',d.last_tool||'---');"
"    if(d.ax!=null){set('ax',d.ax.toFixed(3)+'g');set('ay',d.ay.toFixed(3)+'g');set('az',d.az.toFixed(3)+'g');}"
"    if(d.gx!=null){set('gx',d.gx.toFixed(1)+'dps');set('gy',d.gy.toFixed(1)+'dps');set('gz',d.gz.toFixed(1)+'dps');}"
"    if(camOn){set('cam-fps',(d.cam_fps!=null?d.cam_fps.toFixed(1):'0.0')+'fps');"
/* 監視: ストリーム停止(fps=0が約3秒継続)を検知したら自動再接続 */
"      if(d.cam_fps>0.2){camZero=0;}else if(++camZero>=10){camZero=0;camStart();}}"
"    if(d.linefollow!=null)updLF(d.linefollow);"
"    if(d.lfbl!=null)initLFB(d.lfbl,d.lfbr,d.lfkp);"
"    if(d.pv!=null)updPV(d.pv,d.pvs);"
"    if(d.claw_open!=null)initClaw(d.claw_open,d.claw_close);"
"    if(d.guard_dmin!=null)updGuard(d.guard_en,d.guard_dmin);"
"    recLog(d);"
"  }catch(e){}"
"}"
"setInterval(poll,300);"

/* カメラ ON/OFF — ネイティブ MJPEG <img> ストリーム
 * ブラウザがデコード・描画をネイティブ実行するため JS オーバーヘッドゼロ。
 * FPS はサーバ側(cam_stream_get_fps)が計測し /telemetry の cam_fps で表示。 */
"var camOn=false,camZero=0,camRetryT=null;"
"function camStart(){var img=document.getElementById('cam-img');"
"  img.src='http://'+location.hostname+':81/stream?t='+Date.now();"
"  document.getElementById('cam-off').style.display='none';}"
/* ストリームの<img>接続が切れた時（走行中の電波変動・カメラ再init等）に自動再接続 */
"function camErr(){if(!camOn)return;clearTimeout(camRetryT);"
"  camRetryT=setTimeout(function(){if(camOn)camStart();},800);}"
"function toggleCam(){"
"  camOn=!camOn;camZero=0;"
"  var img=document.getElementById('cam-img');"
"  var btn=document.getElementById('cam-btn');"
"  var off=document.getElementById('cam-off');"
"  if(camOn){"
"    camStart();"
"    btn.textContent='Camera OFF';btn.className='btn';"
"    if(recOn&&!mediaRec)setTimeout(startVideo,1000);"  /* 記録中にカメラONしたら録画も開始 */
"  }else{"
"    clearTimeout(camRetryT);img.src='';off.style.display='';"
"    btn.textContent='Camera ON';btn.className='btn on';"
"    set('cam-fps','---');"
"    if(mediaRec)stopVideo();"  /* 記録中にカメラOFFしたらその区間の録画を保存 */
"  }"
"}"
/* カメラ画質コントロール（WebSocket経由でランタイム変更） */
"function setSize(sz){"
"  sendWs({cmd:'cam',size:sz});"
"  var bs=document.querySelectorAll('.szb');"
"  for(var i=0;i<bs.length;i++)bs[i].classList.toggle('active',bs[i].dataset.sz===sz);"
"}"
"function qLabel(v){v=+v;return v+(v<=14?' (高画質)':v<=26?' (中)':' (軽量)');}"
"var qTimer=null;"
"function setQ(v){"
"  set('q-val',qLabel(v));"
"  clearTimeout(qTimer);"
"  qTimer=setTimeout(function(){sendWs({cmd:'cam',quality:+v});},150);"
"}"
/* 起動時デフォルト(VGA)をハイライト */
"window.addEventListener('load',function(){setTimeout(function(){"
"  var b=document.querySelector(\".szb[data-sz='vga']\");if(b)b.classList.add('active');"
"},100);});"
"</script>"
"</body></html>";

/* ------------------------------------------------------------------ */
/* HTTP ハンドラ                                                         */
/* ------------------------------------------------------------------ */

static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, DASHBOARD_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t telemetry_error(httpd_req_t *req, char *buf, const char *status)
{
    free(buf);
    httpd_resp_set_status(req, status);
    return httpd_resp_send(req, NULL, 0);
}

/* GET /telemetry — telemetry_to_json() の JSON に IMU を追加して返す */
static esp_err_t telemetry_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    /* 長いメッセージが入ると数KBになるため、httpdタスクのスタックではなくPSRAMに置く */
    const size_t cap = TELEM_JSON_MAX + 512;   /* 512 = 下で追加するフィールドの分 */
    char *buf = heap_caps_malloc_prefer(cap, 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_8BIT);
    if (!buf) return telemetry_error(req, NULL, "500 Internal Server Error");

    /* ベースJSON: telemetry_to_json() は "{ ... }" を返す。作れなければ 0 */
    int base_len = telemetry_to_json(buf, cap);
    if (base_len <= 1) return telemetry_error(req, buf, "503 Service Unavailable");

    /* IMU 読み取り */
    float ax=0,ay=0,az=0,gx=0,gy=0,gz=0;
    bool imu_ok = false;
    if (imu_mpu6886_is_ready()) {
        imu_data_t imu;
        if (imu_mpu6886_read(&imu) == ESP_OK) {
            ax=imu.ax; ay=imu.ay; az=imu.az;
            gx=imu.gx; gy=imu.gy; gz=imu.gz;
            imu_ok = true;
        }
    }

    float cam_fps = cam_stream_get_fps();

    int lf = tool_robot_get_linefollow() ? 1 : 0;
    int lfbl, lfbr; tool_robot_get_linefollow_base(&lfbl, &lfbr);
    int lfkp = tool_robot_get_linefollow_gain();
    int pv  = course_preview_get_enabled() ? 1 : 0;
    int pvs = course_preview_get_scale();
    int cao, cac; tool_robot_get_claw_angles(&cao, &cac);
    bool guard_en; uint16_t guard_dmin;
    tool_robot_get_guard_cache(&guard_en, &guard_dmin);

    /* ベースJSONの末尾 "}" の位置から、残りのフィールドを上書きで続ける */
    char  *tail     = buf + base_len - 1;
    size_t tail_cap = cap - (base_len - 1);
    int len;
    if (imu_ok) {
        len = snprintf(tail, tail_cap,
            ",\"ax\":%.4f,\"ay\":%.4f,\"az\":%.4f"
            ",\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"cam_fps\":%.1f"
            ",\"linefollow\":%d,\"lfbl\":%d,\"lfbr\":%d,\"lfkp\":%d"
            ",\"pv\":%d,\"pvs\":%d,\"claw_open\":%d,\"claw_close\":%d"
            ",\"guard_en\":%d,\"guard_dmin\":%d}",
            ax, ay, az, gx, gy, gz, cam_fps, lf, lfbl, lfbr, lfkp, pv, pvs, cao, cac,
            guard_en ? 1 : 0, guard_dmin);
    } else {
        len = snprintf(tail, tail_cap,
            ",\"cam_fps\":%.1f,\"linefollow\":%d,\"lfbl\":%d,\"lfbr\":%d,\"lfkp\":%d"
            ",\"pv\":%d,\"pvs\":%d,\"claw_open\":%d,\"claw_close\":%d"
            ",\"guard_en\":%d,\"guard_dmin\":%d}",
            cam_fps, lf, lfbl, lfbr, lfkp, pv, pvs, cao, cac,
            guard_en ? 1 : 0, guard_dmin);
    }
    if (len < 0 || (size_t)len >= tail_cap) return telemetry_error(req, buf, "500 Internal Server Error");

    esp_err_t err = httpd_resp_send(req, buf, base_len - 1 + len);
    free(buf);
    return err;
}

/* WebSocket — RC コマンド受信 */
static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) return ESP_OK; /* handshake */

    httpd_ws_frame_t pkt = { .type = HTTPD_WS_TYPE_TEXT };
    uint8_t buf[128] = {0};
    pkt.payload = buf;
    esp_err_t ret = httpd_ws_recv_frame(req, &pkt, sizeof(buf)-1);
    if (ret != ESP_OK || pkt.len == 0) return ret;
    buf[pkt.len] = '\0';

    cJSON *root = cJSON_Parse((char *)buf);
    if (!root) return ESP_OK;

    cJSON *cmd_j = cJSON_GetObjectItem(root, "cmd");
    if (cmd_j && cJSON_IsString(cmd_j)) {
        const char *cmd = cmd_j->valuestring;

        if (strcmp(cmd, "drive") == 0) {
            cJSON *spd_j = cJSON_GetObjectItem(root, "speed");
            cJSON *dir_j = cJSON_GetObjectItem(root, "dir");
            int spd = (spd_j && cJSON_IsNumber(spd_j)) ? (int)spd_j->valuedouble : 60;
            const char *dir = (dir_j && cJSON_IsString(dir_j)) ? dir_j->valuestring : "fwd";
            int8_t L=0, R=0;
            if      (strcmp(dir,"fwd")  == 0) { L= spd; R= spd; }
            else if (strcmp(dir,"back") == 0) { L=-spd; R=-spd; }
            else if (strcmp(dir,"left") == 0) { L=-spd; R= spd; }
            else if (strcmp(dir,"right")== 0) { L= spd; R=-spd; }
            tool_robot_motor_raw(L, R);

        } else if (strcmp(cmd, "stop") == 0) {
            tool_robot_motor_raw(0, 0);

        } else if (strcmp(cmd, "claw") == 0) {
            cJSON *act = cJSON_GetObjectItem(root, "action");
            if (act && cJSON_IsString(act)) {
                char out[64];
                if (strcmp(act->valuestring, "open") == 0) {
                    tool_claw_open_execute("{}", out, sizeof(out));
                } else if (strcmp(act->valuestring, "close") == 0) {
                    tool_claw_close_execute("{}", out, sizeof(out));
                }
            }

        } else if (strcmp(cmd, "servo_park") == 0) {
            tool_robot_motor_raw(0, 0);
            tool_robot_servo_emergency_park();

        } else if (strcmp(cmd, "cam") == 0) {
            /* カメラのランタイム調整: {"cmd":"cam","quality":N} / {"cmd":"cam","size":"vga"} */
            cJSON *q = cJSON_GetObjectItem(root, "quality");
            if (q && cJSON_IsNumber(q)) camera_driver_set_quality((int)q->valuedouble);
            cJSON *sz = cJSON_GetObjectItem(root, "size");
            if (sz && cJSON_IsString(sz)) camera_driver_set_framesize_name(sz->valuestring);

        } else if (strcmp(cmd, "linefollow") == 0) {
            /* ライントレース走行 ON/OFF: {"cmd":"linefollow","on":true/false} */
            cJSON *on = cJSON_GetObjectItem(root, "on");
            tool_robot_set_linefollow(on && cJSON_IsTrue(on));

        } else if (strcmp(cmd, "preview") == 0) {
            /* カメラ先読み速度調整 ON/OFF: {"cmd":"preview","on":true/false} */
            cJSON *on = cJSON_GetObjectItem(root, "on");
            course_preview_set_enabled(on && cJSON_IsTrue(on));

        } else if (strcmp(cmd, "clawcfg") == 0) {
            /* クローOpen/Close角度設定: {"cmd":"clawcfg","open":N,"close":N} */
            int co, cc; tool_robot_get_claw_angles(&co, &cc);
            cJSON *jo = cJSON_GetObjectItem(root, "open");
            cJSON *jc = cJSON_GetObjectItem(root, "close");
            if (jo && cJSON_IsNumber(jo)) co = (int)jo->valuedouble;
            if (jc && cJSON_IsNumber(jc)) cc = (int)jc->valuedouble;
            tool_robot_set_claw_angles(co, cc);

        } else if (strcmp(cmd, "lfbase") == 0) {
            /* ベースPWM左右独立＋操舵ゲイン調整: {"cmd":"lfbase","l":N,"r":N,"kp":N} */
            int cl, cr; tool_robot_get_linefollow_base(&cl, &cr);
            cJSON *jl = cJSON_GetObjectItem(root, "l");
            cJSON *jr = cJSON_GetObjectItem(root, "r");
            if (jl && cJSON_IsNumber(jl)) cl = (int)jl->valuedouble;
            if (jr && cJSON_IsNumber(jr)) cr = (int)jr->valuedouble;
            tool_robot_set_linefollow_base(cl, cr);
            cJSON *jk = cJSON_GetObjectItem(root, "kp");
            if (jk && cJSON_IsNumber(jk)) tool_robot_set_linefollow_gain((int)jk->valuedouble);

        } else if (strcmp(cmd, "speak") == 0) {
            /* B-2計測用: 定型WAV発話をUSB非接続時でもWiFi経由で呼べるようにする。
             * {"cmd":"speak","phrase":0} — 0=こんにちは 1=ガード停止発話 */
            cJSON *ph = cJSON_GetObjectItem(root, "phrase");
            uint8_t phrase_id = (ph && cJSON_IsNumber(ph)) ? (uint8_t)ph->valuedouble : 0;
            bridge_speak(phrase_id);

        } else if (strcmp(cmd, "guard") == 0) {
            /* ToF安全ガードの有効/無効・停止距離をダッシュボードから変更する。
             * {"cmd":"guard","enabled":true/false,"d_min":150}
             * d_min省略時は現在値を維持できないため、省略時は150mm(安全側デフォルト)を使う。
             * 無効化は自己責任の操作のため、呼び出し側UIで確認を取ること。 */
            cJSON *en = cJSON_GetObjectItem(root, "enabled");
            cJSON *dm = cJSON_GetObjectItem(root, "d_min");
            bool enabled = en ? cJSON_IsTrue(en) : true;
            uint16_t d_min = (dm && cJSON_IsNumber(dm)) ? (uint16_t)dm->valuedouble : 150;
            bridge_set_guard(enabled, d_min);
        }
    }

    cJSON_Delete(root);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* B-5: テキスト指令注入エンドポイント（半自動ハーネス用）                        */
/* POST /command {"token":"...","text":"前に1秒進んで"} をmessage_busの      */
/* inboundに注入し、通常のTelegram/エージェントループと同じ経路でツール実行     */
/* させる。LAN上の第三者が任意コマンドを注入できないよう、build-time secret    */
/* (MIMI_SECRET_HARNESS_TOKEN) との完全一致を要求する。トークン未設定(空文字)  */
/* の場合はエンドポイント自体を無効化する。                                   */
/* 応答本文は待たず、呼び出し側は /telemetry 等をポーリングして完走/失敗を     */
/* 判定する想定（agent_loop.cの返信はharnessチャンネル宛のため未知チャンネル   */
/* としてmimi.c側で読み捨てられる）。                                        */
/* ------------------------------------------------------------------ */
static esp_err_t command_handler(httpd_req_t *req)
{
    if (MIMI_SECRET_HARNESS_TOKEN[0] == '\0') {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"harness endpoint disabled (no token configured)\"}");
        return ESP_OK;
    }

    /* 自然文の長い指示（日本語UTF-8はマルチバイト）を受け付けられるよう余裕を持たせる。
     * 旧512byte固定では長文ミッション指示が切り詰められ、不正JSONとして
     * cJSON_Parse失敗→誤って"invalid token"を返す不具合があったため拡張(2026-07実機確認)。 */
    char buf[2048];
    int total = 0;
    while (total < (int)sizeof(buf) - 1 && total < req->content_len) {
        int received = httpd_req_recv(req, buf + total, sizeof(buf) - 1 - total);
        if (received <= 0) {
            if (received == HTTPD_SOCK_ERR_TIMEOUT) continue;
            return ESP_FAIL;
        }
        total += received;
    }
    buf[total] = '\0';

    cJSON *root = cJSON_Parse(buf);
    cJSON *token_j = root ? cJSON_GetObjectItem(root, "token") : NULL;
    cJSON *text_j  = root ? cJSON_GetObjectItem(root, "text")  : NULL;

    if (!root || !cJSON_IsString(token_j) ||
        strcmp(token_j->valuestring, MIMI_SECRET_HARNESS_TOKEN) != 0) {
        if (root) cJSON_Delete(root);
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"invalid token\"}");
        return ESP_OK;
    }
    if (!cJSON_IsString(text_j) || text_j->valuestring[0] == '\0') {
        cJSON_Delete(root);
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"missing 'text'\"}");
        return ESP_OK;
    }

    mimi_msg_t msg = {0};
    snprintf(msg.channel, sizeof(msg.channel), "harness");
    snprintf(msg.chat_id, sizeof(msg.chat_id), "harness");
    msg.content = strdup(text_j->valuestring);
    cJSON_Delete(root);

    esp_err_t err = ESP_FAIL;
    if (msg.content) {
        err = message_bus_push_inbound(&msg);
        if (err != ESP_OK) free(msg.content);
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, err == ESP_OK ? "{\"ok\":true}" : "{\"ok\":false}");
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* サーバ起動                                                            */
/* ------------------------------------------------------------------ */
esp_err_t dashboard_server_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port      = 80;
    config.max_open_sockets = 7;
    config.stack_size       = 8192;
    config.max_uri_handlers = 12;   /* 既定8。RC用の4本を追加したため */

    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: 0x%x", err);
        return err;
    }

    httpd_uri_t root = { .uri="/",          .method=HTTP_GET, .handler=root_handler };
    httpd_uri_t tel  = { .uri="/telemetry", .method=HTTP_GET, .handler=telemetry_handler };
    httpd_uri_t ws   = { .uri="/ws",        .method=HTTP_GET, .handler=ws_handler,
                         .is_websocket=true };
    httpd_uri_t cmd  = { .uri="/command",   .method=HTTP_POST, .handler=command_handler };
    httpd_register_uri_handler(s_server, &root);
    httpd_register_uri_handler(s_server, &tel);
    httpd_register_uri_handler(s_server, &ws);
    httpd_register_uri_handler(s_server, &cmd);

    /* スマホRCアプリ(/rc)。HTTP版はキー操作・タッチ操作が使える（傾きはHTTPS版のみ） */
    rc_register_handlers(s_server);

    ESP_LOGI(TAG, "Dashboard server started on port 80");
    return ESP_OK;
}

void dashboard_server_stop(void)
{
    if (s_server) { httpd_stop(s_server); s_server = NULL; }
}
