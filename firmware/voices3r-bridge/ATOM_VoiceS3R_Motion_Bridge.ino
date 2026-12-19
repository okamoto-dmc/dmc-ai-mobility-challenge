/*
 * ATOM VoiceS3R Motion Bridge (2026-06-21 rev2 / 2026-07-28 ToF: VL53L0X→VL53L1X)
 * ============================================================================
 * Wire 管理方針:
 *   tofAvailable=true の場合: Wire を ToF ピン (G6/G5) に固定し連続測距。
 *   Motion Base への I2C アクセス時のみ一時的に G38/G39 へ切り替え→即戻す。
 *   これにより GET_TOF ごとの Wire 切り替えを廃止し安定性を向上。
 *
 *   tofAvailable=false の場合: Wire を G38/G39 (Motion Base) に固定（従来通り）。
 * ============================================================================
 * ToF センサー: M5Stack ToF測距センサユニット (VL53L1X, 最大4m)
 *   旧 VL53L0X から交換。I2Cアドレス(0x29)・Grove端子・配線は同じだが、
 *   レジスタマップが別物なので Pololu の VL53L1X ライブラリを使う
 *   （VL53L0X 用ライブラリでは init() が通らず tofAvailable=false になる）。
 *   ⚠️ B-1 の安全ガード反応時間は VL53L0X で実測した凍結値。センサー交換で
 *      応答特性が変わるため、D_MIN の妥当性は実機で再検証すること。
 * ============================================================================
 */

#include <M5Unified.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <VL53L0X.h>       // 2台目ToF(上段・旧センサー)。1台目のVL53L1Xとは別ライブラリ
#include <M5Chain.h>       // トライアル: M5Stack Chain ToF (VL53L0C, UARTデイジーチェーン)
#include "tts_phrases.h"   // B-2: 定型WAVフレーズ（AquesTalk頒布ライセンス未取得のため固定WAV方式で代替）

// ===== ピン割り当て =====
#define BRIDGE_RX_PIN   1
#define BRIDGE_TX_PIN   2
#define MOTION_SDA_PIN  38
#define MOTION_SCL_PIN  39

// ===== Atomic Motion Base =====
#define MOTION_BASE_ADDR     0x38
#define REG_SERVO_ANGLE_CH1  0x00
#define REG_MOTOR_SPEED_CH1  0x20
#define REG_MOTOR_SPEED_CH2  0x21

// ===== INA226 電源モニタ (Atomic Motion Base v1.1+ に搭載) =====
// Motion Baseと同じI2Cバス(G38/G39)上。Busレジスタ0x02を読み ×1.25mV でバッテリー電圧。
#define INA226_ADDR          0x40
#define INA226_REG_BUSV      0x02

// ===== プロトコル定数 =====
#define PKT_HEADER1  0xAA
#define PKT_HEADER2  0x55
#define PKT_FOOTER1  0x55
#define PKT_FOOTER2  0xAA
#define INDEX_ID     0x01

#define CMD_SET_MOTORS    0x60
#define CMD_SET_SERVO     0x61
#define CMD_SERVO_DETACH  0x62
#define CMD_STOP_ALL      0x63
#define CMD_HEARTBEAT     0xFD
#define CMD_GET_TOF       0xFE
#define CMD_GET_LINE      0xFC   // ライントレースセンサ(0x49, Motion Base Port C/I2C) を読む
#define CMD_LF_CTRL       0xFA   // ライントレース走行制御: data=[on, baseL, baseR, kp]
#define CMD_LF_STATE      0xF9   // LF状態取得: 応答 data=[F9, on, state, pos_x10]
#define CMD_LF_SPEED      0xF8   // カメラ先読み速度スケール: data=[scale% 40-150]
#define CMD_GET_VBAT      0xF7   // バッテリー電圧取得(INA226): 応答 data=[F7, mv_hi, mv_lo] (0xFFFF=無)
#define CMD_SPEAK         0xF6   // B-2: 定型フレーズ発話: data=[phrase_id] (0=こんにちは, 1=ガード停止発話)
#define CMD_SET_GUARD     0xF5   // ToFガード設定: data=[enabled(0/1), d_min_hi, d_min_lo]
#define CMD_GET_GUARD     0xF4   // ToFガード状態取得: 応答 data=[F4, enabled, d_min_hi, d_min_lo]
#define CMD_GET_CHAIN_TOF 0xF3   // トライアル: Chain ToF距離取得: 応答 data=[F3, mm_hi, mm_lo] (0xFFFF=未検出/失敗)
#define CMD_GET_TOF2      0xF2   // 2台目ToF(上段/VL53L0X)距離取得: 応答 data=[F2, mm_hi, mm_lo]
                                 //   0xFFFF=センサー検出不可 / 0xFFFE=対象なし（CMD_GET_TOFと同じ規約）

#define LINE_I2C_ADDR     0x49   // ラインセンサ I2Cアドレス（Motion Baseと同じ G38/G39 バス）

#define RESP_ACK 0x06
#define RESP_NAK 0x15
#define WATCHDOG_MS 500UL
/* シリアルデバッグ出力。0=無効(本番) / 1=有効。
 * 1にすると起動時のI2Cスキャン結果（どのピンでToF・ラインセンサが見つかったか）や
 * ガード発報・回りすぎ検知がSerialに出るため、センサー接続トラブルの切り分けに有効。
 * ⚠️ 本番配布は0にすること。1のままUSBを挿しっぱなしにすると、ホストが読み出して
 *    いない場合にSerial出力がUSB CDCバッファ待ちとなり loop() を止める恐れがある。 */
/* シリアルデバッグ出力。0=無効(本番) / 1=有効。
 * 1にすると起動時のI2Cスキャン結果（どのピンでToF・ラインセンサが見つかったか）や
 * ガード発報・回りすぎ検知がSerialに出るため、センサー接続トラブルの切り分けに有効。
 * ⚠️ 本番配布は0にすること。1のままUSBを挿しっぱなしにすると、ホストが読み出して
 *    いない場合にSerial出力がUSB CDCバッファ待ちとなり loop() を止める恐れがある。 */
#define DEBUG_UART 0

// ===== B-1: ToF安全ガード =====
// ダッシュボードから有効/無効・距離を変更できるようランタイム変数化。
// 起動時は必ず有効側に初期化し、無効化状態は電源断で引き継がない。
//
// D_MIN の履歴:
//   150mm … B-1実測で確定した旧凍結値（最大コースト距離23mm×安全係数2以上）
//    90mm … 2026-07-28 に運用判断で変更（現在値）。実測コースト23mmに対して約3.9倍の余裕。
// ⚠️ 余裕を150mm時より縮めているうえ、ToFがVL53L0X→VL53L1Xに替わり応答特性も
//    変わっているため、**この値での停止距離をB-1手順で実測して妥当性を再確認すること**。
#define TOF_GUARD_D_MIN_DEFAULT_MM   90
static bool     s_guardEnabled = true;
static uint16_t s_guardDMinMm  = TOF_GUARD_D_MIN_DEFAULT_MM;
/* ガードのポーリング周期。ToFの連続測距は100ms周期だが、ここを100msにすると
 * 位相のズレで新データを取りこぼし続ける（ガード更新が実質200ms間隔に落ちる）。
 * dataReady()の確認は1バイトのレジスタ読み(~0.3ms)と軽いので短周期で確認し、
 * 完了しているときだけ本読み(~3-5ms)を行う。ブロッキングはしない(tofGuardCheck参照)。 */
#define TOF_GUARD_POLL_MS    25

// ===== ToF (VL53L1X) =====
static const uint8_t TOF_CANDIDATES[][2] = {
    {7,8},{8,7},{5,6},{6,5},{3,4},{4,3}
};
static const int TOF_NUM_CANDIDATES = sizeof(TOF_CANDIDATES) / sizeof(TOF_CANDIDATES[0]);

VL53L1X tof;
bool    tofAvailable = false;
uint8_t tof_sda = 0, tof_scl = 0;

/* ToFの最新有効距離[mm]。センサーを実際に読むのは tofGuardCheck() の1箇所だけとし、
 * CMD_GET_TOF ハンドラ等はこのキャッシュを返す（コマンド処理でI2Cを触らせない）。
 * 0xFFFF = 有効な値をまだ取得できていない。
 *
 * ⚠️【2026-07-28 修正】鮮度(lastToFValidMs)を必ず併せて見ること。
 *   VL53L1Xは「視野内に対象が無い」場合 range_status が無効になり値が更新されない。
 *   鮮度を見ずにキャッシュを返すと、手をかざして外した後もその距離を返し続ける
 *   （実機で「手を外しても90mm/120mmのまま固定される」症状として発生した）。 */
uint16_t lastToFmm = 0xFFFF;
static unsigned long lastToFValidMs = 0;    // 最後に有効値を得た時刻
#define TOF_STALE_MS 300                    // これを超えたら「対象なし」として扱う

/* CMD_GET_TOF で返す特殊値。実距離と区別できるよう上位2値を予約する。
 *   0xFFFF = センサー検出不可（未接続・init失敗・I2C応答なし）→ ダッシュボード "---"
 *   0xFFFE = センサーは動作中だが視野内に対象なし（測定値なし）→ ダッシュボード "***"
 * この2つを分けることで「センサーが壊れている」のか「何も無いだけ」なのかを
 * 現場で区別できる（区別できないと故障切り分けに時間を取られる）。 */
#define TOF_VAL_NO_SENSOR  0xFFFF
#define TOF_VAL_NO_TARGET  0xFFFE

/* 鮮度を考慮したToF距離。 */
static uint16_t tofDistanceFresh() {
    if (!tofAvailable)      return TOF_VAL_NO_SENSOR;   // センサーそのものが居ない
    if (lastToFValidMs == 0) return TOF_VAL_NO_TARGET;  // 起動後まだ一度も捉えていない
    if (millis() - lastToFValidMs > TOF_STALE_MS)
                             return TOF_VAL_NO_TARGET;  // 動作中だが今は対象なし
    return lastToFmm;
}

/* ===== 2台目ToF（上段・旧VL53L0X） =====
 * 1台目(VL53L1X)は低い位置でピンポン玉の上端を捉える用、こちらは高い位置で
 * 玉より背の高い障害物だけを見る用。両方とも前方向き。
 * ⚠️ 両センサーともI2Cアドレスは0x29で同一のため、**必ず別ピン(別バス)に繋ぐこと**。
 *    M5StackのToFユニットはGroveにXSHUTが出ておらず、アドレス変更で共存させられない。
 *    想定: 1台目=Port C(G7/G8, ラインセンサと同居) / 2台目=Port B(G5/G6)。 */
VL53L0X tof2;
bool     tof2Available = false;
uint8_t  tof2_sda = 0, tof2_scl = 0;
uint16_t lastToF2mm = 0xFFFF;
static unsigned long lastToF2ValidMs = 0;

static uint16_t tof2DistanceFresh() {
    if (!tof2Available)       return TOF_VAL_NO_SENSOR;
    if (lastToF2ValidMs == 0) return TOF_VAL_NO_TARGET;
    if (millis() - lastToF2ValidMs > TOF_STALE_MS) return TOF_VAL_NO_TARGET;
    return lastToF2mm;
}

/* VL53L1X の測距設定。init() 直後と再初期化時の両方で必ず呼ぶこと。
 * Long: 最大4m（ライブラリ既定）。強い環境光でノイズが出る場合は
 *       VL53L1X::Short（最大1.3m・環境光に強い）に変更する。
 * タイミングバジェットは連続測距周期(TOF_GUARD_POLL_MS=100ms)以下にする必要がある。 */
/* ROI(視野)のSPADサイズ。VL53L1Xの最小は4×4。
 *   16×16(既定) ≒ 27°  /  8×8 ≒ 20°  /  4×4 ≒ 15°
 * ★視野を絞る理由（2026-07-28・実機で確定）:
 *   既定の27°は広すぎて、前方に何も無くても **クロー(機体の一部)と床** を視野に拾い、
 *   常時150mm前後を返していた（クローの開閉で値が変わることで確定）。
 *   幾何学的にも、取り付け高さ h の床が視野に入り始める距離は概ね h/tan(視野角/2) で、
 *   27°なら約4.2h（h=36mmで約150mm）、15°なら約7.6h（同 約274mm）と大きく改善する。
 * ★ROI中心は既定(光軸中心=真っ直ぐ)のまま動かさない。
 *   setROISize()はサイズ10以下なら中心レジスタに触らないため、上下にずれない。
 *   上方へずらすとピンポン玉のような低い対象を見失うため、意図的に中心維持とする。
 * ⚠️ トレードオフ: 視野を絞ると受光量が減り、遠距離・低反射率の対象は検出しにくくなる。
 *   最大測距は公称4mより短くなる。近距離の障害物検知が主用途なので許容する。 */
#define TOF_ROI_SPADS   4

/* ROIの中心SPAD（視野をどちらへ向けるか）。既定=199 が光軸中心。
 * SPAD配列は16×16で、同じ列では **番号が1増えると1行ぶん**ずれる
 * （VL53L1X.cpp のUM2555配置表より。例: 列8は上から 192,193,…,199）。
 * 1行 ≒ 27°/16 ≒ 1.7°。
 *
 * ★狙い: センサーを物理的に上向きにできないため、視野だけを数度上へずらして
 *   床を拾い始める距離を稼ぐ。上げすぎるとピンポン玉(直径40mm・床上)を見失うので少量に留める。
 * ⚠️ レンズで像が反転するため「番号を減らす=実世界で上」とは限らない。
 *   実機で床までの距離が**伸びる**方向が正しい。伸びずに縮んだら符号を逆にすること。
 *   199±2 = 2行 ≒ 3.4° 相当。 */
#define TOF_ROI_CENTER  198

static void tofConfigure() {
    tof.setDistanceMode(VL53L1X::Long);
    tof.setMeasurementTimingBudget(50000);  // 50ms
    tof.setROISize(TOF_ROI_SPADS, TOF_ROI_SPADS);
    tof.setROICenter(TOF_ROI_CENTER);       // サイズ設定の後に中心を指定する
}

/* 測距結果が有効かどうか。VL53L1X は測定できなかった場合でも数値自体は返すため、
 * range_status を見ないと無意味な距離をそのまま採用してしまう
 * （VL53L0X は範囲外が 8190 固定だったので判定不要だった。ここが移行時の差分）。 */
static inline bool tofReadingValid() {
    return tof.ranging_data.range_status == VL53L1X::RangeValid;
}

// ラインセンサ(0x49) は Motion Base Port C 経由。ピンが不明なので起動時に自動スキャンする。
bool    lineAvailable = false;
uint8_t line_sda = 0, line_scl = 0;
// 候補ピン（G1/G2はUARTブリッジ用なので除外）
static const uint8_t LINE_CANDIDATES[][2] = {
    {6,5},{5,6},{38,39},{39,38},{7,8},{8,7},{8,9},{9,8},{13,15},{15,13}
};
static const int LINE_NUM_CANDIDATES = sizeof(LINE_CANDIDATES) / sizeof(LINE_CANDIDATES[0]);

// ===== トライアル: M5Stack Chain ToF (VL53L0C, UARTデイジーチェーン, https://www.switch-science.com/products/11001) =====
// Motion Base Port B / Port C のどちらのGroveケーブルに挿しても動くよう、
// 既存のTOF_CANDIDATES/LINE_CANDIDATESと同じ実績ピンプールを起動時にスキャンする
// (I2Cのアドレス自動判定と同じ考え方。UARTなのでGET_DEVICE_TYPE照会で応答有無を見る)。
// 既にToF(I2C)/ラインセンサが確定使用中のピンとは重複させない。
//
// ⚠️【動作確認結果・重要】Port Cでは動作しないことを実機で確認済み(2026-07-14)。
//   - Port B (G7/G8) : Chain ToF 動作OK（本ファイルの標準対応範囲）
//   - Port C (G6/G5) : Chain ToF 応答なし(isDeviceConnected()が常にfalse)。
//     ただし同じPort C(G6/G5)でVL53L0X(I2C)・ラインセンサ(I2C)は正常動作することを
//     別途確認済みのため、ピンの特定間違いではない。GPIO33-37(PSRAM予約領域、
//     使用禁止)を除く安全な追加候補(G10-G21, G40-G48, 既知ピンとの交差組合せ)
//     計38通りを含め総当たりスキャンしたが検出できず、配線の抜き差し・再接続を
//     複数回行っても再現性をもって検出できなかった。VoiceS3R(Atom EchoS3R)は
//     公式には単一Groveポート(PORT.CUSTOM, G1/G2)のみを持つ市販品であり、
//     Motion Base Port B/C への配線は本プロジェクト固有の手配線(Ext.Pinヘッダ経由)
//     のため、Port C側の配線・個体差が原因と推測されるが、M5Stack公式の配線図等は
//     存在せず、これ以上のソフトウェア的な原因特定・対応は困難と判断した。
//   → 現状はPort BのみでChain ToFトライアルをサポートする。Port Cを使いたい場合は
//     配線のやり直し(導通確認・再はんだ付け等)を検討すること。
Chain chainBus;
HardwareSerial ChainUART(2);
bool    chainTofAvailable = false;
uint8_t chain_rx = 0, chain_tx = 0;
static const uint8_t CHAIN_CANDIDATES[][2] = {
    {6,5},{5,6},{7,8},{8,7},{8,9},{9,8},{13,15},{15,13},{3,4},{4,3},{38,39},{39,38}
};
// ⚠️GPIO33-37はこのチップ(N8R8, オクタルPSRAM内蔵)ではPSRAM用に予約済みのため
//   絶対に候補に含めないこと(誤検出＋PSRAM破損リスクが実機で確認された)。
static const int CHAIN_NUM_CANDIDATES = sizeof(CHAIN_CANDIDATES) / sizeof(CHAIN_CANDIDATES[0]);

HardwareSerial BridgeSerial(1);
unsigned long lastCmdMillis = 0;
bool motorsActive  = false;
bool motionBaseOk  = false;
bool inaAvailable  = false;   // INA226電源モニタ(0x40)の有無

/* B-1追加修正: ToFガードが前進・後退を区別できるようにするための方向追跡。
 * CH1(REG_MOTOR_SPEED_CH1)は前進時に負、CH2(REG_MOTOR_SPEED_CH2)は前進時に正
 * になる実機の極性規約(tool_robot.cのINVERT_LEFT=true/INVERT_RIGHT=falseに対応)。
 * よって (ch2 - ch1) > 0 なら前進バイアス、<=0 なら後退orその場停止/旋回とみなす。 */
static int8_t s_lastCh1 = 0, s_lastCh2 = 0;

// ============================================================================
// Motion Base I2C ヘルパー
// tofAvailable=true の場合: Wire を G38/G39 に一時切り替え→操作→ToF ピンに戻す
// tofAvailable=false の場合: 操作後も G38/G39 に残す
// ★書く前に必ず G38/G39 を選び直すこと。「ToFが無ければWireはすでにMotion Baseを
//   向いている」という前提は、上段ToF(tof2Poll)やLF中のラインセンサ読みがWireを
//   別ピンへ切り替えるため成り立たない（停止命令が別バスへ飛んで止まれなくなる）。
// ============================================================================
bool writeMotionReg(uint8_t reg, uint8_t val) {
    Wire.end();
    Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000);
    Wire.beginTransmission(MOTION_BASE_ADDR);
    Wire.write(reg); Wire.write(val);
    bool ok = (Wire.endTransmission() == 0);
    if (tofAvailable) {
        Wire.end();
        Wire.begin(tof_sda, tof_scl, 100000);
        tof.setBus(&Wire);  // ToFピンに戻したことをライブラリに通知
    }
    return ok;
}

bool probeMotionBase() {
    // setup() 中に呼ぶ: Wire は G38/G39 を向いている前提
    Wire.beginTransmission(MOTION_BASE_ADDR);
    return Wire.endTransmission() == 0;
}

bool probeIna226() {
    // Wire は G38/G39 を向いている前提
    Wire.beginTransmission(INA226_ADDR);
    return Wire.endTransmission() == 0;
}

// INA226 Busレジスタ(0x02)を読んでバッテリー電圧をmVで返す。失敗時 0xFFFF。
// Wireは呼び出し側で Motion Base バス(G38/G39)に切替済みの前提。
uint16_t ina226ReadMv() {
    Wire.beginTransmission(INA226_ADDR);
    Wire.write(INA226_REG_BUSV);
    if (Wire.endTransmission() != 0) return 0xFFFF;
    if (Wire.requestFrom((uint8_t)INA226_ADDR, (uint8_t)2) != 2) return 0xFFFF;
    uint16_t raw = ((uint16_t)Wire.read() << 8) | Wire.read();
    // 電圧 = raw × 1.25mV → mV = raw × 5 / 4
    uint32_t mv = (uint32_t)raw * 5 / 4;
    if (mv > 65000) mv = 65000;
    return (uint16_t)mv;
}

// ============================================================================
// CRC8 / 応答パケット送信
// ============================================================================
uint8_t calcCrc8(const uint8_t* data, size_t len) {
    uint16_t s = 0;
    for (size_t i = 0; i < len; i++) s += data[i];
    return (uint8_t)(s & 0xFF);
}

void sendResponse(uint8_t ackOrNak, const uint8_t* data, uint8_t dataLen) {
    uint8_t buf[16]; uint8_t idx = 0;
    buf[idx++]=PKT_HEADER1; buf[idx++]=PKT_HEADER2;
    uint8_t len = 2 + dataLen;
    buf[idx++]=len;
    uint8_t cs = idx;
    buf[idx++]=INDEX_ID; buf[idx++]=ackOrNak;
    for (uint8_t i=0; i<dataLen; i++) buf[idx++]=data[i];
    buf[idx++]=calcCrc8(&buf[cs],len);
    buf[idx++]=PKT_FOOTER1; buf[idx++]=PKT_FOOTER2;
    BridgeSerial.write(buf,idx);
}

// ============================================================================
// 音声フィードバック
// ============================================================================
void playMotionBaseOK() { M5.Speaker.tone(1320,100); M5.Speaker.tone(1760,200); }
void playMotionBaseNG() { M5.Speaker.tone(400,300);  M5.Speaker.tone(280,500);  }
void playStartupChime() { M5.Speaker.tone(880,150); M5.Speaker.tone(1108,150); M5.Speaker.tone(1320,300); }
void playACK()           { M5.Speaker.tone(1400,45); }
void playNAK()           { M5.Speaker.tone(280,130); }
void playWatchdogFired() { M5.Speaker.tone(600,90); M5.Speaker.tone(600,90); }
void playGuardTripped()  { M5.Speaker.tone(200,200); }  // フォールバック用ビープ（発話再生に失敗した場合用）

// ============================================================================
// B-2: 定型WAV発話（AquesTalk頒布ライセンス未取得のため固定フレーズ方式で代替）
// phrase_id: 0=こんにちは(テスト用) 1=ガード停止発話「まえが、ちかいです。とまります。」
// ============================================================================
static bool speakPhrase(uint8_t phraseId) {
    switch (phraseId) {
        case 0: return M5.Speaker.playWav(phrase_konnichiwa, phrase_konnichiwa_len, 1, -1, true);
        case 1: return M5.Speaker.playWav(phrase_guard_stop,  phrase_guard_stop_len,  1, -1, true);
        default: return false;
    }
}

// ============================================================================
// CMD_GET_TOF ハンドラ
// Wire は ToF ピン固定 (tofAvailable=true 時) → 切り替え不要
// ============================================================================
// VL53L1X を連続モードで再初期化（Wire はすでに ToF ピンを向いている前提）
// tof.init() は ~300ms かかるため 5秒に1回だけ実行する
static unsigned long lastReinitMs = 0;

static bool tofReinit() {
    unsigned long now = millis();
    if (now - lastReinitMs < 5000) return false;  // 5秒クールダウン
    lastReinitMs = now;
    tof.setBus(&Wire);
    if (!tof.init()) return false;
    tofConfigure();
    tof.startContinuous(100);
    return true;
}

void handleGetTof() {
    /* ★ここでI2Cを触ってはいけない（2026-07-28・逆走の真因）。
     *
     * 旧実装は blocking な readRangeContinuousMillimeters() を呼び、しかも Wire を
     * ToFピンへ切り替えていなかった。LF走行中は lfWriteMotors() が Wire を
     * Motion Base(G38/G39) に残すため、**別バス上でToFを読みに行って必ずNACK**し、
     * dataReady() が永久にfalse → setTimeout(200ms) をフルに待ち、さらに
     * tofReinit()(~300ms) まで走ることがあった。
     * S3R-CAM が 500ms 周期で CMD_GET_TOF を送るので、走行中これが繰り返し発生し、
     * **loop() が 200〜330ms 停止 → 125Hz の lfCycle() がその間まるごと止まる**。
     * ロボットは無補正で直前のPWMのまま走り続けてコースアウトし、
     * PIVOT/SEARCH で旋回した末にラインを逆向きに再捕捉して逆走していた。
     * （実機ログで t_ms が 222ms/214ms/329ms 飛ぶことを確認）
     * ToFを外すと tofAvailable=false で即 return するため症状が消えていた。
     *
     * → ToFの実読み取りは tofGuardCheck() が25ms周期・ノンブロッキングで行う。
     *   ここはその最新値を返すだけにして、コマンド処理を常に一定時間で終わらせる。 */
    uint16_t dist = tofDistanceFresh();   // 古い値は返さない（0xFFFF=不明→ダッシュボード "---"）
    uint8_t rd[3] = { CMD_GET_TOF, (uint8_t)(dist>>8), (uint8_t)(dist&0xFF) };
    sendResponse(RESP_ACK, rd, 3);
}

// ============================================================================
// CMD_GET_LINE ハンドラ：ラインセンサ(0x49)を Motion Base バス(G38/G39)で生読み
// 応答: AA 55 06 01 ACK FC b0 b1 b2 CRC 55 AA （生3バイト）
// デバイス無応答時は 0xFF を返す
// ============================================================================
// ADS1115 単発測定で1チャンネル(0-3, single-ended A0-A3)を読む。
// config: OS=1(開始) | MUX=(4+ch)<<12(A0-A3) | PGA=000(±6.144V) | MODE=1(single-shot)
//         | DR=128SPS(0x80) | COMP disable(0x03)
// 戻り値: 16bit ADC値(single-endedは0..32767)。失敗時 -1。
static int16_t ads1115ReadCh(uint8_t ch) {
    uint16_t config = 0x8000 | ((uint16_t)(0x04 + ch) << 12) | 0x0183;
    Wire.beginTransmission(LINE_I2C_ADDR);
    Wire.write(0x01);                       // Config レジスタ
    Wire.write((uint8_t)(config >> 8));
    Wire.write((uint8_t)(config & 0xFF));
    if (Wire.endTransmission() != 0) return -1;
    delay(2);                               // 変換待ち (ADS1015 1600SPS=0.6ms, 余裕み2ms)
    Wire.beginTransmission(LINE_I2C_ADDR);
    Wire.write(0x00);                       // Conversion レジスタを指す
    if (Wire.endTransmission() != 0) return -1;
    if (Wire.requestFrom((uint8_t)LINE_I2C_ADDR, (uint8_t)2) != 2) return -1;
    int16_t v = ((int16_t)Wire.read() << 8) | Wire.read();
    return v;
}

/* ============================================================
 * ライントレース走行エンジン (オンボード ~125Hz)
 *
 * 設計（競技用ライントレーサーの定石を採用）:
 *  - 高速制御ループ: センサ/モーターとも本機のI2C直結なのでUART往復なし。
 *    ADS1015を3300SPSで4ch読み(~5ms) → 制御周期8ms(125Hz)。
 *  - 正規化: 各chの黒(min)/白(max)を走行中に自動キャリブレーションし、
 *    黒さ0..100に正規化 → 加重重心でライン位置 pos∈[-3,+3]。
 *  - PD制御: steer = kp*posF + kd*Δpos (posFはEMA平滑)。
 *  - カーブ減速: |pos|に比例して減速。
 *  - ★急カーブ(PIVOT)状態: 外側センサ支配 or |pos|>2.1 で
 *    信地旋回（内輪後転・外輪前転）に切替。ラインが中央に戻ったら復帰。
 *    → PID単独では45°超で逆に曲がって外れる既知問題への対策。
 *  - SEARCH状態: ライン喪失時は最後に見えた側へ旋回して再捕捉。
 *    2秒回復しなければ自動停止＋OFF。
 * ============================================================ */
bool     lf_on = false;
uint8_t  lf_baseL = 60, lf_baseR = 60, lf_kp = 20;
uint8_t  lf_state = 0;                 // 0=FOLLOW 1=PIVOT 2=SEARCH
/* カメラ先読み速度スケール(%)。S3R-CAMから CMD_LF_SPEED で更新。
 * ★フェイルセーフ: 800ms更新が無ければ自動で100%（純粋ライントレース）に復帰。
 *   → カメラ解析が止まっても・機能OFFでも、必ず従来制御に戻る。 */
uint8_t  lf_speedScale = 100;
unsigned long lf_scaleMs = 0;
float    lf_posF = 0, lf_prevPosF = 0;
int8_t   lf_dir = 1;                   // 最後にラインが見えた側 (+1右/-1左)
unsigned long lf_lostSince = 0, lf_lastCycle = 0;

/* ★逆走対策(2026-07-28): PIVOT/SEARCH の「連続回転時間」の上限。
 * 旧実装は回転量に一切の上限が無く、次の2経路で180°以上回れてしまい、
 * その姿勢でラインを再捕捉すると FOLLOW に戻って**逆走**する（実機で発生）:
 *   ① PIVOT: ラインが見えていても中央(|pos|<0.7)でなければ復帰せず、しかも
 *      else節で lf_lostSince=0 にリセットするため2秒タイムアウトも効かず無限に回れた
 *   ② SEARCH: found になった瞬間に「向きを問わず」FOLLOW へ復帰していた
 * → 回転しっぱなしの時間に上限を設け、超えたら「自分の向きが不明」とみなして安全停止する。
 *
 * 目安: 超信地旋回の角速度は概ね 300〜700°/s。800ms は約240〜560°に相当し「回りすぎ」の
 * 検出には広すぎるので、実機で 1/4回転(90°)に要する時間を計って
 * その2倍程度に調整すること。値を小さくしすぎると通常の急カーブで停止してしまう。 */
#define LF_SPIN_LIMIT_MS 800
unsigned long lf_spinStart = 0;        // PIVOT/SEARCH に入った時刻 (0=回転していない)

uint8_t  lineCache[4] = {0xFF,0xFF,0xFF,0xFF};
uint8_t  calMin[4] = {25,25,25,25}, calMax[4] = {85,85,85,85};  // 自動更新

// 高速版ADC読み (3300SPS, DR=110)。約1.3ms/ch。
static int16_t adsReadFast(uint8_t ch) {
    uint16_t config = 0x8000 | ((uint16_t)(0x04 + ch) << 12) | 0x01C3;
    Wire.beginTransmission(LINE_I2C_ADDR);
    Wire.write(0x01);
    Wire.write((uint8_t)(config >> 8));
    Wire.write((uint8_t)(config & 0xFF));
    if (Wire.endTransmission() != 0) return -1;
    delayMicroseconds(500);                    // 変換待ち (3300SPS=303us)
    Wire.beginTransmission(LINE_I2C_ADDR);
    Wire.write(0x00);
    if (Wire.endTransmission() != 0) return -1;
    if (Wire.requestFrom((uint8_t)LINE_I2C_ADDR, (uint8_t)2) != 2) return -1;
    return ((int16_t)Wire.read() << 8) | Wire.read();
}

// LF専用の高速モーター書き込み。pwm>0=前進。
// Motion Baseのレジスタ極性: 前進 = CH1(0x20)が負 / CH2(0x21)が正（実機ログで確認済み）
static void lfWriteMotors(int pwmL, int pwmR) {
    if (pwmL >  100) pwmL =  100;
    if (pwmL < -100) pwmL = -100;
    if (pwmR >  100) pwmR =  100;
    if (pwmR < -100) pwmR = -100;
    Wire.end(); Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000);
    Wire.beginTransmission(MOTION_BASE_ADDR);
    Wire.write(REG_MOTOR_SPEED_CH1); Wire.write((uint8_t)(int8_t)(-pwmL));
    Wire.endTransmission();
    Wire.beginTransmission(MOTION_BASE_ADDR);
    Wire.write(REG_MOTOR_SPEED_CH2); Wire.write((uint8_t)(int8_t)(pwmR));
    Wire.endTransmission();
    motorsActive = (pwmL != 0) || (pwmR != 0);
    s_lastCh1 = (int8_t)(-pwmL);
    s_lastCh2 = (int8_t)(pwmR);
}

static void lfStop() {
    lf_on = false;
    lf_state = 0;
    lf_spinStart = 0;      // 回転タイマー解除（次回LF開始時に持ち越さない）
    lfWriteMotors(0, 0);
    motorsActive = false;
}

static void lfCycle() {
    unsigned long now = millis();
    if (now - lf_lastCycle < 8) return;        // ~125Hz cap
    lf_lastCycle = now;
    if (!lineAvailable) { lfStop(); return; }

    // --- 1) センサ4ch読み (ラインバス) ---
    Wire.end(); Wire.begin(line_sda, line_scl, 100000);
    uint8_t raw[4];
    for (uint8_t ch = 0; ch < 4; ch++) {
        int16_t v = adsReadFast(ch);
        raw[ch] = (v < 0) ? 0xFF : (uint8_t)(v >> 7);
        lineCache[ch] = raw[ch];
    }
    // H1..H4(左→右) = raw[3],raw[2],raw[1],raw[0]
    uint8_t H[4] = { raw[3], raw[2], raw[1], raw[0] };

    // --- 2) 自動キャリブレーション + 黒さ正規化(0..100) + 加重重心 ---
    static const float POSN[4] = { -3.0f, -1.0f, 1.0f, 3.0f };
    float nd[4], sw = 0, swp = 0;
    for (int i = 0; i < 4; i++) {
        if (H[i] < calMin[i]) calMin[i] = H[i];
        if (H[i] > calMax[i]) calMax[i] = H[i];
        int range = (int)calMax[i] - (int)calMin[i];
        if (range < 20) range = 20;
        float d = 100.0f * ((int)calMax[i] - (int)H[i]) / range;
        if (d < 0) d = 0;
        if (d > 100) d = 100;
        nd[i] = d; sw += d; swp += d * POSN[i];
    }
    bool found = sw > 60.0f;
    float pos = found ? (swp / sw) : 0.0f;

    // --- 3) 状態機械 ---
    float kp = (float)lf_kp;
    float kd = kp * 2.0f;

    if (lf_state == 0) {                        // === FOLLOW (PD) ===
        lf_spinStart = 0;                       // 直進追従中は回転タイマーを解除
        if (!found) {
            lf_state = 2; lf_lostSince = now;   // → SEARCH
            lf_spinStart = now;                 // 回転開始（逆走対策の計時起点）
        } else {
            lf_prevPosF = lf_posF;
            lf_posF = 0.6f * pos + 0.4f * lf_posF;
            if (lf_posF >  0.4f) lf_dir = +1;
            if (lf_posF < -0.4f) lf_dir = -1;
            float ap = fabsf(lf_posF);
            // 急カーブ検出 → PIVOT（外側センサ支配 or 大偏差）
            bool outerDom = (lf_posF > 0) ? (nd[3] > 55 && nd[0] < 25)
                                          : (nd[0] > 55 && nd[3] < 25);
            if (ap > 2.1f || outerDom) {
                lf_state = 1; lf_lostSince = 0;
                lf_spinStart = now;             // 回転開始（逆走対策の計時起点）
            } else {
                float steer = kp * lf_posF + kd * (lf_posF - lf_prevPosF) * 3.0f;
                float apc = ap > 2.0f ? 2.0f : ap;
                float sf = 1.0f - 0.55f * apc / 2.0f;     // カーブ減速(最大55%)
                // カメラ先読みスケール (フェイルセーフ: 800ms未更新なら100%へ)
                if (lf_speedScale != 100 && now - lf_scaleMs > 800) lf_speedScale = 100;
                float sc = lf_speedScale / 100.0f;        // ベース速度のみに適用(操舵は不変)
                lfWriteMotors((int)(lf_baseL * sf * sc + steer),
                              (int)(lf_baseR * sf * sc - steer));
            }
        }
    }
    if (lf_state == 1) {                        // === PIVOT (信地旋回) ===
        /* ★逆走対策: 回りすぎ検出。ここに達した時点で自機の向きが分からなくなっており、
         * このまま回り続けるとラインを逆向きに捕まえて逆走する。安全側に倒して停止する。 */
        if (lf_spinStart && now - lf_spinStart > LF_SPIN_LIMIT_MS) {
#if DEBUG_UART
            Serial.printf("[lf] PIVOT回りすぎ %lu ms → 逆走防止のため停止\n", now - lf_spinStart);
#endif
            lfStop(); return;
        }
        int T = (lf_baseL + lf_baseR) / 2;
        if (T < 50) T = 50;
        if (T > 75) T = 75;
        // 内輪後転・外輪前転の超信地旋回（競技機の定石）
        lfWriteMotors(lf_dir > 0 ?  T : -T,
                      lf_dir > 0 ? -T :  T);
        if (found && fabsf(pos) < 0.7f) {
            lf_state = 0; lf_posF = pos; lf_prevPosF = pos; lf_lostSince = 0;
            lf_spinStart = 0;                   // 復帰したので回転タイマー解除
        } else if (!found) {
            if (lf_lostSince == 0) lf_lostSince = now;
            else if (now - lf_lostSince > 2000) lfStop();
        }
        /* ⚠️ 旧実装にあった else { lf_lostSince = 0; } は削除した。
         * 「ラインは見えているが中央でない」状態で見失いタイマーをリセットしていたため、
         * 2秒タイムアウトが永久に発火せず無限に回転できてしまっていた（逆走の主因の一つ）。
         * 回転の打ち切りは上の LF_SPIN_LIMIT_MS が担当する。 */
    }
    else if (lf_state == 2) {                   // === SEARCH (再捕捉旋回) ===
        /* ★逆走対策: SEARCHは「foundになった瞬間に向きを問わず復帰」するため、
         * 180°以上回ってから再捕捉すると確実に逆走する。回転量に上限を設ける。 */
        if (lf_spinStart && now - lf_spinStart > LF_SPIN_LIMIT_MS) {
#if DEBUG_UART
            Serial.printf("[lf] SEARCH回りすぎ %lu ms → 逆走防止のため停止\n", now - lf_spinStart);
#endif
            lfStop(); return;
        }
        int T = 60;
        lfWriteMotors(lf_dir > 0 ?  T : -T,
                      lf_dir > 0 ? -T :  T);
        if (found) {
            lf_state = 0; lf_posF = pos; lf_prevPosF = pos; lf_lostSince = 0;
            lf_spinStart = 0;                   // 復帰したので回転タイマー解除
        } else if (now - lf_lostSince > 2000) {
            lfStop();                            // コースアウト2秒 → 自動OFF
        }
    }
    lastCmdMillis = now;                        // ウォッチドッグ抑止
}

// ============================================================================
// B-1: ToF安全ガード（決定的・最優先）
// LF実行中・RC操作中・AIのSET_MOTORS受信中のいずれでも、ToF < D_MIN かつ
// 前進バイアス(s_lastCh2 - s_lastCh1 > 0、後退時は負)のときのみ強制停止する。
//
// ★判定に使うセンサー: 【上段 VL53L0X (Port C)】 ← 2026-07-28 に下段から変更
//   下段(VL53L1X, Port B)はピンポン玉の上端が見える高さのため、ガードに使うと
//   競技で掴む対象の玉で停止してしまう。上段は玉より高い位置を見るので、
//   壁・箱など本来避けるべき障害物にだけ反応する。下段は表示専用で、
//   上段が未検出/故障のときだけ予備として判定に使う。
// 2026-07実機テストで判明: 修正前は後退中も止まってしまい、障害物に接近後は
// 一切動けなくなる不具合があったため、方向判定を追加した。
// TOF_GUARD_POLL_MS(100ms)間隔でのみ実センサー読み取りを行い、
// loop()/lfCycle()の周期を阻害しない。
// ============================================================================
static unsigned long lastGuardPollMs = 0;
static bool guardActive = false;

/* 上段ToF(VL53L0X)のポーリング。★安全ガードの判定に使うのはこちら。
 *   上段はピンポン玉より高い位置を見るため、拾うべき障害物（壁・箱など）だけに反応し、
 *   競技で掴む対象であるピンポン玉では停止しない。下段(VL53L1X)は表示専用。
 * 戻り値: 今回「新しい有効値」が取れたら true（＝ガード判定を行う契機）
 * ⚠️ VL53L0Xの readRangeContinuousMillimeters() もブロッキング（内部で割り込みフラグを
 *    待ち続ける）。下段で走行が破綻した原因と同じなので、**必ず割り込みステータスを
 *    先に見て、完了しているときだけ読む**こと。
 * ⚠️ 下段ToF・ラインセンサ・Motion Base と別ピンなので、読む前後でWireを切り替える。 */
#define TOF2_LOST_MS 1000   // 上段ToFの測定完了がこの時間途絶えたら故障扱い
static bool tof2Poll(unsigned long now) {
    if (!tof2Available) return false;
    static unsigned long lastPoll = 0;
    if (now - lastPoll < TOF_GUARD_POLL_MS) return false;
    lastPoll = now;
    static unsigned long lastReadyMs = 0;      // 最後に「測定完了」を確認できた時刻
    if (lastReadyMs == 0) lastReadyMs = now;

    Wire.end(); Wire.begin(tof2_sda, tof2_scl, 100000); tof2.setBus(&Wire);
    /* RESULT_INTERRUPT_STATUS の下位3bitが立っていれば測定完了。立っていなければ
     * 今回は読まずに抜ける（ブロッキングを避ける）。 */
    uint8_t irq = tof2.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
    bool ready = (tof2.last_status == 0) && (irq & 0x07) != 0;   // 応答なし時は0xFFが返るためI2C結果も見る
    bool gotNew = false;
    if (ready) {
        lastReadyMs = now;
        uint16_t d2 = tof2.readRangeContinuousMillimeters();   // 完了済みなので待たずに返る
        /* VL53L0Xは測定範囲外を 8190 前後で返すため、それも無効として弾く */
        if (!tof2.timeoutOccurred() && d2 != 0 && d2 < 8000) {
            lastToF2mm = d2; lastToF2ValidMs = now; gotNew = true;
        }
    }
    else if (now - lastReadyMs > TOF2_LOST_MS) {
        /* 連続測距は対象が無くても100ms周期で「測定完了」になる。それが途絶えた＝
         * 抜けた/故障した、とみなして以後は使わない（ガードは下段ToFへ切り替わる）。
         * 挿し直しても測距は再開しないため、復帰は再起動で行う。 */
        tof2Available = false;
    }
    /* Wireは呼び出し元の想定に戻す（LF中はラインセンサ、それ以外は下段ToF、
     * 下段ToFも無ければMotion Base） */
    if (lf_on && lineAvailable) { Wire.end(); Wire.begin(line_sda, line_scl, 100000); }
    else if (tofAvailable)      { Wire.end(); Wire.begin(tof_sda, tof_scl, 100000); tof.setBus(&Wire); }
    else                        { Wire.end(); Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000); }
    return gotNew;
}

/* 下段ToF(VL53L1X)を読む。通常は表示専用で、**上段があるときはガード判定に使わない**
 * （下段はピンポン玉の上端が見える高さなので、玉で止まってしまうため）。
 * 上段が無い/故障したときだけ、tofGuardCheck() が予備としてこの値で判定する。
 * 戻り値: 今回「新しい有効値」が取れたら true */
static bool tof1Poll(unsigned long now) {
    if (!tofAvailable) return false;
    if (now - lastGuardPollMs < TOF_GUARD_POLL_MS) return false;
    lastGuardPollMs = now;

    /* LF中は必ず ToFピンへ切り替えてから読む。
     * ⚠️【2026-07-28 事故記録】ここに「ToFとラインセンサが同一ピンなら切替不要」という
     *    最適化を入れたが、これは誤りだった。lfWriteMotors() は Wire を
     *    Motion Base(G38/G39) に切り替えたまま関数を抜けるため、tofGuardCheck() に来た
     *    時点でバスは**ラインセンサ側ではなく Motion Base 側**にいる。
     *    同一ピンでも「切替不要」にはならず、Motion Baseバス上でToFを読みに行って
     *    NACK→dataReady()常時false→**LF走行中だけ安全ガードが無言で機能停止**していた。
     *    ピンが同一かどうかに関わらず、LF中は毎回切り替えること。 */
    bool needSwitch = lf_on;
    if (needSwitch) { Wire.end(); Wire.begin(tof_sda, tof_scl, 100000); tof.setBus(&Wire); }

    /* ★ブロッキング読み取り厳禁（2026-07-28修正）
     * readRangeContinuousMillimeters() は既定で blocking=true であり、
     * dataReady() を I2C ポーリングし続けるビジーウェイト(最大 setTimeout=200ms)。
     * 連続測距は100ms周期なので、ガードのポーリングと位相がずれると最大100ms も
     * loop() が返らなくなり、125Hz(8ms周期)の lfCycle() が最大12サイクル停止する。
     * その間ロボットは補正なしで直前のPWMのまま走るため、ライントレースが破綻する
     * （実機症状: 「ToFを挿すとライントレースが乱れ、抜くと正常」）。
     * → dataReady() で1回だけ確認し、未完了なら今回はスキップして次のポーリングに回す。 */
    bool haveNew = tof.dataReady();
    uint16_t d = haveNew ? tof.read(false) : 0;
    bool timedOut = tof.timeoutOccurred();

    if (needSwitch) { Wire.end(); Wire.begin(line_sda, line_scl, 100000); }

    /* 新しい測定値が取れない状態が続く場合の復旧。
     * ⚠️ 復旧の tof.init() は約300msブロックするため、**走行中は絶対に行わない**
     *    （走行中にやると制御ループが止まり、それ自体が逆走の原因になる）。
     *    停止中(LF停止かつモータ停止)のときだけ再初期化を試みる。 */
    static unsigned long noDataSince = 0;
    if (!haveNew) {
        if (noDataSince == 0) {
            noDataSince = now;
        } else if (!lf_on && !motorsActive && now - noDataSince > 3000) {
            noDataSince = 0;
            Wire.end(); Wire.begin(tof_sda, tof_scl, 100000);
            if (tofReinit()) lastToFmm = 0xFFFF;
        }
        return false;       // 前回値を保持して次回へ
    }
    noDataSince = 0;        // 取得できたので無応答タイマー解除

    if (timedOut) return false;   // 読み取り失敗時は判定しない(誤停止よりも既存動作を優先)
    /* VL53L1X は測定失敗時も数値を返すため range_status で弾く。
     * 弾いた場合はタイムアウトと同じく「判定しない」= 既存の設計方針を踏襲する。
     * ⚠️ この分岐は「無効読み取り中はガードが働かない」ことを意味する。VL53L0Xでも
     *    タイムアウト時は同じだったため挙動は変えていないが、安全設計上の残存リスク
     *    として認識しておくこと（B-1再検証時の確認項目）。 */
    if (!tofReadingValid()) return false;
    lastToFmm = d;           // 表示用に距離を保持
    lastToFValidMs = now;    // 鮮度を記録（古くなったら tofDistanceFresh() が不明扱いにする）
    return true;
}

/* ============================================================================
 * B-1 安全ガード本体。★判定に使うのは【上段ToF(VL53L0X)】。
 *   下段(VL53L1X)はピンポン玉の上端が見える高さに取り付けてあるため、
 *   ガードに使うと競技で掴む対象である玉の手前で停止してしまう。
 *   上段は玉より高い位置を見るので、壁・箱など本来避けるべき障害物にだけ反応する。
 * ★上段が未検出/故障のときは下段(VL53L1X)で代用する。玉の手前でも止まりうるが、
 *   ガードが無言で無効になるよりは安全側。
 * 呼び出し: loop() から毎周。内部で TOF_GUARD_POLL_MS 間隔に間引く。
 * ========================================================================== */
static void tofGuardCheck() {
    unsigned long now = millis();

    bool newLower = tof1Poll(now);      // 下段（通常は表示用。上段が無いときの予備）
    bool newUpper = tof2Poll(now);      // 上段（故障を検知すると tof2Available を落とす）

    bool useUpper = tof2Available;      // ★上段があれば必ず上段で判定。無ければ下段
    if (!(useUpper ? newUpper : newLower)) return;   // 新しい測定値なし → 判定しない（前回状態を維持）

    uint16_t d = useUpper ? lastToF2mm : lastToFmm;

    if (!s_guardEnabled) { guardActive = false; return; }   // ダッシュボードから無効化された場合は判定自体をスキップ

    bool obstacleNear = (d < s_guardDMinMm);
    bool driving = motorsActive || lf_on;
    /* CH1(前進時は負)/CH2(前進時は正)の極性規約より、ch2-ch1が正なら前進バイアス。
     * わずかなノイズ・信地旋回時のオフセットを無視するため閾値5を設ける。 */
    bool movingForward = ((int)s_lastCh2 - (int)s_lastCh1) > 5;

    if (obstacleNear && driving && movingForward) {
        if (!guardActive) {
#if DEBUG_UART
            Serial.printf("[GUARD] TRIP t=%lu d=%u(%s) D_MIN=%u\n", now, d, useUpper ? "上段" : "下段", s_guardDMinMm);
#endif
            if (!speakPhrase(1)) playGuardTripped();   // 「まえが、ちかいです。とまります。」／失敗時はビープにフォールバック
        }
        guardActive = true;
        stopAllMotors();
        if (lf_on) { lf_on = false; lf_state = 0; motorsActive = false; }
    } else {
#if DEBUG_UART
        if (guardActive) Serial.printf("[GUARD] CLEAR t=%lu d=%u(%s)\n", now, d, useUpper ? "上段" : "下段");
#endif
        guardActive = false;
    }
}

void handleGetLine() {
    uint8_t b[4] = { 0xFF, 0xFF, 0xFF, 0xFF };
    if (lf_on) {
        // LF走行中は制御ループが更新するキャッシュを返す（I2C競合回避＋高速）
        memcpy(b, (const void*)lineCache, 4);
    } else if (lineAvailable) {
        // Wire をラインセンサ(ADS1015)のピンへ一時切替（読んだ後 ToF/Motion Base に戻す）
        Wire.end();
        Wire.begin(line_sda, line_scl, 100000);
        for (uint8_t ch = 0; ch < 4; ch++) {
            int16_t v = ads1115ReadCh(ch);
            if (v < 0) v = 0;
            b[ch] = (uint8_t)(v >> 7);      // 0..32767 → 0..255 にスケール
            lineCache[ch] = b[ch];
        }
        Wire.end();
        if (tofAvailable) { Wire.begin(tof_sda, tof_scl, 100000); tof.setBus(&Wire); }
        else              { Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000); }
    }
    uint8_t rd[5] = { CMD_GET_LINE, b[0], b[1], b[2], b[3] };
    sendResponse(RESP_ACK, rd, 5);
}

// ============================================================================
// コマンド処理
// ============================================================================
void stopAllMotors() {
    writeMotionReg(REG_MOTOR_SPEED_CH1,0);
    writeMotionReg(REG_MOTOR_SPEED_CH2,0);
    motorsActive=false;
    s_lastCh1 = 0; s_lastCh2 = 0;
}

void handleCommand(uint8_t cmd, const uint8_t* data, uint8_t dataLen) {
    if (cmd==CMD_GET_TOF)  { handleGetTof();  return; }
    if (cmd==CMD_GET_LINE) { handleGetLine(); return; }
    if (cmd==CMD_GET_VBAT) {
        uint16_t mv = 0xFFFF;
        if (inaAvailable) {
            // Motion Base バス(G38/G39)へ一時切替してINA226を読む
            Wire.end(); Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000);
            mv = ina226ReadMv();
            if (tofAvailable) { Wire.end(); Wire.begin(tof_sda, tof_scl, 100000); tof.setBus(&Wire); }
        }
        uint8_t rd[3] = { CMD_GET_VBAT, (uint8_t)(mv >> 8), (uint8_t)(mv & 0xFF) };
        sendResponse(RESP_ACK, rd, 3);
        return;
    }
    if (cmd==CMD_SPEAK) {
        bool okSpeak = (dataLen >= 1) && speakPhrase(data[0]);
        uint8_t rd[1] = { CMD_SPEAK };
        sendResponse(okSpeak ? RESP_ACK : RESP_NAK, rd, 1);
        return;
    }
    if (cmd==CMD_LF_STATE) {
        int8_t p10 = (int8_t)(lf_posF * 10.0f);
        uint8_t rd[4] = { CMD_LF_STATE, (uint8_t)(lf_on ? 1 : 0), lf_state, (uint8_t)p10 };
        sendResponse(RESP_ACK, rd, 4);
        return;
    }
    if (cmd==CMD_SET_GUARD) {
        /* data=[enabled(0/1), d_min_hi, d_min_lo]。安全のため電源断/リセットでは
         * 継承されず必ず有効・既定距離(TOF_GUARD_D_MIN_DEFAULT_MM)に戻る。 */
        if (dataLen >= 3) {
            s_guardEnabled = (data[0] != 0);
            uint16_t dmin = ((uint16_t)data[1] << 8) | data[2];
            if (dmin < 30)  dmin = 30;    // センサーの物理的な最短測距限界を下回らないよう下限を設ける
            if (dmin > 2000) dmin = 2000; // 過大値の誤送信対策
            s_guardDMinMm = dmin;
            guardActive = false;
#if DEBUG_UART
            Serial.printf("[GUARD] CONFIG enabled=%d d_min=%u\n", s_guardEnabled, s_guardDMinMm);
#endif
            uint8_t rd[1] = { CMD_SET_GUARD };
            sendResponse(RESP_ACK, rd, 1);
        } else {
            uint8_t rd[1] = { CMD_SET_GUARD };
            sendResponse(RESP_NAK, rd, 1);
        }
        return;
    }
    if (cmd==CMD_GET_GUARD) {
        uint8_t rd[4] = { CMD_GET_GUARD, (uint8_t)(s_guardEnabled ? 1 : 0),
                           (uint8_t)(s_guardDMinMm >> 8), (uint8_t)(s_guardDMinMm & 0xFF) };
        sendResponse(RESP_ACK, rd, 4);
        return;
    }
    if (cmd==CMD_GET_CHAIN_TOF) {
        uint16_t dist = 0xFFFF;
        if (chainTofAvailable) {
            uint16_t d;
            chain_status_t st = chainBus.getToFDistance(1, &d, 200);
            if (st == CHAIN_OK) dist = d;
        }
        uint8_t rd[3] = { CMD_GET_CHAIN_TOF, (uint8_t)(dist >> 8), (uint8_t)(dist & 0xFF) };
        sendResponse(RESP_ACK, rd, 3);
        return;
    }
    if (cmd==CMD_GET_TOF2) {
        /* 1台目と同じく、ここではI2Cを触らずキャッシュを返す（コマンド処理を一定時間で
         * 終わらせ、125HzのLF制御ループを止めないため）。実読みは tof2Poll()。 */
        uint16_t dist = tof2DistanceFresh();
        uint8_t rd[3] = { CMD_GET_TOF2, (uint8_t)(dist >> 8), (uint8_t)(dist & 0xFF) };
        sendResponse(RESP_ACK, rd, 3);
        return;
    }
    // 手動操作(RC/停止)はライントレースを自動解除（安全: ダッシュボード■で即停止）
    if (lf_on && (cmd==CMD_SET_MOTORS || cmd==CMD_STOP_ALL || cmd==CMD_SET_SERVO)) {
        lf_on = false; lf_state = 0;
    }
    bool ok=true;
    switch(cmd) {
        case CMD_LF_SPEED:
            if (dataLen >= 1) {
                uint8_t s = data[0];
                if (s < 40)  s = 40;
                if (s > 150) s = 150;
                lf_speedScale = s;
                lf_scaleMs = millis();
                lastCmdMillis = millis();
            } else ok = false;
            break;
        case CMD_LF_CTRL:
            if (dataLen >= 4) {
                bool newOn = data[0] != 0;
                lf_baseL = data[1];
                lf_baseR = data[2];
                lf_kp    = data[3] < 1 ? 1 : data[3];
                if (newOn && !lf_on) {
                    lf_on = true; lf_state = 0;
                    lf_posF = 0; lf_prevPosF = 0;
                    lf_lostSince = 0; lf_lastCycle = 0;
                    lf_spinStart = 0;           // 回転タイマーを初期化して開始
                } else if (!newOn && lf_on) {
                    lfStop();
                }
                lastCmdMillis = millis();
            } else ok = false;
            break;
        case CMD_SET_MOTORS:
            if(dataLen>=2){
                /* Wire 切り替えを1回にまとめて両モーターを書く（4回→2回に削減） */
                Wire.end(); Wire.begin(MOTION_SDA_PIN,MOTION_SCL_PIN,100000);  // 必ず選び直す(writeMotionReg参照)
                Wire.beginTransmission(MOTION_BASE_ADDR);
                Wire.write(REG_MOTOR_SPEED_CH1); Wire.write(data[0]);
                bool ok1=(Wire.endTransmission()==0);
                Wire.beginTransmission(MOTION_BASE_ADDR);
                Wire.write(REG_MOTOR_SPEED_CH2); Wire.write(data[1]);
                bool ok2=(Wire.endTransmission()==0);
                if (tofAvailable) { Wire.end(); Wire.begin(tof_sda,tof_scl,100000); tof.setBus(&Wire); }
                ok = ok1 && ok2;
#if DEBUG_UART
                Serial.printf("SET_MOTORS M1=%d(0x%02X) M2=%d(0x%02X) ok=%d\n",
                    (int8_t)data[0],data[0],(int8_t)data[1],data[1],ok);
#endif
                motorsActive=((int8_t)data[0]!=0)||((int8_t)data[1]!=0);
                s_lastCh1 = (int8_t)data[0];
                s_lastCh2 = (int8_t)data[1];
                lastCmdMillis=millis();
            } else ok=false;
            break;
        case CMD_SET_SERVO:
            if(dataLen>=2&&data[0]>=1&&data[0]<=4&&data[1]<=180){
                ok &= writeMotionReg(REG_SERVO_ANGLE_CH1+(data[0]-1),data[1]);
                lastCmdMillis=millis();
            } else ok=false;
            break;
        case CMD_SERVO_DETACH:
            if(dataLen>=1&&data[0]>=1&&data[0]<=4){
                ok &= writeMotionReg(REG_SERVO_ANGLE_CH1+(data[0]-1),0);
                lastCmdMillis=millis();
            } else ok=false;
            break;
        case CMD_STOP_ALL:  stopAllMotors(); lastCmdMillis=millis(); break;
        case CMD_HEARTBEAT: lastCmdMillis=millis(); break;
        default: ok=false; break;
    }
    uint8_t rd[1]={cmd};
    sendResponse(ok?RESP_ACK:RESP_NAK,rd,1);
    if(cmd!=CMD_HEARTBEAT&&cmd!=CMD_SET_MOTORS&&cmd!=CMD_LF_SPEED){ if(ok)playACK(); else playNAK(); }
    else if(!ok) playNAK();
}

// ============================================================================
// パケットパーサ
// ============================================================================
enum ParseState { WAIT_H1,WAIT_H2,WAIT_LEN,WAIT_BODY,WAIT_CRC,WAIT_F1,WAIT_F2 };
static ParseState state=WAIT_H1;
static uint8_t pktLen=0,pktBuf[64],pktIdx=0;

void parseByte(uint8_t b) {
    switch(state){
        case WAIT_H1: state=(b==PKT_HEADER1)?WAIT_H2:WAIT_H1; break;
        case WAIT_H2: state=(b==PKT_HEADER2)?WAIT_LEN:WAIT_H1; break;
        case WAIT_LEN:
            pktLen=b; pktIdx=0;
            state=(pktLen>=2&&pktLen<=(uint8_t)sizeof(pktBuf))?WAIT_BODY:WAIT_H1;
            break;
        case WAIT_BODY:
            pktBuf[pktIdx++]=b;
            if(pktIdx>=pktLen) state=WAIT_CRC;
            break;
        case WAIT_CRC:{
            uint8_t ex=calcCrc8(pktBuf,pktLen);
            state=(b==ex)?WAIT_F1:WAIT_H1; break;
        }
        case WAIT_F1: state=(b==PKT_FOOTER1)?WAIT_F2:WAIT_H1; break;
        case WAIT_F2:
            if(b==PKT_FOOTER2&&pktBuf[0]==INDEX_ID)
                handleCommand(pktBuf[1],&pktBuf[2],pktLen-2);
            state=WAIT_H1; break;
    }
}

// ============================================================================
// setup
// ============================================================================
void setup() {
    auto cfg = M5.config();
    cfg.internal_spk = true;
    M5.begin(cfg);
    M5.Speaker.setVolume(150);

    BridgeSerial.begin(115200, SERIAL_8N1, BRIDGE_RX_PIN, BRIDGE_TX_PIN);

#if DEBUG_UART
    Serial.begin(115200); delay(100);
    Serial.println("=== ATOM VoiceS3R Motion Bridge rev2 ===");

#endif

    // 1. Motion Base 疎通確認 (Wire → G38/G39)
    Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000);
    motionBaseOk = probeMotionBase();
    inaAvailable = probeIna226();   // 電源モニタINA226(0x40)の有無 (Motion Base v1.1+)

    // 2. トライアル: Chain ToF (UARTデイジーチェーン) スキャン。Port B/Port Cどちらでも
    //    動くよう候補ピンを順に試す。
    //    ★VL53L0X/ラインセンサのI2Cスキャンより先に行う: I2C(Wire)の
    //    beginTransmission/endTransmissionはSCL/SDAピンをbit-bangでトグルするため、
    //    Chain ToFのUART RXピンに繋がった候補ピンへ後からI2C探索をかけると、そのパルスが
    //    Chain ToF側STM32のUART受信をノイズとして誤って取り込み、直後のUARTハンドシェイクに
    //    応答しなくなる（framingエラー等で詰まる）ことが実機で確認された。そのためChain ToFの
    //    UARTプロトコル確認(CRC付き, isDeviceConnected)を他のI2Cスキャンより先に行い、
    //    そのピンにI2C探索が触れないようにする。
    for(int i=0; i<CHAIN_NUM_CANDIDATES; i++){
        uint8_t rx=CHAIN_CANDIDATES[i][0], tx=CHAIN_CANDIDATES[i][1];
        chainBus.begin(&ChainUART, 115200, rx, tx);
        delay(30);   // Chain ToF側のSTM32起動待ち
        bool connOk = chainBus.isDeviceConnected(3, 50);
#if DEBUG_UART
        Serial.printf("[dbg] Chain probe RX=G%d TX=G%d connected=%d\n", rx, tx, connOk);
#endif
        if (connOk) {
            chain_rx = rx; chain_tx = tx;
            chainTofAvailable = true;
#if DEBUG_UART
            Serial.printf("Chain ToF found RX=G%d TX=G%d\n", rx, tx);
#endif
            break;
        }
        ChainUART.end();
    }
    // ★Chain ToFのデバイス設定(enum/mode/time)は、この直後ではなく、
    //   VL53L0X/ラインセンサのI2Cスキャンが完了した後にまとめて行う
    //   (下記「Chain ToFデバイス設定」ブロック参照・理由もそちらに記載)。

    /* 3. ToFスキャン（2台対応・型番で自動判別）
     * 0x29 が応答したピンごとに、まず VL53L1X → だめなら VL53L0X の順に init を試し、
     * **成功した方の型としてそのピンに割り当てる**。
     * ★スキャン順ではなくモデルIDで判別するので、どちらのセンサーをどのポートに挿しても
     *   正しく認識する（Port B/C を入れ替えてもファーム修正不要）。
     *   旧実装は「最初に見つかった0x29＝VL53L1X」と決め打ちしており、ポートを
     *   入れ替えると誤認する問題があった（2026-07-28 修正）。
     * ⚠️ 2台とも同じアドレス0x29なので、**必ず別ポート（別ピン）に接続すること**。
     *    同一バスに2台居ると同時にACKして通信が破綻する。
     * 役割: VL53L1X=下段(ピンポン玉の上端が見える高さ) / VL53L0X=上段(玉より高い障害物用) */
    tof.setTimeout(200);
    tof2.setTimeout(200);
    for(int i=0; i<TOF_NUM_CANDIDATES; i++){
        if (tofAvailable && tof2Available) break;          // 2台とも確定したら終了
        uint8_t sda=TOF_CANDIDATES[i][0], scl=TOF_CANDIDATES[i][1];
        if (chainTofAvailable && ((sda==chain_rx&&scl==chain_tx)||(sda==chain_tx&&scl==chain_rx))) continue;
        /* 既に確定したピン（順序違いも含む）は再スキャンしない＝同じセンサーを二重登録しない */
        if (tofAvailable  && ((sda==tof_sda &&scl==tof_scl )||(sda==tof_scl &&scl==tof_sda ))) continue;
        if (tof2Available && ((sda==tof2_sda&&scl==tof2_scl)||(sda==tof2_scl&&scl==tof2_sda))) continue;

        Wire.end();
        Wire.begin(sda, scl, 100000);
        delay(5);
        Wire.beginTransmission(0x29);
        uint8_t tofErr = Wire.endTransmission();
#if DEBUG_UART
        Serial.printf("[dbg] TOF probe SDA=G%d SCL=G%d addr=0x29 err=%d\n", sda, scl, tofErr);
#endif
        if(tofErr != 0) continue;  // 0x29 が居ない

        /* まず VL53L1X として初期化を試す。モデルIDが一致しなければ即falseで返る。 */
        if (!tofAvailable) {
            tof.setBus(&Wire);
            if (tof.init()) {
                tof_sda=sda; tof_scl=scl; tofAvailable=true;
                tofConfigure();
                tof.startContinuous(100);
#if DEBUG_UART
                Serial.printf("VL53L1X(下段) OK SDA=G%d SCL=G%d (continuous)\n",sda,scl);
#endif
                continue;
            }
        }
        /* VL53L1X でなければ VL53L0X として試す */
        if (!tof2Available) {
            tof2.setBus(&Wire);
            if (tof2.init()) {
                tof2_sda=sda; tof2_scl=scl; tof2Available=true;
                tof2.startContinuous(100);
#if DEBUG_UART
                Serial.printf("VL53L0X(上段) OK SDA=G%d SCL=G%d (continuous)\n",sda,scl);
#endif
                continue;
            }
        }
#if DEBUG_UART
        Serial.printf("[dbg] SDA=G%d SCL=G%d に0x29は居るがToFとして初期化できず\n", sda, scl);
#endif
    }

    if(!tofAvailable) {
        // 下段ToF なし → Wire を Motion Base に戻す
        Wire.end();
        Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000);
#if DEBUG_UART
        Serial.println("VL53L1X(下段) not found, Wire→MotionBase");
#endif
    }

    // 4. ラインセンサ(0x49) スキャン: 候補ピンで 0x49 が ACK するピンを探す。
    //    Chain ToF(UART)のピンとは重複できないため除外するが、ToF(I2C, 0x29)のピンは
    //    除外しない。Motion Base Port B/Port C は同一I2Cバスをパラレルに配線している
    //    構成があり、ToFとラインセンサが同じSDA/SCLペア上に共存しうる
    //    （I2Cはアドレスで区別されるバスなので、別デバイスがACKしても問題ない）。
    //    2026-07-28: ラインセンサ基板をPort B、ToFをPort Cに接続した構成で、両方が
    //    同一ピン(G5/G6)に存在するのに旧除外ロジックでラインセンサが検出できなかった実機不具合を修正。
    for(int i=0; i<LINE_NUM_CANDIDATES; i++){
        uint8_t sda=LINE_CANDIDATES[i][0], scl=LINE_CANDIDATES[i][1];
        if (chainTofAvailable && ((sda==chain_rx&&scl==chain_tx)||(sda==chain_tx&&scl==chain_rx))) continue;
        Wire.end();
        Wire.begin(sda, scl, 100000);
        delay(5);
        Wire.beginTransmission(LINE_I2C_ADDR);
        uint8_t lineErr = Wire.endTransmission();
#if DEBUG_UART
        Serial.printf("[dbg] LINE probe SDA=G%d SCL=G%d addr=0x49 err=%d\n", sda, scl, lineErr);
#endif
        if(lineErr == 0){
            line_sda=sda; line_scl=scl; lineAvailable=true;
#if DEBUG_UART
            Serial.printf("LINE(0x49) found SDA=G%d SCL=G%d\n", sda, scl);
#endif
            break;
        }
    }
#if DEBUG_UART
    if (!tof2Available) Serial.println("[dbg] 上段ToF(VL53L0X)なし（別ポートに接続されているか確認）");
#endif

    // Wire を元に戻す（ToF固定 or Motion Base）
    Wire.end();
    if(tofAvailable) { Wire.begin(tof_sda, tof_scl, 100000); tof.setBus(&Wire); }
    else             { Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000); }

    // ===== Chain ToFデバイス設定 =====
    // ★VL53L0X/ラインセンサのI2C(Wire)スキャンが完了した"後"に行う。
    //   Chain ToF検出直後にUART2(ChainUART)へ enum/setMeasureMode 等を送っても、
    //   その後で他候補ピンに対しWire.end()/begin()を何度も繰り返すI2Cスキャンが走ると、
    //   ChainUART自体のピンとは重複していないにもかかわらず、以降のgetToFDistance()/
    //   getToFMeasureCompleteFlag()が原因不明のタイムアウトを起こし続ける現象が実機で
    //   確認された（ESP32-S3のペリフェラル/GPIOマトリクス関連の何らかの副作用と推測）。
    //   対策として、全I2Cスキャンが終わってから ChainUART を一度クリーンに再初期化し、
    //   その後で初めてデバイス設定(enum/getDeviceType/setMeasureMode/setMeasureTime)を
    //   行う。この順序で実機検証済み(distance値が継続して正常取得できることを確認)。
    if (chainTofAvailable) {
        ChainUART.end();
        delay(20);
        chainBus.begin(&ChainUART, 115200, chain_rx, chain_tx);
        delay(30);

        uint16_t chainDevNum = 0;
        chain_status_t enumSt = chainBus.getDeviceNum(&chainDevNum, 200);
#if DEBUG_UART
        Serial.printf("[dbg] Chain enum status=%d deviceNum=%u\n", (int)enumSt, chainDevNum);
#endif
        chain_device_type_t chainDevType;
        chain_status_t typeSt = chainBus.getDeviceType(1, &chainDevType, 200);
#if DEBUG_UART
        Serial.printf("[dbg] Chain getDeviceType(id=1) status=%d type=0x%04X (TOF=0x0005)\n",
                      (int)typeSt, (unsigned)chainDevType);
#endif
        // 連続測定モードに設定しないと getToFDistance() が値を返さない
        // (公式ToF_Example/Continuous.ino準拠。デフォルトはSINGLE測定で明示トリガが必要なため)。
        uint8_t chainOpStatus = 0;
        chain_status_t modeSt = chainBus.setToFMeasureMode(1, CHAIN_TOF_MODE_CONTINUOUS, &chainOpStatus, 200);
#if DEBUG_UART
        Serial.printf("[dbg] Chain setMeasureMode(CONTINUOUS) status=%d opStatus=%d\n", (int)modeSt, chainOpStatus);
#endif
        // 測定周期(ms)も明示設定する(公式サンプル準拠)。
        uint8_t chainTimeStatus = 0;
        chain_status_t timeSt = chainBus.setToFMeasureTime(1, 33, &chainTimeStatus, 200);
#if DEBUG_UART
        Serial.printf("[dbg] Chain setMeasureTime(33ms) status=%d opStatus=%d\n", (int)timeSt, chainTimeStatus);
#endif
        // ★setToFMeasureStatus(START)は呼ばない: 公式ToF_Example/Continuous.ino準拠
        //   (CONTINUOUSモードではSTART不要)。
    }

#if DEBUG_UART
    Serial.printf("motionBaseOk=%d tofAvailable=%d tof2Available=%d lineAvailable=%d chainTofAvailable=%d\n",
                  motionBaseOk,tofAvailable,tof2Available,lineAvailable,chainTofAvailable);
#endif

    if(motionBaseOk){ playMotionBaseOK(); } else { playMotionBaseNG(); }
    if(tofAvailable){ M5.Speaker.tone(2000,80); delay(120); }
    playStartupChime();

    lastCmdMillis=millis();
}

// ============================================================================
// loop
// ============================================================================
void loop() {
    M5.update();
    while(BridgeSerial.available()){
        parseByte((uint8_t)BridgeSerial.read());
    }
    tofGuardCheck();     // ★B-1安全ガード最優先（LF/RC/AI駆動のいずれも上書きして停止させうる）
    if (lf_on) {
        lfCycle();   // オンボード制御ループ (~125Hz)。内部でウォッチドッグ抑止
    } else if(motorsActive&&(millis()-lastCmdMillis>WATCHDOG_MS)){
        stopAllMotors();
        playWatchdogFired();
    }
}
