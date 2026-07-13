/*
 * ATOM VoiceS3R Motion Bridge (2026-06-21 rev2)
 * ============================================================================
 * Wire 管理方針:
 *   tofAvailable=true の場合: Wire を VL53L0X ピン (G6/G5) に固定し連続測距。
 *   Motion Base への I2C アクセス時のみ一時的に G38/G39 へ切り替え→即戻す。
 *   これにより GET_TOF ごとの Wire 切り替えを廃止し安定性を向上。
 *
 *   tofAvailable=false の場合: Wire を G38/G39 (Motion Base) に固定（従来通り）。
 * ============================================================================
 */

#include <M5Unified.h>
#include <Wire.h>
#include <VL53L0X.h>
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

#define LINE_I2C_ADDR     0x49   // ラインセンサ I2Cアドレス（Motion Baseと同じ G38/G39 バス）

#define RESP_ACK 0x06
#define RESP_NAK 0x15
#define WATCHDOG_MS 500UL
#define DEBUG_UART 1   // ★B-1 PoC計測のため一時的に有効化（ガード反応時間をSerialログで実測するため）

// ===== B-1: ToF安全ガード =====
// D_MIN=150mmはB-1実測で確定した凍結値（最大コースト距離23mm×安全係数2以上）。
// ダッシュボードから有効/無効・距離を変更できるようランタイム変数化。
// 起動時は必ず安全側(有効・150mm)に初期化し、無効化状態は電源断で引き継がない。
#define TOF_GUARD_D_MIN_DEFAULT_MM   150
static bool     s_guardEnabled = true;
static uint16_t s_guardDMinMm  = TOF_GUARD_D_MIN_DEFAULT_MM;
#define TOF_GUARD_POLL_MS    100   // VL53L0Xの連続測距更新周期(100ms)に合わせる

// ===== VL53L0X =====
static const uint8_t TOF_CANDIDATES[][2] = {
    {7,8},{8,7},{5,6},{6,5},{3,4},{4,3}
};
static const int TOF_NUM_CANDIDATES = sizeof(TOF_CANDIDATES) / sizeof(TOF_CANDIDATES[0]);

VL53L0X tof;
bool    tofAvailable = false;
uint8_t tof_sda = 0, tof_scl = 0;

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
// tofAvailable=false の場合: Wire はすでに G38/G39 を向いている
// ============================================================================
bool writeMotionReg(uint8_t reg, uint8_t val) {
    if (tofAvailable) {
        Wire.end();
        Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000);
    }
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
// VL53L0X を連続モードで再初期化（Wire はすでに ToF ピンを向いている前提）
// tof.init() は ~300ms かかるため 5秒に1回だけ実行する
static unsigned long lastReinitMs = 0;

static bool tofReinit() {
    unsigned long now = millis();
    if (now - lastReinitMs < 5000) return false;  // 5秒クールダウン
    lastReinitMs = now;
    tof.setBus(&Wire);
    if (!tof.init()) return false;
    tof.startContinuous(100);
    return true;
}

void handleGetTof() {
    uint16_t dist = 0xFFFF;
    if (tofAvailable) {
        uint16_t raw = tof.readRangeContinuousMillimeters();
        if (tof.timeoutOccurred()) {
            // Wire 切り替え後にセンサーが連続モードを失った場合のみ再初期化
            // (5秒クールダウン付き: 毎回 tof.init() を呼ばないため loop() がブロックされない)
            Wire.end();
            Wire.begin(tof_sda, tof_scl, 100000);
            if (tofReinit()) {
                raw = tof.readRangeContinuousMillimeters();
                if (!tof.timeoutOccurred()) dist = raw;
            }
        } else {
            dist = raw;
        }
    }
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
        if (!found) {
            lf_state = 2; lf_lostSince = now;   // → SEARCH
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
        int T = (lf_baseL + lf_baseR) / 2;
        if (T < 50) T = 50;
        if (T > 75) T = 75;
        // 内輪後転・外輪前転の超信地旋回（競技機の定石）
        lfWriteMotors(lf_dir > 0 ?  T : -T,
                      lf_dir > 0 ? -T :  T);
        if (found && fabsf(pos) < 0.7f) {
            lf_state = 0; lf_posF = pos; lf_prevPosF = pos; lf_lostSince = 0;
        } else if (!found) {
            if (lf_lostSince == 0) lf_lostSince = now;
            else if (now - lf_lostSince > 2000) lfStop();
        } else {
            lf_lostSince = 0;
        }
    }
    else if (lf_state == 2) {                   // === SEARCH (再捕捉旋回) ===
        int T = 60;
        lfWriteMotors(lf_dir > 0 ?  T : -T,
                      lf_dir > 0 ? -T :  T);
        if (found) {
            lf_state = 0; lf_posF = pos; lf_prevPosF = pos; lf_lostSince = 0;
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
// 2026-07実機テストで判明: 修正前は後退中も止まってしまい、障害物に接近後は
// 一切動けなくなる不具合があったため、方向判定を追加した。
// TOF_GUARD_POLL_MS(100ms)間隔でのみ実センサー読み取りを行い、
// loop()/lfCycle()の周期を阻害しない。
// ============================================================================
static unsigned long lastGuardPollMs = 0;
static bool guardActive = false;
uint16_t lastToFmm = 0xFFFF;

static void tofGuardCheck() {
    if (!tofAvailable) return;
    unsigned long now = millis();
    if (now - lastGuardPollMs < TOF_GUARD_POLL_MS) return;
    lastGuardPollMs = now;

    // LF中はWireがラインセンサーバスにいる可能性が高いため一時的にToFピンへ切替
    bool needSwitch = lf_on;
    if (needSwitch) { Wire.end(); Wire.begin(tof_sda, tof_scl, 100000); tof.setBus(&Wire); }

    uint16_t d = tof.readRangeContinuousMillimeters();
    bool timedOut = tof.timeoutOccurred();

    if (needSwitch) { Wire.end(); Wire.begin(line_sda, line_scl, 100000); }

    if (timedOut) return;   // 読み取り失敗時は判定しない(誤停止よりも既存動作を優先)
    lastToFmm = d;           // 無効化中もテレメトリ用に距離は更新し続ける

    if (!s_guardEnabled) { guardActive = false; return; }   // ダッシュボードから無効化された場合は判定自体をスキップ

    bool obstacleNear = (d < s_guardDMinMm);
    bool driving = motorsActive || lf_on;
    /* CH1(前進時は負)/CH2(前進時は正)の極性規約より、ch2-ch1が正なら前進バイアス。
     * わずかなノイズ・信地旋回時のオフセットを無視するため閾値5を設ける。 */
    bool movingForward = ((int)s_lastCh2 - (int)s_lastCh1) > 5;

    if (obstacleNear && driving && movingForward) {
        if (!guardActive) {
#if DEBUG_UART
            Serial.printf("[GUARD] TRIP t=%lu d=%u D_MIN=%u\n", now, d, s_guardDMinMm);
#endif
            if (!speakPhrase(1)) playGuardTripped();   // 「まえが、ちかいです。とまります。」／失敗時はビープにフォールバック
        }
        guardActive = true;
        stopAllMotors();
        if (lf_on) { lf_on = false; lf_state = 0; motorsActive = false; }
    } else {
#if DEBUG_UART
        if (guardActive) Serial.printf("[GUARD] CLEAR t=%lu d=%u\n", now, d);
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
         * 継承されず必ず有効・150mmに戻る(グローバル初期値のまま)。 */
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
                } else if (!newOn && lf_on) {
                    lfStop();
                }
                lastCmdMillis = millis();
            } else ok = false;
            break;
        case CMD_SET_MOTORS:
            if(dataLen>=2){
                /* Wire 切り替えを1回にまとめて両モーターを書く（4回→2回に削減） */
                if (tofAvailable) { Wire.end(); Wire.begin(MOTION_SDA_PIN,MOTION_SCL_PIN,100000); }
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

    // 3. VL53L0X スキャン: 見つかったら Wire をそこに固定し連続測距開始。
    //    Chain ToFで確定済みのピンは除外する。
    tof.setTimeout(200);
    for(int i=0; i<TOF_NUM_CANDIDATES; i++){
        uint8_t sda=TOF_CANDIDATES[i][0], scl=TOF_CANDIDATES[i][1];
        if (chainTofAvailable && ((sda==chain_rx&&scl==chain_tx)||(sda==chain_tx&&scl==chain_rx))) continue;
        Wire.end();
        Wire.begin(sda, scl, 100000);
        delay(5);
        Wire.beginTransmission(0x29);
        uint8_t tofErr = Wire.endTransmission();
#if DEBUG_UART
        Serial.printf("[dbg] TOF probe SDA=G%d SCL=G%d addr=0x29 err=%d\n", sda, scl, tofErr);
#endif
        if(tofErr != 0) continue;  // not found, try next
        tof.setBus(&Wire);
        if(tof.init()){
            tof_sda=sda; tof_scl=scl; tofAvailable=true;
            tof.startContinuous(100);  // 100ms 周期の連続測距
            // Wire はここで G6/G5 に固定（以降は Motion Base 操作時のみ一時切替）
#if DEBUG_UART
            Serial.printf("VL53L0X OK SDA=G%d SCL=G%d (continuous)\n",sda,scl);
#endif
            break;
        }
    }

    if(!tofAvailable) {
        // VL53L0X なし → Wire を Motion Base に戻す
        Wire.end();
        Wire.begin(MOTION_SDA_PIN, MOTION_SCL_PIN, 100000);
#if DEBUG_UART
        Serial.println("VL53L0X not found, Wire→MotionBase");
#endif
    }

    // 4. ラインセンサ(0x49) スキャン: 候補ピンで 0x49 が ACK するピンを探す。
    //    Chain ToF/VL53L0Xで確定済みのピンは除外する。
    for(int i=0; i<LINE_NUM_CANDIDATES; i++){
        uint8_t sda=LINE_CANDIDATES[i][0], scl=LINE_CANDIDATES[i][1];
        if (chainTofAvailable && ((sda==chain_rx&&scl==chain_tx)||(sda==chain_tx&&scl==chain_rx))) continue;
        if (tofAvailable && ((sda==tof_sda&&scl==tof_scl)||(sda==tof_scl&&scl==tof_sda))) continue;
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
    Serial.printf("motionBaseOk=%d tofAvailable=%d lineAvailable=%d chainTofAvailable=%d\n",
                  motionBaseOk,tofAvailable,lineAvailable,chainTofAvailable);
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
