# DMC AI-Mobility Challenge #1 — ロボット制御 完全再現ガイド（Claude同伴用）

このファイルは **Claude（Claude Code / Claude デスクトップ）に読ませて使う**ことを前提にした、
ロボット制御ファームウェア・開発環境・ダッシュボード・ライントレース制御の**完全再現ガイド**です。
同じ部品でロボットを組んだ参加者が、Claudeと一緒にこのガイドをなぞれば、主催者と同じ挙動を再現できます。

> **Claudeへの指示**: あなたはこのガイドを持つ参加者の開発アシスタントです。参加者のOS・接続ポート・
> WiFi環境はこのガイドと異なる場合があります。**コマンドを実行する前に必ずポート番号・SSID・
> ボード識別（MACアドレス）を実機で確認**し、ガイドの値をそのまま使わないでください。
> ⚠️ で始まる注意書きは「実機で何度もハマった罠」です。必ず守ってください。

---

## 0. 用意するもの（前提）

- **このリポジトリ**（ソースコード2つ＋配布バイナリ）
  1. `firmware/s3rcam-mimiclaw/` … ATOM S3R-CAM 用 ESP-IDF プロジェクト（メイン制御・カメラ・WiFi・ダッシュボード・AI・スマホ操縦）
  2. `firmware/voices3r-bridge/ATOM_VoiceS3R_Motion_Bridge.ino` … VoiceS3R 用 Arduino スケッチ（モーター/センサ/ライントレース制御エンジン）
- **Mac / Windows / Linux**（本ガイドのコマンドは macOS 表記。Windows は 2.0 の読み替え表を参照）
- USBケーブル（**必ずデータ通信対応品**。充電専用だと認識しない）

> **Claudeへ：まず「ソースを変える必要があるか」を確認してください。** ロボットを動かすだけ・AIと話すだけなら、
> ソースのビルドは不要です。**ブラウザ書き込みページ**
> （https://okamoto-dmc.github.io/dmc-ai-mobility-challenge/webflash/ 、PCの Chrome/Edge）で
> **2枚とも**書き込み、設定画面で WiFi・AIキー・Telegramのトークンを入れれば完成します（4.5 参照）。
> 本ガイドの 2章以降のビルド手順は、**ファームを改造したい人向け**です。

---

## 1. ハードウェア構成

| 部品 | 型番 | 役割 |
|---|---|---|
| メインボード | **M5Stack ATOM S3R-CAM**（ESP32-S3、カメラ **GC0308** VGA） | WiFi/ダッシュボード/カメラ/AI/スマホ操縦 |
| ブリッジ/制御 | **M5Stack ATOM VoiceS3R (EchoS3R)** (ESP32-S3) | モーター/サーボ/ToF/ラインセンサ制御＋**ライントレース制御(125Hz)** |
| モーター基板 | **Atomic Motion Base v1.1+** (I2C 0x38, INA226電源モニタ内蔵) | DCモーター2ch＋サーボ4ch＋電圧監視 |
| アンテナ台座 | **Atomic ToChain Base** | ★S3R-CAMのアンテナ用グランドプレーン（WiFi安定に必須） |
| 測距（下段） | **VL53L1X**（M5Stack ToFユニット, I2C 0x29） | 表示用。ピンポン玉の上端が見える高さ |
| 測距（上段） | **VL53L0X**（I2C 0x29） | **障害物停止（安全ガード）の判定用**。玉より高い位置を見る |
| ラインセンサ | 自作4ch（**ADS1015 @0x49** + ITR9909×4） | Motion Base Port C |

### 配線
```
ATOM S3R-CAM Port A (G1=TX, G2=RX) ── Groveケーブル ── ATOM VoiceS3R Port A (G1=RX, G2=TX)
   → UART 115200 8N1 で独自ブリッジプロトコル通信

VoiceS3R 内部I2C (Wire, G38/G39) を時分割で共有:
   - Atomic Motion Base (0x38) … モーター/サーボ
   - INA226 (0x40) … バッテリー電圧
   - ラインセンサ ADS1015 (0x49) … Port C

ToF 2台は、起動時に候補ピンを自動スキャンして見つける（VL53L1X→下段、VL53L0X→上段と種類で判別）:
   - ⚠️ 2台とも同じアドレス 0x29 なので、**必ず別のGroveポートにつなぐ**（同じバスに2台だと通信が破綻）
   - 片方だけでも動く。上段が無いときは、下段で安全ガードを続ける
```

> ⚠️ **カメラは GC0308 版専用**です。旧 M12 版（OV3660）のコードは撤去済みで、M12版では映像を確認していません。
> ⚠️ **取り付けは上下逆さ**が前提（上下=センサーの vflip、左右=ソフトウェア反転。`camera_driver.c`）。

### ラインセンサ仕様（重要）
- ADS1015(12bit ADC 0x49) に IR反射センサ ITR9909×4。進行方向**左からH1/H2/H3/H4**、ピッチ12mm均等
- ADCチャンネル対応: `[ch0,ch1,ch2,ch3] = [H4,H3,H2,H1]`（左右逆順）
- 生値: **黒線 10〜15 / 白紙 100〜110**。20mm黒ラインをH2-H3間に置いた状態が「中央」
- センサ高さは床上3〜5mm推奨（車軸から40〜60mm前方）

---

## 2. 開発環境のセットアップ

### 2.0 OS別の要点（Windows/Mac/Linux）

本ガイドのコマンド例は **macOS/Linux（bash）** 表記です。Windowsは以下に読み替えてください。
Claudeは参加者のOSを確認し、適切な方に翻訳して案内すること。

| 項目 | macOS / Linux | Windows |
|---|---|---|
| ポート名 | `/dev/cu.usbmodem…` / `/dev/ttyACM0` | `COM3` 等（デバイスマネージャーで確認） |
| ESP-IDF有効化 | `source ~/esp/esp-idf/export.sh` | 「ESP-IDF PowerShell/CMD」を使う or `export.bat` |
| ESP-IDF導入 | `install.sh esp32s3` | **公式Windowsインストーラ** |
| Arduino CLIパス | `/Applications/Arduino IDE.app/…/arduino-cli` | `%LOCALAPPDATA%\Programs\arduino-ide\…\arduino-cli.exe`（GUIのIDEでも可） |
| python | `python3` | `python` |
| ボード識別スクリプト | `scripts/flash.sh` | `scripts/flash.ps1`（PowerShell） |

> 🪟 **どのOSでも最速なのは「ブラウザ書き込み」**（Chrome/Edgeでツールチェイン不要・ドライバ不要）。
> 開発環境を作らずに、AIとの会話・スマホ操縦まで使えます。ソースからのビルド（本章）は**改造する場合のみ**でOK。

### 2.1 ESP-IDF v5.5（S3R-CAM 用）
```bash
mkdir -p ~/esp && cd ~/esp
git clone -b v5.5 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32s3
# 毎ターミナルで有効化:
source ~/esp/esp-idf/export.sh
```

### 2.2 Arduino CLI + ESP32 コア（VoiceS3R 用）
```bash
# Arduino IDE 2.x をインストールすると arduino-cli が同梱される（下記パスは macOS 例）
ARDUINO_CLI="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
"$ARDUINO_CLI" core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
"$ARDUINO_CLI" core install esp32:esp32 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
# 必要ライブラリ:
"$ARDUINO_CLI" lib install "M5Unified"
"$ARDUINO_CLI" lib install "VL53L1X"   # Pololu 製。下段ToF用（VL53L0X用ライブラリでは init() が通らない）
"$ARDUINO_CLI" lib install "VL53L0X"   # Pololu 製。上段ToF用（手動bringupは失敗するのでこのライブラリを使う）
"$ARDUINO_CLI" lib install "M5Chain"   # トライアル機能（Chain ToF）用。ビルドに必要
```
- FQBN: `esp32:esp32:m5stack_atoms3`

### 2.3 依存コンポーネント（mimiclaw 側）
`firmware/s3rcam-mimiclaw/main/idf_component.yml` に記載。`idf.py build` 時に自動取得される。
- `espressif/esp32-camera`（カメラ）
- `espressif/esp_new_jpeg`（ストリーム用のJPEGエンコーダ。GC0308はハードウェアJPEG非対応のため）
- `espressif/esp_jpeg`（先読み用JPEGデコード。上の依存として自動で入る）
- `espressif/esp_websocket_client` … ⚠️ **`">=1.0.0,<1.4.0"` に制約**（v1.4.0+ は IDF v5.5 の
  tcp_transport と非互換で `esp_transport_ws_get_redir_uri` 未定義エラーになる）

---

## 3. ファームウェアの構造

### 3.1 二層アーキテクチャ（最重要の設計思想）
```
[S3R-CAM: mimiclaw]  WiFi/カメラ/ダッシュボード/AI/上位指令
      │  UART独自プロトコル (Port A, 115200)
      ▼
[VoiceS3R: bridge]   センサ/モーターに直結。ライントレース制御ループ(125Hz)を実行
```
**制御ループはVoiceS3R側にある。** センサ(ADS1015)もモーター(Motion Base)もVoiceS3RのI2C直結
のため、上位(S3R-CAM)で制御するとUART往復15-20msで実効30Hzに落ち急カーブに追従できない。
オンボード化で8ms周期(125Hz)を実現している。

### 3.2 UARTブリッジ プロトコル
```
送信: AA 55 LEN 01 CMD [DATA...] CRC8 55 AA   (LEN=INDEX_ID+CMD+DATAのバイト数, CRC8=それらの総和)
応答: AA 55 LEN 01 ACK(06)|NAK(15) [DATA...] CRC8 55 AA
```
> S3R-CAM 側は応答を 500ms 待ち、最大3回送り直す。**VoiceS3R が応答しないと、1命令に約1.5秒かかる**
> （スマホ操縦がカクカクする・センサー値が全部出ない、の典型原因。8章参照）。
| CMD | 名称 | 用途 |
|---|---|---|
| 0x60 | SET_MOTORS | [m1,m2] int8。前進=reg0x20へ負/reg0x21へ正 |
| 0x61 / 0x62 | SET_SERVO / SERVO_DETACH | サーボ角/デタッチ |
| 0x63 / 0xFD | STOP_ALL / HEARTBEAT | 停止/疎通 |
| 0xFE / 0xFC | GET_TOF / GET_LINE | ToF距離 / ライン4ch生値 |
| 0xFA / 0xF9 | LF_CTRL / LF_STATE | ライントレース ON/OFF+パラメータ / 状態取得 |
| 0xF8 | LF_SPEED | カメラ先読み速度スケール% |
| 0xF7 | GET_VBAT | INA226バッテリー電圧mV |
| 0xF6 | SPEAK | 定型フレーズの発話 |
| 0xF5 / 0xF4 | SET_GUARD / GET_GUARD | 安全ガードの有効/無効・停止距離mm / 状態取得 |
| 0xF3 | GET_CHAIN_TOF | Chain ToF 距離（トライアル。イベントでは未採用） |
| 0xF2 | GET_TOF2 | 上段ToF（VL53L0X）距離 |

> 距離の応答は `0xFFFF`=センサーが見つからない、`0xFFFE`=前に何もない（範囲外）。
> ダッシュボードではそれぞれ `---` と `***` で表示される。

### 3.3 mimiclaw 主要ファイル（`firmware/s3rcam-mimiclaw/` 以下）
```
main/mimi.c                       初期化シーケンス（電源3回で設定画面を出す処理もここ）
main/wifi/wifi_manager.c          WiFi(PS_NONE/TX最大/11b/g/n)
main/onboard/                     初回設定用アクセスポイント（MimiClaw-XXXX）と設定画面
main/camera/camera_driver.c       GC0308(XCLK 24MHz/YUV422→esp_new_jpeg/上下vflip+ソフト左右反転)
main/web/cam_stream_server.c      MJPEGストリーム(port81/25fpsペーシング//perf で内訳)
main/web/dashboard_server.c       ダッシュボード(port80/RC/LF/カメラ/電池/安全ガード/ログ)
main/web/rc_server.c, rc_page.html スマホ操縦 /rc（HTTP:80 と HTTPS:443）
main/web/rc_cert.c, rc_identity.c HTTPSの鍵と証明書をロボットごとに作り、NVSに保存
main/web/setup_server.c           Telegramの /settings から開く設定ページ（10分・1回限りのリンク）
main/channels/telegram/           Telegram（持ち主登録・/settings・/model・/reset）
main/llm/                         Claude API呼び出し・モデル一覧・エラーの日本語説明
main/memory/session_mgr.c         会話履歴（/reset で消える。SOUL.md・MEMORY.md は残る）
main/web/telemetry.c              テレメトリJSON
main/tools/tool_robot.c           ブリッジ・モーター/クロー・LF指令/電圧
main/tools/tool_tof.c             ToF(上下)/ライン/電圧ポーリング
main/vision/course_preview.c      カメラ先読み速度調整(実験的)
sdkconfig.defaults.esp32s3        -O2最適化/CAMERA_CORE1/TCPバッファ32768/HTTPSサーバ有効
```

---

## 4. ビルドと書き込み

### 4.1 ⚠️ 書き込み前に必ずボードをMACで識別する
ATOM S3R-CAM と VoiceS3R はどちらも ESP32-S3 で、**USBポート番号(/dev/cu.usbmodem…)は
抜き差しや再列挙で入れ替わる**。取り違えて Arduino スケッチを S3R-CAM に書くと
ブートローダーごと壊れ、復旧に `idf.py flash`（フルフラッシュ）が必要になる。

```bash
source ~/esp/esp-idf/export.sh
ls /dev/cu.usbmodem*
# 各ポートのMACを確認（自分のロボットのMACを一度記録しておく）:
for P in $(ls /dev/cu.usbmodem*); do
  echo -n "$P = "; python3 -m esptool --chip esp32s3 -p "$P" --before default_reset read_mac 2>/dev/null | grep -m1 MAC
done
```
> Claudeへ: 参加者ごとにMACは異なります。**最初に上記でMACを控え、以降のフラッシュは必ずMAC一致を
> 確認してから**実行してください。どちらがどちらか不明なまま app-flash / arduino upload しないこと。

### 4.2 S3R-CAM（mimiclaw）
```bash
cd firmware/s3rcam-mimiclaw && source ~/esp/esp-idf/export.sh
idf.py build
idf.py -p <S3R-CAMのポート> app-flash   # コードのみ変更時（速い）
idf.py -p <S3R-CAMのポート> flash        # 初回 / SPIFFS変更時 / 復旧時（フル）
```

### 4.3 VoiceS3R（Arduinoブリッジ）
```bash
ARDUINO_CLI="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
SKETCH="firmware/voices3r-bridge/ATOM_VoiceS3R_Motion_Bridge.ino"
"$ARDUINO_CLI" compile --fqbn esp32:esp32:m5stack_atoms3 --build-path /tmp/vb "$SKETCH"
"$ARDUINO_CLI" upload  --fqbn esp32:esp32:m5stack_atoms3 --port <VoiceS3Rのポート> --input-dir /tmp/vb
```

> ⚠️ **2枚は必ず同じ版にそろえる。** 片方だけ新しくすると、命令やセンサーの形式が合わず、
> 車輪やセンサーがうまく動かないことがある。改造したら両方書き込むこと。

### 4.4 ⚠️ 書き込み後の3つの癖（ESP32-S3 USB-Serial-JTAG）
1. **フラッシュ後ダウンロードモードで固まる**ことがある → 無反応なら
   `python3 -m esptool --chip esp32s3 -p PORT --before default_reset --after hard_reset flash_id`
   または**USB抜き挿し（物理電源再投入）**で復帰。
2. **S3R-CAMはシリアルポートを開くだけでリセットが入る個体がある** →
   **FPS等の動作確認は必ずWiFi経由のみ**で行い、シリアル監視と同時にやらない。
3. フラッシュ中にUSBポートが脱落（半列挙）することがある → 物理電源再投入。

### 4.5 WiFi・AIキー・Telegramの設定（ビルド不要）
配布バイナリには秘密情報が入っていない。設定はロボットの中（NVS）に保存される。

1. **初回**: S3R-CAM を起動すると、設定用アクセスポイント **`MimiClaw-XXXX`**（XXXXは1台ごとに違う）が出る。
   スマホでつなぎ、設定画面で **自分のWiFi（2.4GHzのみ）・AIキー・Telegramのボット用トークン** を入れて保存
2. Telegramでボットの「開始」を押すと、**最初に押した人が持ち主として登録**され、ダッシュボードと `/rc` のアドレスが返る
3. **あとから直す**: Telegramで `/settings` → 届いたリンク（10分・1回限り）から設定ページを開く
   - ⚠️ **iPhone は Telegram の中で開くと真っ白になる**。リンクをコピーして Safari で開く
   - 自己署名の証明書なので警告が出る（iPhone:「詳細を表示」→「このWebサイトを閲覧」、Android:「詳細設定」→「…にアクセスする（安全ではありません）」）
4. **Telegramが使えないとき**: 電源を「入れて3秒待って切る」を2回、3回目は入れたまま → 設定用アクセスポイントがもう一度出る
5. トークンを変えると持ち主の登録は消えるので、新しいボットで「開始」を押し直す

| Telegramコマンド | 内容 |
|---|---|
| `/settings` | 設定ページのリンク＋ダッシュボードのアドレス（**IPアドレスを知る最短手段**） |
| `/model` | AIモデルを一覧から選ぶ（既定は `claude-haiku-5-5`） |
| `/reset` | 会話の履歴を消す（`SOUL.md`・`MEMORY.md` は残る。電源を切っても履歴は消えない） |

- **1台につきボットは1つ。** 同じトークンを2台に入れると動かない（間違えたら上の4で入れ直す）
- ソースからビルドする場合は `main/mimi_secrets.h`（`.gitignore` 済み）にも書けるが、**絶対にコミットしない**
- 書き込み直しても WiFi・キー・トークンは残る（ブラウザ書き込みで「Erase device」にチェックを入れない限り）。
  ただし **SPIFFS（`SOUL.md`・`MEMORY.md`・会話）は最初の状態に戻る**

### 4.6 スマホ操縦（/rc）
スマホ/PCのブラウザで `http://<IP>/rc`（キー・タッチ）または **`https://<IP>/rc`（傾き操作も可）**。
- 傾き操作はブラウザの仕様で HTTPS 必須。**HTTPS の鍵と証明書はロボットごとに初回起動時に作る**
  （共通の鍵はリポジトリにも配布バイナリにも無い）。警告はロボットごとに最初の1回、IPが変わったら再度出る
- 失敗安全: 操作が 350ms 途切れると自動停止。画面が隠れる・ページを離れると即停止
- 同じWiFiに複数台あっても、アドレスと名前（`MimiClaw-XXXX`）で区別できる

### 4.7 安全ガード（障害物で止まる）
- VoiceS3R 側で判定。**上段ToF**（無ければ下段）が **停止距離（既定 90mm）** 未満のとき、**前進だけ**を止める（後退・旋回はできる）
- ダッシュボードの「安全ガード」で ON/OFF と停止距離を変えられる。**電源を入れ直すと ON・90mm に戻る**
- 停止までの距離は機体・速度・クローの形で変わる。改造したら、箱などに向けて実際に止まる位置を測ること

---

## 5. ライントレース制御（競技のコア）

### 5.1 アルゴリズム（VoiceS3R上・125Hz・状態機械）
1. **ADS1015を3300SPSで4ch高速読み**（~5ms）→ 8ms周期
2. **自動キャリブレーション**: 各chの黒/白を走行中に学習し黒さを0-100に正規化（個体差・環境光吸収）
3. **加重重心**でライン位置 `pos ∈ [-3,+3]`（位置重み H1=-3,H2=-1,H3=+1,H4=+3）
4. **3状態の状態機械**（PID単独は45°超カーブで必ず外れるため状態分離が必須）:

| 状態 | 動作 | 遷移 |
|---|---|---|
| FOLLOW | PD制御 `steer=kp·pos+kd·Δpos`＋カーブ減速 | \|pos\|>2.1 or 外側センサ支配→PIVOT / ライン消失→SEARCH |
| PIVOT | **信地旋回**（内輪後転・外輪前転）で急カーブを回頭 | \|pos\|<0.7で FOLLOW復帰 / 消失2秒で停止 |
| SEARCH | 最後に見えた側へ旋回して再捕捉 | 発見→FOLLOW / 2秒→自動停止+OFF |

5. **安全**: RC操作(手動)受信でLF自動解除（ダッシュボードの■が緊急停止）

### 5.2 チューニング（ダッシュボードからライブ調整）
| パラメータ | 効果・調整指針 |
|---|---|
| 左PWM/右PWM | 直進速度。まっすぐ走らない時は左右差で調整（遅れて曲がる側を上げる） |
| 操舵ゲイン(4-40) | 大=キビキビ。急カーブ曲がれない→上げる / 蛇行→下げる |
| （.ino内）kd, カーブ減速率, PIVOT閾値, 信地旋回速度 | 高速化の詰めに使う |

**手順**: ①低速(PWM50)で完走 → ②左右差で直進性確保 → ③PWMを上げる → ④振動したらゲイン下げ →
⑤急カーブで膨らむならPIVOT閾値を下げる。詳細は設計思想を別紙「カメラ先読みライントレース設計ガイド」参照。

### 5.3 カメラ先読み速度調整（実験的・デフォルトOFF）
カメラ画像から前方コース形状を解析し、直進で加速/カーブ手前で減速。多重フェイルセーフで
「不明時は100%=純ライントレース」に必ず戻る設計。うまく決まらない時はOFFで従来制御に完全復帰。

---

## 6. ダッシュボード（http://\<IP\>/）

| 機能 | 内容 |
|---|---|
| ヘッダー | タイトル＋**バッテリー電圧**（セル数自動判定・緑/黄/赤）＋WS接続●＋RSSI/Heap＋スマホRCへのリンク |
| カメラ | MJPEG表示（自動再接続付き）・解像度(QVGA 25fps/CIF 19fps/HVGA 20fps/VGA 11fps)・画質スライダー・実測FPS |
| ライントレース | ON/OFFボタン・横ずれ表示・左右PWM/操舵ゲインスライダー・先読みON/OFF |
| RC操作 | 前後左右＋停止・クロー開閉・**クロー開/閉角度スライダー** |
| 安全ガード | ON/OFF・停止距離(30〜500mm、既定90mm) |
| センサー | Motor(PWM)・Claw・**ToF下/ToF上**（数値=距離 / `***`=前に何もない / `---`=センサーなし）・IMU・Line H1-H4 |
| **ロギング** | 記録ON/OFF（デフォルトOFF）。ONで**センサCSV＋（カメラON時は）映像webm**をブラウザに記録、OFFで自動ダウンロード |

- ロギングは**全てブラウザ側**（ESP32のSPIFFSは小さいため）。CSVは常に取得可、映像は
  MediaRecorder対応ブラウザ（Chrome推奨）で。カメラは別ポート(81)配信のため `<img crossorigin>`＋
  ストリームサーバの `Access-Control-Allow-Origin:*` でcanvas録画を可能にしている。

---

## 7. カメラFPS・WiFi安定化（重要な前提知識）

**診断はまず `http://<IP>:81/perf`**（ストリーム中に開く）。1フレームの内訳が µs で返る。
- `capture_us` が大きい → センサー律速（XCLK）／`encode_us` → CPU律速（解像度・画質）／`send_us` → WiFi律速
- ⚠️ 測定は WiFi 経由で。シリアル監視と同時にやらない

確定している設定と、そのトレードオフ:
1. **XCLK 24MHz**（`CAM_XCLK_HZ`）… GC0308 の fps は XCLK に比例（12MHz≒12fps → 24MHz≒25fps）。
   ⚠️ XCLK の高調波は 2.4GHz のアンテナ受信を自己妨害する。**弱電界でカメラON時だけWiFiが崩れるなら 20M→12M に下げる**
2. **WiFi: PS_NONE / TX最大 / 11b/g/n**。⚠️ 弱電界（RSSI -70dBm台）でロスが多い会場では `WIFI_PROTOCOL_11B` 単独に戻す（FPSは下がる）
3. **ビルド最適化 -O2 必須**（-Og だとJPEGエンコードが3倍遅い）。カメラをCORE1・TCP送信バッファ32768
4. **S3R-CAMを ToChain Base に装着**（アンテナのグランドプレーン。単体だとWiFiが大きく劣化）
5. ストリームは 25fps ペーシング＋単一クライアント
- VGA で 20fps は不可能（ESP32-S3 にハードウェアJPEGが無い）。速さが要るなら QVGA/HVGA
- 「pingは通る/HTMLは落とせるのにストリームだけ崩壊」→ XCLK EMI。
  「RSSI良好なのにpingロス・持ち方で乱高下」→ アンテナ(ToChain Base/設置)

---

## 8. トラブルシューティング（実機でハマった罠 一覧）

| 症状 | 原因 / 対処 |
|---|---|
| フラッシュ後 無反応 | ダウンロードモード。USB抜き挿し or esptool hard_reset |
| **車輪が動かない・ToF上下も電池も出ない・スマホ操縦がカクカク** | **2枚の基板の通信が切れている**（1命令に約1.5秒）。電池を切る→Groveケーブル(Port A)を両端とも挿し直す→電池を入れる。直らなければケーブル交換、**2枚が同じ版か**を確認 |
| 前にだけ進まない | 安全ガードが働いている（前方 90mm 以内に物）。ダッシュボードの ToF上 を見る |
| motor_drive/claw 効かない | 起動ログ `ATOM Lite Bridge OK` が出るか（※ログ名は旧構成の名残。実体は VoiceS3R）。`heartbeat failed` ならGroveケーブル/電源、TX-RX(G1/G2)確認 |
| ToF が `---` | センサーが見つかっていない（付けていない場所は常に `---`）。2台を同じポートにつないでいないか |
| ToF が `***` | 前に何もない（正常） |
| カメラが映らない | GC0308版か確認（M12版=OV3660は非対応）。電源を入れ直して30秒待つ |
| Telegram が無反応 | トークンの貼り間違い、または**別のロボットのトークン**を入れた → 4.5 の4で入れ直す |
| 「持ち主専用です」と返る | 他人が先に「開始」を押した → 設定ページで「Reset Telegram owner」にチェックして保存し、すぐ自分で「開始」 |
| `/settings` のリンクが真っ白 | iPhone の Telegram 内ブラウザ。コピーして Safari で開く |
| カメラONでWiFi崩壊 | XCLK EMI（24M→20M→12Mに）＋ToChain Base |
| ライン急カーブで外れる | PIVOT状態必須。操舵ゲイン↑・PIVOT閾値↓・カーブで減速 |
| ADS1015の値が動かない | 単純読みでは不可。config→変換→読み出しのシーケンスが必要（実装済み） |
| ビルドで esp_websocket_client 未定義 | idf_component.yml で `<1.4.0` に制約 |
| ボード取り違えでS3R-CAM破損 | MAC確認を徹底。復旧は `idf.py flash`（フル）か、ブラウザ書き込み |

---

## 9. Claudeと一緒に進めるときのおすすめプロンプト

- 「`ls /dev/cu.usbmodem*` して各ポートのMACを調べ、どちらがS3R-CAM/VoiceS3Rか特定して」
- 「MACを確認した上で、S3R-CAMにmimiclawを app-flash して。書き込み後無反応ならesptoolでhard_resetして」
- 「Telegramの `/settings` で分かったIPで、`http://<IP>/telemetry` が応答するか確認して」
- 「スマホ操縦がカクカクする。`/rcstat` で ToF・電池の値が出ているか見て、基板間の通信を切り分けて」
- 「ライントレースが急カーブで外れる。操舵ゲインとPIVOT閾値を上げる方向で1つずつ試したい」
- 「カメラONでFPSが出ない。ping・HTML連続DL・ストリームを比較して原因を切り分けて」

> ⚠️ Claudeへの重要ルール: **本番前の破壊的操作（フルflash・パラメータ大変更）は
> 参加者に一言確認**してから。**FPS/動作確認はWiFi経由のみ**（シリアルを開くとリセットが入る個体がある）。
> ポート・MAC・SSIDはガイドの値を流用せず**必ず実機で確認**。

---

この1ファイル＋ソースコード＋Claudeがあれば、同じ部品のロボットで主催者機と同じ制御を再現できます。
ハードウェアのピン配置・レジスタ・設定値の詳細や、制御を拡張・作り込むためのリファレンスは
別紙「ロボット ハードウェア設定・コンフィグレーション リファレンス」を参照してください。
健闘を祈ります。
