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

- **ソースコード一式**（主催者から共有される2つ）
  1. `mimiclaw/` … ATOM S3R-CAM 用 ESP-IDF プロジェクト（メイン制御・カメラ・WiFi・ダッシュボード）
  2. `ATOM_VoiceS3R_Motion_Bridge/ATOM_VoiceS3R_Motion_Bridge.ino` … VoiceS3R 用 Arduino スケッチ（モーター/センサ/ライントレース制御エンジン）
- **Mac または Linux**（本ガイドは macOS を例に記載。Windows は WSL 推奨）
- USBケーブル（**必ずデータ通信対応品**。充電専用だと認識しない）

---

## 1. ハードウェア構成

| 部品 | 型番 | 役割 |
|---|---|---|
| メインボード | **M5Stack ATOM S3R-CAM M12** (ESP32-S3, OV3660 3MP) | WiFi/ダッシュボード/カメラ/AI |
| ブリッジ/制御 | **M5Stack ATOM VoiceS3R (EchoS3R)** (ESP32-S3) | モーター/サーボ/ToF/ラインセンサ制御＋**ライントレース制御(125Hz)** |
| モーター基板 | **Atomic Motion Base v1.1+** (I2C 0x38, INA226電源モニタ内蔵) | DCモーター2ch＋サーボ4ch＋電圧監視 |
| アンテナ台座 | **Atomic ToChain Base** | ★S3R-CAMのアンテナ用グランドプレーン（WiFi安定に必須） |
| 測距 | VL53L0X (I2C 0x29) | Motion Base Port B |
| ラインセンサ | 自作4ch（**ADS1015 @0x49** + ITR9909×4） | Motion Base Port C |

### 配線
```
ATOM S3R-CAM Port A (G1=TX, G2=RX) ── Groveケーブル ── ATOM VoiceS3R Port A (G1=RX, G2=TX)
   → UART 115200 8N1 で独自ブリッジプロトコル通信

VoiceS3R 内部I2C (Wire, G38/G39) を時分割で共有:
   - Atomic Motion Base (0x38) … モーター/サーボ
   - INA226 (0x40) … バッテリー電圧
   - ラインセンサ ADS1015 (0x49) … Port C
   - VL53L0X (0x29) … Port B  ※起動時に候補ピンを自動スキャンして発見
```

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

> 🪟 **Windowsで最速なのは「ブラウザ書き込み」**（`webflash/` ＝ Chrome/Edgeでツールチェイン不要・
> ドライバ不要）。開発環境を作らずロボットを動かせます。ソースからのビルド（本章）は
> カスタマイズ・AI機能を使う場合のみでOK。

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
"$ARDUINO_CLI" lib install "VL53L0X"   # Pololu 製（手動bringupは失敗するのでこのライブラリを使う）
```
- FQBN: `esp32:esp32:m5stack_atoms3`

### 2.3 依存コンポーネント（mimiclaw 側）
`mimiclaw/main/idf_component.yml` に記載。`idf.py build` 時に自動取得される。
- `espressif/esp32-camera`（カメラ）
- `espressif/esp_jpeg`（先読み用JPEGデコード）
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
| CMD | 名称 | 用途 |
|---|---|---|
| 0x60 | SET_MOTORS | [m1,m2] int8。前進=reg0x20へ負/reg0x21へ正 |
| 0x61 / 0x62 | SET_SERVO / SERVO_DETACH | サーボ角/デタッチ |
| 0x63 / 0xFD | STOP_ALL / HEARTBEAT | 停止/疎通 |
| 0xFE / 0xFC | GET_TOF / GET_LINE | ToF距離 / ライン4ch生値 |
| 0xFA / 0xF9 | LF_CTRL / LF_STATE | ライントレース ON/OFF+パラメータ / 状態取得 |
| 0xF8 | LF_SPEED | カメラ先読み速度スケール% |
| 0xF7 | GET_VBAT | INA226バッテリー電圧mV |

### 3.3 mimiclaw 主要ファイル
```
main/mimi.c                  初期化シーケンス
main/wifi/wifi_manager.c     WiFi(PS_NONE/TX最大/11B)
main/camera/camera_driver.c  OV3660(XCLK 12MHz/ゼロコピー/mutex/自己修復)
main/web/cam_stream_server.c MJPEGストリーム(port81/ペーシング15fps/単一化)
main/web/dashboard_server.c  ダッシュボード(port80/RC/LF/カメラ/電池/ログ)
main/web/telemetry.c         テレメトリJSON
main/tools/tool_robot.c      ブリッジ・モーター/クロー・LF指令/電圧
main/tools/tool_tof.c        ToF/ライン/電圧ポーリング
main/vision/course_preview.c カメラ先読み速度調整(実験的)
sdkconfig.defaults.esp32s3   CAMERA_CORE1/TCPバッファ32768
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
cd ~/mimiclaw && source ~/esp/esp-idf/export.sh
idf.py build
idf.py -p <S3R-CAMのポート> app-flash   # コードのみ変更時（速い）
idf.py -p <S3R-CAMのポート> flash        # 初回 / SPIFFS変更時 / 復旧時（フル）
```

### 4.3 VoiceS3R（Arduinoブリッジ）
```bash
ARDUINO_CLI="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
SKETCH=".../ATOM_VoiceS3R_Motion_Bridge/ATOM_VoiceS3R_Motion_Bridge.ino"
"$ARDUINO_CLI" compile --fqbn esp32:esp32:m5stack_atoms3 --build-path /tmp/vb "$SKETCH"
"$ARDUINO_CLI" upload  --fqbn esp32:esp32:m5stack_atoms3 --port <VoiceS3Rのポート> --input-dir /tmp/vb
```

### 4.4 ⚠️ 書き込み後の3つの癖（ESP32-S3 USB-Serial-JTAG）
1. **フラッシュ後ダウンロードモードで固まる**ことがある → 無反応なら
   `python3 -m esptool --chip esp32s3 -p PORT --before default_reset --after hard_reset flash_id`
   または**USB抜き挿し（物理電源再投入）**で復帰。
2. **S3R-CAMはシリアルポートを開くだけでリセットが入る個体がある** →
   **FPS等の動作確認は必ずWiFi経由のみ**で行い、シリアル監視と同時にやらない。
3. フラッシュ中にUSBポートが脱落（半列挙）することがある → 物理電源再投入。

### 4.5 WiFi設定
WiFi認証情報はファームに組み込み（`wifi_manager.c`／NVS）。自分の環境に合わせて
SSID/パスワードを設定し直すこと（主催者と参加者で環境が違う）。接続後、起動ログの
`Connected! IP: 192.168.x.x` でIPを確認 → ブラウザで `http://<IP>/` がダッシュボード。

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
| ヘッダー | タイトル＋**バッテリー電圧**（セル数自動判定・緑/黄/赤）＋WS接続●＋RSSI/Heap |
| カメラ | MJPEG表示（自動再接続付き）・解像度(QVGA/VGA/SVGA)・画質スライダー・実測FPS |
| ライントレース | ON/OFFボタン・横ずれ表示・左右PWM/操舵ゲインスライダー・先読みON/OFF |
| RC操作 | 前後左右＋停止・クロー開閉・**クロー開/閉角度スライダー** |
| センサー | Motor(PWM)・Claw・ToF・IMU・Line H1-H4 |
| **ロギング** | 記録ON/OFF（デフォルトOFF）。ONで**センサCSV＋（カメラON時は）映像webm**をブラウザに記録、OFFで自動ダウンロード |

- ロギングは**全てブラウザ側**（ESP32のSPIFFSは小さいため）。CSVは常に取得可、映像は
  MediaRecorder対応ブラウザ（Chrome推奨）で。カメラは別ポート(81)配信のため `<img crossorigin>`＋
  ストリームサーバの `Access-Control-Allow-Origin:*` でcanvas録画を可能にしている。

---

## 7. カメラFPS・WiFi安定化（重要な前提知識）

FPSが出ない/カメラONでWiFiが崩壊する場合、原因は概ねRF/EMI。確定している対策:
1. **XCLK 12MHz**（camera_driver.c）… 20MHzだとDVPクロック高調波が2.4GHzアンテナ受信を自己妨害
   （弱電界でカメラON時だけWiFi崩壊する主因）。
2. **WiFi: PS_NONE / TX最大 / 11B専用モード**（弱電界でOFDM復調破綻対策）。
3. **カメラをCORE1・TCP送信バッファ32768**（sdkconfig）。
4. **S3R-CAMを ToChain Base に装着**（アンテナのグランドプレーン。単体だと3fps級に崩壊）。
5. ストリームはネイティブMJPEG＋15fpsペーシング＋単一クライアント強制。
- 診断: 「pingは通る/HTMLは落とせるのにストリームだけ崩壊」→ XCLK EMI。
  「RSSI良好なのにpingロス・持ち方で乱高下」→ アンテナ(ToChain Base/設置)。

---

## 8. トラブルシューティング（実機でハマった罠 一覧）

| 症状 | 原因 / 対処 |
|---|---|
| フラッシュ後 無反応 | ダウンロードモード。USB抜き挿し or esptool hard_reset |
| motor_drive/claw 効かない | ブリッジ無応答。起動ログ "ATOM Lite Bridge OK"→"heartbeat OK" を確認。Groveケーブル/電源、TX-RX(G1/G2)確認 |
| カメラ "Detected camera not supported 0x106" | probe_sccb_once(0x3C)が必須（センサー整定）。全アドレススキャンにしない。TIMEOUT継続=M12コネクタ緩み→物理再装着 |
| 衝撃でカメラ通信断 | M12フレックスコネクタ接触不良。ホットボンドで固定。ファームは約5-10秒で自動復旧 |
| カメラONでWiFi崩壊 | XCLK EMI（12MHzに）＋ToChain Base |
| ライン急カーブで外れる | PIVOT状態必須。操舵ゲイン↑・PIVOT閾値↓・カーブで減速 |
| ADS1015の値が動かない | 単純読みでは不可。config→変換→読み出しのシーケンスが必要（実装済み） |
| ビルドで esp_websocket_client 未定義 | idf_component.yml で `<1.4.0` に制約 |
| ボード取り違えでS3R-CAM破損 | MAC確認を徹底。復旧は `idf.py flash`（フル） |

---

## 9. Claudeと一緒に進めるときのおすすめプロンプト

- 「`ls /dev/cu.usbmodem*` して各ポートのMACを調べ、どちらがS3R-CAM/VoiceS3Rか特定して」
- 「MACを確認した上で、S3R-CAMにmimiclawを app-flash して。書き込み後無反応ならesptoolでhard_resetして」
- 「WiFi接続後のIPを起動ログから探して、`http://<IP>/telemetry` が応答するか確認して」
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
