# DMC AI-Mobility Challenge #1 — ロボット制御スターターキット

主催機と同じ制御を再現するための、ファームウェア・ドキュメント・ブラウザ書き込みツール一式です。
同じ部品でロボットを組んだ参加者が、**このリポジトリ＋Claude** で主催機の挙動を再現・拡張できます。

> 🤖 **Claudeと一緒に進めるのがおすすめ**です。`docs/参加者向け_ロボット再現ガイド_forClaude.md` を
> Claudeに読ませると、環境構築・書き込み・チューニングを対話で手伝ってくれます。

---

## これは何？

2枚のM5Stack ESP32-S3ボードで動く自律ロボットのファームウェアです。

| ボード | 役割 |
|---|---|
| **ATOM S3R-CAM**（カメラはGC0308版） | WiFi・ダッシュボード・カメラ・AIエージェント（`firmware/s3rcam-mimiclaw/`） |
| **ATOM VoiceS3R** | モーター/サーボ/センサ制御＋**ライントレース制御エンジン(125Hz)**（`firmware/voices3r-bridge/`） |

主な機能：ライントレース走行（信地旋回対応）、カメラFPV（自動再接続）、バッテリー電圧監視、
RC操作、クロー制御、センサ/映像ロギング、カメラ先読み速度調整（実験的）。

---

## リポジトリ構成
```
firmware/
  s3rcam-mimiclaw/     ESP-IDF v5.5 プロジェクト（メイン）
  voices3r-bridge/     Arduino スケッチ（ブリッジ＋LF制御）
docs/
  参加者向け_ロボット再現ガイド_forClaude.md          ← まずこれをClaudeへ
  ロボット_ハードウェア設定コンフィグレーション_リファレンス.md   ← 制御を作り込む辞書
webflash/             ブラウザ書き込み（ESP Web Tools）＋配布バイナリ ← Windows/Mac/Linux共通
scripts/flash.sh      MACゲート付き書き込みヘルパー（Mac/Linux）
scripts/flash.ps1     同（Windows PowerShell）
```

---

## 対応OS

| OS | ブラウザ書込み(A) | esptool(B) | ソースビルド(C) |
|---|---|---|---|
| **Windows 10/11** | ✅ Chrome/Edge（ドライバ不要） | ✅ | ✅ ESP-IDF/Arduino |
| **macOS** | ✅ Chrome/Edge | ✅ | ✅ |
| **Linux** | ✅ Chrome/Edge | ✅ | ✅ |

> 🪟 **Windowsユーザーへ**：まず **A) ブラウザ書き込み**を使ってください。**開発環境の構築もコマンドライン
> も一切不要**で、そのままロボットが動きます。ソースからビルドする場合(C)は、各コマンドに
> **Windows版**を併記しています（`COMx` ポート、`export.bat` など）。

## 使い方は3通り

### A) いちばん簡単：ブラウザで書き込み（ツールチェイン不要・**全OS共通**）
1. **Chrome または Edge（Windows/Mac/Linux）** で書き込みページを開く
   **https://okamoto-dmc.github.io/dmc-ai-mobility-challenge/webflash/**
2. カメラ付き基板＝S3R-CAM / Motion Base上＝VoiceS3R を、それぞれのボタンで書き込み
   - Windowsは**ドライバ不要**（ESP32-S3はネイティブUSB。COMポートとして自動認識）
   - 途中の「Erase device」は**チェックを入れない**（入れると、保存済みのWiFi・AIキー・トークンが消える）
3. 起動後、WiFi設定用のアクセスポイント **「MimiClaw-XXXX」**（XXXXは1台ごとに違う英数字）にスマホで繋ぎ、
   自分のWiFi(2.4GHz)・AIキー・Telegramのボット用トークンを設定
4. ロボットのIPにアクセス → ダッシュボード

**ネットにつながらない場所で使うとき（ローカルで開く）**
```bash
# Mac/Linux:
cd webflash && python3 -m http.server 8000
# Windows (PowerShell):
cd webflash ; python -m http.server 8000
```
→ Chrome/Edge で `http://localhost:8000`（Web Serialはlocalhostで動作）

> ※配布バイナリには**WiFi・AIキー・トークンが入っていません**（＝秘密情報ゼロ）。上の設定画面で自分のものを入れれば、
> **再ビルドなしでAIエージェントまで使えます**。キーとトークンが無くても、基本機能はそのまま動きます。
> あとから直すときは、Telegramでロボットに `/settings` と送ります。Telegramが使えないときは、電源を
> 「入れて3秒待って切る」を2回くり返し、3回目は入れたままにすると、設定用のアクセスポイントがもう一度出ます。
> ⚠️ 書き込み直すと `SOUL.md`・`MEMORY.md`・会話の履歴は最初の状態に戻ります（WiFi・キー・トークンは残ります）。

### B) 完成バイナリを esptool で書き込み
`<PORT>` は **Windows=`COM3`等 / Mac=`/dev/cu.usbmodem…` / Linux=`/dev/ttyACM0`等**。
デバイスマネージャー（Windows）や `ls /dev/cu.*`（Mac）でポート番号を確認してください。
```bash
# Windows: pip install esptool   /   Mac/Linux: pip3 install esptool
pip install esptool
# S3R-CAM（カメラ付き基板を接続）
esptool --chip esp32s3 -p <PORT> write_flash \
  0x0 webflash/s3rcam/bootloader.bin \
  0x8000 webflash/s3rcam/partition-table.bin \
  0x10000 webflash/s3rcam/mimiclaw.bin \
  0x200000 webflash/s3rcam/spiffs.bin
# VoiceS3R（Motion Base上の基板を接続）
esptool --chip esp32s3 -p <PORT> write_flash 0x0 webflash/voices3r/voices3r-merged.bin
```
> Windowsで `esptool` が見つからない場合は `python -m esptool ...` と書き換えてください。

### C) ソースからビルド（カスタマイズする場合）
これが**主催機を完全再現**する方法です。詳細は `docs/参加者向け_ロボット再現ガイド_forClaude.md`。

**S3R-CAM（ESP-IDF v5.5）** — [ESP-IDF導入: Windowsは公式インストーラ / Mac/Linuxは `install.sh`](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32s3/get-started/)
```bash
# 1) 秘密情報を設定（自分のWiFi・任意でClaude APIキー）
#    Mac/Linux:
cp firmware/s3rcam-mimiclaw/main/mimi_secrets.h.example firmware/s3rcam-mimiclaw/main/mimi_secrets.h
#    Windows (PowerShell):
#    copy firmware\s3rcam-mimiclaw\main\mimi_secrets.h.example firmware\s3rcam-mimiclaw\main\mimi_secrets.h
#    → mimi_secrets.h を編集して WIFI_SSID/WIFI_PASS（必須）, API_KEY（AI使うなら）を記入

# 2) ESP-IDF環境を有効化してビルド＆書込み
cd firmware/s3rcam-mimiclaw
#    Mac/Linux:
source ~/esp/esp-idf/export.sh
#    Windows: スタートメニューの「ESP-IDF PowerShell/CMD」を使うか  %userprofile%\esp\esp-idf\export.bat
idf.py build
idf.py -p <PORT> flash        # PORT= Windows:COM3 / Mac:/dev/cu.usbmodem… 。初回はフル、以降は app-flash
```

**VoiceS3R（Arduino）** — Arduino IDE 2.x（全OS）＋ボードマネージャで `esp32` を導入
```bash
# ARDUINO_CLI の場所（OSで異なる）:
#   Windows: %LOCALAPPDATA%\Programs\arduino-ide\resources\app\lib\backend\resources\arduino-cli.exe
#   macOS:   /Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli
"$ARDUINO_CLI" compile --fqbn esp32:esp32:m5stack_atoms3 \
  --build-path ./vb firmware/voices3r-bridge/ATOM_VoiceS3R_Motion_Bridge.ino
"$ARDUINO_CLI" upload  --fqbn esp32:esp32:m5stack_atoms3 --port <PORT> --input-dir ./vb
```
必要ライブラリ：**M5Unified**、**VL53L1X（Pololu）**（下段ToF）、**VL53L0X（Pololu）**（上段ToF）、**M5Chain**（M5Stack Chain ToF用、トライアル機能）。
> GUIのArduino IDEで `firmware/voices3r-bridge/ATOM_VoiceS3R_Motion_Bridge.ino` を開き、ボード
> `M5Stack-ATOMS3` を選んで「書き込み」ボタンでもOK（Windowsユーザーはこちらが簡単）。

---

## ⚠️ 書き込み前の必須注意（実機でハマった罠）

- **2枚とも同じESP32-S3。USBポート番号は入れ替わる。書き込み前に必ずボードを識別**すること。
  カメラ付き＝S3R-CAM。取り違えて Arduino を S3R-CAM に書くと `idf.py flash`（フル）で復旧が必要。
  補助スクリプト：**Mac/Linux=`scripts/flash.sh`** / **Windows=`scripts/flash.ps1`**（初回に各ボードのMACを記録して以降ゲート）。
  ※このボード識別が不安な場合は **A)ブラウザ書き込み**が最も安全（ボタンごとに1枚ずつ書ける）。
- **ポート名**：Windows=`COM3`等（デバイスマネージャーで確認）／ Mac=`/dev/cu.usbmodem…`（`ls /dev/cu.*`）／ Linux=`/dev/ttyACM0`等。
- **フラッシュ後に無反応**なら USB抜き挿し（電源再投入）で起動（ESP32-S3の癖）。
- **動作確認はWiFi経由**で。S3R-CAMはシリアルを開くとリセットが入る個体あり。

---

## 秘密情報について（このリポジトリは安全）
- ブラウザ書き込み版では、WiFiパスワード・AIキー・トークンは**設定画面から入れ、ロボットの中にだけ保存**されます。
- ソースからビルドするときの秘密情報は **`mimi_secrets.h`（.gitignore済み・非同梱）** にのみ置きます。
- スマホ操縦（HTTPS）の鍵と証明書は、**ロボットごとに初回起動時に端末内で作ります**。共通の鍵はリポジトリにも配布バイナリにも入っていません。
- リポジトリには **`mimi_secrets.h.example`（空テンプレート）** のみ。配布バイナリも秘密ゼロでビルド。
- 自分の鍵を入れて再ビルドした `mimi_secrets.h` は**絶対にコミットしない**でください。

---

## ドキュメント
- [参加者向け_ロボット再現ガイド_forClaude.md](docs/参加者向け_ロボット再現ガイド_forClaude.md) — Claude同伴の再現手順・トラブルシュート・チューニング
- [ロボット_ハードウェア設定コンフィグレーション_リファレンス.md](docs/ロボット_ハードウェア設定コンフィグレーション_リファレンス.md) — ピン/レジスタ/プロトコル/全設定定数・拡張方法

---

## ライセンス

本リポジトリの独自部分（`firmware/voices3r-bridge/`、`firmware/s3rcam-mimiclaw/`内のチャレンジ向け改変、`webflash/`・`scripts/`・`docs/`）は **[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)**（表示 - 非営利 - 継承）の下で公開しています。

- ✅ **自由な改変・再配布OK**: イベント参加者はフォーク・改変・拡張して構いません
- ❌ **商用利用は禁止**: 本リポジトリの独自部分およびその改変物を商用目的で利用することはできません
- 🔁 **改変版の公開義務**: 改変を加えて配布・共有する場合は、変更後のソースを公開する必要があります
- 🔗 **同一ライセンスの継承**: 改変版も必ず同じ CC BY-NC-SA 4.0 で公開してください

⚠️ **本リポジトリは複数ライセンスの複合構成です**。土台となっている **mimiclaw**（Ziboyan Wang氏によるMITライセンスのOSS）は `firmware/s3rcam-mimiclaw/LICENSE` にオリジナルのMITライセンスをそのまま残しています。MITはサブライセンスを許容するため上記CC BY-NC-SAとの併用自体は問題ありませんが、**mimiclawそのものの素のコードは引き続きMIT（商用利用可）であり、この上位ライセンス表示によって覆されるものではありません**。ESP-IDF・esp32-camera等のEspressifコンポーネント（Apache 2.0）、esp_new_jpeg（ESPRESSIF MIT License：Espressif製品での利用に限る）、M5Unified・VL53L0X・M5Chainライブラリ（MIT。VL53L0XのST由来部分はBSD 3-Clause）、VL53L1Xライブラリ（BSD 3-Clause）、esp-web-tools（Apache 2.0、CDN参照のみ）も同梱・利用しています。詳細な帰属表示は[LICENSE](LICENSE)のNOTICESを参照してください。

Happy hacking! 🏁
