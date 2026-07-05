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
| **ATOM S3R-CAM M12** | WiFi・ダッシュボード・カメラ・AIエージェント（`firmware/s3rcam-mimiclaw/`） |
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
webflash/             ブラウザ書き込み（ESP Web Tools）＋配布バイナリ
scripts/flash.sh      MACゲート付き書き込みヘルパー
```

---

## 使い方は3通り

### A) いちばん簡単：ブラウザで書き込み（ツールチェイン不要）
1. **Chrome / Edge（デスクトップ）** で公開ページの `webflash/index.html` を開く
   （GitHub Pages公開後に有効。ローカルなら簡易HTTPSサーバ経由で）
2. カメラ付き基板＝S3R-CAM / Motion Base上＝VoiceS3R を、それぞれのボタンで書き込み
3. 起動後、WiFi設定用AP **「MimiClaw-Setup」** にスマホで繋ぎ、自分のWiFi(2.4GHz)を設定
4. ロボットのIPにアクセス → ダッシュボード

> ※配布バイナリは**WiFi・APIキー未設定**（＝秘密情報ゼロ）。基本機能はそのまま動きます。
> AIエージェントまで使うにはCで再ビルド（下記C）。

### B) 完成バイナリを esptool で書き込み
```bash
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

### C) ソースからビルド（カスタマイズ・AI機能を使う場合）
これが**主催機を完全再現**する方法です。詳細は `docs/参加者向け_ロボット再現ガイド_forClaude.md`。

**S3R-CAM（ESP-IDF v5.5）**
```bash
# 秘密情報を設定（自分のWiFi・任意でClaude APIキー）
cd firmware/s3rcam-mimiclaw/main
cp mimi_secrets.h.example mimi_secrets.h
#   → mimi_secrets.h を編集して WIFI_SSID/WIFI_PASS（必須）, API_KEY（AI使うなら）を記入
cd .. && source ~/esp/esp-idf/export.sh
idf.py build
idf.py -p <S3R-CAMのポート> flash        # 初回はフル。以降は app-flash
```

**VoiceS3R（Arduino）**
```bash
ARDUINO_CLI=".../arduino-cli"
"$ARDUINO_CLI" compile --fqbn esp32:esp32:m5stack_atoms3 \
  --build-path /tmp/vb firmware/voices3r-bridge/ATOM_VoiceS3R_Motion_Bridge.ino
"$ARDUINO_CLI" upload  --fqbn esp32:esp32:m5stack_atoms3 --port <VoiceS3Rのポート> --input-dir /tmp/vb
```
必要ライブラリ：**M5Unified**、**VL53L0X（Pololu）**。

---

## ⚠️ 書き込み前の必須注意（実機でハマった罠）

- **2枚とも同じESP32-S3。USBポート番号は入れ替わる。書き込み前に必ずボードを識別**すること。
  カメラ付き＝S3R-CAM。取り違えて Arduino を S3R-CAM に書くと `idf.py flash`（フル）で復旧が必要。
  補助スクリプト：`scripts/flash.sh`（初回に各ボードのMACを記録して以降ゲート）。
- **フラッシュ後に無反応**なら USB抜き挿し（電源再投入）で起動（ESP32-S3の癖）。
- **動作確認はWiFi経由**で。S3R-CAMはシリアルを開くとリセットが入る個体あり。

---

## 秘密情報について（このリポジトリは安全）
- 実際のWiFiパスワード・APIキーは **`mimi_secrets.h`（.gitignore済み・非同梱）** にのみ置きます。
- リポジトリには **`mimi_secrets.h.example`（空テンプレート）** のみ。配布バイナリも秘密ゼロでビルド。
- 自分の鍵を入れて再ビルドした `mimi_secrets.h` は**絶対にコミットしない**でください。

---

## ドキュメント
- [参加者向け_ロボット再現ガイド_forClaude.md](docs/参加者向け_ロボット再現ガイド_forClaude.md) — Claude同伴の再現手順・トラブルシュート・チューニング
- [ロボット_ハードウェア設定コンフィグレーション_リファレンス.md](docs/ロボット_ハードウェア設定コンフィグレーション_リファレンス.md) — ピン/レジスタ/プロトコル/全設定定数・拡張方法

Happy hacking! 🏁
