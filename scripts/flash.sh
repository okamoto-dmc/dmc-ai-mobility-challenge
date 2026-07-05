#!/bin/bash
# MACゲート付き書き込みヘルパー
# 使い方:
#   1回目: 各ボードを1枚ずつ繋いで  ./flash.sh id      … MACを表示（メモする）
#   S3R-CAM: ./flash.sh cam  <MAC>   … mimiclaw を app-flash（MAC一致時のみ）
#   VoiceS3R: ./flash.sh voice <MAC> … ブリッジを書き込み（MAC一致時のみ）
set -e
CMD="$1"; WANT_MAC="$2"
IDF_DIR="$(cd "$(dirname "$0")/../firmware/s3rcam-mimiclaw" && pwd)"
INO="$(cd "$(dirname "$0")/../firmware/voices3r-bridge" && pwd)/ATOM_VoiceS3R_Motion_Bridge.ino"
ARDUINO_CLI="${ARDUINO_CLI:-/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli}"

mac_of(){ python3 -m esptool --chip esp32s3 -p "$1" --before default_reset read_mac 2>/dev/null | grep -m1 MAC | awk '{print $2}'; }

if [ "$CMD" = "id" ]; then
  for P in /dev/cu.usbmodem* /dev/ttyUSB* /dev/ttyACM*; do [ -e "$P" ] || continue; echo "$P = $(mac_of "$P")"; done
  exit 0
fi
[ -z "$WANT_MAC" ] && { echo "MACを指定してください（まず ./flash.sh id で確認）"; exit 1; }
PORT=""; for P in /dev/cu.usbmodem* /dev/ttyUSB* /dev/ttyACM*; do [ -e "$P" ] || continue; [ "$(mac_of "$P")" = "$WANT_MAC" ] && PORT="$P"; done
[ -z "$PORT" ] && { echo "MAC $WANT_MAC のボードが見つかりません"; exit 1; }
echo "対象ポート: $PORT (MAC $WANT_MAC)"

case "$CMD" in
  cam)   ( cd "$IDF_DIR" && idf.py -p "$PORT" app-flash ) ;;
  voice) "$ARDUINO_CLI" compile --fqbn esp32:esp32:m5stack_atoms3 --build-path /tmp/vb "$INO"
         "$ARDUINO_CLI" upload  --fqbn esp32:esp32:m5stack_atoms3 --port "$PORT" --input-dir /tmp/vb ;;
  *) echo "usage: flash.sh id | cam <MAC> | voice <MAC>"; exit 1 ;;
esac
