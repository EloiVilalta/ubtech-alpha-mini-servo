#!/usr/bin/env bash
# Self-contained toolchain for the ESP8266 + UBTECH servo lab.
# Everything lands under ubtech-servo-lab/tools; nothing is installed system-wide.
set -euo pipefail

TOOLS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ACLI_DIR="$TOOLS/arduino-cli"
ESPTOOL_DIR="$TOOLS/esptool"
DL="$TOOLS/downloads"
mkdir -p "$ACLI_DIR" "$ESPTOOL_DIR" "$DL"

echo "== arduino-cli =="
if [ ! -x "$ACLI_DIR/arduino-cli" ]; then
  curl -fsSL -o "$DL/arduino-cli.tar.gz" \
    https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_64bit.tar.gz
  tar -xzf "$DL/arduino-cli.tar.gz" -C "$ACLI_DIR"
fi
"$ACLI_DIR/arduino-cli" version

echo "== esptool (standalone binary) =="
if ! find "$ESPTOOL_DIR" -type f -name 'esptool*' -perm -u+x | grep -q .; then
  url="$(curl -fsSL https://api.github.com/repos/espressif/esptool/releases/latest |
    python3 -I -c 'import json,sys
for a in json.load(sys.stdin)["assets"]:
    n = a["name"]
    if "linux-amd64" in n and (n.endswith(".zip") or n.endswith(".tar.gz")):
        print(a["browser_download_url"]); break')"
  echo "asset: $url"
  file="$DL/$(basename "$url")"
  curl -fsSL -o "$file" "$url"
  case "$file" in
    *.zip) unzip -q -o "$file" -d "$ESPTOOL_DIR" ;;
    *.tar.gz) tar -xzf "$file" -C "$ESPTOOL_DIR" ;;
  esac
  find "$ESPTOOL_DIR" -type f -name 'esptool*' -exec chmod +x {} +
fi
find "$ESPTOOL_DIR" -type f -name 'esptool*'

echo "== ESP8266 core + libraries =="
"$TOOLS/acli" core update-index
"$TOOLS/acli" core install esp8266:esp8266
"$TOOLS/acli" lib install U8g2
"$TOOLS/acli" core list
"$TOOLS/acli" lib list

echo "== SETUP DONE =="
