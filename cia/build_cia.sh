#!/bin/sh
# Builds 3ds_navi.cia from the normal build output.
#
#   make                 (in the devkitPro shell, first)
#   sh cia/build_cia.sh  (needs makerom and bannertool on PATH, or in MAKEROM and
#                         BANNERTOOL, plus python3)
#
# Neither tool comes with devkitPro.

set -e

MAKEROM=${MAKEROM:-makerom}
BANNERTOOL=${BANNERTOOL:-bannertool}
TITLE="3DS Navi"
AUTHOR="taikoretros"
OUT=build_cia

cd "$(dirname "$0")/.."
# The version comes from the Makefile (APP_VERSION), so the CIA and the app agree.
VERSION=$(sed -n 's/^APP_VERSION[[:space:]]*:=[[:space:]]*//p' Makefile | tr -d '')
MAJOR=$(echo "$VERSION" | cut -d. -f1)
MINOR=$(echo "$VERSION" | cut -d. -f2)
MICRO=$(echo "$VERSION" | cut -d. -f3)
mkdir -p "$OUT"

# A short rising tone, generated here so no third-party audio is needed.
python3 cia/make_banner_audio.py "$OUT/banner.wav"

"$BANNERTOOL" makebanner -i banner.png -a "$OUT/banner.wav" -o "$OUT/banner.bnr"
"$BANNERTOOL" makesmdh -s "$TITLE" -l "$TITLE" -p "$AUTHOR" -i icon.png -o "$OUT/icon.icn"

"$MAKEROM" -f cia -o 3ds_navi.cia -target t -exefslogo \
    -rsf cia/app.rsf \
    -elf 3ds_navi.elf \
    -icon "$OUT/icon.icn" \
    -banner "$OUT/banner.bnr" \
    -major "$MAJOR" -minor "$MINOR" -micro "$MICRO" \
    -DAPP_TITLE="3DS Navi" \
    -DAPP_PRODUCT_CODE="CTR-H-3DSM" \
    -DAPP_UNIQUE_ID=0xF3D5A \
    -DAPP_CATEGORY=Application \
    -DAPP_USE_ON_SD=true \
    -DAPP_ENCRYPTED=false \
    -DAPP_MEMORY_TYPE=Application \
    -DAPP_SYSTEM_MODE=64MB \
    -DAPP_SYSTEM_MODE_EXT=124MB \
    -DAPP_CPU_SPEED=804MHz \
    -DAPP_ENABLE_L2_CACHE=true \
    -DAPP_ROMFS=romfs

echo "Built 3ds_navi.cia"
