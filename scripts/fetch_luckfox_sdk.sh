#!/bin/sh
set -eu
ROOT=$(CDPATH= cd -- "$(dirname "$0")/.." && pwd)
DEST=${1:-"$ROOT/sdk/luckfox-pico"}
URL=https://github.com/LuckfoxTECH/luckfox-pico.git
COMMIT=824b817f889c2cbff1d48fcdb18ab494a68f69d1

if [ -e "$DEST/.git" ]; then
    git -C "$DEST" fetch --depth 1 origin "$COMMIT"
else
    mkdir -p "$(dirname "$DEST")"
    git clone --filter=blob:none --no-checkout "$URL" "$DEST"
fi
git -C "$DEST" fetch --depth 1 origin "$COMMIT"
git -C "$DEST" checkout --detach "$COMMIT"
printf 'Luckfox SDK ready at %s (%s)\n' "$DEST" "$COMMIT"
