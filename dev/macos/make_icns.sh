#!/bin/bash
# Usage: make_icns.sh <source.png> <output.icns>
set -euo pipefail

SOURCE=$1
OUTPUT=$2

WORK_DIR=$(mktemp -d)
trap 'rm -rf "$WORK_DIR"' EXIT
ICONSET="$WORK_DIR/icon.iconset"
mkdir "$ICONSET"

for size in 16 32 128; do
    sips -z $size $size "$SOURCE" --out "$ICONSET/icon_${size}x${size}.png" >/dev/null
    double=$((size * 2))
    sips -z $double $double "$SOURCE" --out "$ICONSET/icon_${size}x${size}@2x.png" >/dev/null
done

iconutil --convert icns --output "$OUTPUT" "$ICONSET"
