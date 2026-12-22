#!/bin/sh
# HDMI キャプチャ（MacroSilicon MS2130、/dev/video0）から 1 枚とる。
#   scripts/hdmi_capture.sh <出力.png> [大きさ（既定 1280x720）]
# このキャプチャは開き直さないと入力の変化を拾わず、真っ黒のままになる。いったん 1920x1080 で開いてから、
# 指定の大きさで開き直す。最後に画素の値の範囲を出す（((0, 0), (0, 0), (0, 0)) なら真っ黒）。
set -e
out=${1:?出力の PNG}; size=${2:-1280x720}; dev=${VIDEO_DEV:-/dev/video0}
tmp=$(mktemp --suffix=.png); trap 'rm -f "$tmp"' EXIT
ffmpeg -hide_banner -loglevel error -y -f v4l2 -input_format yuyv422 -video_size 1920x1080 -i "$dev" \
  -vf "select=gte(n\,30)" -frames:v 1 "$tmp"
ffmpeg -hide_banner -loglevel error -y -f v4l2 -input_format yuyv422 -video_size "$size" -i "$dev" \
  -vf "select=gte(n\,60)" -frames:v 1 "$out"
python3 -c "from PIL import Image; print(Image.open('$out').getextrema())"
