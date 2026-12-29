#!/bin/bash
# encode.sh gif: frames/ -> polka.gif        encode.sh film: promo/ + promo.wav -> promo.mp4 (under 10 MB, GitHub's upload limit)
set -e
if [ "$1" = film ]; then
  v="-c:v libx264 -preset slow -b:v 4700k -maxrate 11M -bufsize 14M -pix_fmt yuv420p"; f="hqdn3d=2.5:2.5:3:3"
  ffmpeg -y -v error -framerate 30 -i promo/%04d.jpg -vf $f $v -pass 1 -an -f null -
  ffmpeg -y -v error -framerate 30 -i promo/%04d.jpg -i promo.wav -vf $f $v -pass 2 -c:a aac -b:a 160k -shortest -movflags +faststart promo.mp4
  ffmpeg -y -v error -framerate 30 -i promo/%04d.jpg -vf "hqdn3d=4:4:6:6,fps=15,scale=1280:-2:flags=lanczos" -c:v libwebp_anim -q:v 55 -loop 0 promo.webp   # README: autoplays, no sound
  exit
fi
# The swatch reserves red and white, which are too rare for palettegen to keep.
size=$(ffprobe -v error -show_entries stream=width,height -of csv=p=0:s=x frames/0000.png)
ffmpeg -y -v error -f lavfi -i "gradients=s=$size:c0=0x000000:c1=0xff3b30:c2=0xffffff:x0=0:y0=0:x1=${size%x*}:y1=0:n=3:d=0.1" -frames:v 1 swatch.png
ffmpeg -y -v error -framerate 12.5 -i frames/%04d.png -i swatch.png -filter_complex "[0]format=rgb24[a];[1]format=rgb24,loop=5:1[b];[a][b]concat,palettegen=max_colors=72" -frames:v 1 palette.png
ffmpeg -y -v error -framerate 12.5 -i frames/%04d.png -i palette.png -lavfi "paletteuse=dither=none:diff_mode=rectangle" -loop 0 polka.gif
