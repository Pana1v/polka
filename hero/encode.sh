#!/bin/bash
# frames/ -> polka.gif. The swatch reserves red and white, which are too rare for palettegen to keep.
set -e
size=$(ffprobe -v error -show_entries stream=width,height -of csv=p=0:s=x frames/0000.png)
ffmpeg -y -v error -f lavfi -i "gradients=s=$size:c0=0x0d1117:c1=0xff4650:c2=0xffffff:x0=0:y0=0:x1=${size%x*}:y1=0:n=3:d=0.1" -frames:v 1 swatch.png
ffmpeg -y -v error -framerate 10 -i frames/%04d.png -i swatch.png -filter_complex "[0]format=rgb24[a];[1]format=rgb24,loop=5:1[b];[a][b]concat,palettegen=max_colors=72" -frames:v 1 palette.png
ffmpeg -y -v error -framerate 10 -i frames/%04d.png -i palette.png -lavfi "paletteuse=dither=none:diff_mode=rectangle" -loop 0 polka.gif
