#!/bin/sh
# act -> pictures (three parts at once) and voice -> tiny-snappy-little-creature.mp4
cd "$(dirname "$0")" || exit 1; P=../../.venv/bin/python; F=/opt/homebrew/bin/ffmpeg
$P sound.py || exit 1
$P film.py film 0 3 & $P film.py film 1 3 & $P film.py film 2 3 & wait
printf "file part0.mp4\nfile part1.mp4\nfile part2.mp4\n" > parts.txt
$F -y -loglevel error -f concat -i parts.txt -i voice.wav -map 0:v -map 1:a -c:v copy -c:a aac -b:a 160k -shortest -movflags +faststart tiny-snappy-little-creature.mp4 && rm -f part?.mp4 parts.txt voice.wav
