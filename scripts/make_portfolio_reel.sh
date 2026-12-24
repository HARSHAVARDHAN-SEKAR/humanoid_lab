#!/usr/bin/env bash
# Create a silent, 16:9 portfolio reel from previously validated Stage 4 and 6 videos.
# This reel does NOT claim supported stepping is free-floating walking.
set -Eeuo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
for f in docs/media/stage4_supported_stepping.mp4 docs/media/stage6n_ros_40N_forward.mp4 docs/media/stage6n_ros_40N_backward.mp4; do
  [[ -s "$f" ]] || { echo "Missing video: $f" >&2; exit 1; }
done
command -v ffmpeg >/dev/null || { echo 'Install FFmpeg first: sudo apt install ffmpeg' >&2; exit 1; }
mkdir -p results/local
OUTPUT="${1:-results/local/humanoid_lab_portfolio_reel.mp4}"
# Clear, accurate labels. Three real demo clips, 8 s each; no soundtrack.
ffmpeg -hide_banner -loglevel warning -y \
  -i docs/media/stage4_supported_stepping.mp4 \
  -i docs/media/stage6n_ros_40N_forward.mp4 \
  -i docs/media/stage6n_ros_40N_backward.mp4 \
  -filter_complex "\
[0:v]trim=duration=8,setpts=PTS-STARTPTS,fps=30,scale=1280:720:force_original_aspect_ratio=decrease,pad=1280:720:(ow-iw)/2:(oh-ih)/2,drawbox=x=0:y=0:w=1280:h=75:color=black@0.75:t=fill,drawtext=text='Stage 4  |  World-fixed torso  |  Supported stepping':x=30:y=25:fontsize=28:fontcolor=white[v0];\
[1:v]trim=duration=8,setpts=PTS-STARTPTS,fps=30,scale=1280:720:force_original_aspect_ratio=decrease,pad=1280:720:(ow-iw)/2:(oh-ih)/2,drawbox=x=0:y=0:w=1280:h=75:color=black@0.75:t=fill,drawtext=text='Stage 6  |  Free-base  |  +40 N push recovery':x=30:y=25:fontsize=28:fontcolor=white[v1];\
[2:v]trim=duration=8,setpts=PTS-STARTPTS,fps=30,scale=1280:720:force_original_aspect_ratio=decrease,pad=1280:720:(ow-iw)/2:(oh-ih)/2,drawbox=x=0:y=0:w=1280:h=75:color=black@0.75:t=fill,drawtext=text='Stage 6  |  -40 N push  |  Contact limitation recorded':x=30:y=25:fontsize=28:fontcolor=white[v2];\
[v0][v1][v2]concat=n=3:v=1:a=0[v]" \
  -map '[v]' -an -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p -movflags +faststart "$OUTPUT"
ffprobe -v error -show_entries format=duration,size -of default=nw=1 "$OUTPUT"
echo "Created: $OUTPUT"
