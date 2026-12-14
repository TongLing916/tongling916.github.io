# Manim easing-curve demo

A ~7 s, 1920×1080 @ 60 fps, 3Blue1Brown-style clip comparing two easing curves
(`smoothstep` vs. `smootherstep`) — drawn with Manim Community Edition using
`Text` only (no LaTeX).

## Requirements

- macOS with Homebrew `cairo` and `pango` (Manim's rendering backend):
  ```bash
  brew install cairo pango pkg-config
  ```
- Python 3.9+ and [`uv`](https://docs.astral.sh/uv/)
- `ffmpeg` with libx264 for the final encode/poster (Homebrew build):
  ```bash
  brew install ffmpeg
  ```

## 1. Create an isolated environment (outside the repo)

```bash
uv venv -p 3.12 /tmp/manim-demo/venv
uv pip install --python /tmp/manim-demo/venv/bin/python manim
```

If `pkg-config` cannot find cairo/pango on Apple Silicon, prefix commands with:

```bash
export PKG_CONFIG_PATH=/opt/homebrew/lib/pkgconfig
```

## 2. Render

From this directory (`scripts/video-demos/manim/`):

```bash
/tmp/manim-demo/venv/bin/manim -qh scene.py EasingCurves
```

`-qh` renders 1920×1080 at 60 fps. The file is written to
`media/videos/scene/1080p60/EasingCurves.mp4` (relative to the working
directory). To keep render artifacts out of the repo, point Manim elsewhere:

```bash
/tmp/manim-demo/venv/bin/manim -qh scene.py EasingCurves \
  --media_dir /tmp/manim-demo/media
```

## 3. Finalize for the web

Remux without re-encoding, with `+faststart` (moov atom first) and yuv420p:

```bash
ffmpeg -i /tmp/manim-demo/media/videos/scene/1080p60/EasingCurves.mp4 \
  -c:v libx264 -preset slow -crf 20 -pix_fmt yuv420p \
  -movflags +faststart \
  /path/to/repo/assets/video/llm-video/demo-manim.mp4
```

Poster frame (3.9 s: both dots visible and maximally separated):

```bash
ffmpeg -ss 3.9 -i /path/to/repo/assets/video/llm-video/demo-manim.mp4 \
  -frames:v 1 -q:v 2 /path/to/repo/assets/video/llm-video/demo-manim.jpg
```

## Verify

```bash
ffprobe -v error -select_streams v:0 \
  -show_entries stream=codec_name,width,height,r_frame_rate,pix_fmt,nb_frames \
  -show_entries format=duration,size \
  -of default=noprint_wrappers=1 \
  /path/to/repo/assets/video/llm-video/demo-manim.mp4
```

Expected: `codec_name=h264`, `1920x1080`, `r_frame_rate=60/1`,
`pix_fmt=yuv420p`, duration ≈ 7 s, size ≤ 8 MB.

## Notes

- All on-screen text uses `Text` (manimpango/Pango); no `Tex`/`MathTex`, so no
  LaTeX distribution is needed. Formulas use Unicode superscripts.
- The font is `Times New Roman` (a CMU-Serif-like serif preinstalled on macOS;
  Hoefler Text was tried but its upright face falls back to sans under Pango).
  To pin a different font, edit `SERIF` at the top of `scene.py` — e.g.
  `"CMU Serif"` after installing cm-unicode.
- `-ql` (480p15) is handy for quick layout checks:
  `manim -ql scene.py EasingCurves`.
