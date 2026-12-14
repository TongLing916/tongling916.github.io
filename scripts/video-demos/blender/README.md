# Blender studio shot — procedural demo

A fully procedural 9-second beauty shot for the "beautiful videos with LLMs"
article. Everything is built in `scene.py`: a dark infinity-cove studio, a
polished champagne-gold trefoil torus knot on a satin-black plinth, warm window
light + warm key + cool rim + cool fill, an 85 mm f/2.8 camera with a slow
dolly-orbit, AgX colour management, and a subtle compositor bloom.

Deterministic: no external assets, no random values.
Output: 1920x1080, 30 fps, 270 frames (9 s).

## Requirements

- Blender 5.3.1 at `/opt/homebrew/bin/blender` (EEVEE, Metal acceptable)
- ffmpeg/ffprobe at `/opt/homebrew/bin/ffmpeg` / `/opt/homebrew/bin/ffprobe`
  (Homebrew build with libx264; the PATH `ffmpeg` may be an AMR-only build)

Run all commands from the repository root.

## 1. Look at one frame first (half resolution, ~8 s)

```bash
DEMO_TEST=1 \
  /opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 \
  --python scripts/video-demos/blender/scene.py
# -> /tmp/blender-demo-frames-<pid>/test.png   (960x540)
```

`DEMO_OUT=/tmp/somewhere` picks the output directory, and
`DEMO_TEST_FRAME=270` picks the frame (default 135). Set `DEMO_RES_PERCENT=100`
to preview a full-resolution still.

## 2. Render the animation (EEVEE, 16 samples, ~3 s/frame on an M1 Pro)

```bash
FRAMES=/tmp/blender-demo-frames-llm-video
rm -rf "$FRAMES"
DEMO_OUT="$FRAMES" \
  /opt/homebrew/bin/blender -b --factory-startup --python-exit-code 1 \
  --python scripts/video-demos/blender/scene.py
# -> $FRAMES/frame_0001.png ... frame_0270.png
```

Optional knobs: `DEMO_EEVEE_SAMPLES=24` for extra quality,
`DEMO_ENGINE=CYCLES DEMO_CYCLES_SAMPLES=96` for the Cycles fallback,
`DEMO_RENDER_START=100 DEMO_RENDER_END=160` to re-render a sub-range.

## 3. Encode H.264 (yuv420p, +faststart)

```bash
FRAMES=/tmp/blender-demo-frames-llm-video
/opt/homebrew/bin/ffmpeg -y -framerate 30 -i "$FRAMES/frame_%04d.png" \
  -c:v libx264 -preset slow -crf 18 -pix_fmt yuv420p -movflags +faststart \
  assets/video/llm-video/demo-blender.mp4
```

If the file exceeds 8 MB, re-encode with `-crf 21` (slower preset optional).

## 4. Poster frame and contact sheet

Poster at 2.5 s:

```bash
/opt/homebrew/bin/ffmpeg -y -ss 2.5 -i assets/video/llm-video/demo-blender.mp4 \
  -frames:v 1 -q:v 2 assets/video/llm-video/demo-blender.jpg
```

Contact sheet, 12 frames (every 24th frame) tiled 4x3:

```bash
/opt/homebrew/bin/ffmpeg -y -i assets/video/llm-video/demo-blender.mp4 \
  -vf "select='not(mod(n,24))',scale=480:270,tile=4x3" -frames:v 1 -q:v 3 \
  assets/video/llm-video/demo-blender-contact.jpg
```

## 5. Verify

```bash
/opt/homebrew/bin/ffprobe -v error -select_streams v:0 \
  -show_entries stream=codec_name,width,height,r_frame_rate,pix_fmt,nb_frames,duration \
  -of default=noprint_wrappers=1 assets/video/llm-video/demo-blender.mp4
```

Expected: `h264`, `1920x1080`, `30/1`, `yuv420p`, 270 frames, 9.0 s.

## Notes

- Render frames only ever go to `/tmp`; nothing is written into the repo
  except the three deliverables under `assets/video/llm-video/`.
- The scene is single-image deterministic, but EEVEE TAA sampling can differ
  microscopically between runs; the look is stable.
- The camera dollies from 8.45 m to 7.85 m with a 4.5° orbit. Focus is
  keyframed to sit 1 cm behind the sculpture surface along the camera ray.
- The cove is deliberately matte (specular 0): the dark studio falloff comes
  from the window/key/rim light placement, not from glossy wall reflections.
