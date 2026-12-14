# three.js demo — deterministic headless capture

A short, dark, premium-looking three.js scene rendered frame-by-frame in headless
Chrome and encoded with ffmpeg. This is the reference example for the
"web animation → headless Chrome frames → ffmpeg" section of the LLM video
article.

## Output

| File | Spec |
| --- | --- |
| `assets/video/llm-video/demo-threejs.mp4` | H.264 High, 1920×1080, 60 fps, 5.5 s (330 frames), yuv420p, `+faststart`, ≈5.9 MB |
| `assets/video/llm-video/demo-threejs.jpg` | 1920×1080 poster (frame 165, t = 2.75 s) |

## Commands

```bash
# Full render (330 frames, 5.5 s) with a local HTTP server + headless Chrome
node scripts/video-demos/threejs/render.mjs

# Keep the captured /tmp/threejs-frames-* PNGs
KEEP_FRAMES=1 node scripts/video-demos/threejs/render.mjs

# Custom frame count / quality / destinations
FRAMES=300 CRF=22 OUT=/tmp/demo.mp4 POSTER=/tmp/demo.jpg \
  node scripts/video-demos/threejs/render.mjs
```

Requirements:

- Node 20+ (uses `fetch`, ES modules)
- Playwright installed at `/tmp/pw-node/node_modules/playwright` (override with `PW_MODULE`)
- Google Chrome (Playwright `channel: 'chrome'`)
- `python3` for the static server
- `/opt/homebrew/bin/ffmpeg` + `ffprobe` with libx264 (the `ffmpeg` on `PATH` may lack it)
- three.js is vendored at `vendor/three.module.js` — no network needed at render time

## How it works

1. `python3 -m http.server` serves this directory on a free port. ES modules do
   not load over `file://`.
2. Chrome launches headless with
   `--enable-gpu --use-angle=metal --ignore-gpu-blocklist ...`. The script reads
   `WEBGL_debug_renderer_info` and logs the actual renderer. If the WebGL context
   cannot be created it relaunches with `--use-angle=swiftshader`.
3. `index.html` exposes `window.seek(t)`. It sets every uniform, camera position,
   rotation and opacity from `t` alone (no `THREE.Clock`, no accumulating state,
   no unseeded `Math.random`), then renders. The initial `seek(0)` warms the
   pipeline.
4. For each frame `i`: `seek(i / 60)`, wait two `requestAnimationFrame` ticks,
   `page.screenshot()` a 1920×1080 PNG into a unique `mkdtemp` directory.
5. Encode the sequence:

   ```bash
   /opt/homebrew/bin/ffmpeg -framerate 60 -start_number 0 \
     -i /tmp/threejs-frames-XXXX/%05d.png \
     -c:v libx264 -preset slow -crf 22 -pix_fmt yuv420p \
     -movflags +faststart assets/video/llm-video/demo-threejs.mp4
   ```

   `crf 22` (not the more common 18) is deliberate: the 24k twinkling particles
   and animated fine detail exceed 8 MB at crf 18. If the result is still over
   8 MB, the script steps CRF up to 26 automatically.
6. `ffprobe` asserts codec/dimensions/fps/frame count/duration/size, then the
   poster frame is extracted with ffmpeg.

## Scene

- Fullscreen shader gradient with drifting teal/violet nebulae and a static
  dither (kills banding, cheap to encode).
- 24,000-point stardust orb: ~55 % on a shell, the rest filling the volume;
  teal at the top, violet at the bottom; rear hemisphere dimmed for depth.
- Three tilted additive orbit rings with glowing satellites.
- Soft core/halo sprites, sparse background stars, faint near dust.
- Post pass: subtle chromatic aberration, vignette, deterministic grain
  (`uGrain` uniform, default 0.004), fade in/out over 0.55 s.

## Previewing interactively

```bash
cd scripts/video-demos/threejs
python3 -m http.server 8080
# open http://127.0.0.1:8080/index.html
# in DevTools: seek(2.75)
```

`window.__DEBUG` exposes the renderer, scenes, camera, materials and `seek` for
tuning; `window.WEBGL_INFO` reports the live WebGL renderer string.
