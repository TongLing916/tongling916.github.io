#!/usr/bin/env node
/**
 * Deterministic headless capture for the three.js demo.
 *
 * Renders every frame of the scene by calling window.seek(t), screenshots it,
 * then encodes the PNG sequence with ffmpeg (libx264, yuv420p, faststart).
 *
 * Usage:
 *   node render.mjs                 # 330 frames @ 60fps -> 5.5 s
 *   FRAMES=300 node render.mjs      # custom frame count
 *   KEEP_FRAMES=1 node render.mjs   # keep the /tmp/threejs-frames-* directory
 *
 * Env:
 *   FRAMES       frame count (default 330)
 *   CRF          x264 quality (default 22; crf 18 with this much fine detail
 *                exceeds the 8 MB deliverable cap)
 *   OUT          output mp4 (default <repo>/assets/video/llm-video/demo-threejs.mp4)
 *   POSTER       poster jpg (default <repo>/assets/video/llm-video/demo-threejs.jpg)
 *   PW_MODULE    path to the playwright package (default /tmp/pw-node/node_modules/playwright)
 *   FFMPEG       ffmpeg binary (default /opt/homebrew/bin/ffmpeg)
 *   FFPROBE      ffprobe binary (default /opt/homebrew/bin/ffprobe)
 *   KEEP_FRAMES  set to 1 to keep the captured PNGs
 */
import fs from 'node:fs';
import os from 'node:os';
import net from 'node:net';
import path from 'node:path';
import { spawn, spawnSync } from 'node:child_process';
import { fileURLToPath, pathToFileURL } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const REPO_ROOT = path.resolve(HERE, '../../..');

const WIDTH = 1920;
const HEIGHT = 1080;
const FPS = 60;
const FRAMES = Number(process.env.FRAMES || 330);
const CRF = Number(process.env.CRF || 22);
const MAX_CRF = 26;
const OUT = process.env.OUT || path.join(REPO_ROOT, 'assets/video/llm-video/demo-threejs.mp4');
const POSTER = process.env.POSTER || path.join(REPO_ROOT, 'assets/video/llm-video/demo-threejs.jpg');
const PW_MODULE = process.env.PW_MODULE || '/tmp/pw-node/node_modules/playwright';
const FFMPEG = process.env.FFMPEG || '/opt/homebrew/bin/ffmpeg';
const FFPROBE = process.env.FFPROBE || '/opt/homebrew/bin/ffprobe';
const KEEP_FRAMES = process.env.KEEP_FRAMES === '1';
const MAX_BYTES = 8 * 1024 * 1024;

const COMMON_ARGS = [
  '--enable-gpu',
  '--ignore-gpu-blocklist',
  '--disable-partial-raster',
  '--hide-scrollbars',
  '--force-color-profile=srgb'
];

function log(...args) {
  console.log(...args);
}

function assert(cond, message) {
  if (!cond) throw new Error(message);
}

function getFreePort() {
  return new Promise((resolve, reject) => {
    const srv = net.createServer();
    srv.unref();
    srv.on('error', reject);
    srv.listen(0, '127.0.0.1', () => {
      const { port } = srv.address();
      srv.close(() => resolve(port));
    });
  });
}

async function waitForServer(url, timeoutMs = 15000) {
  const started = Date.now();
  while (Date.now() - started < timeoutMs) {
    try {
      const res = await fetch(url);
      if (res.ok) return;
    } catch {
      // server not up yet
    }
    await new Promise((r) => setTimeout(r, 120));
  }
  throw new Error(`HTTP server did not become ready at ${url}`);
}

async function startServer(dir, port) {
  const proc = spawn('python3', ['-m', 'http.server', '--bind', '127.0.0.1', String(port), '--directory', dir], {
    stdio: ['ignore', 'ignore', 'pipe']
  });
  let stderr = '';
  proc.stderr.on('data', (d) => { stderr += d.toString(); });
  proc.on('exit', (code) => {
    if (code !== 0 && code !== null) console.error(`[server] exited with ${code}: ${stderr}`);
  });
  return proc;
}

async function stopServer(proc) {
  if (!proc || proc.exitCode !== null) return;
  proc.kill('SIGTERM');
  await new Promise((resolve) => {
    const timer = setTimeout(() => { proc.kill('SIGKILL'); resolve(); }, 2000);
    proc.on('exit', () => { clearTimeout(timer); resolve(); });
  });
}

async function launchBrowser(chromium, angle) {
  const args = ['--use-angle=' + angle, ...COMMON_ARGS];
  log(`[browser] launching Chrome headless with --use-angle=${angle}`);
  return chromium.launch({ channel: 'chrome', headless: true, args });
}

async function openScene(browser, url) {
  const context = await browser.newContext({
    viewport: { width: WIDTH, height: HEIGHT },
    deviceScaleFactor: 1
  });
  const page = await context.newPage();
  const pageErrors = [];
  page.on('pageerror', (err) => pageErrors.push(String(err)));
  page.on('console', (msg) => {
    if (msg.type() === 'error') pageErrors.push(msg.text());
  });

  await page.goto(url, { waitUntil: 'load', timeout: 30000 });
  await page.waitForFunction(
    () => window.__READY === true || window.__SCENE_ERROR,
    undefined,
    { timeout: 30000 }
  );

  const sceneError = await page.evaluate(() => window.__SCENE_ERROR || null);
  if (sceneError) {
    throw new Error(`Scene failed to initialise:\n${sceneError}\nPage errors:\n${pageErrors.join('\n')}`);
  }

  const info = await page.evaluate(() => window.WEBGL_INFO);
  return { context, page, info, pageErrors };
}

async function probeWebglRenderer(page) {
  return page.evaluate(() => {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2') || canvas.getContext('webgl');
    if (!gl) return null;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    return {
      version: gl.getParameter(gl.VERSION),
      vendor: ext ? gl.getParameter(ext.UNMASKED_VENDOR_WEBGL) : '',
      renderer: ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : ''
    };
  });
}

async function captureFrames(page, framesDir, frameCount) {
  const started = Date.now();
  for (let i = 0; i < frameCount; i++) {
    const t = i / FPS;
    await page.evaluate((time) => window.seek(time), t);
    await page.evaluate(() => new Promise((resolve) => {
      requestAnimationFrame(() => requestAnimationFrame(() => resolve()));
    }));
    await page.screenshot({
      path: path.join(framesDir, `${String(i).padStart(5, '0')}.png`),
      type: 'png',
      clip: { x: 0, y: 0, width: WIDTH, height: HEIGHT }
    });
    if (i === 0 || (i + 1) % 30 === 0 || i === frameCount - 1) {
      const elapsed = (Date.now() - started) / 1000;
      const rate = (i + 1) / elapsed;
      const eta = (frameCount - i - 1) / rate;
      log(`[capture] frame ${i + 1}/${frameCount}  ${rate.toFixed(1)} fps  elapsed ${elapsed.toFixed(1)}s  eta ${eta.toFixed(1)}s`);
    }
  }
  return (Date.now() - started) / 1000;
}

function run(cmd, args, label) {
  const res = spawnSync(cmd, args, { stdio: 'inherit' });
  if (res.error) throw res.error;
  if (res.status !== 0) throw new Error(`${label} failed with exit code ${res.status}`);
}

function encode(framesDir, outPath, frameCount) {
  const args = [
    '-y',
    '-framerate', String(FPS),
    '-start_number', '0',
    '-i', path.join(framesDir, '%05d.png'),
    '-frames:v', String(frameCount),
    '-c:v', 'libx264',
    '-preset', 'slow',
    '-crf', String(CRF),
    '-pix_fmt', 'yuv420p',
    '-movflags', '+faststart',
    outPath
  ];
  log(`[encode] ${FFMPEG} ${args.join(' ')}`);
  run(FFMPEG, args, 'ffmpeg encode');
}

function probeMp4(file) {
  const res = spawnSync(FFPROBE, [
    '-v', 'error',
    '-select_streams', 'v:0',
    '-count_frames',
    '-show_entries', 'stream=codec_name,width,height,pix_fmt,r_frame_rate,avg_frame_rate,nb_read_frames',
    '-show_entries', 'format=duration,size,bit_rate',
    '-of', 'json',
    file
  ], { encoding: 'utf8' });
  if (res.error) throw res.error;
  if (res.status !== 0) throw new Error(`ffprobe failed: ${res.stderr}`);
  return JSON.parse(res.stdout);
}

function makePoster(file, outPath, frameCount) {
  const frame = Math.round(frameCount * 0.5);
  const args = [
    '-y',
    '-i', file,
    '-vf', `select=eq(n\\,${frame})`,
    '-frames:v', '1',
    '-update', '1',
    '-q:v', '2',
    outPath
  ];
  log(`[poster] extracting frame ${frame} -> ${outPath}`);
  run(FFMPEG, args, 'ffmpeg poster');
}

async function main() {
  assert(Number.isInteger(FRAMES) && FRAMES > 0, `Invalid FRAMES: ${process.env.FRAMES}`);
  for (const bin of [FFMPEG, FFPROBE]) {
    assert(fs.existsSync(bin), `Required binary not found at ${bin}`);
  }
  assert(fs.existsSync(path.join(HERE, 'index.html')), 'index.html missing');
  assert(fs.existsSync(path.join(HERE, 'vendor', 'three.module.js')), 'vendor/three.module.js missing');
  fs.mkdirSync(path.dirname(OUT), { recursive: true });
  fs.mkdirSync(path.dirname(POSTER), { recursive: true });

  const { chromium } = await import(pathToFileURL(path.join(PW_MODULE, 'index.mjs')).href);

  const port = await getFreePort();
  const url = `http://127.0.0.1:${port}/index.html`;
  const server = await startServer(HERE, port);
  log(`[server] serving ${HERE} at ${url}`);

  const framesDir = await fs.promises.mkdtemp(path.join(os.tmpdir(), 'threejs-frames-'));
  log(`[capture] frames directory: ${framesDir}`);

  let browser = null;
  let context = null;
  let captureSeconds = 0;
  let info = null;

  try {
    await waitForServer(url);

    let usedAngle = 'metal';
    browser = await launchBrowser(chromium, usedAngle);
    try {
      const opened = await openScene(browser, url);
      context = opened.context;
      info = opened.info;
      if (opened.pageErrors.length) log('[page] errors:', opened.pageErrors);
    } catch (metalErr) {
      log(`[browser] Metal WebGL attempt failed: ${metalErr.message}`);
      log('[browser] falling back to --use-angle=swiftshader');
      await browser.close();
      usedAngle = 'swiftshader';
      browser = await launchBrowser(chromium, usedAngle);
      const opened = await openScene(browser, url);
      context = opened.context;
      info = opened.info;
      if (opened.pageErrors.length) log('[page] errors:', opened.pageErrors);
    }

    const probePage = context.pages()[0];
    const probe = await probeWebglRenderer(probePage);
    log(`[webgl] ${JSON.stringify({ usedAngle, ...info, probe }, null, 2)}`);
    if (probe && /swiftshader|software/i.test(probe.renderer || '')) {
      log('[webgl] WARNING: renderer is software (SwiftShader); capture will be slower.');
    }

    captureSeconds = await captureFrames(context.pages()[0], framesDir, FRAMES);
    log(`[capture] done in ${captureSeconds.toFixed(1)}s (${(FRAMES / captureSeconds).toFixed(1)} fps)`);

    const encodeStart = Date.now();
    encode(framesDir, OUT, FRAMES);
    const encodeSeconds = (Date.now() - encodeStart) / 1000;
    log(`[encode] done in ${encodeSeconds.toFixed(1)}s`);

    // safety net: the fine particle field is expensive at low CRF,
    // so step up until the deliverable fits the 8 MB cap
    let crf = CRF;
    while (fs.statSync(OUT).size > MAX_BYTES && crf < MAX_CRF) {
      crf += 2;
      log(`[encode] output exceeds 8 MB, retrying at crf ${crf}`);
      run(FFMPEG, [
        '-y', '-framerate', String(FPS), '-start_number', '0',
        '-i', path.join(framesDir, '%05d.png'),
        '-frames:v', String(FRAMES),
        '-c:v', 'libx264', '-preset', 'slow', '-crf', String(crf),
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
        OUT
      ], 'ffmpeg re-encode');
    }

    makePoster(OUT, POSTER, FRAMES);

    const probeData = probeMp4(OUT);
    const stream = probeData.streams[0];
    const format = probeData.format;
    const fpsNum = String(stream.r_frame_rate);
    const duration = Number(format.duration);
    const size = Number(format.size);

    log('[verify]', JSON.stringify(probeData, null, 2));
    assert(stream.codec_name === 'h264', `unexpected codec ${stream.codec_name}`);
    assert(stream.width === WIDTH && stream.height === HEIGHT, `unexpected dimensions ${stream.width}x${stream.height}`);
    assert(stream.pix_fmt === 'yuv420p', `unexpected pix_fmt ${stream.pix_fmt}`);
    assert(fpsNum === '60/1', `unexpected frame rate ${fpsNum}`);
    assert(Number(stream.nb_read_frames) === FRAMES, `expected ${FRAMES} frames, found ${stream.nb_read_frames}`);
    assert(Math.abs(duration - FRAMES / FPS) < 0.06, `unexpected duration ${duration}`);
    assert(size <= MAX_BYTES, `output is ${(size / 1024 / 1024).toFixed(2)} MB, over the 8 MB limit`);

    const posterSize = fs.statSync(POSTER).size;
    log('');
    log('=== DONE ===');
    log(`renderer      : ${info.renderer || 'unknown'} (vendor: ${info.vendor || 'unknown'})`);
    log(`capture       : ${captureSeconds.toFixed(1)}s for ${FRAMES} frames`);
    log(`video         : ${OUT}  ${(size / 1024 / 1024).toFixed(2)} MB  ${stream.width}x${stream.height} ${fpsNum} ${stream.pix_fmt} ${duration.toFixed(3)}s`);
    log(`poster        : ${POSTER}  ${(posterSize / 1024).toFixed(0)} KB`);
    log(`frames dir    : ${KEEP_FRAMES ? framesDir : '(removed)'}`);
  } finally {
    if (context) await context.close().catch(() => {});
    if (browser) await browser.close().catch(() => {});
    await stopServer(server);
    if (!KEEP_FRAMES) {
      fs.rmSync(framesDir, { recursive: true, force: true });
    }
  }
}

main().catch((err) => {
  console.error('[fatal]', err && err.stack || err);
  process.exitCode = 1;
});
