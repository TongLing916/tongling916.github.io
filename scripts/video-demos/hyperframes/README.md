# HyperFrames 示例（文章示例 A）

12 秒、1920×1080、60fps 的标题动效短片：标题卡 → 模拟 Codex 风格窗口 → 光标点击（6.2 → 6.3）→ 三张镜头卡 → 穿窗转场 → 数据页 → 尾卡。

成片：`assets/video/llm-video/demo-web.mp4`。

## 依赖

- Node.js ≥ 22.19（本机 26.x 验证通过）
- FFmpeg（渲染需要；本机 PATH 上的 `ffmpeg` 可能是精简构建，确保用 `/opt/homebrew/bin/ffmpeg` 这类带 libx264 的版本）
- HyperFrames 0.10.42（首次 `npx` 会自动下载）

## 运行

```bash
# 在包含本 README 的目录中执行
npx hyperframes check                       # lint + 运行时 + 布局审计
npx hyperframes preview                     # Studio 预览（http://localhost:3002）
npx hyperframes render --fps 60 --quality high --crf 21 --output demo-web.mp4
```

## 结构

- `index.html`：根合成（`data-composition-id="main"`），挂载两个子合成：`film` 与 `agent-cursor`。
- `compositions/film.html`：主片场景。所有动画在一条 `paused` 的 GSAP 时间线上，注册为 `window.__timelines["film"]`。
- `compositions/components/agent-cursor.html`：来自 HyperFrames registry 的 Agent Cursor 组件（HeyGen，Apache-2.0），用来演示"AI 导演操作界面"。
- `assets/gsap.min.js`：本地 GSAP 3.15.0，避免渲染时依赖 CDN。

## 契约要点

- 时间线上的一切都是 `t` 的纯函数：没有 `Date.now()`、没有未播种的 `Math.random()`、没有 CSS keyframes / 定时器。
- 入场一律 `gsap.fromTo`（不用 `from`），避免 seek 回退时漂移。
- 动画只碰 transform / opacity / filter；不动 display / visibility / left / top / width / height。
- 布局审计对"光标压住按钮文字"给出 info 级提示，属于光标交互的正常遮挡。

## 注意

HyperFrames 仍是 pre-1.0（本文以 0.10.42 为准），CLI 与 registry 结构可能变化；升级后先跑 `npx hyperframes check`。
