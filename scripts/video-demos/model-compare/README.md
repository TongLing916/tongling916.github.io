# 模型对照实验：同一提示词，两个模型各写一段 HyperFrames 动画

文章里的"同一提示词，两个模型"小实验的原始材料。

- `prompt.txt`：发给两个模型的完全相同提示词（4 秒 1920×1080 标题卡，硬性要求 HyperFrames 契约）。
- `astra.html`：GPT-6.3 Astra 的输出（经本地 magpie 网关调用）。
- `flash.html`：DeepSeek V4.1 Flash 1017 的输出（同一网关）。

两段 HTML 都是模型原始输出，仅去掉了外层 Markdown 代码围栏。

## 复现

在任一模型输出所在目录新建一个 HyperFrames 项目（把 `astra.html` 或 `flash.html` 复制为 `index.html`），然后：

```bash
npx hyperframes check --json
npx hyperframes render --fps 30 --quality draft --workers 1 --output out.mp4
```

两段输出都引用了 CDN 上的 GSAP；离线渲染时把 `https://cdn.jsdelivr.net/npm/gsap@3.15.0/dist/gsap.min.js` 换成本地的 `assets/gsap.min.js`。

## 2026-12-14 单次采样结果

| 指标 | GPT-6.3 Astra | DeepSeek V4.1 Flash 1017 |
| --- | --- | --- |
| lint | 0 error，1 warning（`nested_structure_needs_subcomposition`） | 1 error（`font_family_without_font_face`：`Inter Display` / `SFMono-Regular`），1 warning（同上） |
| runtime | 0 error | 0 error |
| 渲染 | 4.0s / 1920×1080 / 30fps，23.0s | 4.0s / 1920×1080 / 30fps，19.9s |
| 文件 | 495 KB | 1.33 MB |
| 画面 | 与右图几乎一致 | 与左图几乎一致 |

## 读法

- 两者都遵守了 `paused` 时间线、`fromTo`、注册 `window.__timelines`、`seek(0)`、无随机/时钟依赖等硬约束。
- 差异主要在字体声明的严谨性与文件体积，而不在画面风格。这说明**当 brief 足够具体、契约足够硬时，模型差距首先体现在"守约"而不是"品味"**。
- Flash 的字体 error 是检查器的保守判断：字体栈里排在后面的 `Inter Display` / `SFMono-Regular` 没有 `@font-face`，但实际渲染会回退到已解析的 Inter / Space Mono，画面没有明显损坏。检查器抓的是可交付性，不是审美。
- 这是单次采样（temperature 0.7），不能代表模型总体水平；结论只对"这类标题卡 + 这套契约"成立。
