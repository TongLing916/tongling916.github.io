# tongling916.github.io — 项目规则

## 移动端阅读（所有文章 / 页面）

发布前必须在手机宽度（390×844）和桌面宽度（1440×900）各验证一次。不是“页面不横向溢出”就够了，还要看字号、表格、图表和 TOC 是否真的可读。

- **页面**：`document.documentElement.scrollWidth <= window.innerWidth + 1`；正文不小于 16px；标题、代码、公式不能撑破容器。
- **表格**：
  - 手机端：≤3 列的 `<table>` 在 `@media (max-width: 640px)` 下自动适配屏宽（`assets/css/main.css`）。
  - ≥4 列：`assets/js/site.js` 自动统计列数（含 colspan）并加 `class="table-wide"`，按 `8rem × 列数` 保证可读列宽（4 列 32rem，8 列 64rem），在 `.table-wrap` 内部横向滚动；页面本身仍然不能横滚。
  - ≤3 列但内容很长、需要更宽的表格，仍可手动加 `class="table-wide"` 强制最小 32rem。列数能减就减，能拆成两张表就拆。
- **图表**：ECharts 必须 responsive；手机宽度下每张图都要 `data-chart-ready="true"`，图例/坐标轴字号可读，支持触摸拖动/双指缩放；关键数字不要只放在 hover tooltip 里，正文或图注要能直接看到。
- **TOC**：手机端 TOC 浮动按钮可打开、可跳转、可关闭；锚点 id 不重复。
- **代码 / 公式**：代码块内部横滚，不撑破页面；KaTeX 无 error、无未渲染的 `.kdmath`。
- **验证**：
  ```bash
  SMOKE_BASE=http://127.0.0.1:8081 node scripts/smoke_test.js
  ```
  重点看 `mobile ... no horizontal overflow`、`mobile ... charts ready`、`all notes: no mobile overflow`、`all notes: 4+ col tables classified wide`、`all notes: no KaTeX errors`。
- **发布后**：用 Playwright 以 390×844 打开线上文章，确认 `scrollWidth == innerWidth`、所有图表 ready、无 console error。
- 移动端不是“缩小版桌面”：窄屏优先单列、短段落、少列宽表；能拆的表就拆，能放正文的数字不要只放图里。

## 文章发布检查

1. `python3 scripts/check_content.py`
2. `bundle exec jekyll build`
3. `SMOKE_BASE=http://127.0.0.1:8081 node scripts/smoke_test.js`（重点看 mobile / all notes）
4. 390×844 与 1440×900 各看一次：宽表内部横滚、图表 ready、TOC 可用、无 console error。
5. push master 后等 GitHub Actions，线上再按 390×844 复查。

## 文件约定

- `AGENTS.md` 是指向 `CLAUDE.md` 的软链接；只改 `CLAUDE.md`，不要在 `AGENTS.md` 上单独改。
- 文章：`_posts/YYYY-MM-DD-slug.html` + `layout: html-post`；图表数据放 `assets/data/<slug>/`；系列信息在 `_data/series.yml`。
