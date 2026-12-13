# Tong's Blog

A personal notebook: code, mathematics, and ideas that are still taking shape.
The home-page copy lives in `_data/i18n.yml` (the `hero` block for each language),
so the site is not pinned to any one topic.

A dependency-free static site: Jekyll for templating, one hand-written CSS design
system, a small WebGL shader for the hero, KaTeX for mathematics. Dark and light
themes, system preference by default.

## Local preview

Requires Ruby 3.x (tested on Ruby 4) with Bundler, and Jekyll 4.4.

```bash
bundle install
bundle exec jekyll serve --livereload    # http://localhost:4000
```

## Content workflow

```bash
python3 scripts/check_content.py     # lint: descriptions, images, math, headings, fences
python3 scripts/analyze_content.py   # optional, verbose inventory of the posts
```

The lint must pass before a deploy. It checks that every post has a description,
that no image is remote or missing, that alt text exists, that no single-dollar
LaTeX is left in the prose, that headings start at `h2` without level jumps, and
that every code fence declares a language. It now also scans `_posts/*.html`,
raw `<img>`/`<iframe>` tags in Markdown posts, and iframe `title`/`loading`
attributes.

`scripts/migrate_content.py` is the idempotent migration that produced the current
front matter (descriptions, series, image localisation). It is Markdown-only;
HTML posts are not touched by it.

## Structure

```
_includes/      head, nav, footer, post card, series nav, ai-note, rich-icons
_layouts/       default, post, html-post, page
_posts/         the notes (Markdown or HTML, plus front matter)
assets/css/     main.css (design system), rich.css (rich-post components), syntax.css
assets/js/      site.js (interactions), hero-shader.js (WebGL), math.js (KaTeX)
assets/fonts/   Inter, Space Grotesk, JetBrains Mono (woff2, OFL)
assets/vendor/  vendored KaTeX
img/            post images; unused originals live in img/_archive (not published)
scripts/        content analysis, migration and lint
_plugins/       kdmath_escape.rb (escapes < > & in TeX before the browser parses it)
_data/i18n.yml  interface strings for every language
en/             the English edition of the pages (posts stay wherever they are)
zh/             redirects from the old Chinese URLs to /
```

## Writing

Front matter is a suggestion, not a contract. Only `title` and `date` (from the
filename) really matter; everything else has a fallback:

```yaml
---
layout: post
title: "An essay with no tags and no description"
date: 2026-01-20
tags: [Notes]        # optional
description: "…"     # optional; the excerpt / first paragraph is used instead
series: DSO          # optional; a series card appears automatically
series_order: 3      # optional
featured: true       # optional; pins it to the home page
---
```

- Mathematics: `$$...$$`, inline or display. kramdown wraps it in `.kdmath`, a
  build hook escapes `<`, `>` and `&`, and `assets/js/math.js` renders it with
  KaTeX. Single `$` is not parsed by kramdown (GFM), so the lint mentions it.
- Drafts: drop a file in `_drafts/` and run `bundle exec jekyll serve --drafts`.
  It will not be published until you move it to `_posts/`.
- Series: any post can start one with `series: Name`. `/series/` and the home page
  group them automatically; blurbs live in `_data/series.yml` (optional).
- Deleting posts is safe: navigation, series, related notes, sitemap, search and
  the archive are all derived from what exists.
- Images: `/img/...` keeps the build self-contained; remote URLs still work.
- Code fences: a language is nice for highlighting; `text` for output samples.
- Headings: start at `h2` and the table of contents builds itself (3+ headings).

## Post formats

1. **Markdown post** (default): `_posts/YYYY-MM-DD-slug.md`, `layout: post`.
2. **Rich Markdown post**: add `rich: true` to the front matter; raw HTML blocks
   and the `.rich-*` components work. Markdown inside a block element needs
   `markdown="1"`; keep the opening tag at column 0 and leave a blank line before
   Markdown content.
3. **HTML post**: `_posts/YYYY-MM-DD-slug.html`, `layout: html-post`. The body is
   raw HTML (no Markdown), but gets the normal post chrome, TOC, feed, search and
   sitemap. Give article `<h2>`/`<h3>` an `id` so the TOC can find them. Liquid
   still runs: use `{% raw %}` for literal `{{`/`{%`, or set
   `render_with_liquid: false` in the front matter.
4. **Standalone full HTML page** (future): a file with its own
   `<head>/<style>/<script>` belongs in a static folder, not `_posts`; link to it
   from a post. Not used on the site yet.

HTML drafts work the same way: `_drafts/*.html` + `layout: html-post`, preview
with `bundle exec jekyll serve --drafts`.

## Rich components

`assets/css/rich.css` is loaded only for `rich: true` and `html-post` pages. It
provides: `.rich-hero`/`.rich-stat`, `.rich-grid`/`.rich-card`,
`.rich-callout--info|warn|ok|danger`, `.rich-steps`/`.rich-step`,
`.rich-compare`, `.rich-figure`, `.rich-cta`, `.rich-kv`, `.rich-pill`,
`.rich-eli15`, `.rich-glossary`, `.rich-term`, `.rich-details`, `.rich-quote`,
`.rich-divider` and `.rich-calc`.

Icons are a hidden SVG sprite in `_includes/rich-icons.html`; use them with:

```html
<svg class="rich-icon" aria-hidden="true"><use href="#ri-info"></use></svg>
```

Available ids: `ri-sparkle`, `ri-gold`, `ri-chart`, `ri-scale`, `ri-shield`,
`ri-warning`, `ri-check`, `ri-book`, `ri-compass`, `ri-flame`, `ri-calculator`,
`ri-arrow-up-right`, `ri-info`, `ri-coins`, `ri-clock`, `ri-play`, `ri-x`.

## AI disclosure

Add these two fields to an AI-generated post:

```yaml
ai_generated: true
ai_note: "本文由 AI（Claude）整理，经作者编辑；仅供个人学习，不构成投资建议。"
```

The layout renders an "AI 生成" badge and a disclosure box automatically;
`ai_note` supports Markdown. Do not add a separate hand-written disclosure
blockquote — it would duplicate the rendered one.

`scripts/check_content.py` is advisory: it prints tips and exits 0. Use
`--strict` if you want it to fail a release build.

## Two languages

The interface is bilingual (Chinese at `/`, English at `/en/`). Post bodies are
never machine-translated: a note is written once, in whatever language you like.
The old `/zh/` URLs are small redirects to the Chinese root.

- A page or post renders Chinese chrome by declaring `lang: zh` in its front matter.
  Everything else falls back to English.
- Interface copy lives in `_data/i18n.yml` — copy a block to add a third language.
- When a post exists in two languages, pair them so readers (and search engines)
  can switch:

  ```yaml
  # _posts/2026-01-20-一个想法.md
  lang: zh
  translation: /2026/01/20/An-Idea/    # the other version
  translation_lang: en
  ```

  The `中文 / EN` button in the navigation uses `translation` when present,
  otherwise it goes to the other edition's home page.
- `/en/` has its own home, archive, tags, series, legacy and about pages; they are
  thin wrappers around `_includes/*.html`, so editing one include updates both editions.
- The feed, search index and sitemap are shared; `sitemap.xml` lists every page.

## Deploy

Push to `master`. `.github/workflows/pages.yml` lints the content, builds with
Jekyll 4 and publishes the artifact to GitHub Pages. The site needs no
third-party plugins, so it also builds on the legacy Pages pipeline if you ever pin
Jekyll 3.9 — but the workflow is the supported path.

One-time repository setting: **Settings → Pages → Source: GitHub Actions**.
