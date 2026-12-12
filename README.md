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
that every code fence declares a language.

`scripts/migrate_content.py` is the idempotent migration that produced the current
front matter (descriptions, series, image localisation). Running it again is a
no-op unless new posts need the same normalisation.

## Structure

```
_includes/      head, nav, footer, post card, series navigation
_layouts/       default, post, page
_posts/         the notes (Markdown + front matter)
assets/css/     main.css (design system), syntax.css (Rouge tokens)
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
