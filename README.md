# Tong's Blog

Notes from the latent space of robot perception: visual SLAM, VIO, dense
reconstruction, the linear algebra underneath, and the C++ that holds it together.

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
```

## Conventions

- Front matter: `title`, `date`, `description` (required, plain text, ≤ 160 chars),
  optional `series` + `series_order`, `featured: true`, `tags`.
- Mathematics: `$$...$$` for both inline and display math. kramdown wraps it in
  `.kdmath`, a build hook escapes `<`, `>` and `&`, and `assets/js/math.js` renders
  it with KaTeX (then reveals it, so there is no flash of raw LaTeX).
  Never use single `$`.
- Code fences always declare a language; use `text` for output samples.
- Images are local (`/img/...`), always with alt text.
- Headings in the body start at `h2` (the title is the `h1`).

## Deploy

Push to `master`. `.github/workflows/pages.yml` lints the content, builds with
Jekyll 4 and publishes the artifact to GitHub Pages. The site itself needs no
custom plugins, so it also builds on the legacy Pages pipeline if you ever pin
Jekyll 3.9 — but the workflow is the supported path.

One-time repository setting: **Settings → Pages → Source: GitHub Actions**.
