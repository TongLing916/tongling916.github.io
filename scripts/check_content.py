#!/usr/bin/env python3
"""Content lint for the Jekyll posts.

Advisory by default: it prints suggestions and exits 0, because a draft or an
essay should never be blocked by a style rule. Pass --strict when you want the
old behaviour (exit 1 on any suggestion) — useful in CI for release builds.

What it looks at:
  * missing description / title
  * remote images, missing local images, empty alt text (Markdown and raw HTML)
  * raw <iframe> without a title / local src / loading="lazy"
  * single-dollar math left over (Markdown only; it would not render)
  * body headings that start above h2 or skip a level
  * fences that are unbalanced or do not declare a language (Markdown only)
  * a header-img that does not exist
  * HTML posts: layout: html-post, h1 in body, h2/h3 without an id (TOC)

Usage: python3 scripts/check_content.py [--strict]
"""

from __future__ import annotations

import re
import sys
from html.parser import HTMLParser
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POSTS = ROOT / "_posts"

FENCE = re.compile(r"^(\s*)(`{3,}|~{3,})(.*)$")
HEADING = re.compile(r"^(#{1,6})\s+(.*)$")
MD_IMAGE = re.compile(r"!\[(?P<alt>[^\]]*)\]\((?P<src>[^)\s]+)")
REMOTE = re.compile(r"^https?://", re.I)
LIQUID_OPEN = re.compile(r"\{%\s*(highlight|raw)\b")
LIQUID_CLOSE = re.compile(r"\{%\s*end(highlight|raw)\s*%\}")
INLINE_CODE = re.compile(r"`[^`]*`")
LIQUID_VALUE = re.compile(r"\{\{|\{%")


def split_front_matter(text: str) -> tuple[dict[str, str], str]:
    if not text.startswith("---\n"):
        return {}, text
    end = text.find("\n---", 3)
    if end == -1:
        return {}, text
    meta = {}
    for line in text[3:end].strip("\n").splitlines():
        if not line.strip() or line.startswith((" ", "-", "#")):
            continue
        key, _, value = line.partition(":")
        meta[key.strip()] = value.strip().strip('"').strip("'")
    return meta, text[end + 4 :].lstrip("\n")


class HTMLAudit(HTMLParser):
    """Collect headings, images and iframes from a raw HTML fragment."""

    def __init__(self) -> None:
        super().__init__(convert_charrefs=True)
        self.headings: list[tuple[int, int, str, str]] = []
        self.images: list[tuple[int, str, str]] = []
        self.iframes: list[tuple[int, str, str, str]] = []
        self._heading: tuple[int, int] | None = None
        self._heading_text: list[str] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        line, _ = self.getpos()
        values = {key: (value or "") for key, value in attrs}
        if tag in {"h1", "h2", "h3", "h4", "h5", "h6"}:
            self._heading = (line, int(tag[1]))
            self._heading_text = []
        elif tag == "img":
            self.images.append((line, values.get("src", ""), values.get("alt", "")))
        elif tag == "iframe":
            self.iframes.append(
                (line, values.get("src", ""), values.get("title", ""), values.get("loading", ""))
            )

    def handle_endtag(self, tag: str) -> None:
        if self._heading and tag == f"h{self._heading[1]}":
            line, level = self._heading
            text = " ".join("".join(self._heading_text).split())[:50]
            self.headings.append((line, level, text, ""))
            self._heading = None
            self._heading_text = []

    def handle_data(self, data: str) -> None:
        if self._heading is not None:
            self._heading_text.append(data)


VOID_TAGS = {
    "area", "base", "br", "col", "embed", "hr", "img", "input",
    "link", "meta", "param", "source", "track", "wbr",
}


class HTMLHeadingAudit(HTMLParser):
    """Heading collector for HTML posts.

    Headings inside rich components (cards, steps, glossary groups, etc.) are
    visual labels, not article sections: they are skipped so they neither join
    the TOC-id check nor break the h2/h3 level order.
    """

    def __init__(self) -> None:
        super().__init__(convert_charrefs=True)
        self.headings: list[tuple[int, int, str, str]] = []
        self._heading: tuple[int, int, str] | None = None
        self._heading_text: list[str] = []
        self._stack: list[tuple[str, bool]] = []
        self._inside_component = False

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        values = {key: (value or "") for key, value in attrs}
        if tag not in VOID_TAGS:
            is_component = "rich-" in values.get("class", "")
            inside = self._inside_component or is_component
            self._stack.append((tag, inside))
            self._inside_component = inside
        if tag in {"h1", "h2", "h3", "h4", "h5", "h6"} and not self._inside_component:
            line, _ = self.getpos()
            self._heading = (line, int(tag[1]), values.get("id", ""))
            self._heading_text = []

    def handle_endtag(self, tag: str) -> None:
        if tag not in VOID_TAGS:
            while self._stack:
                opened, _ = self._stack.pop()
                if opened == tag:
                    break
            self._inside_component = self._stack[-1][1] if self._stack else False
        if self._heading and tag == f"h{self._heading[1]}":
            line, level, heading_id = self._heading
            text = " ".join("".join(self._heading_text).split())[:50]
            self.headings.append((line, level, text, heading_id))
            self._heading = None
            self._heading_text = []

    def handle_data(self, data: str) -> None:
        if self._heading is not None:
            self._heading_text.append(data)


def image_problem(src: str, alt: str) -> list[str]:
    problems: list[str] = []
    if not src or LIQUID_VALUE.search(src):
        return problems
    if REMOTE.match(src):
        problems.append(f"remote image {src[:70]}")
        return problems
    if not alt.strip():
        problems.append(f"image without alt text ({src[:60]})")
    if src.startswith("/"):
        local = ROOT / src.lstrip("/").split("?")[0]
        if not local.exists():
            problems.append(f"missing image {src}")
    else:
        problems.append(f"relative image path; prefer /img/... ({src[:60]})")
    return problems


def iframe_problems(src: str, title: str, loading: str) -> list[str]:
    problems: list[str] = []
    if not src or LIQUID_VALUE.search(src):
        problems.append("iframe without a concrete src")
        return problems
    if REMOTE.match(src):
        problems.append(f"remote iframe {src[:70]}")
    elif src.startswith("/"):
        local = ROOT / src.lstrip("/").split("?")[0]
        if not local.exists():
            problems.append(f"iframe target missing {src}")
    else:
        problems.append(f"relative iframe src; prefer /... ({src[:60]})")
    if not title.strip():
        problems.append("iframe without a title")
    if loading.lower() != "lazy":
        problems.append(f'iframe should use loading="lazy" ({src[:60]})')
    return problems


def check_headings(
    name: str, headings: list[tuple[int, int, str, str]], html: bool, errors: list[str], warnings: list[str]
) -> None:
    if not headings:
        return
    if html:
        h1 = [heading for heading in headings if heading[1] == 1]
        if h1:
            errors.append(f"{name}:{h1[0][0]}: h1 in body (the layout already renders the title)")
        for line, level, label, heading_id in headings:
            if level in (2, 3) and not heading_id:
                warnings.append(f"{name}:{line}: h{level} without id (won't appear in the TOC): {label}")
    first = headings[0][1]
    if first > 2:
        errors.append(f"{name}: first body heading is h{first} (want h2)")
    previous = first
    for line, level, label, _ in headings:
        if level > previous + 1:
            errors.append(f"{name}:{line}: heading jumps h{previous} -> h{level} ({label})")
        previous = level


def lint_markdown(path: Path, meta: dict[str, str], body: str, errors: list[str], warnings: list[str]) -> None:
    name = path.name
    fence = None
    liquid = False
    headings: list[tuple[int, int, str, str]] = []
    html_lines: list[str] = []

    for number, line in enumerate(body.split("\n"), 1):
        if LIQUID_OPEN.search(line):
            liquid = True
        if liquid:
            html_lines.append("")
            if LIQUID_CLOSE.search(line):
                liquid = False
            continue

        m = FENCE.match(line)
        if fence is None and m:
            fence = m.group(2)
            if not m.group(3).strip():
                errors.append(f"{name}:{number}: fenced block without a language")
            html_lines.append("")
            continue
        if fence is not None:
            if m and m.group(2)[0] == fence[0] and len(m.group(2)) >= len(fence):
                fence = None
            html_lines.append("")
            continue

        h = HEADING.match(line)
        if h:
            headings.append((number, len(h.group(1)), h.group(2)[:50], ""))

        for m2 in MD_IMAGE.finditer(line):
            src = m2.group("src")
            alt = m2.group("alt")
            for problem in image_problem(src, alt):
                errors.append(f"{name}:{number}: {problem}")

        clean = INLINE_CODE.sub("", line).replace("$$", "")
        if re.search(r"(?<!\\)\$[^$\n]+\$", clean):
            errors.append(f"{name}:{number}: single-dollar math: {line.strip()[:60]}")

        html_lines.append(INLINE_CODE.sub("", line))

    if fence is not None:
        errors.append(f"{name}: unclosed code fence")

    check_headings(name, headings, False, errors, warnings)

    audit = HTMLAudit()
    audit.feed("\n".join(html_lines))
    for line, src, alt in audit.images:
        for problem in image_problem(src, alt):
            errors.append(f"{name}:{line}: {problem}")
    for line, src, title, loading in audit.iframes:
        for problem in iframe_problems(src, title, loading):
            errors.append(f"{name}:{line}: {problem}")


def lint_html(path: Path, meta: dict[str, str], body: str, errors: list[str], warnings: list[str]) -> None:
    name = path.name
    if meta.get("layout") != "html-post":
        warnings.append(f"{name}: HTML post should set layout: html-post (found {meta.get('layout') or 'none'})")

    audit = HTMLAudit()
    audit.feed(body)
    for line, src, alt in audit.images:
        for problem in image_problem(src, alt):
            errors.append(f"{name}:{line}: {problem}")
    for line, src, title, loading in audit.iframes:
        for problem in iframe_problems(src, title, loading):
            errors.append(f"{name}:{line}: {problem}")

    heading_audit = HTMLHeadingAudit()
    heading_audit.feed(body)
    check_headings(name, heading_audit.headings, True, errors, warnings)


def main() -> int:
    errors: list[str] = []
    warnings: list[str] = []

    paths = sorted(POSTS.glob("*.md")) + sorted(POSTS.glob("*.html"))
    for path in paths:
        text = path.read_text(encoding="utf-8")
        meta, body = split_front_matter(text)
        name = path.name

        if not meta.get("title"):
            errors.append(f"{name}: missing title")
        if not meta.get("description"):
            errors.append(f"{name}: missing description")
        elif len(meta["description"]) > 200:
            warnings.append(f"{name}: description is {len(meta['description'])} chars (>200)")

        if path.suffix == ".html":
            lint_html(path, meta, body, errors, warnings)
        else:
            lint_markdown(path, meta, body, errors, warnings)

        if meta.get("header-img"):
            local = ROOT / meta["header-img"].lstrip("/")
            if not local.exists():
                errors.append(f"{name}: header-img missing: {meta['header-img']}")

    strict = "--strict" in sys.argv
    for warning in warnings:
        print("  note:", warning)
    for error in errors:
        print("  tip: ", error)
    total = len(warnings) + len(errors)
    if total:
        print(f"\n{total} suggestion(s). Nothing is blocking you; use --strict to fail on these.")
        return 1 if strict else 0
    print("All content checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
