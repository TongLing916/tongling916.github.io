#!/usr/bin/env python3
"""Content lint for the Jekyll posts.

Advisory by default: it prints suggestions and exits 0, because a draft or an
essay should never be blocked by a style rule. Pass --strict when you want the
old behaviour (exit 1 on any suggestion) — useful in CI for release builds.

What it looks at:
  * missing description / title
  * remote images, missing local images, empty alt text
  * single-dollar math left over (it would not render)
  * body headings that start above h2 or skip a level
  * fences that are unbalanced or do not declare a language
  * a header-img that does not exist

Usage: python3 scripts/check_content.py [--strict]
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POSTS = ROOT / "_posts"

FENCE = re.compile(r"^(\s*)(`{3,}|~{3,})(.*)$")
HEADING = re.compile(r"^(#{1,6})\s+(.*)$")
MD_IMAGE = re.compile(r"!\[(?P<alt>[^\]]*)\]\((?P<src>[^)\s]+)")
REMOTE = re.compile(r"^https?://", re.I)
LIQUID_OPEN = re.compile(r"\{%\s*(highlight|raw)\b")
LIQUID_CLOSE = re.compile(r"\{%\s*end(highlight|raw)\s*%\}")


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


def main() -> int:
    errors: list[str] = []
    warnings: list[str] = []

    for path in sorted(POSTS.glob("*.md")):
        text = path.read_text(encoding="utf-8")
        meta, body = split_front_matter(text)
        name = path.name

        if not meta.get("title"):
            errors.append(f"{name}: missing title")
        if not meta.get("description"):
            errors.append(f"{name}: missing description")
        elif len(meta["description"]) > 200:
            warnings.append(f"{name}: description is {len(meta['description'])} chars (>200)")

        fence = None
        liquid = False
        headings: list[tuple[int, int, str]] = []
        for number, line in enumerate(body.split("\n"), 1):
            if LIQUID_OPEN.search(line):
                liquid = True
            if liquid:
                if LIQUID_CLOSE.search(line):
                    liquid = False
                continue

            m = FENCE.match(line)
            if fence is None and m:
                fence = m.group(2)
                if not m.group(3).strip():
                    errors.append(f"{name}:{number}: fenced block without a language")
                continue
            if fence is not None:
                if m and m.group(2)[0] == fence[0] and len(m.group(2)) >= len(fence):
                    fence = None
                continue

            h = HEADING.match(line)
            if h:
                headings.append((number, len(h.group(1)), h.group(2)[:50]))

            for m2 in MD_IMAGE.finditer(line):
                src = m2.group("src")
                alt = m2.group("alt").strip()
                if REMOTE.match(src):
                    errors.append(f"{name}:{number}: remote image {src[:70]}")
                    continue
                if not alt:
                    errors.append(f"{name}:{number}: image without alt text ({src[:60]})")
                local = ROOT / src.lstrip("/").split("?")[0]
                if src.startswith("/") and not local.exists():
                    errors.append(f"{name}:{number}: missing image {src}")

            clean = re.sub(r"`[^`]*`", "", line).replace("$$", "")
            if re.search(r"(?<!\\)\$[^$\n]+\$", clean):
                errors.append(f"{name}:{number}: single-dollar math: {line.strip()[:60]}")

        if fence is not None:
            errors.append(f"{name}: unclosed code fence")

        if headings:
            level = headings[0][1]
            if level > 2:
                errors.append(f"{name}: first body heading is h{level} (want h2)")
            previous = level
            for number, current, label in headings:
                if current > previous + 1:
                    errors.append(f"{name}:{number}: heading jumps h{previous} -> h{current} ({label})")
                previous = current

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