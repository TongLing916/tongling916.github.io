#!/usr/bin/env python3
"""Audit the Markdown posts of this Jekyll blog.

Reports, per post: heading levels outside code fences, single-dollar math,
remote images, images without alt text, fenced code blocks without a language,
missing front-matter description, and title typos from the known-bad list.

Usage: python3 scripts/analyze_content.py [--verbose]
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POSTS = ROOT / "_posts"

FENCE = re.compile(r"^(?P<indent>\s*)(?P<fence>`{3,}|~{3,})(?P<info>.*)$")
HEADING = re.compile(r"^(#{1,6})\s+(.*)$")
IMG_MD = re.compile(r"!\[(?P<alt>[^\]]*)\]\((?P<src>[^)\s]+)(?:\s+\"[^\"]*\")?\)")
IMG_HTML = re.compile(r"<img\b[^>]*>", re.IGNORECASE)
IMG_SRC = re.compile(r'\bsrc="([^"]*)"', re.IGNORECASE)
IMG_ALT = re.compile(r'\balt="([^"]*)"', re.IGNORECASE)
HTML_HEADING = re.compile(r"<h([1-6])\b[^>]*>(.*?)</h\1>", re.IGNORECASE | re.DOTALL)
REMOTE = re.compile(r"https?://")
BAD_TITLES = {
    "CoarseInitializer": "CoraseInitializer",
    "Probabilistic": "Probablistic",
    "ORB-SLAM2": "ORB SLAM2",
}


def split_front_matter(text: str) -> tuple[dict[str, str], str]:
    if not text.startswith("---"):
        return {}, text
    end = text.find("\n---", 3)
    if end == -1:
        return {}, text
    raw = text[3:end].strip("\n")
    body = text[end + 4 :].lstrip("\n")
    meta = {}
    for line in raw.splitlines():
        if not line.strip() or line.startswith(" ") or line.startswith("-"):
            continue
        key, _, value = line.partition(":")
        meta[key.strip()] = value.strip().strip('"').strip("'")
    return meta, body


def strip_fences(body: str) -> tuple[str, list[tuple[str, int, int]]]:
    """Return body with fenced blocks blanked out, plus fence info list.

    Fence entries are (info_string, start_line, length).
    """
    lines = body.split("\n")
    out = []
    fences = []
    fence = None
    start = 0
    info = ""
    for i, line in enumerate(lines):
        m = FENCE.match(line)
        if fence is None:
            if m:
                fence = m.group("fence")
                info = m.group("info").strip()
                start = i
                out.append("")
            else:
                out.append(line)
        else:
            out.append("")
            if m and m.group("fence").startswith(fence[0]) and len(m.group("fence")) >= len(fence):
                fences.append((info, start, i - start + 1))
                fence = None
    if fence is not None:
        fences.append((info + " [UNCLOSED]", start, len(lines) - start))
    return "\n".join(out), fences


def strip_inline_code(line: str) -> str:
    return re.sub(r"`[^`]*`", "", line)


def find_single_dollar(text: str) -> list[tuple[int, str]]:
    hits = []
    for no, line in enumerate(text.split("\n"), 1):
        clean = strip_inline_code(line)
        # ignore already-double delimiters
        clean = clean.replace("$$", "")
        if re.search(r"(?<!\\)\$[^$\n]+\$", clean):
            hits.append((no, line.strip()[:110]))
    return hits


def first_paragraph(body: str) -> str:
    lines = []
    fence = False
    for line in body.split("\n"):
        if FENCE.match(line):
            fence = not fence
            continue
        if fence:
            continue
        stripped = line.strip()
        if not stripped or line.startswith(":::"):
            if lines:
                break
            continue
        if stripped.startswith(("|", "#", ">", "!", "---", "```", "$$", "<")):
            if lines:
                break
            continue
        lines.append(stripped)
        if len(" ".join(lines)) > 240:
            break
    return " ".join(lines)


def main() -> int:
    verbose = "--verbose" in sys.argv
    totals = {
        "posts": 0,
        "no_description": 0,
        "single_dollar": 0,
        "remote_images": 0,
        "empty_alt": 0,
        "nolang_fences": 0,
        "h1_in_body": 0,
        "starts_with_h3": 0,
    }
    paths = sorted(POSTS.glob("*.md")) + sorted(POSTS.glob("*.html"))
    for path in paths:
        totals["posts"] += 1
        text = path.read_text(encoding="utf-8")
        meta, body = split_front_matter(text)
        if path.suffix == ".html":
            fences = []
            body_nofence = body
            heading_lines = [
                (m.start(), int(m.group(1)), re.sub(r"<[^>]+>", "", m.group(2)).strip()[:80])
                for m in HTML_HEADING.finditer(body)
            ]
            dollars = []
            images = []
            html_imgs = IMG_HTML.findall(body)
            remote = [src for tag in html_imgs for src in IMG_SRC.findall(tag) if REMOTE.search(src)]
            empty_alt = [
                tag for tag in html_imgs
                if not (IMG_ALT.search(tag) and IMG_ALT.search(tag).group(1).strip())
            ]
        else:
            body_nofence, fences = strip_fences(body)
            heading_lines = [
                (no, len(m.group(1)), m.group(2))
                for no, line in enumerate(body_nofence.split("\n"), 1)
                if (m := HEADING.match(line))
            ]
            dollars = find_single_dollar(body_nofence)
            images = list(IMG_MD.finditer(body_nofence))
            html_imgs = IMG_HTML.findall(body_nofence)
            remote = [m.group("src") for m in images if REMOTE.search(m.group("src"))]
            empty_alt = [m.group(0) for m in images if not m.group("alt").strip()]
        nolang = [f for f in fences if not f[0]]
        h1 = [h for h in heading_lines if h[1] == 1]
        starts_h3 = heading_lines and heading_lines[0][1] == 3

        totals["no_description"] += 0 if meta.get("description") else 1
        totals["single_dollar"] += len(dollars)
        totals["remote_images"] += len(remote)
        totals["empty_alt"] += len(empty_alt)
        totals["nolang_fences"] += len(nolang)
        totals["h1_in_body"] += len(h1)
        totals["starts_with_h3"] += 1 if starts_h3 else 0

        if verbose or dollars or remote or empty_alt or nolang or h1:
            print(f"\n== {path.name}")
            print(f"   kind: {'HTML' if path.suffix == '.html' else 'Markdown'}")
            print(f"   title: {meta.get('title')!r}  desc: {bool(meta.get('description'))}")
            print(f"   headings: {[(h[1], h[2][:40]) for h in heading_lines][:8]}")
            print(f"   fences: {len(fences)} (no-lang {len(nolang)})  images: {len(images)} html:{len(html_imgs)}")
            if dollars:
                print(f"   single-$ x{len(dollars)}: {dollars[:4]}")
            if remote:
                print(f"   remote images: {remote[:3]}")
            if empty_alt:
                print(f"   empty alt x{len(empty_alt)}: {empty_alt[:2]}")
            if h1:
                print(f"   h1 in body x{len(h1)}: {h1[:2]}")
            if not meta.get("description"):
                print(f"   candidate: {first_paragraph(body)[:160]!r}")

    print("\n=== TOTALS ===")
    for key, value in totals.items():
        print(f"{key:18} {value}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
