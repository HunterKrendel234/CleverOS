#!/usr/bin/env python3
"""Render upstream Clover GitBook Markdown as local static HTML."""

from __future__ import annotations

import html
import os
import re
import shutil
import sys
from pathlib import Path, PurePosixPath

import markdown


LINK_RE = re.compile(r'href=(?P<quote>["\'])(?P<url>[^"\']+\.md(?:#[^"\']*)?)(?P=quote)')
SUMMARY_LINK_RE = re.compile(r"^\s*(?:[-*+]\s*)?\[([^\]]+)\]\(([^)]+\.md)(?:#[^)]*)?\)")


def summary_entries(summary: Path, docs_root: Path) -> list[tuple[str, str]]:
    entries: list[tuple[str, str]] = []
    if not summary.is_file():
        return entries
    for line in summary.read_text(encoding="utf-8", errors="replace").splitlines():
        match = SUMMARY_LINK_RE.match(line)
        if not match:
            continue
        source = (summary.parent / Path(*PurePosixPath(match.group(2)).parts)).resolve()
        try:
            relative = source.relative_to(docs_root.resolve())
        except ValueError:
            continue
        if source.is_file():
            entries.append((match.group(1), relative.with_suffix(".html").as_posix()))
    return entries


def convert_markdown_links(fragment: str) -> str:
    def replace(match: re.Match[str]) -> str:
        url = match.group("url")
        if url.startswith(("https://", "http://", "mailto:")):
            return match.group(0)
        return f"href={match.group('quote')}{url[:-3]}.html{match.group('quote')}"

    return LINK_RE.sub(replace, fragment)


def write_page(path: Path, title: str, content: str, navigation: str, css_path: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    page = f"""<!doctype html>
<html lang="ru">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>{html.escape(title)} · Clover docs</title>
  <link rel="stylesheet" href="{html.escape(css_path, quote=True)}">
</head>
<body>
  <header><a href="/docs/">Clover · документация</a></header>
  <div class="layout"><nav aria-label="Содержание">{navigation}</nav><main><article>{content}</article></main></div>
</body>
</html>
"""
    path.write_text(page, encoding="utf-8")


def main() -> int:
    if len(sys.argv) != 3:
        print("usage: build_docs.py DOCS_SOURCE OUTPUT_DIR", file=sys.stderr)
        return 2
    docs_root = Path(sys.argv[1]).resolve()
    output_root = Path(sys.argv[2]).resolve()
    if not docs_root.is_dir() or docs_root == output_root:
        print(f"invalid documentation source/output: {docs_root} -> {output_root}", file=sys.stderr)
        return 1
    if output_root.exists():
        shutil.rmtree(output_root)
    shutil.copytree(docs_root, output_root, ignore=shutil.ignore_patterns(".git", "node_modules"))
    (output_root / "style.css").write_text(
        "body{margin:0;background:#101419;color:#dce3ec;font:16px/1.65 system-ui,sans-serif}"
        "header{padding:16px 4vw;background:#171d24;border-bottom:1px solid #303944}"
        "header a{color:#fff;text-decoration:none;font-weight:700}.layout{display:grid;grid-template-columns:minmax(210px,280px) 1fr;min-height:calc(100vh - 60px)}"
        "nav{padding:24px 18px;border-right:1px solid #303944;font-size:14px}nav a{color:#9fc8ff;text-decoration:none}"
        "main{padding:32px clamp(20px,5vw,80px);max-width:1100px}a{color:#8fc4ff}code,pre{background:#1a222b;border-radius:5px}code{padding:2px 5px}pre{padding:16px;overflow:auto}"
        "table{border-collapse:collapse}td,th{border:1px solid #45515f;padding:7px 10px}img{max-width:100%}"
        "@media(max-width:760px){.layout{grid-template-columns:1fr}nav{border-right:0;border-bottom:1px solid #303944}}\n",
        encoding="utf-8",
    )

    markdown_files = sorted(docs_root.rglob("*.md"))
    for source in markdown_files:
        relative = source.relative_to(docs_root)
        target = output_root / relative.with_suffix(".html")
        language_root = source.parent
        while language_root.parent != docs_root and language_root != docs_root:
            language_root = language_root.parent
        entries = summary_entries(language_root / "SUMMARY.md", docs_root)
        if not entries:
            entries = [
                (item.stem.replace("_", " "), item.relative_to(docs_root).with_suffix(".html").as_posix())
                for item in markdown_files
                if item.parent == language_root and item.name.lower() not in {"summary.md", "readme.md"}
            ]
        navigation = "<ul>" + "".join(
            f'<li><a href="/docs/{html.escape(url, quote=True)}">{html.escape(label)}</a></li>'
            for label, url in entries
        ) + "</ul>"
        parser = markdown.Markdown(extensions=["fenced_code", "tables", "toc"])
        content = convert_markdown_links(parser.convert(source.read_text(encoding="utf-8", errors="replace")))
        css_path = Path(os.path.relpath(output_root / "style.css", target.parent)).as_posix()
        title_match = re.search(r"<h1[^>]*>(.*?)</h1>", content, flags=re.DOTALL)
        title = re.sub(r"<[^>]+>", "", title_match.group(1)) if title_match else source.stem.replace("_", " ")
        write_page(target, title, content, navigation, css_path)

    language_links = "".join(
        f'<li><a href="{lang}/index.html">{label}</a></li>'
        for lang, label in (("ru", "Русская документация"), ("en", "English documentation"))
        if (output_root / lang / "SUMMARY.md").is_file()
    )
    write_page(output_root / "index.html", "Документация Clover", f"<h1>Документация Clover</h1><ul>{language_links}</ul>", "", "style.css")
    for language in ("ru", "en"):
        summary = docs_root / language / "SUMMARY.md"
        if not summary.is_file():
            continue
        links = "".join(
            f'<li><a href="/docs/{url}">{html.escape(label)}</a></li>'
            for label, url in summary_entries(summary, docs_root)
        )
        write_page(output_root / language / "index.html", f"Clover — {language.upper()}", f"<h1>Clover — {language.upper()}</h1><ul>{links}</ul>", "", "../style.css")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
