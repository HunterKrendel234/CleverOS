"""Check the generated multilingual book as served under /docs/."""

from functools import lru_cache
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import sys
from urllib.parse import unquote, urljoin, urlsplit


CSS_URL = re.compile(r"url\(\s*['\"]?([^'\"\s)]+)", re.IGNORECASE)


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.urls = []

    def handle_starttag(self, tag, attrs):
        values = dict(attrs)
        for key in ("src", "poster", "href", "xlink:href"):
            if key in values and values[key]:
                navigation = key == "href" and tag in {"a", "area"}
                self.urls.append((values[key], navigation))
        if "style" in values:
            self.urls.extend((url, False) for url in CSS_URL.findall(values["style"]))
        if "srcset" in values:
            self.urls.extend((item.strip().split()[0], False)
                             for item in values["srcset"].split(",") if item.strip())


def check_book(root: Path) -> None:
    for resource in ("index.html", "gitbook/style.css", "gitbook/gitbook.js", "clover.css"):
        assert (root / resource).stat().st_size, resource
    assert "book-langs-index" in (root / "index.html").read_text(encoding="utf-8")
    for language in ("ru", "en"):
        home = (root / language / "index.html").read_text(encoding="utf-8")
        index = json.loads((root / language / "search_index.json").read_text(encoding="utf-8"))
        assert len(index.get("store", {})) > 100 and index.get("index"), f"Empty or incomplete search index in {language}"
        assert 'id="book-search-input"' in home and 'class="book-summary"' in home
        assert 'search-lunr.js' in home and 'gitbook-plugin-language-picker' in home

    @lru_cache(maxsize=None)
    def entries(path):
        return {entry.name for entry in path.iterdir()} if path.is_dir() else set()

    def exact_path_exists(path):
        current = root
        for part in path.relative_to(root).parts:
            if part not in entries(current):
                return False
            current /= part
        return current.is_file()

    problems = []
    checked = 0
    for page in [*root.rglob("*.html"), *root.rglob("*.css")]:
        relative = page.relative_to(root).as_posix()
        source = page.read_text(encoding="utf-8")
        if page.suffix == ".html":
            parser = Links()
            parser.feed(source)
            urls = parser.urls
        else:
            urls = [(url, False) for url in CSS_URL.findall(source)]
        for url, navigation in urls:
            if url.startswith(("#", "data:", "mailto:", "tel:")):
                continue
            if urlsplit(url).scheme or url.startswith("//"):
                if not navigation:
                    problems.append(f"{relative}: external resource {url}")
                continue
            target_url = unquote(urlsplit(urljoin("/docs/" + relative, url)).path)
            if not target_url.startswith("/docs/"):
                problems.append(f"{relative}: path escapes book: {url}")
                continue
            target = root / target_url.removeprefix("/docs/")
            if target.is_dir():
                target /= "index.html"
            if not exact_path_exists(target):
                problems.append(f"{relative}: missing {url}")
            checked += 1
    if problems:
        raise SystemExit("\n".join(sorted(set(problems))))
    pages = {
        language: sorted(path.relative_to(root / language).as_posix()
                         for path in (root / language).rglob("*.html"))
        for language in ("ru", "en")
    }
    (root / "clover-languages.js").write_text(
        f"window.cloverBookPages = {json.dumps(pages)};\n", encoding="utf-8"
    )
    print(f"Verified {checked} local GitBook links and assets, including both search indexes")


if __name__ == "__main__":
    check_book(Path(sys.argv[1]))
