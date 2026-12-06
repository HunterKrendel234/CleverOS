"""Apply offline policy to a temporary checkout of the upstream GitBook."""

import html
import json
from pathlib import Path
import re
import sys


def prepare(root: Path) -> None:
    config_file = root / "book.json"
    config = json.loads(config_file.read_text(encoding="utf-8"))
    removed = {"yametrika", "validate-links", "bulk-redirect", "sitemap"}
    plugins = [entry.split("@", 1)[0] for entry in config["plugins"]]
    config["plugins"] = [plugin for plugin in plugins if plugin not in removed]
    config.pop("gitbook", None)
    for plugin in removed:
        config["pluginsConfig"].pop(plugin, None)
    # The upstream JavaScript queries live GitHub release APIs. Keep the CSS.
    config["pluginsConfig"]["addcssjs"]["js"] = ["../clover-languages.js"]
    (root / "docs/clover-languages.js").write_text("", encoding="utf-8")
    (root / "docs/clover.js").unlink()
    config["pluginsConfig"]["fontsettings"] = {"theme": "white"}
    config_file.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")

    picker = root / "node_modules/gitbook-plugin-language-picker/book/plugin.js"
    original = picker.read_text(encoding="utf-8")
    old_href = 'l.attr("href", gitbook.state.bookRoot.replace(/([^\\/])$/, "$1/") + langData[ins][0] +"/"+ CurAddrNoAnchor);'
    new_href = """var base = gitbook.state.bookRoot.replace(/([^\\/])$/, "$1/");
            var language = langData[ins][0];
            var page = CurAddrNoAnchor.split("?")[0] || "index.html";
            var pages = window.cloverBookPages[language];
            l.attr("href", base + language + "/" + (pages.includes(page) ? page : ""));"""
    if old_href not in original:
        raise ValueError("Pinned language-picker plugin changed")
    picker.write_text(original.replace(old_href, new_href), encoding="utf-8")

    def media_link(match: re.Match[str]) -> str:
        url = html.escape(html.unescape(match[1]), quote=True)
        return f'<p><a href="{url}">{media_label}</a></p>'

    def image_link(match: re.Match[str]) -> str:
        caption = html.escape(match.groupdict().get("caption") or image_label)
        return f'<a href="{html.escape(match["url"], quote=True)}">{caption}</a>'

    for language, media_label in (("ru", "Открыть видео в интернете"),
                                   ("en", "Open video online")):
        image_label = "Открыть изображение в интернете" if language == "ru" else "Open image online"
        for page in (root / "docs" / language).rglob("*.md"):
            source = page.read_text(encoding="utf-8")
            output = re.sub(
                r'<iframe\b[^>]*\bsrc=["\']((?:https?:)?//[^"\']+)["\'][^>]*>\s*</iframe>',
                media_link, source, flags=re.IGNORECASE,
            )
            output = re.sub(
                r'!\[(?P<caption>[^\]]*)\]\((?P<url>https?://[^\s)]+)\)',
                image_link, output,
            )
            output = re.sub(
                r'<img\b[^>]*\bsrc=["\'](?P<url>https?://[^"\']+)["\'][^>]*>',
                image_link, output, flags=re.IGNORECASE,
            )
            # Correct broken references in the pinned tag. Retain the caption if the
            # photo is absent from the source rather than substituting a different photo.
            output = output.replace("../../assets/startPDBtest.jpg", "../assets/startPDBtest.jpg")
            if page.name == "assemble_2.md":
                output = re.sub(r'!\[([^\]]+)\]\(\.\./assets/escCase\.png\)', r'\1', output)
            if page.name == "mechanical_grip.md":
                output = re.sub(r'<img\b[^>]*mech_grip_18\.png[^>]*>', "", output)
            if language == "en" and page.name == "ssh_keys.md":
                output = output.replace("](wi fi.md)", "](wifi.md)")
            if language == "en" and page.name == "ros.md":
                output = output.replace("((https://docs.ros.org/api/std_msgs/html/msg/String.html))",
                                        "(https://docs.ros.org/api/std_msgs/html/msg/String.html)")
            output = re.sub(r'^(\s*\x60{3})(?:\((bash)\)|(conf|nsh))[ \t]*$',
                            lambda match: match[1] + (match[2] or "text"), output, flags=re.MULTILINE)
            # Remove live firmware lookup. The page already links to GitHub releases.
            if page.name == "firmware.md":
                output = re.sub(r"<script\b[^>]*>.*?</script>", "", output, flags=re.DOTALL)
            if output != source:
                page.write_text(output, encoding="utf-8")


if __name__ == "__main__":
    prepare(Path(sys.argv[1]))
