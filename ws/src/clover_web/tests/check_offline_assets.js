const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const root = path.join(__dirname, "../www");
const html = fs.readFileSync(path.join(root, "index.html"), "utf8");
const urls = [...html.matchAll(/<script[^>]+src="([^"]+)"/g)].map((match) => match[1]);
assert.equal(urls.length, 3);
const browser = vm.createContext({ console });
for (const url of urls) {
  assert.match(url, /^\/(vendor|assets)\//);
  const source = fs.readFileSync(path.join(root, url), "utf8");
  if (url.startsWith("/vendor/")) vm.runInContext(source, browser, { filename: url });
}
assert.equal(typeof browser.THREE.WebGLRenderer, "function");
assert.equal(typeof browser.THREE.OrbitControls, "function");

// Verify new ROS 2 offline docs assets & search index
const docsRoot = path.join(root, "docs-new");
const docsPages = fs.readdirSync(docsRoot).filter((name) => name.endsWith(".html"));
assert(docsPages.length >= 10, "Expected at least 10 ROS 2 documentation pages");
const docsCtx = vm.createContext({ window: {} });
vm.runInContext(fs.readFileSync(path.join(docsRoot, "docs-search.js"), "utf8"), docsCtx, { filename: "docs-search.js" });
assert(Array.isArray(docsCtx.window.CLOVER_DOCS_INDEX), "Missing CLOVER_DOCS_INDEX");
assert.equal(docsCtx.window.CLOVER_DOCS_INDEX.length, docsPages.length);

for (const page of docsPages) {
  const pageHtml = fs.readFileSync(path.join(docsRoot, page), "utf8");
  for (const [, src] of pageHtml.matchAll(/<(?:script|img)[^>]+src="([^"]+)"/g)) {
    assert(!/^(?:https?:)?\/\//.test(src), `${page}: external asset ${src}`);
    assert(fs.existsSync(path.join(docsRoot, src)), `${page}: missing asset ${src}`);
  }
  for (const [, href] of pageHtml.matchAll(/<link[^>]+href="([^"]+)"/g)) {
    assert(!/^(?:https?:)?\/\//.test(href), `${page}: external stylesheet ${href}`);
    assert(fs.existsSync(path.join(docsRoot, href)), `${page}: missing stylesheet ${href}`);
  }
}
