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
