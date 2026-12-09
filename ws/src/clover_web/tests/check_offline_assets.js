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

// Run the dashboard's pose handlers with the bundled Three.js and a controlled clock.
let now = 0;
let activePage = "page-visualization";
const elements = new Map();
let poseSocket;
class TestWebSocket {
  static OPEN = 1;
  readyState = TestWebSocket.OPEN;
  listeners = new Map();
  sent = [];

  constructor() { poseSocket = this; }
  addEventListener(name, callback) { this.listeners.set(name, callback); }
  emit(name, event) { this.listeners.get(name)?.(event); }
  send(ack) { this.sent.push(ack); }
  close() { this.readyState = 3; this.emit("close"); }
}
Object.assign(browser, {
  window: { THREE: browser.THREE },
  document: {
    hidden: false,
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { classList: { contains: () => id === activePage } });
      return elements.get(id);
    },
  },
  location: { protocol: "http:", host: "clover" },
  WebSocket: TestWebSocket,
  performance: { now: () => now },
  requestAnimationFrame: () => 1,
  setTimeout: () => 1,
});
const app = fs.readFileSync(path.join(root, "assets/app.js"), "utf8");
// Expose the private handlers before page initialization, which needs a browser and WebGL.
const poseTestApp = app.replace("  const themeKey =", `
  globalThis.poseTest = { connectPoseSocket, drawPoseView };
  return;
  const themeKey =`);
vm.runInContext(poseTestApp, browser, { filename: "assets/app.js" });
const { connectPoseSocket, drawPoseView } = browser.poseTest;
connectPoseSocket();
poseSocket.emit("open");

function receivePose(sequence, rangeTime, extra = {}) {
  now += 500;
  poseSocket.emit("message", { data: JSON.stringify({
    sequence, interval_ms: 50, sample_time: 10, tf: [], range: [1, rangeTime],
    pose: { frame_id: "map", x: 0, y: 0, z: 1, quaternion: [0, 0, 0, 1], received_at: 10 },
    ...extra,
  }) });
}

receivePose(1, 10, { static_tf: [["aruco_map", "map", [0, 0, -3], [0, 0, 0, 1]]] });
assert.deepEqual(poseSocket.sent, [], "The delayed frame is acknowledged after drawing");
now += 300; // A delayed animation callback must still consume the received frame.
drawPoseView();
assert.deepEqual(poseSocket.sent, ["1"]);
assert.equal(elements.get("scene-frame").textContent, "aruco_map");
assert.equal(elements.get("scene-altitude").textContent, "-2.00 м");

receivePose(2, 9);
drawPoseView();
assert.equal(elements.get("scene-altitude").textContent, "-2.00 м", "Range staleness cannot change scene Z");

receivePose(3, 10);
drawPoseView();
assert.equal(elements.get("scene-altitude").textContent, "-2.00 м", "Range recovery cannot change scene Z");

activePage = "page-calibration";
receivePose(4, 10, { imu: { quaternion: [0.5, 0, 0, Math.sqrt(0.75)], received_at: 10 } });
drawPoseView();
assert.deepEqual(poseSocket.sent, ["1", "2", "3", "4"]);
assert.equal(elements.get("calibration-roll").textContent, "60.0°");

receivePose(3, 10);
assert.notEqual(poseSocket.readyState, TestWebSocket.OPEN, "Out-of-order frames close the socket");
assert.deepEqual(poseSocket.sent, ["1", "2", "3", "4"]);

activePage = "page-visualization";
connectPoseSocket();
receivePose(1, 10, { static_tf: [] });
drawPoseView();
assert.deepEqual(poseSocket.sent, ["1"]);
assert.equal(elements.get("scene-frame").textContent, "map");
assert.equal(elements.get("scene-altitude").textContent, "1.00 м");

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
