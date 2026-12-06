const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");

const root = path.resolve(process.argv[2]);
const lunr = require(path.join(root, "gitbook/@honkit/honkit-plugin-lunr/lunr.min.js"));
for (const [language, query] of [["ru", "камера"], ["en", "camera"]]) {
  const snapshot = JSON.parse(fs.readFileSync(path.join(root, language, "search_index.json"), "utf8"));
  const matches = lunr.Index.load(snapshot.index).search(query);
  assert(matches.length > 0, "No offline search results for " + language);
  for (const match of matches) {
    assert(snapshot.store[match.ref], "Search result missing its document");
    assert(fs.existsSync(path.join(root, language, match.ref)), "Search result missing its page");
  }
  console.log(language + " offline search returned " + matches.length + " matches");
}
