/* Offline CloverOS ROS 2 documentation interactions: search, theme, copy buttons, mobile nav */
(() => {
  "use strict";

  const root = document.documentElement;
  const savedTheme = localStorage.getItem("clover-docs-theme");
  if (savedTheme === "light" || savedTheme === "dark") {
    root.setAttribute("data-theme", savedTheme);
  }

  const themeBtn = document.getElementById("theme-toggle");
  function syncThemeLabel() {
    if (!themeBtn) return;
    const isLight = root.getAttribute("data-theme") === "light";
    themeBtn.textContent = isLight ? "Тёмная тема" : "Светлая тема";
  }
  syncThemeLabel();

  if (themeBtn) {
    themeBtn.addEventListener("click", () => {
      const next = root.getAttribute("data-theme") === "light" ? "dark" : "light";
      root.setAttribute("data-theme", next);
      localStorage.setItem("clover-docs-theme", next);
      syncThemeLabel();
    });
  }

  const sidebar = document.getElementById("docs-sidebar");
  const backdrop = document.getElementById("docs-backdrop");
  const menuBtn = document.getElementById("menu-toggle");
  function toggleMenu(force) {
    if (!sidebar || !backdrop) return;
    const open = force !== undefined ? force : !sidebar.classList.contains("open");
    sidebar.classList.toggle("open", open);
    backdrop.classList.toggle("open", open);
  }
  if (menuBtn) menuBtn.addEventListener("click", () => toggleMenu());
  if (backdrop) backdrop.addEventListener("click", () => toggleMenu(false));

  // Copy buttons for every code block
  document.querySelectorAll(".code-copy").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const codeEl = btn.closest(".code-block")?.querySelector("pre code");
      if (!codeEl) return;
      const text = codeEl.textContent || "";
      try {
        if (navigator.clipboard && navigator.clipboard.writeText) {
          await navigator.clipboard.writeText(text);
        } else {
          const area = document.createElement("textarea");
          area.value = text;
          area.style.position = "fixed";
          area.style.opacity = "0";
          document.body.appendChild(area);
          area.select();
          document.execCommand("copy");
          area.remove();
        }
        const prev = btn.textContent;
        btn.textContent = "Скопировано";
        window.setTimeout(() => { btn.textContent = prev; }, 1400);
      } catch (_err) {
        btn.textContent = "Ошибка";
      }
    });
  });

  // Offline search
  const searchInput = document.getElementById("docs-search");
  const resultsBox = document.getElementById("docs-search-results");
  if (searchInput && resultsBox) {
    const pages = Array.isArray(window.CLOVER_DOCS_INDEX) ? window.CLOVER_DOCS_INDEX : [];

    function makeSnippet(text, query) {
      const lower = text.toLocaleLowerCase();
      const idx = lower.indexOf(query);
      if (idx < 0) return text.slice(0, 110) + (text.length > 110 ? "…" : "");
      const start = Math.max(0, idx - 36);
      const end = Math.min(text.length, idx + query.length + 72);
      return (start > 0 ? "…" : "") + text.slice(start, end) + (end < text.length ? "…" : "");
    }

    function runSearch() {
      const raw = searchInput.value.trim();
      const query = raw.toLocaleLowerCase();
      resultsBox.replaceChildren();
      if (query.length < 2) {
        resultsBox.classList.remove("open");
        return;
      }
      const tokens = query.split(/\s+/).filter(Boolean);
      const scored = [];
      for (const page of pages) {
        const hayTitle = (page.title || "").toLocaleLowerCase();
        const hayBody = (page.text || "").toLocaleLowerCase();
        if (!tokens.every((tok) => hayTitle.includes(tok) || hayBody.includes(tok))) continue;
        let score = 0;
        for (const tok of tokens) {
          if (hayTitle.includes(tok)) score += 10;
          if (hayBody.includes(tok)) score += 2;
        }
        scored.push({ page, score });
      }
      scored.sort((a, b) => b.score - a.score);
      if (!scored.length) {
        const empty = document.createElement("div");
        empty.className = "search-empty";
        empty.textContent = "Ничего не найдено";
        resultsBox.append(empty);
      } else {
        for (const { page } of scored.slice(0, 8)) {
          const link = document.createElement("a");
          link.className = "search-item";
          link.href = page.href;
          const title = document.createElement("span");
          title.className = "search-item-title";
          title.textContent = page.title;
          const snippet = document.createElement("span");
          snippet.className = "search-item-snippet";
          snippet.textContent = makeSnippet(page.text || "", tokens[0]);
          link.append(title, snippet);
          resultsBox.append(link);
        }
      }
      resultsBox.classList.add("open");
    }

    searchInput.addEventListener("input", runSearch);
    searchInput.addEventListener("focus", runSearch);
    document.addEventListener("click", (ev) => {
      if (!resultsBox.contains(ev.target) && ev.target !== searchInput) {
        resultsBox.classList.remove("open");
      }
    });
    document.addEventListener("keydown", (ev) => {
      if (ev.key === "Escape") resultsBox.classList.remove("open");
    });
  }
})();
