/* Local-only flight dashboard; all scripts and styles are served by nginx. */
(() => {
  "use strict";

  const topicLabels = {
    "/main_camera/image_raw": "main",
    "/main_camera/image_raw_throttled": "HD",
    "/aruco_detect/debug": "aruco detect debug",
    "/optical_flow/debug": "optical flow",
    "/aruco_map/image": "Карта ArUco",
  };
  const mapUrl = "/api/aruco_map.png";
  const encodeTopicPath = (topic) => String(topic).split("/").map(encodeURIComponent).join("/");
  const streamUrl = (topic) => {
    if (topic === "/aruco_map/image") return mapUrl;
    const type = topic === "/main_camera/image_raw_throttled" ? "ros_compressed" : "mjpeg";
    return `/stream/stream?topic=${encodeTopicPath(topic)}&type=${type}&qos_profile=sensor_data`;
  };
  const byId = (id) => document.getElementById(id);
  const state = {
    status: null,
    telemetry: null,
    topicTimer: null,
    topicSignature: null,
    three: null,
    calibrationThree: null,
    mapMarkers: [],
    mapBounds: null,
    mapStatusSignature: null,
    mapRequest: null,
    mapGeometrySignature: null,
    mapTextureRevision: null,
    mapTextureRequest: null,
    logs: { socket: null, paused: false, records: [], reconnectTimer: null },
  };
  const poseStream = { socket: null, pending: null, staticTf: [], reconnect: 0, animation: 0, page: null };
  const calibrationReadout = window.THREE ? new THREE.Euler(0, 0, 0, "ZYX") : null;

  const themeKey = "clover-docs-theme";
  const themeRoot = document.documentElement;
  const themeToggle = byId("theme-toggle");
  function applyTheme(theme) {
    const light = theme === "light";
    themeRoot.dataset.theme = light ? "light" : "dark";
    themeToggle.textContent = light ? "☾" : "☀";
    themeToggle.title = light ? "Тёмная тема" : "Светлая тема";
    themeToggle.setAttribute("aria-pressed", String(light));
    const palette = getComputedStyle(themeRoot);
    document.querySelector('meta[name="theme-color"]').content = palette.getPropertyValue("--bg").trim();

    const background = palette.getPropertyValue("--scene-bg").trim();
    state.three?.scene.background.set(background);
    state.calibrationThree?.scene.background.set(background);
    state.calibrationThree?.horizon.material.color.set(palette.getPropertyValue("--grid-center").trim());
    if (state.three) {
      const { grid, gridDivisions } = state.three;
      const colors = grid.geometry.attributes.color;
      const center = new THREE.Color(palette.getPropertyValue("--grid-center").trim());
      const line = new THREE.Color(palette.getPropertyValue("--grid-line").trim());
      for (let i = 0; i < colors.count; i += 4) {
        const color = i / 4 === gridDivisions / 2 ? center : line;
        for (let j = i; j < i + 4; j++) colors.setXYZ(j, color.r, color.g, color.b);
      }
      colors.needsUpdate = true;
    }
  }

  function savedTheme() {
    try { return localStorage.getItem(themeKey); } catch { return null; }
  }

  themeToggle.addEventListener("click", () => {
    const theme = themeRoot.dataset.theme === "light" ? "dark" : "light";
    try { localStorage.setItem(themeKey, theme); } catch { /* Storage is optional. */ }
    applyTheme(theme);
  });
  window.addEventListener("storage", (event) => {
    if (event.key === themeKey || event.key === null) applyTheme(savedTheme());
  });
  window.addEventListener("pageshow", (event) => {
    if (event.persisted) applyTheme(savedTheme());
  });
  applyTheme(savedTheme());

  function terminalUrl(path) {
    if (themeRoot.dataset.theme !== "light") return path;
    const palette = getComputedStyle(themeRoot);
    const foreground = palette.getPropertyValue("--text").trim();
    const theme = {
      background: palette.getPropertyValue("--surface").trim(),
      foreground,
      cursor: foreground,
      black: foreground,
      white: palette.getPropertyValue("--text-secondary").trim(),
    };
    return `${path}?theme=${encodeURIComponent(JSON.stringify(theme))}`;
  }

  function navigate(page) {
    document.querySelectorAll(".nav-item[data-page]").forEach((item) => item.classList.toggle("active", item.dataset.page === page));
    document.querySelectorAll(".page").forEach((item) => item.classList.toggle("active", item.id === `page-${page}`));
    const titles = {
      overview: "Обзор",
      topics: "Топики",
      images: "Изображения",
      visualization: "3D визуализация",
      calibration: "Калибровка",
      terminal: "Терминал",
      docs: "Документация",
      logs: "Логи",
    };
    byId("page-title").textContent = titles[page] || "Обзор";
    for (const group of ["overview", "images"]) {
      const image = byId(group + "-stream");
      if (page === group && image.dataset.loaded !== "true") {
        const selected = document.querySelector('[data-stream-group="' + group + '"] .stream-tab.active');
        if (selected) setStream(group, selected.dataset.topic);
      } else if (page !== group && image.dataset.loaded === "true") {
        image.removeAttribute("src");
        image.dataset.loaded = "false";
      }
    }
    const terminal = document.querySelector("#page-terminal iframe");
    if (page === "terminal" && !terminal.hasAttribute("src")) terminal.src = terminalUrl(terminal.dataset.src);
    else if (page !== "terminal" && terminal.hasAttribute("src")) terminal.removeAttribute("src");
    if (page === "visualization") requestAnimationFrame(resizeScene);
    if (page === "calibration") requestAnimationFrame(resizeCalibrationScene);
    syncPoseView();
    if (page === "logs") startLogsStream();
    else stopLogsStream();
  }

  document.querySelectorAll(".nav-item[data-page]").forEach((item) => item.addEventListener("click", () => navigate(item.dataset.page)));

  function setStream(group, topic) {
    const isOverview = group === "overview";
    const image = byId(isOverview ? "overview-stream" : "images-stream");
    const name = byId(isOverview ? "overview-stream-name" : "images-stream-name");
    const open = byId(isOverview ? "overview-open" : "images-open");
    const empty = byId(isOverview ? "overview-empty" : "images-empty");
    const label = topicLabels[topic] || topic;
    const url = streamUrl(topic);
    document.querySelectorAll(`[data-stream-group="${group}"] .stream-tab`).forEach((tab) => tab.classList.toggle("active", tab.dataset.topic === topic));
    name.textContent = label;
    open.href = url;
    empty.textContent = `Ожидание ${label}`;
    image.onerror = () => { empty.textContent = `Поток ${label} недоступен`; };
    image.onload = () => { empty.textContent = ""; };
    image.src = url;
    image.classList.toggle("map-image", topic === "/aruco_map/image");
    image.dataset.loaded = "true";
    image.dataset.topic = topic;
  }

  document.querySelectorAll("[data-stream-group]").forEach((group) => {
    group.querySelectorAll(".stream-tab").forEach((tab) => tab.addEventListener("click", () => { if (!tab.disabled) setStream(group.dataset.streamGroup, tab.dataset.topic); }));
    const first = group.querySelector(".stream-tab");
    if (first && group.dataset.streamGroup === "overview") setStream(group.dataset.streamGroup, first.dataset.topic);
    if (first && group.dataset.streamGroup === "images") {
      byId("images-stream-name").textContent = topicLabels[first.dataset.topic] || first.dataset.topic;
      byId("images-open").href = streamUrl(first.dataset.topic);
      byId("images-stream").dataset.topic = first.dataset.topic;
    }
  });

  function setConnection(online, label, fcuConnected = null) {
    byId("backend-dot").className = `live-dot ${online ? "online" : "offline"}`;
    const fcuOnline = online && fcuConnected !== false;
    byId("status-dot").className = `live-dot ${fcuOnline ? "online" : "offline"}`;
    byId("backend-label").textContent = online ? "ROS 2 подключён" : "Нет связи с бэкендом";
    byId("fcu-label").textContent = label || (online ? "FCU: ожидание" : "Ожидание FCU");
  }

  function renderWifi(wifi = {}) {
    const clients = Array.isArray(wifi.clients) ? wifi.clients : [];
    if (wifi.mode === "ap") {
      byId("wifi-main").textContent = "Точка доступа";
      byId("wifi-detail").textContent = clients.length ? `${clients.length} клиент(ов) · ${clients.join(", ")}` : (wifi.ssid || "Клиенты не подключены");
    } else if (wifi.mode === "client") {
      byId("wifi-main").textContent = "Клиент";
      byId("wifi-detail").textContent = wifi.ssid || "Сеть подключена";
    } else {
      byId("wifi-main").textContent = "Нет сети";
      byId("wifi-detail").textContent = "NetworkManager недоступен";
    }
  }

  function refreshMap(revision) {
    const image = byId("map-preview");
    const fallback = byId("map-disabled");
    const openLink = byId("map-open");
    if (!revision) {
      clearFloorMapTexture();
      image.removeAttribute("src");
      fallback.classList.add("visible");
      if (openLink) openLink.href = mapUrl;
      return;
    }
    const url = mapUrl + "?v=" + encodeURIComponent(revision);
    if (openLink) openLink.href = url;
    if (image.getAttribute("src") === url) return;
    image.onload = () => { fallback.classList.remove("visible"); };
    image.onerror = () => { fallback.classList.add("visible"); };
    image.src = url;
  }

  let lastStatusAt = -Infinity;
  function renderStatus(data) {
    lastStatusAt = performance.now();
    state.status = data;

    if (data.image_version) {
      const version = String(data.image_version);
      byId("image-version").textContent = version;
      byId("footer-version").textContent = version;
      if (document.title !== version) document.title = version;
    }

    const fcu = data.fcu || {};
    setConnection(true, fcu.connected ? (fcu.armed ? "FCU · armed" : "FCU · disarmed") : "FCU · нет связи", Boolean(fcu.connected));
    renderWifi(data.wifi);

    const map = data.aruco_map || {};
    byId("map-preview-panel").style.display = map.enabled ? "" : "none";
    byId("map-enabled-badge").textContent = map.enabled ? "ВКЛ" : "ВЫКЛ";
    byId("map-enabled-badge").classList.toggle("on", Boolean(map.enabled));
    byId("map-title").textContent = map.filename || "Карта меток";
    refreshMap(map.enabled ? map.image_revision : null);
    const signature = JSON.stringify([
      Boolean(map.enabled), map.filename, map.marker_count, map.image_revision, map.marker_revision,
    ]);
    if (signature !== state.mapStatusSignature) {
      state.mapStatusSignature = signature;
      state.mapRequest = null;
      if (map.enabled && state.three) {
        fetchMap3d();
      } else {
        renderMap3d({ enabled: false, markers: [] });
      }
    } else if (map.enabled) {
      loadFloorMapTexture(map.image_revision);
    }
    const markerSize = Number(map.marker_size_m || 0);
    const metaText = map.enabled
      ? `${map.marker_count || 0} меток · ${markerSize.toFixed(2)} м · словарь ${map.dictionary ?? "—"}`
      : "Отключена";
    byId("map-meta").textContent = metaText;
    byId("aruco-main").textContent = map.enabled ? (map.filename || "Включена") : "Выкл";
    byId("aruco-detail").textContent = metaText;

    const battery = data.battery || {};
    byId("battery-main").textContent = battery.available && Number.isFinite(battery.percentage)
      ? `${battery.percentage.toFixed(0)}%`
      : "—";
    byId("battery-detail").textContent = battery.available && Number.isFinite(battery.voltage)
      ? `${battery.voltage.toFixed(2)} В`
      : "Нет данных";
    const range = data.rangefinder || {};
    byId("range-main").textContent = range.enabled ? (range.formatted || "—") : "—";
    const rangeDetails = { offline: "Нет данных", invalid: "Некорректное измерение" };
    byId("range-detail").textContent = range.enabled ? (rangeDetails[range.status] || "Лазерный дальномер") : "Отключён";
    const cpu = data.cpu || {};
    byId("cpu-main").textContent = Number.isFinite(cpu.temperature_c) ? `${cpu.temperature_c.toFixed(1)} °C` : "—";
    byId("cpu-detail").textContent = Number.isFinite(cpu.load_pct) ? `CPU ${cpu.load_pct.toFixed(0)}%` : "CPU —";
    renderCritical(data.critical_errors || []);
    renderTopics(data.topics || []);
    renderStreamAvailability(data.features || {});
    renderCalibrationStatus(data.calibration || {}, fcu);
  }

  function renderStreamAvailability(features = {}) {
    const checks = {
      "/optical_flow/debug": features.optical_flow !== false,
      "/aruco_detect/debug": features.aruco_detect !== false,
      "/aruco_map/image": features.aruco_map !== false,
    };
    for (const [topic, enabled] of Object.entries(checks)) {
      document.querySelectorAll(`.stream-tab[data-topic="${topic}"]`).forEach((tab) => {
        tab.disabled = !enabled;
        const unavailable = topic === "/aruco_map/image" ? "Карта ArUco недоступна" : "Модуль отключён в ~/clover.yaml";
        tab.title = enabled ? "" : unavailable;
        if (!enabled && tab.classList.contains("active")) {
          const groupEl = tab.closest("[data-stream-group]");
          const fallbackTab = groupEl?.querySelector(".stream-tab:not(:disabled)");
          if (groupEl && fallbackTab) setStream(groupEl.dataset.streamGroup, fallbackTab.dataset.topic);
        }
      });
    }
  }

  function renderCalibrationStatus(calibration = {}, fcu = {}) {
    const hasLiveFcu = typeof fcu.connected === "boolean" && fcu.connected;
    const connected = Boolean(hasLiveFcu ? fcu.connected : (calibration.connected ?? fcu.connected));
    const armed = Boolean(hasLiveFcu ? fcu.armed : (calibration.armed ?? fcu.armed));
    const calibrating = calibration.state === "calibrating";
    const paused = Boolean(calibration.paused) || calibration.state === "paused";
    const fcuBadge = byId("calibration-fcu-badge");
    fcuBadge.replaceChildren();
    const dot = document.createElement("i");
    dot.className = `live-dot ${connected ? "online" : "offline"}`;
    fcuBadge.append(dot, document.createTextNode(connected ? "FCU подключён" : "Нет связи с FCU"));

    const armBadge = byId("calibration-arm-badge");
    armBadge.textContent = armed ? "ARMED" : "DISARMED";
    armBadge.classList.toggle("on", !armed && connected);
    armBadge.classList.toggle("armed", armed);
    const stateLabels = {
      waiting_boot: "Ожидание запуска",
      idle: "Ожидание",
      calibrating: "Идёт калибровка",
      paused: "Пауза",
      armed: "Заармлен",
      disconnected: "Нет связи",
    };
    const stateBadge = byId("calibration-state-badge");
    stateBadge.textContent = stateLabels[calibration.state] || "Ожидание запуска";
    stateBadge.classList.toggle("on", calibration.state === "idle");
    stateBadge.classList.toggle("working", calibrating);
    const seconds = Number(calibration.seconds_until_next);
    const hasCountdown = calibration.seconds_until_next !== null
      && calibration.seconds_until_next !== undefined
      && Number.isFinite(seconds);
    let countdown;
    if (calibrating) countdown = "Идёт калибровка...";
    else if (paused) countdown = "Пауза";
    else if (armed) countdown = "Заармлен";
    else if (hasCountdown) {
      const total = Math.max(0, Math.ceil(seconds));
      const clock = `${String(Math.floor(total / 60)).padStart(2, "0")}:${String(total % 60).padStart(2, "0")}`;
      countdown = `До следующей автокалибровки: ${clock}`;
    } else countdown = connected ? "Ожидание таймера" : "Нет связи с FCU";
    byId("calibration-countdown").textContent = countdown;
    byId("calibration-last-result").textContent = calibration.last_result || "Пока нет данных";
    byId("calibration-trigger").disabled = !connected || armed || calibrating;
    byId("calibration-pause").textContent = paused ? "Возобновить автокалибровку" : "Остановить автокалибровку";
  }

  async function sendCalibrationAction(path, body) {
    const feedback = byId("calibration-feedback");
    feedback.textContent = "Отправка команды…";
    feedback.classList.remove("error");
    try {
      const options = { method: "POST" };
      if (body !== undefined) {
        options.headers = { "Content-Type": "application/json" };
        options.body = JSON.stringify(body);
      }
      const response = await fetch(path, options);
      const result = await response.json();
      feedback.textContent = result.message || (result.success ? "Команда выполнена" : "Команда отклонена");
      feedback.classList.toggle("error", !response.ok || !result.success);
      if (result.success && path.endsWith("/pause") && state.status) {
        const calibration = state.status.calibration || {};
        state.status.calibration = {
          ...calibration,
          paused: result.paused,
          state: result.paused ? "paused" : "idle",
          seconds_until_next: result.paused ? calibration.seconds_until_next : calibration.interval_sec,
        };
        renderCalibrationStatus(state.status.calibration, state.status.fcu || {});
      }
    } catch (_error) {
      feedback.textContent = "Нет ответа от сервера калибровки";
      feedback.classList.add("error");
    }
  }

  byId("calibration-trigger").addEventListener("click", () => sendCalibrationAction("/api/calibration/trigger"));
  byId("calibration-pause").addEventListener("click", () => {
    const paused = Boolean(state.status?.calibration?.paused);
    sendCalibrationAction("/api/calibration/pause", { paused: !paused });
  });

  function renderCritical(alerts) {
    const banner = byId("critical-banner");
    const list = byId("critical-list");
    list.replaceChildren();
    banner.hidden = alerts.length === 0;
    for (const alert of alerts) {
      const row = document.createElement("div");
      row.className = "critical-item";
      const message = document.createElement("div");
      message.className = "critical-message";
      const title = document.createElement("span");
      title.className = "critical-title";
      title.textContent = alert.title || "Ошибка";
      const detail = document.createElement("span");
      detail.className = "critical-detail";
      detail.textContent = alert.detail || "";
      message.append(title, detail);
      row.append(message);
      if (alert.dismissible) {
        const dismiss = document.createElement("button");
        dismiss.className = "dismiss-alert";
        dismiss.type = "button";
        dismiss.textContent = "Скрыть";
        dismiss.setAttribute("aria-label", `Скрыть: ${alert.title || "ошибка"}`);
        dismiss.addEventListener("click", async () => {
          try {
            await fetch(`/api/errors/${encodeURIComponent(alert.code)}/dismiss`, { method: "POST" });
          } catch (_error) { /* websocket reconnect reports current state */ }
        });
        row.append(dismiss);
      }
      list.append(row);
    }
  }

  function renderTopics(topics) {
    const signature = JSON.stringify([byId("hide-mavlink").checked, topics]);
    if (signature === state.topicSignature) return;
    state.topicSignature = signature;
    if (state.topicTimer) clearInterval(state.topicTimer);
    state.topicTimer = null;
    const container = byId("topic-list");
    const hideMavlink = byId("hide-mavlink").checked;
    const visible = topics.filter((topic) => !hideMavlink || !topic.name.startsWith("/mavros/"));
    container.replaceChildren();
    if (!visible.length) {
      const empty = document.createElement("p");
      empty.className = "empty-state";
      empty.textContent = "Активные топики не обнаружены";
      container.append(empty);
      return;
    }
    for (const topic of visible) {
      const row = document.createElement("div");
      row.className = "topic-row";
      const name = document.createElement("span");
      name.className = "topic-name";
      name.textContent = topic.name;
      const type = document.createElement("span");
      type.className = "topic-type";
      type.textContent = topic.type;
      const previewButton = document.createElement("button");
      previewButton.className = "topic-active";
      previewButton.type = "button";
      previewButton.textContent = "Показать";
      previewButton.setAttribute("aria-expanded", "false");
      row.append(name, type, previewButton);
      const sample = document.createElement("pre");
      sample.className = "topic-preview";
      sample.hidden = true;
      const wrapper = document.createElement("div");
      wrapper.className = "topic-row-wrap";
      wrapper.append(row, sample);
      previewButton.addEventListener("click", () => toggleTopicPreview(previewButton, sample, topic.name));
      container.append(wrapper);
    }
  }

  async function toggleTopicPreview(button, panel, name) {
    const opening = panel.hidden;
    panel.hidden = !opening;
    button.setAttribute("aria-expanded", String(opening));
    button.textContent = opening ? "Скрыть" : "Показать";
    if (state.topicTimer) clearInterval(state.topicTimer);
    state.topicTimer = null;
    if (!opening) return;
    const refresh = async () => {
      try {
        const response = await fetch(`/api/topic-preview?name=${encodeURIComponent(name)}`);
        const data = await response.json();
        panel.textContent = data.error || (data.message ? `${data.type}
${JSON.stringify(data.message, null, 2)}` : `${data.type}
Ожидание сообщения…`);
      } catch (_error) {
        panel.textContent = "Предпросмотр недоступен";
      }
    };
    await refresh();
    state.topicTimer = setInterval(refresh, 1000);
  }

  byId("hide-mavlink").addEventListener("change", () => { state.topicSignature = null; renderTopics(state.status?.topics || []); });

  function connectSocket(path, onData) {
    const scheme = location.protocol === "https:" ? "wss" : "ws";
    const socket = new WebSocket(`${scheme}://${location.host}${path}`);
    socket.addEventListener("message", (event) => {
      try { onData(JSON.parse(event.data)); } catch (error) { console.warn("Invalid dashboard payload", error); }
    });
    socket.addEventListener("close", () => {
      window.setTimeout(() => connectSocket(path, onData), 1800);
    });
    socket.addEventListener("error", () => socket.close());
  }

  setConnection(false);
  window.setInterval(() => {
    if (performance.now() - lastStatusAt > 8000) setConnection(false);
  }, 1000);
  connectSocket("/api/ws/status", renderStatus);
  window.setInterval(() => { byId("clock").textContent = new Date().toLocaleTimeString("ru-RU", { hour12: false }); }, 1000);

  /* Logs */
  function setLogsConnection(connected, label) {
    const status = byId("logs-connection");
    const dot = status.querySelector(".live-dot");
    dot.className = `live-dot ${connected ? "online" : "offline"}`;
    status.lastChild.textContent = label;
  }

  function closeLogsSocket() {
    if (state.logs.reconnectTimer) clearTimeout(state.logs.reconnectTimer);
    state.logs.reconnectTimer = null;
    const socket = state.logs.socket;
    state.logs.socket = null;
    if (socket && socket.readyState < WebSocket.CLOSING) socket.close(1000, "Logs view stopped");
  }

  function stopLogsStream() {
    closeLogsSocket();
    if (!state.logs.paused) setLogsConnection(false, "Не подключено");
  }

  function startLogsStream() {
    if (state.logs.paused || state.logs.socket || !byId("page-logs").classList.contains("active")) return;
    const source = byId("log-source").value;
    const scheme = location.protocol === "https:" ? "wss" : "ws";
    const socket = new WebSocket(`${scheme}://${location.host}/api/ws/logs?source=${encodeURIComponent(source)}`);
    state.logs.socket = socket;
    setLogsConnection(false, "Подключение…");
    socket.addEventListener("open", () => {
      if (state.logs.socket !== socket) return;
      setLogsConnection(true, "Поток активен");
      if (!state.logs.records.length) renderLogs();
    });
    socket.addEventListener("message", (event) => {
      try { appendLogRecord(JSON.parse(event.data)); }
      catch (_error) { appendLogRecord({ severity: "ERROR", name: "WebSocket", message: "Получена некорректная запись лога" }); }
    });
    socket.addEventListener("close", () => {
      if (state.logs.socket !== socket) return;
      state.logs.socket = null;
      if (state.logs.paused || !byId("page-logs").classList.contains("active")) {
        setLogsConnection(false, state.logs.paused ? "Пауза" : "Не подключено");
        return;
      }
      setLogsConnection(false, "Переподключение…");
      state.logs.reconnectTimer = window.setTimeout(startLogsStream, 1500);
    });
    socket.addEventListener("error", () => socket.close());
  }

  function logPassesFilters(record) {
    const selected = byId("log-level").value;
    const order = { DEBUG: 10, INFO: 20, WARN: 30, ERROR: 40, FATAL: 50 };
    const severity = String(record.severity || "INFO").toUpperCase();
    if (selected !== "ALL" && (order[severity] || 20) < order[selected]) return false;
    const query = byId("log-search").value.trim().toLocaleLowerCase();
    if (!query) return true;
    return `${record.timestamp || ""} ${record.severity || ""} ${record.name || ""} ${record.unit || ""} ${record.message || ""}`
      .toLocaleLowerCase().includes(query);
  }

  function makeLogElement(record) {
    const severity = String(record.severity || "INFO").toUpperCase();
    const row = document.createElement("div");
    row.className = `log-line severity-${severity.toLowerCase()}`;
    const parts = [];
    if (record.timestamp) parts.push(String(record.timestamp));
    parts.push(`[${severity}]`);
    const name = record.name || record.unit || record.source;
    if (name) parts.push(`[${name}]`);
    parts.push(String(record.message || ""));
    row.textContent = parts.join(" ");
    return row;
  }

  function appendLogRecord(record) {
    if (!record || typeof record !== "object") return;
    if (state.logs.records.length >= 2000) {
      const removed = state.logs.records.shift();
      removed?._element?.remove();
    }
    state.logs.records.push(record);
    const viewer = byId("log-viewer");
    if (viewer.querySelector(".log-placeholder")) viewer.replaceChildren();
    if (logPassesFilters(record)) {
      record._element = makeLogElement(record);
      viewer.append(record._element);
      if (byId("log-autoscroll").checked) viewer.scrollTop = viewer.scrollHeight;
    }
    byId("logs-count").textContent = `${state.logs.records.length} строк`;
  }

  function renderLogs() {
    const viewer = byId("log-viewer");
    viewer.replaceChildren();
    let visible = 0;
    for (const record of state.logs.records) {
      record._element = null;
      if (!logPassesFilters(record)) continue;
      record._element = makeLogElement(record);
      viewer.append(record._element);
      visible += 1;
    }
    if (!visible) {
      const empty = document.createElement("div");
      empty.className = "log-placeholder";
      if (state.logs.records.length) empty.textContent = "Нет строк, подходящих под фильтр";
      else if (state.logs.paused) empty.textContent = "Поток приостановлен. Нажмите «Продолжить», чтобы снова подключиться.";
      else if (state.logs.socket?.readyState === WebSocket.OPEN) empty.textContent = "Ожидание новых записей…";
      else empty.textContent = "Выберите источник — поток запускается только при открытой вкладке «Логи».";
      viewer.append(empty);
    }
    if (byId("log-autoscroll").checked) viewer.scrollTop = viewer.scrollHeight;
    byId("logs-count").textContent = `${state.logs.records.length} строк`;
  }

  byId("log-source").addEventListener("change", () => {
    state.logs.records = [];
    renderLogs();
    closeLogsSocket();
    if (!state.logs.paused && byId("page-logs").classList.contains("active")) startLogsStream();
  });
  byId("log-level").addEventListener("change", renderLogs);
  byId("log-search").addEventListener("input", renderLogs);
  byId("logs-clear").addEventListener("click", () => { state.logs.records = []; renderLogs(); });
  byId("logs-pause").addEventListener("click", () => {
    state.logs.paused = !state.logs.paused;
    byId("logs-pause").textContent = state.logs.paused ? "Продолжить" : "Пауза";
    if (state.logs.paused) {
      closeLogsSocket();
      setLogsConnection(false, "Пауза");
      renderLogs();
    } else startLogsStream();
  });
  byId("logs-download").addEventListener("click", async () => {
    const source = byId("log-source").value;
    const button = byId("logs-download");
    button.disabled = true;
    try {
      const response = await fetch(`/api/logs/download?source=${encodeURIComponent(source)}&lines=2000`);
      if (!response.ok) throw new Error("download failed");
      const blob = await response.blob();
      const url = URL.createObjectURL(blob);
      const link = document.createElement("a");
      link.href = url;
      link.download = `clover-logs-${source}.txt`;
      link.click();
      URL.revokeObjectURL(url);
    } catch (_error) {
      setLogsConnection(false, "Ошибка скачивания");
    } finally {
      button.disabled = false;
    }
  });

  /* Minimalist 3D helpers */
  function makeSpeedLabel(text, color = "#e4e4e7") {
    const canvas = document.createElement("canvas");
    canvas.width = 192;
    canvas.height = 56;
    const context = canvas.getContext("2d");
    drawCleanText(context, 192, 56, text, color, 26);
    const texture = new THREE.CanvasTexture(canvas);
    texture.encoding = THREE.sRGBEncoding;
    const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, transparent: true, depthTest: false }));
    sprite.scale.set(0.56, 0.16, 1);
    sprite.renderOrder = 20;
    sprite.userData = { canvas, context, width: 192, height: 56, fontSize: 26 };
    return sprite;
  }

  function makeMarkerLabel(text, color = "#f4f4f5") {
    const canvas = document.createElement("canvas");
    canvas.width = 96;
    canvas.height = 48;
    const context = canvas.getContext("2d");
    drawCleanText(context, 96, 48, text, color, 28);
    const texture = new THREE.CanvasTexture(canvas);
    texture.encoding = THREE.sRGBEncoding;
    const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, transparent: true, depthTest: false }));
    sprite.scale.set(0.22, 0.11, 1);
    sprite.renderOrder = 15;
    sprite.userData = { canvas, context, width: 96, height: 48, fontSize: 28 };
    return sprite;
  }

  function drawCleanText(context, width, height, text, color, fontSize) {
    context.clearRect(0, 0, width, height);
    context.font = `600 ${fontSize}px Inter, system-ui, sans-serif`;
    context.textAlign = "center";
    context.textBaseline = "middle";
    context.lineWidth = 4;
    context.strokeStyle = "rgba(12, 12, 14, 0.88)";
    context.strokeText(text, width / 2, height / 2);
    context.fillStyle = color;
    context.fillText(text, width / 2, height / 2);
  }

  function updateCleanText(sprite, text, color) {
    if (sprite.userData.text === text && sprite.userData.color === color) return;
    Object.assign(sprite.userData, { text, color });
    const { context, width, height, fontSize } = sprite.userData;
    drawCleanText(context, width, height, text, color, fontSize);
    sprite.material.map.needsUpdate = true;
  }

  function line(points, color, dashed = false, opacity = 1.0) {
    const geometry = new THREE.BufferGeometry().setFromPoints(points.map((point) => new THREE.Vector3(...point)));
    const material = dashed
      ? new THREE.LineDashedMaterial({ color, dashSize: 0.08, gapSize: 0.06, transparent: true, opacity })
      : new THREE.LineBasicMaterial({ color, transparent: opacity < 1.0, opacity });
    const result = new THREE.Line(geometry, material);
    if (dashed) result.computeLineDistances();
    return result;
  }

  function buildDroneModel({ scale = 1.0, showAxes = true } = {}) {
    const group = new THREE.Group();

    const frameMat = new THREE.MeshStandardMaterial({ color: 0x2c2c34, metalness: 0.2, roughness: 0.55 });
    const topMat = new THREE.MeshStandardMaterial({ color: 0x45454f, metalness: 0.15, roughness: 0.45 });
    const armMat = new THREE.MeshStandardMaterial({ color: 0x3b3b44, metalness: 0.25, roughness: 0.5 });
    const motorMat = new THREE.MeshStandardMaterial({ color: 0x71717a, metalness: 0.35, roughness: 0.35 });
    const frontMat = new THREE.MeshStandardMaterial({ color: 0xf4f4f5, emissive: 0x27272a, roughness: 0.3 });

    // Compact chamfered octagonal central hub
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.105, 0.118, 0.036, 8), frameMat);
    hub.rotation.x = Math.PI / 2;
    hub.rotation.y = Math.PI / 8;
    group.add(hub);

    const topPlate = new THREE.Mesh(new THREE.CylinderGeometry(0.072, 0.082, 0.012, 8), topMat);
    topPlate.rotation.x = Math.PI / 2;
    topPlate.rotation.y = Math.PI / 8;
    topPlate.position.z = 0.022;
    group.add(topPlate);

    // Sleek carbon X-arms
    const arm1 = new THREE.Mesh(new THREE.BoxGeometry(0.45, 0.018, 0.014), armMat);
    arm1.rotation.z = Math.PI / 4;
    group.add(arm1);
    const arm2 = new THREE.Mesh(new THREE.BoxGeometry(0.45, 0.018, 0.014), armMat);
    arm2.rotation.z = -Math.PI / 4;
    group.add(arm2);

    // Subtle forward indicator bar along +X
    const noseBar = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.052, 0.012), frontMat);
    noseBar.position.set(0.108, 0, 0.016);
    group.add(noseBar);

    // Four motors + minimalist rotor rings (front pair lighter for clear heading)
    const motorOffset = 0.158;
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const isFront = sx > 0;
        const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.022, 0.026, 16), motorMat);
        motor.rotation.x = Math.PI / 2;
        motor.position.set(sx * motorOffset, sy * motorOffset, 0.014);
        group.add(motor);

        const disc = new THREE.Mesh(
          new THREE.CircleGeometry(0.088, 32),
          new THREE.MeshBasicMaterial({
            color: isFront ? 0xe4e4e7 : 0x71717a,
            transparent: true,
            opacity: isFront ? 0.12 : 0.07,
            side: THREE.DoubleSide,
            depthWrite: false,
          }),
        );
        disc.position.set(sx * motorOffset, sy * motorOffset, 0.028);
        group.add(disc);

        const ring = new THREE.Mesh(
          new THREE.RingGeometry(0.084, 0.091, 32),
          new THREE.MeshBasicMaterial({
            color: isFront ? 0xd4d4d8 : 0x63636e,
            side: THREE.DoubleSide,
            transparent: true,
            opacity: isFront ? 0.78 : 0.48,
          }),
        );
        ring.position.set(sx * motorOffset, sy * motorOffset, 0.029);
        group.add(ring);
      }
    }

    // Integrated compact LED ring beneath central hub
    const halo = new THREE.Mesh(
      new THREE.RingGeometry(0.118, 0.132, 48),
      new THREE.MeshBasicMaterial({ color: 0x52525b, side: THREE.DoubleSide, transparent: true, opacity: 0.45 }),
    );
    halo.position.z = -0.022;
    group.add(halo);

    if (showAxes) {
      group.add(new THREE.AxesHelper(0.36));
    }
    group.scale.setScalar(scale);
    return { group, halo };
  }

  function computeFallbackBounds(markers) {
    let minX = 0, maxX = 0, minY = 0, maxY = 0;
    for (const marker of markers || []) {
      const half = Number(marker.length || 0) / 2;
      const cosY = Math.cos(Number(marker.yaw || 0));
      const sinY = Math.sin(Number(marker.yaw || 0));
      for (const [dx, dy] of [[-half, half], [half, half], [half, -half], [-half, -half]]) {
        const wx = Number(marker.x || 0) + dx * cosY - dy * sinY;
        const wy = Number(marker.y || 0) + dx * sinY + dy * cosY;
        minX = Math.min(minX, wx);
        maxX = Math.max(maxX, wx);
        minY = Math.min(minY, wy);
        maxY = Math.max(maxY, wy);
      }
    }
    const maxSpan = Math.max(maxX - minX, maxY - minY, 0.1);
    const scale = (2000 - 200) / maxSpan;
    return {
      center_x: (minX + maxX) / 2,
      center_y: (minY + maxY) / 2,
      world_size: 2000 / scale,
    };
  }

  function clearFloorMapTexture() {
    state.mapTextureRevision = null;
    state.mapTextureRequest = null;
    const group = state.three?.floorMapGroup;
    if (!group) return;
    while (group.children.length) {
      const child = group.children[0];
      group.remove(child);
      child.geometry.dispose();
      child.material.map.dispose();
      child.material.dispose();
    }
  }

  function loadFloorMapTexture(revision) {
    if (!revision || !state.three || !state.mapBounds || state.mapTextureRevision === revision ||
        state.mapTextureRequest?.revision === revision) return;
    const { floorMapGroup, renderer } = state.three;
    const request = { revision };
    state.mapTextureRequest = request;
    const url = `${mapUrl}?v=${encodeURIComponent(revision)}`;
    const loader = new THREE.TextureLoader();
    loader.load(
      url,
      (texture) => {
        if (state.mapTextureRequest !== request || state.status?.aruco_map?.image_revision !== revision) {
          texture.dispose();
          return;
        }
        texture.encoding = THREE.sRGBEncoding;
        texture.anisotropy = Math.min(4, renderer.capabilities.getMaxAnisotropy());
        clearFloorMapTexture();
        const { center_x, center_y, world_size } = state.mapBounds;
        const material = new THREE.MeshBasicMaterial({
          map: texture,
          transparent: true,
          opacity: 0.9,
          side: THREE.DoubleSide,
          polygonOffset: true,
          polygonOffsetFactor: 1,
          polygonOffsetUnits: 1,
        });
        const plane = new THREE.Mesh(new THREE.PlaneGeometry(world_size, world_size), material);
        plane.position.set(center_x, center_y, -0.004);
        plane.renderOrder = 1;
        floorMapGroup.add(plane);
        state.mapTextureRevision = revision;
      },
      undefined,
      () => {
        if (state.mapTextureRequest === request) state.mapTextureRequest = null;
      },
    );
  }

  function initScene() {
    const container = byId("scene-container");
    if (!window.THREE || !THREE.OrbitControls) {
      byId("scene-message").textContent = "Локальные библиотеки 3D сцены недоступны";
      return;
    }
    const scene = new THREE.Scene();
    scene.background = new THREE.Color();
    const camera = new THREE.PerspectiveCamera(45, 1, 0.05, 250);
    camera.up.set(0, 0, 1);
    camera.position.set(3.2, -4.2, 3.6);
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: "low-power" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
    renderer.outputEncoding = THREE.sRGBEncoding;
    container.append(renderer.domElement);
    const controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.target.set(0.5, 0.5, 0.25);
    controls.maxPolarAngle = Math.PI * 0.495;

    scene.add(new THREE.HemisphereLight(0xf4f4f5, 0x27272a, 1.5));
    const key = new THREE.DirectionalLight(0xffffff, 1.0);
    key.position.set(-4, -5, 9);
    scene.add(key);

    const gridDivisions = 32;
    const grid = new THREE.GridHelper(16, gridDivisions);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -0.008;
    grid.material.transparent = true;
    grid.material.opacity = 0.55;
    scene.add(grid);

    const originAxes = new THREE.AxesHelper(0.6);
    originAxes.position.z = 0.002;
    scene.add(originAxes);

    const floorMapGroup = new THREE.Group();
    scene.add(floorMapGroup);

    const markerGroup = new THREE.Group();
    scene.add(markerGroup);

    const { group: drone, halo } = buildDroneModel({ scale: 1.0, showAxes: true });
    scene.add(drone);

    const groundDot = new THREE.Mesh(
      new THREE.RingGeometry(0.03, 0.055, 24),
      new THREE.MeshBasicMaterial({ color: 0xfbbf24, side: THREE.DoubleSide }),
    );
    scene.add(groundDot);

    const altitudeLine = line([[0, 0, 0], [0, 0, 1]], 0x71717a, true, 0.65);
    scene.add(altitudeLine);

    const velocityArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, 0xfbbf24, 0.14, 0.09);
    scene.add(velocityArrow);
    const speedLabel = makeSpeedLabel("0.00 м/с", "#fde68a");
    scene.add(speedLabel);

    const targetDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.075, 18, 14),
      new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0x450a0a, roughness: 0.35 }),
    );
    scene.add(targetDot);
    const targetDrop = line([[0, 0, 0], [0, 0, 1]], 0xef4444, true, 0.65);
    scene.add(targetDrop);

    state.three = {
      scene,
      grid,
      gridDivisions,
      camera,
      renderer,
      controls,
      drone,
      halo,
      groundDot,
      altitudeLine,
      velocityArrow,
      speedLabel,
      targetDot,
      targetDrop,
      markerGroup,
      floorMapGroup,
    };

    window.addEventListener("resize", () => {
      resizeScene();
      resizeCalibrationScene();
    });

    resizeScene();
  }

  function resizeScene() {
    if (!state.three) return;
    const { camera, renderer } = state.three;
    const box = byId("scene-container").getBoundingClientRect();
    if (box.width < 5 || box.height < 5) return;
    camera.aspect = box.width / box.height;
    camera.updateProjectionMatrix();
    renderer.setSize(box.width, box.height, false);
  }

  function initCalibrationScene() {
    const container = byId("calibration-scene-container");
    if (!window.THREE) {
      byId("calibration-scene-message").textContent = "Локальная библиотека 3D сцены недоступна";
      return;
    }
    const scene = new THREE.Scene();
    scene.background = new THREE.Color();
    const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 40);
    camera.up.set(0, 0, 1);
    camera.position.set(1.35, -1.65, 1.15);
    camera.lookAt(0, 0, 0);
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: "low-power" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
    renderer.outputEncoding = THREE.sRGBEncoding;
    container.append(renderer.domElement);

    scene.add(new THREE.HemisphereLight(0xf4f4f5, 0x27272a, 1.5));
    const key = new THREE.DirectionalLight(0xffffff, 1.0);
    key.position.set(-3, -4, 7);
    scene.add(key);

    const horizon = new THREE.Mesh(
      new THREE.RingGeometry(0.56, 0.57, 72),
      new THREE.MeshBasicMaterial({ side: THREE.DoubleSide, transparent: true, opacity: 0.7 }),
    );
    horizon.position.z = -0.12;
    scene.add(horizon);

    const { group: drone } = buildDroneModel({ scale: 1.45, showAxes: true });
    scene.add(drone);

    state.calibrationThree = {
      scene,
      horizon,
      camera,
      renderer,
      drone,
    };
    byId("calibration-scene-message").classList.add("hidden");
    resizeCalibrationScene();
  }

  function resizeCalibrationScene() {
    if (!state.calibrationThree) return;
    const { camera, renderer } = state.calibrationThree;
    const box = byId("calibration-scene-container").getBoundingClientRect();
    if (box.width < 5 || box.height < 5) return;
    camera.aspect = box.width / box.height;
    camera.updateProjectionMatrix();
    renderer.setSize(box.width, box.height, false);
  }

  async function fetchMap3d() {
    const request = Symbol();
    state.mapRequest = request;
    try {
      const response = await fetch("/api/aruco_map.json", { cache: "no-store" });
      if (!response.ok) throw new Error(`ArUco map HTTP ${response.status}`);
      const map = await response.json();
      if (state.mapRequest === request) renderMap3d(map);
    } catch (_error) {
      if (state.mapRequest !== request) return;
      state.mapStatusSignature = null;
      byId("scene-message").textContent = "Карта меток пока недоступна";
      byId("scene-message").classList.remove("hidden");
    }
  }

  function renderMap3d(map) {
    const markers = map.enabled ? (map.markers || []) : [];
    const signature = JSON.stringify([map.enabled, map.filename, markers]);
    const revision = state.status?.aruco_map?.image_revision;
    if (!map.enabled || !markers.length) clearFloorMapTexture();
    if (!state.three) return;
    if (state.mapGeometrySignature === signature) {
      loadFloorMapTexture(revision);
      if (map.enabled) byId("scene-message").classList.add("hidden");
      return;
    }
    state.mapGeometrySignature = signature;
    const firstBounds = state.mapBounds === null;
    clearFloorMapTexture();
    const { markerGroup, controls, camera } = state.three;
    while (markerGroup.children.length) {
      const child = markerGroup.children[0];
      markerGroup.remove(child);
      child.traverse?.((node) => {
        node.geometry?.dispose();
        if (Array.isArray(node.material)) node.material.forEach((m) => m.dispose());
        else {
          node.material?.map?.dispose();
          node.material?.dispose();
        }
      });
    }
    state.mapMarkers = markers;
    state.mapBounds = markers.length ? (map.image_bounds || computeFallbackBounds(markers)) : null;

    if (!map.enabled) {
      byId("scene-message").textContent = "Карта ArUco отключена";
      byId("scene-message").classList.remove("hidden");
      return;
    }

    for (const marker of state.mapMarkers) {
      const group = new THREE.Group();
      group.position.set(marker.x, marker.y, marker.z + 0.004);
      group.rotation.order = "ZYX";
      group.rotation.set(marker.roll, marker.pitch, marker.yaw);
      const half = marker.length / 2;
      const corners = [[-half, -half, 0], [half, -half, 0], [half, half, 0], [-half, half, 0], [-half, -half, 0]];
      const square = line(corners, 0x71717a, false, 0.72);
      group.add(square);
      group.userData.markerId = marker.id;
      group.userData.marker = marker;

      const label = makeMarkerLabel(String(marker.id), "#e4e4e7");
      label.position.set(half * 0.78, -half * 0.78, 0.018);
      group.add(label);
      markerGroup.add(group);
    }

    if (state.mapBounds && firstBounds) {
      const { center_x, center_y, world_size } = state.mapBounds;
      controls.target.set(center_x, center_y, 0.2);
      const dist = Math.max(2.6, world_size * 1.45);
      camera.position.set(center_x + dist * 0.75, center_y - dist * 0.95, dist * 0.85);
      controls.update();
    }
    loadFloorMapTexture(revision);

    byId("scene-message").classList.add("hidden");
  }

  function activePosePage() {
    if (document.hidden || !window.THREE) return null;
    if (byId("page-visualization").classList.contains("active")) return "visualization";
    if (byId("page-calibration").classList.contains("active")) return "calibration";
    return null;
  }

  function syncPoseView() {
    if (!activePosePage()) {
      clearTimeout(poseStream.reconnect);
      cancelAnimationFrame(poseStream.animation);
      poseStream.animation = poseStream.reconnect = 0;
      const socket = poseStream.socket;
      poseStream.socket = poseStream.pending = poseStream.page = state.telemetry = null;
      socket?.close();
      return;
    }
    if (!poseStream.animation) poseStream.animation = requestAnimationFrame(drawPoseView);
    if (!poseStream.socket && !poseStream.reconnect) connectPoseSocket();
  }

  function connectPoseSocket() {
    const scheme = location.protocol === "https:" ? "wss" : "ws";
    const socket = new WebSocket(`${scheme}://${location.host}/api/ws/3d`);
    poseStream.socket = socket;
    poseStream.staticTf = [];
    state.telemetry = null;
    let lastSequence = 0;
    let requestedAt = performance.now();
    const acknowledge = (sequence) => {
      if (poseStream.socket === socket && socket.readyState === WebSocket.OPEN) {
        requestedAt = performance.now();
        socket.send(String(sequence));
      }
    };
    socket.addEventListener("open", () => { requestedAt = performance.now(); });
    socket.addEventListener("message", (event) => {
      if (poseStream.socket !== socket) return;
      let data;
      try { data = JSON.parse(event.data); } catch (_error) { socket.close(); return; }
      if (!Number.isSafeInteger(data.sequence) || data.sequence <= lastSequence) {
        socket.close();
        return;
      }
      lastSequence = data.sequence;
      if (data.static_tf) poseStream.staticTf = data.static_tf;
      const receivedAt = performance.now();
      if (receivedAt - requestedAt > data.interval_ms + 250) {
        acknowledge(data.sequence);
        return;
      }
      poseStream.pending = { data, receivedAt, acknowledge };
    });
    socket.addEventListener("close", () => {
      if (poseStream.socket !== socket) return;
      poseStream.socket = poseStream.pending = null;
      if (activePosePage()) {
        poseStream.reconnect = setTimeout(() => {
          poseStream.reconnect = 0;
          syncPoseView();
        }, 500);
      }
    });
    socket.addEventListener("error", () => socket.close());
  }

  function drawPoseView() {
    poseStream.animation = 0;
    const page = activePosePage();
    if (!page) return;

    const pending = poseStream.pending;
    poseStream.pending = null;
    const fresh = pending && performance.now() - pending.receivedAt <= 250;
    if (fresh) state.telemetry = pending.data;
    const viewChanged = page !== poseStream.page;
    poseStream.page = page;
    if (state.telemetry && (fresh || viewChanged)) updateScene(state.telemetry, page);

    if (page === "visualization" && state.three) {
      const { controls, renderer, scene, camera } = state.three;
      controls.update();
      renderer.render(scene, camera);
    } else if (page === "calibration" && state.calibrationThree) {
      const { renderer, scene, camera } = state.calibrationThree;
      renderer.render(scene, camera);
    }
    if (pending) pending.acknowledge(pending.data.sequence);
    poseStream.animation = requestAnimationFrame(drawPoseView);
  }

  function recent(receivedAt, sampleTime) {
    return Number.isFinite(receivedAt) && sampleTime - receivedAt <= 0.5;
  }

  function sceneQuaternion(value) {
    // The scene is Z-up and the model has +X forward and +Y left. ROS ENU/FLU
    // and this Three.js scene share a right-handed basis.
    return new THREE.Quaternion(...value).normalize();
  }

  function scenePosition(point) {
    return new THREE.Vector3(point.x, point.y, point.z);
  }

  function poseTransforms(staticTf, dynamicTf, sampleTime) {
    const edges = new Map(staticTf.map((edge) => [edge[1], edge]));
    for (const edge of dynamicTf) {
      if (recent(edge[5], sampleTime)) edges.set(edge[1], edge);
    }
    const graph = new Map();
    function add(from, to, position, rotation) {
      if (!graph.has(from)) graph.set(from, []);
      graph.get(from).push({ to, position, rotation });
    }
    for (const [parent, child, translation, quaternion] of edges.values()) {
      // TF gives the child's pose in its parent frame.
      const position = new THREE.Vector3(...translation);
      const rotation = sceneQuaternion(quaternion);
      add(child, parent, position, rotation);
      const inverse = rotation.clone().invert();
      add(parent, child, position.clone().negate().applyQuaternion(inverse), inverse);
    }
    return (source, target) => {
      const pending = [{ to: source, position: new THREE.Vector3(), rotation: new THREE.Quaternion() }];
      const seen = new Set([source]);
      for (const transform of pending) {
        if (transform.to === target) return transform;
        for (const edge of graph.get(transform.to) || []) {
          if (seen.has(edge.to)) continue;
          seen.add(edge.to);
          pending.push({
            to: edge.to,
            position: transform.position.clone().applyQuaternion(edge.rotation).add(edge.position),
            rotation: edge.rotation.clone().multiply(transform.rotation),
          });
        }
      }
      return null;
    };
  }

  function liveAttitude(data) {
    // Use the higher-rate FCU attitude for both views. The local pose supplies
    // translation and can also supply attitude when the IMU stream is absent.
    if (recent(data.imu?.received_at, data.sample_time)) {
      return { frame: "map", rotation: sceneQuaternion(data.imu.quaternion) };
    }
    if (recent(data.pose?.received_at, data.sample_time)) {
      return { frame: data.pose.frame_id, rotation: sceneQuaternion(data.pose.quaternion) };
    }
    return null;
  }

  function resolveScenePose(data, staticTf) {
    const transform = poseTransforms(staticTf, data.tf, data.sample_time);
    const localFrame = data.pose?.frame_id || "map";
    const mapTransform = data.pose && transform(localFrame, "aruco_map");
    const localFresh = recent(data.pose?.received_at, data.sample_time);
    const observed = (!mapTransform || !localFresh) &&
      (transform("base_link", "aruco_map") || transform("base_link", "aruco_map_detected"));
    const frame = observed ? observed.to : (mapTransform ? "aruco_map" : localFrame);
    const position = observed ? observed.position : (data.pose ? scenePosition(data.pose) : new THREE.Vector3());
    if (!observed && mapTransform) position.applyQuaternion(mapTransform.rotation).add(mapTransform.position);
    const [range, rangeTime] = data.range;
    if (Number.isFinite(range) && recent(rangeTime, data.sample_time)) position.z = range;

    const attitude = liveAttitude(data);
    const orientationTf = attitude && transform(attitude.frame, frame);
    let rotation = observed?.rotation;
    if (orientationTf) rotation = attitude.rotation.premultiply(orientationTf.rotation).normalize();
    else if (localFresh && localFrame === frame) rotation = sceneQuaternion(data.pose.quaternion);

    const velocity = new THREE.Vector3();
    if (recent(data.velocity?.received_at, data.sample_time)) {
      const { vx, vy, vz, frame_id } = data.velocity;
      velocity.set(vx, vy, vz);
      const velocityTf = transform(frame_id, frame);
      if (velocityTf) velocity.applyQuaternion(velocityTf.rotation);
    }

    const target = data.target;
    let point = null;
    if (target?.active && target.position_in_map) {
      point = scenePosition(target.position_in_map);
      const targetTf = transform("map", frame);
      if (targetTf) point.applyQuaternion(targetTf.rotation).add(targetTf.position);
    } else if (!target && data.armed) {
      point = transform("navigate_target", frame)?.position || null;
    }
    return { position, rotation, frame, velocity, point, target };
  }

  function setVerticalLine(line, point) {
    line.position.set(point.x, point.y, 0.015);
    line.scale.z = point.z - 0.015;
    const distance = line.geometry.getAttribute("lineDistance");
    distance.setX(1, Math.abs(line.scale.z));
    distance.needsUpdate = true;
  }

  function updateScene(data, page) {
    if (page === "calibration") {
      const attitude = liveAttitude(data);
      if (!attitude) return;
      state.calibrationThree?.drone.quaternion.copy(attitude.rotation);
      const readout = calibrationReadout.setFromQuaternion(attitude.rotation);
      byId("calibration-roll").textContent = `${THREE.MathUtils.radToDeg(readout.x).toFixed(1)}°`;
      byId("calibration-pitch").textContent = `${THREE.MathUtils.radToDeg(readout.y).toFixed(1)}°`;
      byId("calibration-yaw").textContent = `${THREE.MathUtils.radToDeg(readout.z).toFixed(1)}°`;
      return;
    }

    const { position, rotation, frame, velocity, point, target } = resolveScenePose(data, poseStream.staticTf);
    const speed = Math.hypot(velocity.x, velocity.y);
    byId("scene-altitude").textContent = `${position.z.toFixed(2)} м`;
    byId("scene-speed").textContent = `${speed.toFixed(2)} м/с`;
    byId("scene-frame").textContent = data.pose || rotation ? frame : "ожидание";
    if (!state.three) return;
    const { drone, halo, groundDot, altitudeLine, velocityArrow, speedLabel, targetDot, targetDrop, markerGroup } = state.three;
    drone.position.copy(position);
    if (rotation) drone.quaternion.copy(rotation);
    groundDot.position.set(position.x, position.y, 0.012);
    setVerticalLine(altitudeLine, position);

    const led = data.led;
    if (led.active) halo.material.color.setRGB(led.r / 255, led.g / 255, led.b / 255);
    else halo.material.color.set(0x52525b);
    halo.material.opacity = led.active ? 0.95 : 0.4;

    velocityArrow.visible = speed > 0.05;
    speedLabel.visible = velocityArrow.visible;
    if (velocityArrow.visible) {
      const length = Math.max(0.25, Math.min(2.6, speed * 1.4));
      velocityArrow.position.set(position.x, position.y, 0.04);
      velocity.set(velocity.x / speed, velocity.y / speed, 0);
      velocityArrow.setDirection(velocity);
      velocityArrow.setLength(length, Math.min(0.18, length * 0.22), Math.min(0.11, length * 0.14));
      speedLabel.position.set(position.x + velocity.x * length, position.y + velocity.y * length, 0.22);
      updateCleanText(speedLabel, `${speed.toFixed(2)} м/с`, "#fde68a");
    }

    targetDot.visible = targetDrop.visible = Boolean(point);
    if (point) {
      targetDot.position.copy(point);
      setVerticalLine(targetDrop, point);
    }
    const markerId = target?.active ? target.marker_id : -1;
    for (const markerObject of markerGroup.children) {
      const marker = markerObject.userData.marker;
      const isActive = marker.id === markerId || Boolean(point &&
        Math.hypot(marker.x - point.x, marker.y - point.y, marker.z - point.z) < 0.12);
      if (markerObject.userData.highlighted === isActive) continue;
      markerObject.userData.highlighted = isActive;
      const [outline, label] = markerObject.children;
      outline.material.color.set(isActive ? 0xef4444 : 0x71717a);
      outline.material.opacity = isActive ? 0.95 : 0.72;
      updateCleanText(label, String(marker.id), isActive ? "#fca5a5" : "#e4e4e7");
    }
  }

  try {
    initScene();
    initCalibrationScene();
  } catch (error) {
    console.error("Unable to initialize dashboard 3D scene", error);
    byId("scene-message").textContent = "Не удалось запустить 3D визуализацию";
  }
  applyTheme(themeRoot.dataset.theme);
  document.addEventListener("visibilitychange", syncPoseView);
  syncPoseView();
})();
