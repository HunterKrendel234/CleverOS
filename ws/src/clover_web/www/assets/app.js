/* Local-only CloverOS dashboard; all scripts and styles are served by nginx. */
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
  const streamUrl = (topic) => topic === "/aruco_map/image" ? mapUrl : `/stream/stream?topic=${encodeURIComponent(topic)}&type=mjpeg`;
  const byId = (id) => document.getElementById(id);
  const state = { status: null, telemetry: null, topicTimer: null, topicSignature: null, three: null, calibrationThree: null, mapMarkers: [], logs: { socket: null, paused: false, records: [], reconnectTimer: null } };
  const statusBar = document.querySelector(".status-bar");
  if (statusBar && window.ResizeObserver) {
    new ResizeObserver((entries) => {
      const height = entries[0]?.contentRect.height || statusBar.getBoundingClientRect().height;
      document.documentElement.style.setProperty("--status-bar-height", `${height}px`);
    }).observe(statusBar);
  }

  function navigate(page) {
    document.querySelectorAll(".nav-item[data-page]").forEach((item) => item.classList.toggle("active", item.dataset.page === page));
    document.querySelectorAll(".page").forEach((item) => item.classList.toggle("active", item.id === `page-${page}`));
    const titles = { overview: "Обзор", topics: "Топики", images: "Изображения", visualization: "3D визуализация", calibration: "Калибровка", terminal: "Терминал", logs: "Логи" };
    byId("page-title").textContent = titles[page] || "CloverOS";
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
    if (page === "terminal") terminal.src = terminal.dataset.src;
    else if (terminal.hasAttribute("src")) terminal.removeAttribute("src");
    if (page === "visualization") requestAnimationFrame(resizeScene);
    if (page === "calibration") requestAnimationFrame(resizeCalibrationScene);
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
    group.querySelectorAll(".stream-tab").forEach((tab) => tab.addEventListener("click", () => setStream(group.dataset.streamGroup, tab.dataset.topic)));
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
      byId("wifi-main").textContent = "Раздача";
      byId("wifi-detail").textContent = clients.length ? `${clients.length} клиент(ов) · ${clients.join(", ")}` : "Клиенты не подключены";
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
    if (!revision) {
      image.removeAttribute("src");
      fallback.classList.add("visible");
      return;
    }
    const url = mapUrl + "?v=" + encodeURIComponent(revision);
    if (image.getAttribute("src") === url) return;
    image.onload = () => { fallback.classList.remove("visible"); };
    image.onerror = () => { fallback.classList.add("visible"); };
    image.src = url;
  }

  let lastStatusAt = -Infinity;
  function renderStatus(data) {
    lastStatusAt = performance.now();
    state.status = data;
    const fcu = data.fcu || {};
    setConnection(true, fcu.connected ? (fcu.armed ? "FCU · armed" : "FCU · disarmed") : "FCU · нет связи", Boolean(fcu.connected));
    renderWifi(data.wifi);

    const map = data.aruco_map || {};
    byId("map-preview-panel").style.display = map.enabled ? "" : "none";
    byId("map-enabled-badge").textContent = map.enabled ? "ВКЛ" : "ВЫКЛ";
    byId("map-enabled-badge").classList.toggle("on", Boolean(map.enabled));
    byId("map-title").textContent = map.filename || "Карта меток";
    if (map.enabled && byId("page-overview").classList.contains("active")) {
      refreshMap(map.image_revision);
    }
    const markerSize = Number(map.marker_size_m || 0);
    byId("map-meta").textContent = map.enabled
      ? `${map.marker_count || 0} меток · ${markerSize.toFixed(2)} м · словарь ${map.dictionary ?? "—"}`
      : "Включите ArUco в clover.yaml";

    const battery = data.battery || {};
    byId("battery-main").textContent = battery.available && Number.isFinite(battery.percentage)
      ? `${battery.percentage.toFixed(0)}%`
      : "—";
    byId("battery-detail").textContent = battery.available && Number.isFinite(battery.voltage)
      ? `${battery.voltage.toFixed(2)} В`
      : "Нет данных";
    const range = data.rangefinder || {};
    byId("range-main").textContent = range.valid ? range.formatted : "—";
    byId("range-detail").textContent = range.enabled ? "Лазерный дальномер" : "Отключён в конфигурации";
    const cpu = data.cpu || {};
    byId("cpu-main").textContent = Number.isFinite(cpu.temperature_c) ? `${cpu.temperature_c.toFixed(1)} °C` : "—";
    byId("cpu-detail").textContent = Number.isFinite(cpu.load_pct) ? `CPU ${cpu.load_pct.toFixed(0)}%` : "CPU —";
    renderCritical(data.critical_errors || []);
    renderTopics(data.topics || []);
    renderCalibrationStatus(data.calibration || {}, fcu);
  }

  function renderCalibrationStatus(calibration = {}, fcu = {}) {
    const connected = Boolean(calibration.connected ?? fcu.connected);
    const armed = Boolean(calibration.armed ?? fcu.armed);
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
      const title = document.createElement("div");
      title.className = "critical-title";
      title.textContent = alert.title || "Критическая ошибка";
      const detail = document.createElement("div");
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
          } catch (_error) { /* the websocket will reconnect and report current state */ }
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
        panel.textContent = data.error || (data.message ? `${data.type}\n${JSON.stringify(data.message, null, 2)}` : `${data.type}\nОжидание сообщения…`);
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
  connectSocket("/api/ws/3d", updateScene);
  window.setInterval(() => { byId("clock").textContent = new Date().toLocaleTimeString("ru-RU", { hour12: false }); }, 1000);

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

  function makeTextSprite(text, color = "#e8eef5") {
    const canvas = document.createElement("canvas");
    canvas.width = 256;
    canvas.height = 96;
    const context = canvas.getContext("2d");
    drawSpriteText(context, text, color);
    const texture = new THREE.CanvasTexture(canvas);
    texture.encoding = THREE.sRGBEncoding;
    const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, transparent: true, depthTest: false }));
    sprite.scale.set(0.9, 0.34, 1);
    sprite.renderOrder = 20;
    sprite.userData.canvas = canvas;
    sprite.userData.context = context;
    return sprite;
  }

  function drawSpriteText(context, text, color) {
    context.clearRect(0, 0, 256, 96);
    context.fillStyle = "#0d141dcc";
    context.beginPath();
    context.moveTo(49, 18); context.lineTo(207, 18); context.quadraticCurveTo(221, 18, 221, 32);
    context.lineTo(221, 64); context.quadraticCurveTo(221, 78, 207, 78); context.lineTo(49, 78);
    context.quadraticCurveTo(35, 78, 35, 64); context.lineTo(35, 32); context.quadraticCurveTo(35, 18, 49, 18);
    context.fill();
    context.fillStyle = color;
    context.font = "600 36px system-ui, sans-serif";
    context.textAlign = "center";
    context.textBaseline = "middle";
    context.fillText(text, 128, 48);
  }

  function updateTextSprite(sprite, text, color) {
    drawSpriteText(sprite.userData.context, text, color);
    sprite.material.map.needsUpdate = true;
  }

  function line(points, color, dashed = false) {
    const geometry = new THREE.BufferGeometry().setFromPoints(points.map((point) => new THREE.Vector3(...point)));
    const material = dashed
      ? new THREE.LineDashedMaterial({ color, dashSize: 0.09, gapSize: 0.07, transparent: true, opacity: 0.65 })
      : new THREE.LineBasicMaterial({ color });
    const result = new THREE.Line(geometry, material);
    if (dashed) result.computeLineDistances();
    return result;
  }

  function initScene() {
    const container = byId("scene-container");
    if (!window.THREE || !THREE.OrbitControls) {
      byId("scene-message").textContent = "Локальные библиотеки 3D сцены недоступны";
      return;
    }
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x101720);
    const camera = new THREE.PerspectiveCamera(48, 1, 0.05, 250);
    camera.up.set(0, 0, 1);
    camera.position.set(6, -8, 6);
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: "low-power" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
    renderer.outputEncoding = THREE.sRGBEncoding;
    container.append(renderer.domElement);
    const controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.target.set(0.5, 0.5, 0.8);
    controls.maxPolarAngle = Math.PI * 0.495;
    scene.add(new THREE.HemisphereLight(0xc9e3ff, 0x253243, 1.7));
    const key = new THREE.DirectionalLight(0xffffff, 1.25);
    key.position.set(-4, -5, 9);
    scene.add(key);

    const grid = new THREE.GridHelper(20, 40, 0x405265, 0x273543);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0;
    grid.material.transparent = true;
    grid.material.opacity = 0.48;
    scene.add(grid);
    const originAxes = new THREE.AxesHelper(0.8);
    scene.add(originAxes);

    const drone = new THREE.Group();
    scene.add(drone);
    const bodyMaterial = new THREE.MeshStandardMaterial({ color: 0xc3d2df, metalness: 0.25, roughness: 0.5 });
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.22, 0.09), bodyMaterial);
    drone.add(body);
    drone.add(new THREE.AxesHelper(0.48));
    const armMaterial = new THREE.MeshStandardMaterial({ color: 0x64778a, metalness: 0.2, roughness: 0.45 });
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
      const propeller = new THREE.Mesh(new THREE.CylinderGeometry(0.085, 0.085, 0.018, 20), new THREE.MeshStandardMaterial({ color: 0x5c7184, transparent: true, opacity: 0.52 }));
      propeller.position.set(sx * 0.28, sy * 0.28, 0.035);
      propeller.rotation.x = Math.PI / 2;
      drone.add(propeller);
      drone.add(line([[0, 0, 0], [sx * 0.28, sy * 0.28, 0]], 0x8498aa));
    }
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.065, 0.15, 16), new THREE.MeshStandardMaterial({ color: 0x5edbc9, emissive: 0x123a34 }));
    nose.rotation.z = -Math.PI / 2;
    nose.position.set(0.19, 0, 0.03);
    drone.add(nose);
    const halo = new THREE.Mesh(new THREE.RingGeometry(0.36, 0.385, 64), new THREE.MeshBasicMaterial({ color: 0x606a76, side: THREE.DoubleSide, transparent: true, opacity: 0.92 }));
    halo.position.z = -0.13;
    drone.add(halo);

    const groundDot = new THREE.Mesh(new THREE.SphereGeometry(0.075, 16, 12), new THREE.MeshBasicMaterial({ color: 0xffa04b }));
    scene.add(groundDot);
    const altitudeLine = line([[0, 0, 0], [0, 0, 1]], 0x8c9bad, true);
    scene.add(altitudeLine);
    const velocityArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, 0xffa04b, 0.17, 0.11);
    scene.add(velocityArrow);
    const speedLabel = makeTextSprite("0.00 м/с", "#ffd19d");
    scene.add(speedLabel);

    const targetDot = new THREE.Mesh(new THREE.SphereGeometry(0.11, 18, 14), new THREE.MeshStandardMaterial({ color: 0xff3d4c, emissive: 0x7d111a, emissiveIntensity: 0.65 }));
    scene.add(targetDot);
    const targetDrop = line([[0, 0, 0], [0, 0, 1]], 0xff4b54, true);
    scene.add(targetDrop);
    const markerGroup = new THREE.Group();
    scene.add(markerGroup);
    state.three = { scene, camera, renderer, controls, drone, halo, groundDot, altitudeLine, velocityArrow, speedLabel, targetDot, targetDrop, markerGroup };

    fetch("/api/aruco_map.json").then((response) => response.json()).then(renderMap3d).catch(() => {
      byId("scene-message").textContent = "Карта меток пока недоступна";
    });
    const resize = () => resizeScene();
    window.addEventListener("resize", resize);
    const draw = () => {
      requestAnimationFrame(draw);
      if (!document.hidden && byId("page-visualization").classList.contains("active")) {
        controls.update();
        renderer.render(scene, camera);
      }
      const calibrationScene = state.calibrationThree;
      if (!document.hidden && calibrationScene && byId("page-calibration").classList.contains("active")) {
        calibrationScene.drone.quaternion.slerp(calibrationScene.targetQuaternion, 0.16);
        calibrationScene.renderer.render(calibrationScene.scene, calibrationScene.camera);
      }
    };
    resize();
    draw();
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
    scene.background = new THREE.Color(0x101720);
    const camera = new THREE.PerspectiveCamera(42, 1, 0.05, 40);
    camera.up.set(0, 0, 1);
    camera.position.set(2.8, -3.4, 2.5);
    camera.lookAt(0, 0, 0);
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: "low-power" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
    renderer.outputEncoding = THREE.sRGBEncoding;
    container.append(renderer.domElement);
    scene.add(new THREE.HemisphereLight(0xc9e3ff, 0x253243, 1.7));
    const key = new THREE.DirectionalLight(0xffffff, 1.2);
    key.position.set(-3, -4, 7);
    scene.add(key);

    const horizon = new THREE.Mesh(
      new THREE.RingGeometry(0.82, 0.835, 96),
      new THREE.MeshBasicMaterial({ color: 0x415767, side: THREE.DoubleSide, transparent: true, opacity: 0.7 }),
    );
    horizon.position.z = -0.16;
    scene.add(horizon);

    const drone = new THREE.Group();
    scene.add(drone);
    const body = new THREE.Mesh(
      new THREE.BoxGeometry(0.34, 0.25, 0.095),
      new THREE.MeshStandardMaterial({ color: 0xc3d2df, metalness: 0.24, roughness: 0.48 }),
    );
    drone.add(body);
    const armMaterial = new THREE.LineBasicMaterial({ color: 0x91a4b7 });
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
      const armGeometry = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0), new THREE.Vector3(sx * 0.32, sy * 0.32, 0),
      ]);
      drone.add(new THREE.Line(armGeometry, armMaterial));
      const rotor = new THREE.Mesh(
        new THREE.CylinderGeometry(0.095, 0.095, 0.025, 20),
        new THREE.MeshStandardMaterial({ color: 0x677b8e, metalness: 0.15, roughness: 0.42 }),
      );
      rotor.rotation.x = Math.PI / 2;
      rotor.position.set(sx * 0.32, sy * 0.32, 0.025);
      drone.add(rotor);
    }
    const nose = new THREE.Mesh(
      new THREE.ConeGeometry(0.065, 0.15, 16),
      new THREE.MeshStandardMaterial({ color: 0x5edbc9, emissive: 0x123a34 }),
    );
    nose.rotation.z = -Math.PI / 2;
    nose.position.set(0.2, 0, 0.04);
    drone.add(nose);
    drone.add(new THREE.AxesHelper(0.62));
    state.calibrationThree = {
      scene,
      camera,
      renderer,
      drone,
      targetQuaternion: new THREE.Quaternion(),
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

  function renderMap3d(map) {
    if (!state.three) return;
    const { markerGroup } = state.three;
    while (markerGroup.children.length) {
      const child = markerGroup.children.pop();
      child.geometry?.dispose();
      if (Array.isArray(child.material)) child.material.forEach((material) => material.dispose());
      else child.material?.dispose();
    }
    state.mapMarkers = map.enabled ? (map.markers || []) : [];
    if (!map.enabled) {
      byId("scene-message").textContent = "Карта ArUco отключена";
      byId("scene-message").classList.remove("hidden");
      return;
    }
    for (const marker of state.mapMarkers) {
      const group = new THREE.Group();
      group.position.set(marker.x, marker.y, marker.z);
      group.rotation.order = "ZYX";
      group.rotation.set(marker.roll, marker.pitch, marker.yaw);
      const half = marker.length / 2;
      const corners = [[-half, -half, 0], [half, -half, 0], [half, half, 0], [-half, half, 0], [-half, -half, 0]];
      const square = line(corners, 0x62d8c6);
      group.add(square);
      group.userData.markerId = marker.id;
      const label = makeTextSprite(String(marker.id));
      label.position.set(0, 0, 0.035);
      group.add(label);
      markerGroup.add(group);
    }
    byId("scene-message").classList.add("hidden");
  }

  function updateScene(data) {
    state.telemetry = data;
    const roll = Number(data.roll || 0);
    const pitch = Number(data.pitch || 0);
    const yaw = Number(data.yaw || 0);
    byId("calibration-roll").textContent = `${(roll * 180 / Math.PI).toFixed(1)}°`;
    byId("calibration-pitch").textContent = `${(pitch * 180 / Math.PI).toFixed(1)}°`;
    byId("calibration-yaw").textContent = `${(yaw * 180 / Math.PI).toFixed(1)}°`;
    if (state.calibrationThree) {
      state.calibrationThree.targetQuaternion.setFromEuler(new THREE.Euler(roll, pitch, yaw, "ZYX"));
    }
    byId("scene-altitude").textContent = `${Number(data.position?.z || 0).toFixed(2)} м`;
    byId("scene-speed").textContent = `${Number(data.speed_m_s || 0).toFixed(2)} м/с`;
    byId("scene-frame").textContent = data.frame_id || "ожидание";
    if (!state.three) return;
    const { drone, halo, groundDot, altitudeLine, velocityArrow, speedLabel, targetDot, targetDrop, markerGroup } = state.three;
    const position = data.position || { x: 0, y: 0, z: 0 };
    drone.position.set(position.x || 0, position.y || 0, position.z || 0);
    drone.rotation.order = "ZYX";
    drone.rotation.set(Number(data.roll || 0), Number(data.pitch || 0), Number(data.yaw || 0));
    const led = data.led || {};
    if (led.active) halo.material.color.setRGB(Number(led.r) / 255, Number(led.g) / 255, Number(led.b) / 255);
    else halo.material.color.set(0x697582);
    halo.material.opacity = led.active ? 0.96 : 0.48;

    groundDot.position.set(position.x || 0, position.y || 0, 0.04);
    altitudeLine.geometry.dispose();
    altitudeLine.geometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(position.x || 0, position.y || 0, 0.05), new THREE.Vector3(position.x || 0, position.y || 0, position.z || 0)]);
    altitudeLine.computeLineDistances();
    const vx = Number(data.velocity?.vx || 0);
    const vy = Number(data.velocity?.vy || 0);
    const speed = Number(data.speed_m_s || 0);
    if (speed > 0.05) {
      const length = Math.max(0.28, Math.min(3.0, speed * 1.6));
      velocityArrow.visible = true;
      velocityArrow.position.set(position.x || 0, position.y || 0, 0.08);
      velocityArrow.setDirection(new THREE.Vector3(vx, vy, 0).normalize());
      velocityArrow.setLength(length, Math.min(0.22, length * 0.22), Math.min(0.14, length * 0.14));
      speedLabel.visible = true;
      speedLabel.position.set((position.x || 0) + vx / speed * length, (position.y || 0) + vy / speed * length, 0.3);
      updateTextSprite(speedLabel, `${speed.toFixed(2)} м/с`, "#ffd19d");
    } else {
      velocityArrow.visible = false;
      speedLabel.visible = false;
    }

    const target = data.target || {};
    const point = target.position_in_map;
    targetDot.visible = Boolean(target.active && point);
    targetDrop.visible = Boolean(target.active && point);
    if (target.active && point) {
      targetDot.position.set(point.x, point.y, point.z);
      targetDrop.geometry.dispose();
      targetDrop.geometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(point.x, point.y, 0.04), new THREE.Vector3(point.x, point.y, point.z)]);
      targetDrop.computeLineDistances();
    }
    const targetMarker = Number(target.marker_id ?? -1);
    for (const markerObject of markerGroup.children) {
      const marker = (state.mapMarkers || []).find((item) => Number(item.id) === markerObject.userData.markerId);
      const matchesId = target.active && targetMarker >= 0 && markerObject.userData.markerId === targetMarker;
      const coincides = target.active && point && marker && Math.hypot(marker.x - point.x, marker.y - point.y, marker.z - point.z) < 0.12;
      const material = markerObject.children[0]?.material;
      if (material) material.color.set(matchesId || coincides ? 0xff3e4b : 0x62d8c6);
      if (markerObject.children[1]?.material) markerObject.children[1].material.color.set(matchesId || coincides ? 0xffd0d2 : 0xe8eef5);
    }
  }

  try { initScene(); initCalibrationScene(); } catch (error) {
    console.error("Unable to initialize dashboard 3D scene", error);
    byId("scene-message").textContent = "Не удалось запустить 3D визуализацию";
  }
})();
