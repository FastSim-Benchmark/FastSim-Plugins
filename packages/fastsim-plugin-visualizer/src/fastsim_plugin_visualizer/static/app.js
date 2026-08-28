const initial = new URLSearchParams(location.search);
const state = {
  snapshot: null,
  selection: null,
  metric: initial.get("metric"),
  cameras: new Set(),
  cameraNames: "",
};
const $ = (id) => document.getElementById(id);

function connect() {
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  const socket = new WebSocket(`${protocol}//${location.host}/api/v1/realtime`);
  socket.onopen = () => setConnection("Live", "live");
  socket.onmessage = (event) => { state.snapshot = JSON.parse(event.data); render(); };
  socket.onerror = () => setConnection("Unavailable", "error");
  socket.onclose = () => { setConnection("Reconnecting", "error"); setTimeout(connect, 1200); };
}

function setConnection(text, kind) { const el = $("connection"); el.textContent = text; el.className = `connection ${kind}`; }
function text(id, value) { $(id).textContent = value ?? "—"; }
function number(value, digits = 2) { return Number.isFinite(Number(value)) ? Number(value).toFixed(digits) : "—"; }

function render() {
  const snap = state.snapshot;
  if (!snap) return;
  const status = snap.status || {};
  const scene = snap.scene || {};
  const viz = snap.visualization || {};
  const lifecycleEnvelope = snap.lifecycle || {};
  const lifecycle = lifecycleEnvelope.value || lifecycleEnvelope;
  const performance = latestMetric(viz.metric_samples || [], "runtime.performance");
  text("runState", lifecycle.application_state || status.lifecycle);
  text("tick", scene.tick ?? viz.sim_tick);
  text("simTime", `${number(scene.sim_time_s ?? viz.sim_time_s, 2)} s`);
  text("fps", number(performance?.values?.fps, 1));
  text("rtf", number(performance?.values?.rtf, 2));
  text("cpu", performance ? `${number(performance.values?.cpu_percent, 1)} %` : "—");
  text("memory", byteSize(performance?.values?.rss_bytes));
  text("gpuMemory", byteSize(performance?.values?.gpu_memory_bytes));
  const droppedGeometry = Number(status.dropped_geometry_items || 0);
  text("geometryCount", status.geometry_items);
  text("geometryBudget", droppedGeometry ? `${droppedGeometry} omitted by budget` : "within configured budget");
  text("metricCount", status.metric_samples);
  text("eventCount", status.events);
  text("errorState", status.last_error ? "Attention" : (droppedGeometry ? "Budgeted" : "Healthy"));
  renderOperator(lifecycle, snap.ui || {});
  renderScene(scene.entities || []);
  renderCameras(snap.cameras || {});
  renderLayers(viz.active_primitives || [], snap.ui?.hidden_layers || {});
  renderMetrics(viz.metric_samples || []);
  renderEvents(viz.events || []);
  renderInspector();
}

function renderOperator(lifecycle, ui) {
  const runtime = lifecycle.runtime?.state || lifecycle.runtime_state || "";
  const available = Boolean(ui.operator_available);
  setOperatorButton("pauseRun", available && runtime === "running");
  setOperatorButton("resumeRun", available && runtime === "paused");
  setOperatorButton("stepRun", available && runtime === "paused");
  setOperatorButton("resetRun", available && ["ready", "running", "paused"].includes(runtime));
}

function setOperatorButton(id, enabled) { $(id).disabled = !enabled; }

async function operator(action) {
  const response = await fetch(`/api/v1/operator/${action}`, { method: "POST" });
  let payload = {};
  try { payload = await response.json(); } catch (_) { payload = {}; }
  if (!response.ok) {
    showToast(payload.message || payload.error || `Could not ${action} this Run`);
    return;
  }
  showToast(`${action[0].toUpperCase()}${action.slice(1)} accepted`);
}

function renderCameras(cameras) {
  const names = Object.keys(cameras).sort();
  const signature = names.join("\u0000");
  if (signature !== state.cameraNames) {
    state.cameraNames = signature;
    state.cameras = new Set(names);
  }
  const toolbar = $("cameraToolbar");
  if (!names.length) {
    toolbar.innerHTML = "<span class=\"toolbar-label\">No camera channels</span>";
    $("cameraGrid").innerHTML = '<div class="empty-state">Configure camera channels to monitor synchronized scene views.</div>';
    return;
  }
  const allSelected = state.cameras.size === names.length;
  toolbar.innerHTML = `<button class="camera-choice ${allSelected ? "selected" : ""}" data-camera-all>All</button>${names.map((name) => `<button class="camera-choice ${state.cameras.has(name) ? "selected" : ""}" data-camera-choice="${escapeAttr(name)}">${escapeHtml(name)}</button>`).join("")}`;
  toolbar.querySelector("[data-camera-all]").onclick = () => { state.cameras = allSelected ? new Set() : new Set(names); renderCameras(cameras); };
  toolbar.querySelectorAll("[data-camera-choice]").forEach((button) => button.onclick = () => {
    const name = button.dataset.cameraChoice;
    state.cameras.has(name) ? state.cameras.delete(name) : state.cameras.add(name);
    renderCameras(cameras);
  });
  const selected = names.filter((name) => state.cameras.has(name));
  const grid = $("cameraGrid");
  const existing = [...grid.querySelectorAll("[data-camera-card]")].map((item) => item.dataset.cameraCard).join("\u0000");
  if (existing !== selected.join("\u0000")) {
    grid.innerHTML = selected.length ? selected.map((name) => `<figure class="camera-card" data-camera-card="${escapeAttr(name)}"><div class="camera-frame"><img alt="${escapeAttr(name)} camera"></div><figcaption><strong>${escapeHtml(name)}</strong><span data-camera-facts>Waiting for frame</span></figcaption></figure>`).join("") : '<div class="empty-state">Select one or more cameras.</div>';
  }
  selected.forEach((name) => {
    const frame = cameras[name];
    const card = [...grid.querySelectorAll("[data-camera-card]")].find((item) => item.dataset.cameraCard === name);
    if (!card) return;
    const image = card.querySelector("img");
    if (image.dataset.sequence !== String(frame.sequence)) {
      image.dataset.sequence = String(frame.sequence);
      image.src = `/api/v1/cameras/${encodeURIComponent(name)}/frame.jpg?sequence=${encodeURIComponent(frame.sequence)}`;
    }
    card.querySelector("[data-camera-facts]").textContent = `${frame.width}×${frame.height}  tick ${frame.tick}`;
  });
}

function renderScene(entities) {
  text("entityCount", entities.length);
  const filter = $("sceneFilter").value.trim().toLowerCase();
  const visible = entities.filter((item) => JSON.stringify(item).toLowerCase().includes(filter));
  const root = $("sceneTree");
  if (!visible.length) { root.className = "scene-tree empty"; root.textContent = entities.length ? "No matching entities" : "No scene entities"; return; }
  root.className = "scene-tree";
  root.innerHTML = visible.map((entity) => `<div class="entity">
    <button class="entity-button" data-entity="${escapeAttr(entity.id)}"><span class="kind-dot kind-${escapeAttr(entity.kind)}"></span><span class="entity-label">${escapeHtml(entity.name || entity.id)}</span><span class="entity-kind">${escapeHtml(entity.kind)}</span></button>
    <div class="joint-list">${(entity.links || []).map((link) => `<button class="joint-button link-button" data-owner="${escapeAttr(entity.id)}" data-link="${escapeAttr(link.id)}"><span class="tree-prefix">L</span>${escapeHtml(link.name || shortName(link.id))}<span class="entity-kind">link</span></button>`).join("")}${(entity.joints || []).map((joint) => `<button class="joint-button ${joint.near_limit ? "limit-warning" : ""}" data-owner="${escapeAttr(entity.id)}" data-joint="${escapeAttr(joint.id)}"><span class="tree-prefix">J</span>${escapeHtml(joint.name || shortName(joint.id))}<span class="entity-kind">${number(joint.position, 3)} ${escapeHtml(joint.unit)}</span></button>`).join("")}</div>
  </div>`).join("");
  root.querySelectorAll("[data-entity]").forEach((button) => button.onclick = () => {
    const entity = entities.find((item) => item.id === button.dataset.entity);
    state.selection = { type: "entity", value: entity };
    renderInspector();
  });
  root.querySelectorAll("[data-joint]").forEach((button) => button.onclick = () => {
    const entity = entities.find((item) => item.id === button.dataset.owner);
    const joint = entity?.joints?.find((item) => item.id === button.dataset.joint);
    state.selection = { type: "joint", value: joint, entity };
    renderInspector();
  });
  root.querySelectorAll("[data-link]").forEach((button) => button.onclick = () => {
    const entity = entities.find((item) => item.id === button.dataset.owner);
    const link = entity?.links?.find((item) => item.id === button.dataset.link);
    state.selection = { type: "link", value: link, entity };
    renderInspector();
  });
  if (!state.selection && visible[0]) {
    const preferred = visible.find((item) => item.kind === "robot") || visible.find((item) => item.kind === "articulation") || visible.find((item) => item.kind === "object") || visible[0];
    state.selection = { type: "entity", value: preferred };
  }
}

function renderLayers(primitives, hidden) {
  const groups = new Map();
  primitives.forEach((item) => { const key = item.layer; groups.set(key, (groups.get(key) || 0) + 1); });
  Object.entries(hidden).forEach(([name, count]) => groups.set(name, count));
  const rows = [...groups.entries()].sort();
  $("layerChips").innerHTML = rows.map(([name, count]) => `<span class="chip">${escapeHtml(name)} · ${count}</span>`).join("");
  const root = $("layers");
  if (!rows.length) { root.className = "layers empty"; root.textContent = "No active overlays"; return; }
  root.className = "layers";
  root.innerHTML = rows.map(([name, count]) => `<div class="layer-row"><button class="layer-button" data-layer="${escapeAttr(name)}">${escapeHtml(name)}<span class="entity-kind">${count}</span></button><button class="clear-layer visibility ${hidden[name] === undefined ? "visible" : "hidden"}" title="${hidden[name] === undefined ? "Hide" : "Show"} this layer" data-visible="${escapeAttr(name)}">${hidden[name] === undefined ? "◉" : "○"}</button><button class="clear-layer" title="Clear this layer" data-clear="${escapeAttr(name)}">×</button></div>`).join("");
  root.querySelectorAll("[data-layer]").forEach((button) => button.onclick = () => { state.selection = { type: "layer", value: primitives.filter((item) => item.layer === button.dataset.layer) }; renderInspector(); });
  root.querySelectorAll("[data-clear]").forEach((button) => button.onclick = () => clearLayer(button.dataset.clear));
  root.querySelectorAll("[data-visible]").forEach((button) => button.onclick = () => setLayerVisible(button.dataset.visible, hidden[button.dataset.visible] !== undefined));
}

async function clearLayer(layer) {
  const response = await fetch(`/api/v1/layers/${encodeURIComponent(layer)}`, { method: "DELETE" });
  showToast(response.ok ? `Cleared ${layer}` : `Could not clear ${layer}`);
}

async function setLayerVisible(layer, visible) {
  const response = await fetch(`/api/v1/layers/${encodeURIComponent(layer)}/visibility?visible=${visible}`, { method: "PUT" });
  showToast(response.ok ? `${visible ? "Showing" : "Hiding"} ${layer}` : `Could not update ${layer}`);
}

function renderMetrics(samples) {
  const ids = [...new Set(samples.map((item) => item.series_id))];
  if (!state.metric || !ids.includes(state.metric)) state.metric = ids[0] || null;
  const select = $("metricSelect");
  select.innerHTML = ids.length ? ids.map((id) => `<option ${id === state.metric ? "selected" : ""}>${escapeHtml(id)}</option>`).join("") : "<option>No metric series</option>";
  select.disabled = !ids.length;
  select.onchange = () => { state.metric = select.value; renderMetrics(samples); };
  const series = samples.filter((item) => item.series_id === state.metric);
  $("metricEmpty").style.display = series.length ? "none" : "block";
  $("metricChart").style.display = series.length ? "block" : "none";
  if (series.length) drawChart(series);
}

function drawChart(series) {
  const canvas = $("metricChart");
  const ratio = devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  canvas.width = Math.max(1, rect.width * ratio); canvas.height = Math.max(1, rect.height * ratio);
  const ctx = canvas.getContext("2d"); ctx.scale(ratio, ratio);
  const width = rect.width, height = rect.height, pad = { l: 58, r: 18, t: 24, b: 38 };
  const keys = [...new Set(series.flatMap((item) => Object.keys(item.values || {})))].sort((left, right) => {
    const priority = { command: 0, state: 1 };
    return (priority[left] ?? 10) - (priority[right] ?? 10) || left.localeCompare(right);
  });
  const values = series.flatMap((item) => keys.map((key) => Number(item.values[key]))).filter(Number.isFinite);
  let low = Math.min(...values), high = Math.max(...values); if (low === high) { low -= 1; high += 1; }
  ctx.clearRect(0, 0, width, height); ctx.strokeStyle = "#29313b"; ctx.fillStyle = "#8993a1"; ctx.font = "11px Inter";
  for (let i = 0; i <= 5; i++) { const y = pad.t + (height - pad.t - pad.b) * i / 5; ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(width - pad.r, y); ctx.stroke(); const value = high - (high - low) * i / 5; ctx.fillText(value.toFixed(3), 6, y + 4); }
  const colors = ["#55a8ff", "#42d3c8", "#f5b84b", "#ad82ff", "#f16367"];
  keys.forEach((key, keyIndex) => { ctx.strokeStyle = colors[keyIndex % colors.length]; ctx.lineWidth = 1.7; ctx.beginPath(); let drawing = false; series.forEach((item, index) => { const value = Number(item.values[key]); if (!Number.isFinite(value)) { drawing = false; return; } const x = pad.l + (width - pad.l - pad.r) * index / Math.max(1, series.length - 1); const y = pad.t + (height - pad.t - pad.b) * (high - value) / (high - low); if (drawing) ctx.lineTo(x, y); else ctx.moveTo(x, y); drawing = true; }); ctx.stroke(); ctx.fillStyle = ctx.strokeStyle; ctx.fillRect(pad.l + keyIndex * 120, 6, 10, 3); ctx.fillText(key, pad.l + 15 + keyIndex * 120, 12); });
  const first = series[0], last = series[series.length - 1]; ctx.fillStyle = "#8993a1"; ctx.fillText(`${number(first.sim_time_s, 2)} s`, pad.l, height - 12); ctx.fillText(`${number(last.sim_time_s, 2)} s`, width - pad.r - 42, height - 12); const units = [...new Set(series.flatMap((item) => Object.values(item.units || {})))]; text("metricUnit", units.join(", ") || "1");
}

function renderEvents(events) {
  const root = $("eventList");
  if (!events.length) { root.className = "event-list empty-state"; root.textContent = "No events"; $("timeline").innerHTML = '<div class="timeline-empty">Mission events appear here as they run.</div>'; return; }
  root.className = "event-list";
  root.innerHTML = events.slice().reverse().map((item) => `<div class="event-row" data-event="${item.sequence}"><span class="event-time">${number(item.sim_time_s, 3)} s</span><span class="event-category">${escapeHtml(item.category)}</span><span>${escapeHtml(item.message)}</span></div>`).join("");
  root.querySelectorAll("[data-event]").forEach((row) => row.onclick = () => { state.selection = { type: "event", value: events.find((item) => String(item.sequence) === row.dataset.event) }; renderInspector(); });
  const start = events[0].sim_time_s, end = events[events.length - 1].sim_time_s, span = Math.max(.001, end - start);
  $("timeline").innerHTML = `<div class="timeline-track">${events.map((item) => `<button title="${escapeAttr(item.message)}" class="timeline-event ${escapeAttr(item.severity)}" data-event="${item.sequence}" style="left:${100 * (item.sim_time_s - start) / span}%"></button><span class="timeline-label" style="left:${100 * (item.sim_time_s - start) / span}%">${number(item.sim_time_s, 1)}s</span>`).join("")}</div>`;
  text("rangeLabel", `${number(start, 2)}–${number(end, 2)} s`);
}

function renderInspector() {
  const root = $("inspector"), selection = state.selection;
  if (!selection) { root.className = "inspector empty"; root.textContent = "Select an entity, joint, layer, or event."; text("selectionKind", "—"); return; }
  root.className = "inspector"; text("selectionKind", selection.type);
  root.innerHTML = propertyMarkup(selection.value);
}

function propertyMarkup(value) {
  if (Array.isArray(value)) return value.map((item, index) => `<div class="property-group"><h3>Primitive ${index + 1}</h3>${propertyRows(item)}</div>`).join("");
  return `<div class="property-group">${propertyRows(value)}</div>`;
}
function propertyRows(value) { return Object.entries(value || {}).map(([key, item]) => `<div class="property"><span>${escapeHtml(key)}</span><code>${escapeHtml(typeof item === "object" ? JSON.stringify(item) : String(item))}</code></div>`).join(""); }
function latestMetric(samples, id) { const values = samples.filter((item) => item.series_id === id); return values[values.length - 1] || null; }
function byteSize(value) { const size = Number(value); if (!Number.isFinite(size)) return "—"; if (size >= 1073741824) return `${number(size / 1073741824, 2)} GiB`; if (size >= 1048576) return `${number(size / 1048576, 1)} MiB`; return `${number(size / 1024, 1)} KiB`; }
function shortName(value) { return value.split(/[/.]/).pop(); }
function escapeHtml(value) { return String(value).replace(/[&<>"']/g, (char) => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[char])); }
function escapeAttr(value) { return escapeHtml(value); }
function showToast(message) { const toast = $("toast"); toast.textContent = message; toast.classList.add("show"); setTimeout(() => toast.classList.remove("show"), 1800); }

document.querySelectorAll(".tab").forEach((tab) => tab.onclick = () => { document.querySelectorAll(".tab,.view").forEach((item) => item.classList.remove("active")); tab.classList.add("active"); $(tab.dataset.view).classList.add("active"); if (state.snapshot) render(); });
const initialView = initial.get("view");
if (["overview", "cameras", "metrics", "events"].includes(initialView)) {
  document.querySelector(`[data-view="${initialView}"]`).click();
}
$("sceneFilter").addEventListener("input", () => state.snapshot && renderScene(state.snapshot.scene?.entities || []));
$("pauseRun").onclick = () => operator("pause");
$("resumeRun").onclick = () => operator("resume");
$("stepRun").onclick = () => operator("step");
$("resetRun").onclick = () => { $("confirmModal").hidden = false; };
$("cancelReset").onclick = () => { $("confirmModal").hidden = true; };
$("confirmReset").onclick = () => { $("confirmModal").hidden = true; operator("reset"); };
connect();
