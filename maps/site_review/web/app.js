"use strict";
const $ = (id) => document.getElementById(id);
const clone = (value) => structuredClone(value);
const map = $("map"),
  ctx = map.getContext("2d");
const palette = {
  geometry: "#f3a632",
  ai: "#00bdd0",
  manual: "#b031af",
  vehicle: "#008796",
  trajectory: "#1c7568",
};
const groups = [
  [
    "现场底图",
    [
      ["occupancy", "原始占据栅格", 1],
      ["ortho", "彩色地面正射", 0.84],
      ["quality", "观测质量", 0.65],
      ["observed", "有效观测掩膜", 0.48],
      ["laser", "雷达点云", 0.8],
      ["rgbd", "RGB-D 点云", 0.75],
      ["trajectory", "建图轨迹", 0.85],
    ],
  ],
  [
    "栅格分类",
    [
      ["free", "已知自由", 0.52],
      ["occupied", "已知障碍", 0.9],
      ["unknown", "未知区域", 0.63],
    ],
  ],
  [
    "工位边界",
    [
      ["geometry", "几何候选", 1],
      ["ai", "AI 判断", 1],
      ["manual", "人工编辑", 1],
    ],
  ],
];
const layers = {},
  images = {};
let bundle,
  bays = [],
  selected = null,
  saved,
  history = [],
  dirty = false;
let tool = "edit",
  drag = null,
  zoom = 1,
  offset = [0, 0],
  fitted = false,
  areaPoint = null;
let inspectorSeq = 0,
  inspectorTimer,
  inspectWanted = false,
  photoFrames = [];
let loadingSave = false;
const fmt = (v, n = 3) => Number(v).toFixed(n);
const deg = (v) => (v * 180) / Math.PI;
const length = (a) => Math.hypot(...a);
const add = (a, b) => [a[0] + b[0], a[1] + b[1]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const mul = (a, n) => [a[0] * n, a[1] * n];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1];
const rotate = (a, r) => [
  a[0] * Math.cos(r) - a[1] * Math.sin(r),
  a[0] * Math.sin(r) + a[1] * Math.cos(r),
];
const norm = (a) => mul(a, 1 / (length(a) || 1));
const selectedBay = () => bays.find((b) => b.id === selected);
const aiUsable = (b) => b.usable && b.corners_m?.length === 4;
const msg = (text, error = false) => {
  $("notice").textContent = text;
  $("notice").classList.toggle("error", error);
};
async function api(url, data) {
  const options =
    data === undefined
      ? {}
      : {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(data),
        };
  const r = await fetch(url, options),
    result = await r.json();
  if (!r.ok) throw Error(result.error || r.statusText);
  return result;
}
function el(tag, text, cls) {
  const node = document.createElement(tag);
  if (text !== undefined) node.textContent = text;
  if (cls) node.className = cls;
  return node;
}
function mapToPixel(p) {
  const local = rotate(sub(p, bundle.origin), -bundle.origin[2]);
  return [
    local[0] / bundle.resolution,
    bundle.height - local[1] / bundle.resolution,
  ];
}
function pixelToMap(p) {
  return add(
    bundle.origin,
    rotate(
      [p[0] * bundle.resolution, (bundle.height - p[1]) * bundle.resolution],
      bundle.origin[2],
    ),
  );
}
function screen(p) {
  return add(offset, mul(mapToPixel(p), zoom));
}
function mapXY(p) {
  return pixelToMap(mul(sub(p, offset), 1 / zoom));
}
function pointer(e) {
  const r = map.getBoundingClientRect();
  return [e.clientX - r.left, e.clientY - r.top];
}
function fit() {
  const { width, height } = map.getBoundingClientRect();
  zoom = Math.max(
    0.1,
    Math.min((width - 62) / bundle.width, (height - 44) / bundle.height),
  );
  offset = [
    (width - bundle.width * zoom) / 2,
    (height - bundle.height * zoom) / 2,
  ];
  fitted = true;
  draw();
}
function resize() {
  const r = map.getBoundingClientRect(),
    ratio = window.devicePixelRatio || 1;
  map.width = Math.round(r.width * ratio);
  map.height = Math.round(r.height * ratio);
  if (bundle) {
    if (fitted || offset[0] === 0) fit();
    else draw();
  }
}
function zoomAt(p, factor) {
  const next = Math.min(65, Math.max(0.35, zoom * factor));
  offset = sub(p, mul(sub(p, offset), next / zoom));
  zoom = next;
  fitted = false;
  draw();
}
function path(points, closed = true) {
  ctx.beginPath();
  points.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p)));
  if (closed) ctx.closePath();
}
function label(text, p, bg = "#203339", color = "#fff") {
  ctx.font = "12px sans-serif";
  const w = ctx.measureText(text).width;
  ctx.fillStyle = bg;
  ctx.fillRect(p[0], p[1] - 16, w + 10, 20);
  ctx.fillStyle = color;
  ctx.fillText(text, p[0] + 5, p[1] - 1);
}
function polygon(
  corners,
  color,
  name,
  key,
  highlight = false,
  invalid = false,
) {
  if (
    corners?.length !== 4 ||
    corners.some((p) => p.length !== 2 || !p.every(Number.isFinite))
  )
    return;
  const pts = corners.map(screen);
  ctx.save();
  ctx.globalAlpha = layers[key].alpha;
  path(pts);
  ctx.strokeStyle = color;
  ctx.lineWidth = key === "geometry" ? 6 : key === "ai" ? 4 : 2.4;
  ctx.setLineDash(
    key === "geometry"
      ? [13, 6]
      : key === "ai"
        ? [4, 5]
        : invalid
          ? [2, 7]
          : [],
  );
  ctx.stroke();
  if (highlight) {
    ctx.setLineDash([]);
    ctx.fillStyle = "rgba(154,37,159,.08)";
    ctx.fill();
    label(name, add(pts[0], [8, -7]), "#672870");
  }
  ctx.restore();
}
function rotationGrip(corners) {
  const center = corners
    .map(screen)
    .reduce((s, p) => add(s, mul(p, 0.25)), [0, 0]);
  const mid = mul(add(screen(corners[0]), screen(corners[1])), 0.5);
  return [mid, add(mid, mul(norm(sub(mid, center)), 26))];
}
function draw() {
  if (!bundle) return;
  const r = map.getBoundingClientRect(),
    ratio = window.devicePixelRatio || 1;
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, r.width, r.height);
  const gridStep = 24;
  ctx.fillStyle = "#35494f";
  for (let u = 0; u < r.width; u += gridStep)
    for (let v = 0; v < r.height; v += gridStep) ctx.fillRect(u, v, 1, 1);
  for (const key of [
    "occupancy",
    "free",
    "unknown",
    "occupied",
    "ortho",
    "observed",
    "quality",
    "rgbd",
    "laser",
  ]) {
    if (vehicleView ? key !== "occupancy" : !layers[key]?.on) continue;
    if (!images[key]?.naturalWidth) continue;
    ctx.globalAlpha = vehicleView ? 1 : layers[key].alpha;
    ctx.imageSmoothingEnabled = ["ortho", "quality", "rgbd"].includes(key);
    ctx.drawImage(
      images[key],
      ...offset,
      bundle.width * zoom,
      bundle.height * zoom,
    );
  }
  ctx.globalAlpha = 1;
  if (vehicleView) drawVehicleLayers();
  else drawBayLayers();
  drawMapAxes(r);
}
function drawBayLayers() {
  if (layers.trajectory.on) {
    ctx.save();
    ctx.globalAlpha = layers.trajectory.alpha;
    ctx.lineWidth = 1.7;
    ctx.strokeStyle = palette.trajectory;
    path(bundle.trajectory.map(screen), false);
    ctx.stroke();
    ctx.restore();
  }
  if (layers.geometry.on)
    bundle.geometry.forEach((b) =>
      polygon(b.corners_m, palette.geometry, b.id, "geometry"),
    );
  if (layers.ai.on)
    for (const b of bundle.ai.bays || []) {
      if (aiUsable(b)) polygon(b.corners_m, palette.ai, b.id, "ai");
      else if (b.proposed_corners_m?.length === 4)
        polygon(b.proposed_corners_m, "#b44930", b.id, "ai", false, true);
      ctx.save();
      ctx.globalAlpha = layers.ai.alpha;
      ctx.fillStyle = palette.ai;
      for (const evidence of b.localized_evidence || []) {
        const points = (evidence.points_m || []).map(screen);
        if (!points.length) continue;
        ctx.strokeStyle = palette.ai;
        ctx.lineWidth = 2.5;
        ctx.setLineDash([5, 3]);
        path(points, false);
        ctx.stroke();
        for (const s of points) ctx.fillRect(s[0] - 3, s[1] - 3, 6, 6);
        if (evidence.feature)
          label(evidence.feature, add(points[0], [4, -4]), "#007680");
      }
      ctx.restore();
    }
  if (layers.manual.on)
    for (const b of bays) {
      polygon(b.corners_m, palette.manual, b.id, "manual", b.id === selected);
      if (b.id === selected && tool === "edit") {
        const [mid, grip] = rotationGrip(b.corners_m);
        ctx.strokeStyle = "#7b2a82";
        ctx.lineWidth = 2;
        path([mid, grip], false);
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(...grip, 6, 0, Math.PI * 2);
        ctx.fillStyle = "#fff";
        ctx.fill();
        ctx.stroke();
        for (const [i, p] of b.corners_m.entries()) {
          const s = screen(p);
          ctx.fillStyle = "white";
          ctx.fillRect(s[0] - 4.5, s[1] - 4.5, 9, 9);
          ctx.strokeRect(s[0] - 4.5, s[1] - 4.5, 9, 9);
          ctx.fillStyle = "#64216c";
          ctx.font = "bold 12px sans-serif";
          ctx.fillText(String(i + 1), s[0] + 6, s[1] + 13);
        }
      }
    }
  drawBayWorkpoints();
  if (drag?.kind === "box" && drag.moved)
    vStroke(boxCorners(drag), palette.manual, 2, true, [5, 3], "#b031af22");
}
function drawMapAxes(r) {
  const origin = screen([0, 0]);
  ctx.lineWidth = 2;
  for (const [vector, color, name] of [
    [[1, 0], "#aa4934", "X"],
    [[0, 1], "#325887", "Y"],
  ]) {
    const end = add(origin, mul(norm(sub(screen(vector), origin)), 30));
    ctx.strokeStyle = color;
    path([origin, end], false);
    ctx.stroke();
    ctx.fillStyle = color;
    ctx.font = "bold 13px sans-serif";
    ctx.fillText(name, ...add(end, [3, -3]));
  }
  ctx.fillStyle = "#233d42";
  ctx.beginPath();
  ctx.arc(...origin, 3, 0, Math.PI * 2);
  ctx.fill();
  ctx.font = "12px sans-serif";
  ctx.fillText("0,0", ...add(origin, [3, 14]));
  const edge = add(offset, [0, bundle.height * zoom]);
  if (edge[0] >= 0 && edge[1] <= r.height - 2)
    label("栅格原点", add(edge, [2, -3]), "#304349c5");
  if (areaPoint && !vehicleView) {
    const s = screen(areaPoint);
    ctx.strokeStyle = "#ffcf65";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(...s, 9, 0, 2 * Math.PI);
    ctx.stroke();
  }
  const metres =
    [0.1, 0.25, 0.5, 1, 2, 5, 10]
      .filter((m) => (m / bundle.resolution) * zoom <= 110)
      .pop() || 0.1;
  const bar = (metres / bundle.resolution) * zoom;
  ctx.fillStyle = "#1c3138e8";
  ctx.fillRect(10, r.height - 39, Math.max(54, bar + 18), 29);
  ctx.fillStyle = "white";
  ctx.fillRect(18, r.height - 17, bar, 2);
  ctx.font = "12px sans-serif";
  ctx.fillText(metres + " m", 18, r.height - 20);
}
function initLayers() {
  document.querySelectorAll("[data-outline]").forEach((swatch) => {
    swatch.style.background = palette[swatch.dataset.outline];
  });
  for (const [group, entries] of groups) {
    $("layer-controls").append(el("div", group, "group-label"));
    for (const [key, title, alpha] of entries) {
      const on = [
        "occupancy",
        "ortho",
        "trajectory",
        "geometry",
        "ai",
        "manual",
      ].includes(key);
      const available =
        key in bundle.layers ||
        ["trajectory", "geometry", "manual"].includes(key) ||
        (key === "ai" && bundle.ai.bays?.length);
      layers[key] = { on: on && !!available, alpha };
      const row = el("div", undefined, "layer"),
        labelNode = el("label"),
        toggle = el("input"),
        slider = el("input");
      toggle.type = "checkbox";
      toggle.id = "layer-" + key;
      toggle.checked = layers[key].on;
      toggle.disabled = !available;
      toggle.onchange = () => {
        layers[key].on = toggle.checked;
        draw();
      };
      labelNode.append(toggle);
      if (palette[key]) {
        const swatch = el("span", undefined, "swatch");
        swatch.style.background = palette[key];
        labelNode.append(swatch);
      }
      labelNode.append(document.createTextNode(title));
      slider.type = "range";
      slider.min = "0";
      slider.max = "100";
      slider.value = String(alpha * 100);
      slider.disabled = !available;
      slider.setAttribute("aria-label", title + "透明度");
      slider.oninput = () => {
        layers[key].alpha = Number(slider.value) / 100;
        draw();
      };
      row.append(labelNode, slider);
      $("layer-controls").append(row);
      if (bundle.layers[key]) {
        const img = new Image();
        images[key] = img;
        img.onload = draw;
        img.onerror = () => msg(title + "载入失败", true);
        img.src = "/assets/" + bundle.layers[key];
      }
    }
  }
}
function slim(b) {
  return {
    id: b.id,
    corners_m: clone(b.corners_m),
    source: b.source || "human",
  };
}
function snapshot() {
  return { bays: clone(bays), selected };
}
function changed(previous) {
  history.push(previous);
  if (history.length > 100) history.shift();
  $("undo").disabled = false;
  dirty = true;
  renderState();
  selectBay(selected);
}
function renderState() {
  $("save-state").textContent = dirty
    ? "编辑尚未保存"
    : saved.confirmation_status === "confirmed"
      ? "人工已确认"
      : saved.revision
        ? "草稿已保存"
        : "等待人工确认";
  $("bay-status").textContent = dirty
    ? "编辑中"
    : saved.confirmation_status === "confirmed"
      ? "已确认"
      : "待确认";
  $("bay-observation").disabled = loadingSave;
  $("bay-workpoint-mode").disabled = loadingSave;
  $("bay-list").querySelectorAll("button").forEach((b) => (b.disabled = loadingSave));
  updateBayWorkpointButton();
}
function bayToolTip() {
  if (tool === "box") {
    const axis = bundle.geometry.length ? "橙色工位纵横轴" : "地图栅格轴";
    return `沿${axis}框选 · Shift + 拖动平移`;
  }
  if (tool === "edit" && bayWorkpoints?.workpoints.some((p) => p.target_pose))
    return "拖动作业点或角点 · 滚轮缩放";
  return "滚轮缩放 · 拖动空白处平移 · 圆柄旋转";
}
function bayToolCursor() {
  return tool === "pan" ? "grab" : tool === "edit" ? "default" : "crosshair";
}
function chooseTool(value) {
  tool = value;
  areaPoint = null;
  document
    .querySelectorAll("[data-tool]")
    .forEach((b) => {
      const active = b.dataset.tool === tool;
      b.classList.toggle("active", active);
      b.setAttribute("aria-pressed", String(active));
    });
  map.style.cursor = bayToolCursor();
  $("map-tip").textContent = bayToolTip();
  draw();
}
function selectBay(id) {
  selected = bays.find((b) => b.id === id)?.id || bays[0]?.id || null;
  areaPoint = null;
  $("bay-list").replaceChildren();
  for (const b of bays) {
    const button = el(
      "button",
      b.id,
      "bay-item" + (b.id === selected ? " selected" : ""),
    );
    button.onclick = () => selectBay(b.id);
    $("bay-list").append(button);
  }
  $("detail-content").hidden = !selected;
  $("remove").disabled = !selected;
  if (selected) {
    $("bay-name").textContent = selected;
    reasons();
    scheduleInspect(true);
  } else {
    inspectorSeq++;
    clearTimeout(inspectorTimer);
    showFrames([], "暂无工位");
  }
  renderState();
  loadSavedBayWorkpoints();
}
function reasons() {
  const g = bundle.geometry.find((b) => b.id === selected),
    a = bundle.ai.bays?.find((b) => b.id === selected);
  const root = $("reason");
  root.replaceChildren();
  function section(title, lines) {
    if (!lines.length) return;
    root.append(el("b", title));
    for (const str of lines) root.append(el("p", str));
  }
  const names = {
    corrected: "已校正",
    unchanged: "保留几何边界",
    insufficient_evidence: "证据不足",
    unidentifiable: "无法识别",
  };
  section(
    "几何推测",
    g ? [...g.evidence, ...g.uncertainties] : ["人工新增工位"],
  );
  section(
    "AI · " + (a ? names[a.status] || a.status : bundle.ai.status),
    a
      ? [...a.evidence, ...a.uncertainties, ...(a.validation_errors || [])]
      : [bundle.ai.reason || "此工位暂无模型判断。"],
  );
  if (a && a.confidence != null)
    root.append(
      el("p", "模型自评 " + fmt(a.confidence, 2) + " · 未经统计标定"),
    );
  if (a && !a.usable && a.proposed_corners_m?.length)
    root.append(el("p", "未通过校验的模型提议以红色显示。"));
}
function table(metrics, bay) {
  const values = {
    length: metrics.length_m,
    width: metrics.width_m,
    angle: deg(metrics.yaw_rad),
  };
  Object.entries(values).forEach(([id, v]) => {
    if (document.activeElement !== $(id))
      $(id).value = fmt(v, id === "angle" ? 1 : 2);
  });
  $("center").textContent =
    metrics.center_m.map((v) => fmt(v)).join(", ") + " m";
  $("area").textContent = fmt(metrics.area_m2, 2) + " m²";
  $("corners").replaceChildren(
    ...bay.corners_m.map((p, i) => {
      const tr = el("tr");
      tr.append(
        el("td", "P" + (i + 1)),
        el("td", fmt(p[0])),
        el("td", fmt(p[1])),
      );
      return tr;
    }),
  );
  $("coverage").replaceChildren();
  $("coverage-bar").replaceChildren();
  for (const [k, name, color] of [
    ["free_ratio", "自由", "#5a9e86"],
    ["occupied_ratio", "已知障碍", "#b65744"],
    ["unknown_ratio", "未知", "#96a0a4"],
  ]) {
    const span = el("span");
    span.style.cssText =
      "background:" + color + ";width:" + 100 * metrics.coverage[k] + "%";
    $("coverage-bar").append(span);
    $("coverage").append(
      el("dt", name),
      el("dd", fmt(100 * metrics.coverage[k], 2) + "%"),
    );
  }
  $("changes").replaceChildren();
  for (const [key, d] of Object.entries(metrics.changes)) {
    $("changes").append(
      el(
        "p",
        (key === "ai" ? "相对 AI" : "相对几何") +
          " · 中心 " +
          fmt(d.center_m, 2) +
          " m · 角度 " +
          fmt(d.angle_deg, 1) +
          "° · IoU " +
          fmt(d.iou, 3),
      ),
    );
  }
  if (!Object.keys(metrics.changes).length)
    $("changes").textContent = "人工新增，无来源边界。";
}
function showFrames(frames, scope) {
  photoFrames = frames;
  $("frame-scope").textContent = scope;
  $("frames").replaceChildren();
  if (!frames.length) {
    $("frames").append(el("span", "该区域没有可定位的地面关键帧。", "hint"));
    return;
  }
  for (const f of frames) {
    const btn = el("button", undefined, "frame"),
      img = el("img");
    img.src = "/assets/" + f.rgb;
    img.alt = "节点 " + f.id + " 原始彩色图";
    img.loading = "lazy";
    btn.append(img, el("span", (f.model_used ? "AI · " : "") + "节点 " + f.id));
    btn.onclick = () => {
      const d = $("photo");
      d.querySelector("h2").textContent = "原始 RGB 关键帧";
      d.querySelector("img").src = img.src;
      d.querySelector("p").textContent =
        "节点 " +
        f.id +
        " · " +
        new Date(f.stamp * 1000).toISOString() +
        " · 底盘 map (" +
        f.xy_m.map((x) => fmt(x, 2)).join(", ") +
        ") m";
      d.showModal();
    };
    $("frames").append(btn);
  }
}
function scheduleInspect(withEvidence) {
  // At most one update per display interval while dragging; stale answers
  // cannot replace the active bay or a later corner position.
  inspectWanted = inspectWanted || withEvidence;
  inspectorSeq++;
  if (inspectorTimer) return;
  inspectorTimer = setTimeout(
    async () => {
      inspectorTimer = null;
      const b = selectedBay();
      if (!b) return;
      const seq = inspectorSeq,
        e = inspectWanted;
      inspectWanted = false;
      try {
        const m = await api("/api/inspect", { ...slim(b), evidence: e });
        if (seq !== inspectorSeq || b.id !== selected || areaPoint) return;
        table(m, b);
        if (e) {
          showFrames(m.frames || [], b.id + " · 地面观测交集");
          const c = bundle.quality?.consistency;
          $("quality-text").textContent = m.observation
            ? "正射观测覆盖工位 " +
              fmt(m.observation.coverage_ratio * 100, 1) +
              "%，可见像素观测中位 " +
              fmt(m.observation.median_count_observed, 0) +
              " 次。" +
              (c?.p95_m != null
                ? "跨帧纹理残差 P95 " + fmt(c.p95_m, 2) + " m。"
                : "")
            : "暂无正射质量记录";
        }
      } catch (err) {
        if (seq === inspectorSeq) msg(err.message, true);
      }
    },
    withEvidence ? 0 : 55,
  );
}
function setCorners(b, p, complete = false) {
  b.corners_m = p;
  clearBayWorkpoints();
  scheduleInspect(complete);
}
function boxHeading(at) {
  const target = bundle.geometry.find((b) => b.id === selected);
  if (target) return target.yaw_rad;
  let nearest = null, distance = Infinity;
  for (const b of bundle.geometry) {
    const next = length(sub(b.center_m, at));
    if (next < distance) {
      nearest = b;
      distance = next;
    }
  }
  return nearest?.yaw_rad ?? bundle.origin[2];
}
function boxCorners(box, at = box.end) {
  const [u, v] = rotate(sub(mapXY(at), box.xy), -box.yaw);
  const left = Math.min(0, u), right = Math.max(0, u);
  const bottom = Math.min(0, v), top = Math.max(0, v);
  return [[left, bottom], [right, bottom], [right, top], [left, top]]
    .map((p) => add(box.xy, rotate(p, box.yaw)));
}
function inside(s, points) {
  let hit = false;
  for (let i = 0, j = points.length - 1; i < points.length; j = i++) {
    const a = points[i],
      b = points[j];
    if (
      a[1] > s[1] !== b[1] > s[1] &&
      s[0] < ((b[0] - a[0]) * (s[1] - a[1])) / (b[1] - a[1]) + a[0]
    )
      hit = !hit;
  }
  return hit;
}
map.onpointerdown = async (e) => {
  if (!bundle || loadingSave) return;
  const s = pointer(e),
    xy = mapXY(s);
  if (vehicleView && e.button === 0) selectAtScreen(s);
  if (!vehicleView && tool === "lookup" && e.button === 0) {
    areaPoint = xy;
    inspectorSeq++;
    draw();
    const clicked = areaPoint;
    try {
      const r = await api("/api/inspect", { point_m: xy });
      if (areaPoint === clicked)
        showFrames(
          r.frames,
          "地图点 (" + xy.map((v) => fmt(v, 2)).join(", ") + ") m",
        );
    } catch (err) {
      msg(err.message, true);
    }
    return;
  }
  let b = selectedBay(),
    index = -1,
    point = null,
    kind = "pan";
  if (!vehicleView && tool === "box" && e.button === 0 && !e.shiftKey) {
    kind = "box";
  } else if (!vehicleView && tool === "edit" && e.button === 0 && !e.shiftKey) {
    point = bayWorkpointAt(s);
    if (point) {
      if (bayWorkpointBusy) return;
      kind = "workpoint";
    } else if (layers.manual.on) {
      if (b) index = b.corners_m.map(screen).findIndex((v) => length(sub(v, s)) < 12);
      if (index >= 0) kind = "corner";
      else if (b && length(sub(rotationGrip(b.corners_m)[1], s)) < 12)
        kind = "rotation";
      else {
        const hit = [...bays].reverse().find((v) => inside(s, v.corners_m.map(screen)));
        if (hit) {
          kind = "move";
          if (hit.id !== selected) selectBay(hit.id);
          b = hit;
        }
      }
    }
  }
  e.preventDefault();
  map.setPointerCapture(e.pointerId);
  drag = {
    kind,
    index,
    point,
    start: s,
    end: s,
    xy,
    yaw: kind === "box" ? boxHeading(xy) : null,
    id: e.pointerId,
    original: b && clone(b.corners_m),
    before: snapshot(),
    offset: [...offset],
    moved: false,
  };
  map.style.cursor = kind === "pan" ? "grabbing" : kind === "box" ? "crosshair" : "move";
};
map.onpointermove = (e) => {
  if (!bundle) return;
  const s = pointer(e),
    xy = mapXY(s);
  $("mouse").textContent = "X " + fmt(xy[0]) + " m　Y " + fmt(xy[1]) + " m";
  if (!drag) {
    if (!vehicleView && tool === "edit")
      map.style.cursor = !e.shiftKey && bayWorkpointAt(s) ? "grab" : bayToolCursor();
    return;
  }
  if (drag.id !== e.pointerId) return;
  const d = drag;
  d.moved ||= length(sub(s, d.start)) > 1;
  if (d.kind === "box" || d.kind === "workpoint") {
    d.end = s;
    draw();
    return;
  }
  if (d.kind === "pan") {
    offset = add(d.offset, sub(s, d.start));
    fitted = false;
    draw();
    return;
  }
  const p = clone(d.original),
    b = selectedBay();
  if (d.kind === "move")
    setCorners(
      b,
      p.map((v) => add(v, sub(xy, d.xy))),
    );
  if (d.kind === "rotation") {
    const c = mul(p.reduce(add, [0, 0]), 0.25),
      u = sub(d.xy, c),
      v = sub(xy, c);
    setCorners(
      b,
      p.map((point) =>
        add(
          c,
          rotate(
            sub(point, c),
            Math.atan2(v[1], v[0]) - Math.atan2(u[1], u[0]),
          ),
        ),
      ),
    );
  }
  if (d.kind === "corner") {
    const i = d.index;
    if ($("mode").value === "free") {
      p[i] = xy;
      setCorners(b, p);
      return;
    }
    const opp = (i + 2) % 4,
      j = (i + 1) % 4,
      k = (i + 3) % 4,
      o = p[opp];
    const u = norm(sub(p[j], o)),
      v = [-u[1], u[0]],
      sign = Math.sign(dot(sub(p[k], o), v)) || 1;
    const diag = sub(xy, o),
      edge1 = mul(u, Math.max(0.05, dot(diag, u))),
      edge2 = mul(v, sign * Math.max(0.05, sign * dot(diag, v)));
    p[j] = add(o, edge1);
    p[k] = add(o, edge2);
    p[i] = add(p[j], edge2);
    setCorners(b, p);
  }
};
function endDrag(e, cancel = false) {
  if (!drag || drag.id !== e.pointerId) return;
  const d = drag;
  drag = null;
  if (map.hasPointerCapture(e.pointerId))
    map.releasePointerCapture(e.pointerId);
  if (d.kind === "workpoint") {
    if (!cancel && d.moved) moveBayWorkpoint(d.point, workpointDrop(d, pointer(e)));
    draw();
  } else if (d.kind === "box") {
    if (!cancel && d.moved) {
      const corners = boxCorners(d, pointer(e));
      if (Math.min(length(sub(corners[1], corners[0])), length(sub(corners[3], corners[0]))) < 0.05) {
        msg("框选的边长至少为 0.05 m，请重新框选", true);
      } else {
        let bay = selectedBay();
        if (!bay) {
          bay = { id: nextBayId() };
          bays.push(bay);
          selected = bay.id;
        }
        bay.source = "human";
        bay.corners_m = corners;
        $("mode").value = "rect";
        layers.manual.on = $("layer-manual").checked = true;
        changed(d.before);
        chooseTool("edit");
        msg("工位边界已框选");
        if (!isBayLayout()) calculateBayWorkpoints();
      }
    }
    draw();
  } else if (cancel && d.kind !== "pan") {
    bays = d.before.bays;
    selectBay(d.before.selected);
  } else if (d.moved && d.kind !== "pan") changed(d.before);
  map.style.cursor = vehicleView ? "grab" : bayToolCursor();
}
map.onpointerup = (e) => endDrag(e);
map.onpointercancel = (e) => endDrag(e, true);
map.onwheel = (e) => {
  e.preventDefault();
  zoomAt(pointer(e), Math.exp(-e.deltaY * 0.0017));
};
$("zoom-in").onclick = () =>
  zoomAt([map.clientWidth / 2, map.clientHeight / 2], 1.3);
$("zoom-out").onclick = () =>
  zoomAt([map.clientWidth / 2, map.clientHeight / 2], 1 / 1.3);
$("fit").onclick = fit;
document
  .querySelectorAll("[data-tool]")
  .forEach((b) => (b.onclick = () => chooseTool(b.dataset.tool)));
$("close-photo").onclick = () => $("photo").close();
$("undo").onclick = () => {
  if (!history.length) return;
  const prev = history.pop();
  bays = prev.bays;
  selected = prev.selected;
  dirty = JSON.stringify(bays) !== JSON.stringify(saved.bays.map(slim));
  $("undo").disabled = !history.length;
  selectBay(selected);
  msg("已撤销上次编辑");
};
window.addEventListener("keydown", (e) => {
  if (vehicleView) return;
  if (
    (e.ctrlKey || e.metaKey) &&
    e.key.toLowerCase() === "z" &&
    !e.target.matches("input")
  ) {
    e.preventDefault();
    $("undo").click();
  }
});
for (const key of ["length", "width", "angle"]) {
  $(key).onchange = async () => {
    const b = selectedBay();
    if (!b) return;
    const given = Number($(key).value),
      prev = snapshot();
    if (!Number.isFinite(given) || (key !== "angle" && given < 0.05)) {
      msg("请输入有效尺寸或角度", true);
      scheduleInspect(true);
      return;
    }
    try {
      const g = await api("/api/inspect", { ...slim(b), evidence: false });
      const c = g.center_m;
      setCorners(
        b,
        b.corners_m.map((p) => {
          const delta = sub(p, c);
          if (key === "angle")
            return add(c, rotate(delta, (given * Math.PI) / 180 - g.yaw_rad));
          const local = rotate(delta, -g.yaw_rad),
            axis = key === "length" ? 0 : 1;
          local[axis] *= given / g[key + "_m"];
          return add(c, rotate(local, g.yaw_rad));
        }),
      );
      $(key).blur();
      changed(prev);
    } catch (err) {
      msg(err.message, true);
    }
  };
}
function nextBayId() {
  let n = 1;
  while (bays.some((b) => b.id === "bay_" + String(n).padStart(2, "0"))) n++;
  return "bay_" + String(n).padStart(2, "0");
}
$("add").onclick = () => {
  const prev = snapshot();
  const id = nextBayId(),
    c = mapXY([map.clientWidth / 2, map.clientHeight / 2]);
  bays.push({
    id,
    source: "human",
    corners_m: [
      [-2, -1],
      [2, -1],
      [2, 1],
      [-2, 1],
    ].map((p) => add(p, c)),
  });
  selected = id;
  changed(prev);
  msg("已新增待确认工位");
};
$("remove").onclick = () => {
  const prev = snapshot();
  bays = bays.filter((b) => b.id !== selected);
  selected = bays[0]?.id;
  changed(prev);
  msg("已删除，可撤销");
};
$("restore-geo").onclick = () => {
  const prev = snapshot();
  bays = bundle.geometry.map((b) => ({ ...slim(b), source: "geometry" }));
  changed(prev);
  msg("已恢复几何候选");
};
$("restore-ai").onclick = () => {
  const prev = snapshot();
  for (const proposal of bundle.ai.bays.filter(aiUsable)) {
    const b = {
        id: proposal.id,
        corners_m: clone(proposal.corners_m),
        source: "ai",
      },
      i = bays.findIndex((x) => x.id === b.id);
    if (i < 0) bays.push(b);
    else bays[i] = b;
  }
  changed(prev);
  msg("已恢复通过校验的 AI 边界");
};
async function save(status) {
  if (loadingSave || bayWorkpointBusy) return;
  const workpoints = status === "confirmed" && bayWorkpoints
    ? bayWorkpointBinding(bayWorkpoints)
    : null;
  loadingSave = true;
  renderState();
  let confirmed = false;
  try {
    const data = await api("/api/save", {
      bays: bays.map(slim),
      revision: saved.revision,
      map_checksums: saved.map_checksums,
      confirmation_status: status,
      ...(workpoints && { workpoint_snapshot: workpoints }),
    });
    saved = data;
    bays = saved.bays.map(slim);
    dirty = false;
    history = [];
    $("undo").disabled = true;
    selectBay(selected);
    confirmed = status === "confirmed";
    msg(status === "confirmed" ? "已写入人工确认记录" : "草稿已写入本机");
  } catch (e) {
    msg(e.message, true);
  } finally {
    loadingSave = false;
    renderState();
  }
  if (confirmed) {
    if (workpoints) {
      publishConfirmedVehicleCase(workpoints.case);
      await loadSavedBayWorkpoints();
    } else await calculateBayWorkpoints();
  }
}
$("draft").onclick = () => save("pending");
$("confirm").onclick = () => {
  $("confirm-description").textContent =
    "即将保存 " + bays.length + " 个工位，以当前画布中的人工编辑边界为准。";
  const observation = $("bay-observation").selectedOptions[0];
  $("confirm-observation").hidden = !observation || !selected;
  if (observation && selected)
    $("confirm-observation").textContent = bayWorkpoints
      ? `将保存 ${selected} 在 ${observation.textContent} 下当前的作业点。`
      : `将使用 ${observation.textContent} 计算 ${selected} 的六个作业点。`;
  $("confirm-dialog").showModal();
};
$("cancel-confirm").onclick = () => $("confirm-dialog").close();
$("apply-confirm").onclick = () => {
  $("confirm-dialog").close();
  save("confirmed");
};
async function init() {
  bundle = await api("/api/site");
  saved = bundle.saved;
  bays = saved.bays.map(slim);
  $("map-id").textContent = bundle.map_id;
  $("resolution").textContent = fmt(bundle.resolution, 3) + " m";
  const ai = bundle.ai.bays || [],
    s = bundle.ai.status;
  $("model-state").textContent =
    s === "PASS"
      ? ai.some((b) => b.status === "corrected" && aiUsable(b))
        ? "AI 已校正"
        : ai.every((b) => b.status === "unchanged" && aiUsable(b)) && ai.length
          ? "AI 保留边界"
          : "AI 已判读 · 待核对"
      : "模型 " + s;
  if (
    s === "PASS" &&
    ai.length &&
    ai.every((b) => b.status === "insufficient_evidence")
  )
    $("model-state").textContent = "AI 判读 · 证据不足";
  $("model-input").hidden = !bundle.evidence_sheet;
  $("model-input").onclick = () => {
    const d = $("photo");
    d.querySelector("h2").textContent = "模型使用的现场证据";
    d.querySelector("img").src = "/assets/" + bundle.evidence_sheet;
    d.querySelector("p").textContent = "线段和地标编号与 AI 判断依据对应。";
    d.showModal();
  };
  $("compare").disabled = !bundle.assets.includes("ai/comparison.png");
  $("compare").onclick = () => {
    const d = $("photo");
    d.querySelector("h2").textContent = "几何 / AI 对比图";
    d.querySelector("img").src = "/assets/ai/comparison.png";
    d.querySelector("p").textContent = ai
      .map((b) => b.id + " · " + b.evidence.join(" "))
      .join("　");
    d.showModal();
  };
  $("restore-ai").disabled = !ai.some(aiUsable);
  if ($("restore-ai").disabled)
    $("restore-ai").title = "模型没有提交可采用的四角，现场边界等待人工判定。";
  initLayers();
  selectBay(bays[0]?.id);
  new ResizeObserver(resize).observe(map.parentNode);
  resize();
  fit();
  await Promise.all([initVehicleView(), initBayWorkpoints()]);
}
init().catch((e) => msg("打开工位数据失败 · " + e.message, true));
