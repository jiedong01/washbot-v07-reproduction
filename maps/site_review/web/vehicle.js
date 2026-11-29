"use strict";
let vehicleView = false,
  carData = null,
  carChoice = "",
  liveFrame = null,
  carIndex,
  pointChoice;
const vehicleWorkpointUpdates = typeof BroadcastChannel === "function"
  ? new BroadcastChannel("washbot-confirmed-workpoints") : null;
const pointColors = {
  valid: "#06845c",
  blocked: "#c9443b",
  unknown: "#d99a13",
};
const stateNames = { valid: "有效", blocked: "受阻", unknown: "未知" };
const tourNames = {
  observing: "采集观测", planning: "规划巡点路线", dispatching: "发送目标",
  navigating: "导航中", dwell: "停留中", completed: "已完成", failed: "失败", canceling: "取消中",
};
const carLayerList = [
  ["bay", "工位边界", "#8d557a"],
  ["trajectory", "巡点路线与实际轨迹", "#2757be"],
  ["scans", "采集雷达回波", "#4b84a4"],
  ["live", "实时雷达", "#12764d"],
  ["shape", "车身轮廓", "#007d8b"],
  ["axis", "无向长轴", "#225865"],
  ["wheels", "参考轮位 · 估计", "#6c747c"],
  ["points", "作业点及朝向", "#13434b"],
  ["footprints", "底盘 footprint", "#426d70"],
  ["obstacles", "新增障碍", "#bf6536"],
  ["truth", "Gazebo 真值", "#747b85"],
];
const carLayers = {};
const labelsForReason = {
  target_face_depends_on_size_prior: "目标端面位置依赖尺寸先验",
  axle_location_depends_on_unseen_extent: "参考轴位依赖未观测车长",
  tool_distance_or_alignment: "作业距离或朝向偏离配置",
  footprint_touches_static: "footprint 接触地图障碍",
  footprint_touches_dynamic: "footprint 接触新增障碍",
  footprint_touches_vehicle: "footprint 接触车辆",
  footprint_in_unknown: "footprint 涉及未知栅格",
  footprint_outside_map: "footprint 超出地图",
  asymmetric_axle_direction_unknown: "非对称轴位方向待辨认",
  planned_body_occupied: "规划车身覆盖障碍格",
  planned_body_unknown: "规划车身覆盖未知或图外区域",
};
function infoTable(pairs) {
  const dl = el("dl");
  for (const [key, value] of pairs) dl.append(el("dt", key), el("dd", value));
  return dl;
}
function displayN(n, s = " m", d = 3) {
  return n == null ? "—" : fmt(n, d) + s;
}
function pairXY(p) {
  return p ? p.map((v) => fmt(v, 3)).join(", ") + " m" : "—";
}
function vStroke(
  points,
  color,
  width = 2,
  close = false,
  dash = [],
  fill = "",
) {
  if (!points?.length) return;
  ctx.save();
  path(points.map(screen), close);
  if (fill) {
    ctx.fillStyle = fill;
    ctx.fill();
  }
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.stroke();
  ctx.restore();
}
function dotCloud(rows, color, size) {
  ctx.fillStyle = color;
  for (const pt of rows || []) {
    const [x, y] = screen(pt);
    ctx.fillRect(x - size / 2, y - size / 2, size, size);
  }
}
function carRing(at, color, size, fill = "white") {
  ctx.beginPath();
  ctx.arc(...screen(at), size, 0, 2 * Math.PI);
  ctx.lineWidth = 2;
  ctx.fillStyle = fill;
  ctx.fill();
  ctx.strokeStyle = color;
  ctx.stroke();
}
function drawVehicleLayers() {
  if (!carData) return;
  const { packet, bay, truth, scans, tour } = carData,
    car = packet.vehicle;
  ctx.save();
  if (carLayers.bay) {
    vStroke(bay.corners_m, "#8c537b", 2, true, [7, 5]);
    for (const outline of carData.original_bays || [])
      vStroke(outline, "#78848e", 2, true, [2, 4]);
    if (packet.bay_source === "simulation_fixture")
      for (const b of saved.bays.filter((b) => b.status === "confirmed"))
        vStroke(b.corners_m, "#a33bad", 2.8, true);
  }
  if (tour && carLayers.trajectory) {
    vStroke(tour.active_path_m ?? tour.initial_path_m, "#6a56b8", 2, false, [6, 5]);
    vStroke(tour.trace_m, "#2757be", 2.5);
  }
  if (carLayers.scans)
    for (const scan of scans) dotCloud(scan.points_m, "#437d9bad", 2.4);
  if (
    carLayers.live &&
    !packet.layout &&
    liveFrame?.active &&
    liveFrame.case_id === carData.case_id &&
    liveFrame.packet.bay_sha256 === packet.bay_sha256
  )
    dotCloud(liveFrame.scan.points_m, "#17764abf", 3.0);
  if (carLayers.truth && truth) {
    if (truth.vehicle) {
      vStroke(truth.vehicle.corners_m, "#555864", 5, true, [7, 6]);
      for (const w of truth.vehicle.wheel_centers_m)
        carRing(w, "#555864", 5, "#aeb5b9");
    }
    for (const obs of truth.obstacles)
      vStroke(obs.corners_m, "#555864", 3, true, [3, 3]);
  }
  if (car && carLayers.shape) {
    vStroke(car.corners_m, "#438897", 1.4, true, [3, 3], "#16a6af1f");
    for (const face of car.faces || [])
      for (const seg of face.observed_segments_m) vStroke(seg, "#007d8b", 3);
  }
  if (car && carLayers.axis) {
    const a = rotate([car.length_m / 2, 0], car.yaw_rad);
    vStroke(
      [sub(car.center_m, a), add(car.center_m, a)],
      "#225865",
      1.8,
      false,
      [9, 4, 2, 4],
    );
    carRing(car.center_m, "#225865", 3);
  }
  if (car && carLayers.wheels)
    for (const w of car.wheels)
      if (w.position_m)
        carRing(
          w.position_m,
          w.status === "observed" ? "#087e70" : "#59656f",
          4.3,
          w.status === "observed" ? "#8bdccc" : "#e2e5e7",
        );
  if (carLayers.obstacles)
    for (const o of packet.independent_obstacles || [])
      vStroke(o.corners_m, "#ac542e", 1, true, [], "#d77e47a1");
  drawWorkpoints(packet.workpoints, {
    footprints: carLayers.footprints,
    points: carLayers.points,
    selected: pointChoice,
    order: tour?.order,
    sideNozzleArrows: Boolean(packet.layout),
  });
  if (tour?.home_m && carLayers.trajectory) {
    carRing(tour.home_m, "#2757be", 6, "#edf3ff");
    label("HOME", add(screen(tour.home_m), [9, 17]), "#2757be");
  }
  ctx.restore();
}
function drawWorkpoints(rows, { footprints = true, points = true, selected, order, sideNozzleArrows = false } = {}) {
  ctx.save();
  for (const p of rows) {
    if (!p.target_pose) continue;
    const c = pointColors[p.status],
      pose = p.target_pose,
      center = [pose.x, pose.y];
    if (footprints)
      vStroke(p.footprint_m, c, 1.6, true, [], c + "24");
    if (!points) continue;
    const arrow = sideNozzleArrows && p.feature === "wheel"
      ? mul(p.normal_m, -0.43) : rotate([0.43, 0], pose.yaw);
    const s = screen(center),
      tip = screen(add(center, arrow));
    const dir = norm(sub(tip, s)),
      left = rotate(dir, Math.PI / 2);
    ctx.strokeStyle = c;
    ctx.lineWidth = 2.5;
    path([s, tip], false);
    ctx.stroke();
    path([
      tip,
      add(sub(tip, mul(dir, 7)), mul(left, 4)),
      sub(sub(tip, mul(dir, 7)), mul(left, 4)),
    ]);
    ctx.fillStyle = c;
    ctx.fill();
    carRing(
      center,
      p.id === selected ? "#183942" : "white",
      p.id === selected ? 7 : 5.5,
      c,
    );
    const anchor = add(s, [-8, dir[1] > 0 ? -10 : 28]);
    const index = order?.indexOf(p.id) ?? -1;
    label(index < 0 ? p.id : (index + 1) + " · " + p.id,
      anchor, c, p.status === "unknown" ? "#2c240e" : "#fff");
  }
  ctx.restore();
}
function selectAtScreen(s) {
  if (!carLayers.points) return;
  let best = null,
    dist = 18;
  for (const p of carData?.packet.workpoints || []) {
    if (!p.target_pose) continue;
    const d = length(sub(s, screen([p.target_pose.x, p.target_pose.y])));
    if (d < dist) {
      dist = d;
      best = p.id;
    }
  }
  if (best) {
    pointChoice = best;
    pointDetails();
    draw();
  }
}
function pointDetails() {
  const box = $("point-detail"),
    buttons = $("car-points"),
    rows = carData?.packet.workpoints || [],
    tour = carData?.tour;
  box.replaceChildren();
  buttons.replaceChildren();
  for (const p of rows) {
    const b = el("button", undefined, "point-chip"),
      dot = el("i");
    dot.style.background = pointColors[p.status];
    b.dataset.point = p.id;
    b.setAttribute("aria-pressed", String(p.id === pointChoice));
    b.setAttribute("aria-label", p.id + " " + stateNames[p.status]);
    const execution = tour ? tourNames[tour.point_states[p.id]] || "待执行" : "";
    b.append(dot, document.createTextNode(p.id + (execution ? " " + execution : "")));
    b.onclick = () => {
      pointChoice = p.id;
      pointDetails();
      draw();
    };
    buttons.append(b);
  }
  const p = rows.find((v) => v.id === pointChoice);
  if (!p) {
    box.append(el("p", "当前观测未生成作业点。"));
    return;
  }
  const target = p.target_pose,
    clear = p.clearances_m || {};
  box.append(
    el("h3", p.id + " · " + stateNames[p.status]),
    infoTable([
      ["目标位置", target ? pairXY([target.x, target.y]) : "待定"],
      ["底盘朝向", target ? displayN(deg(target.yaw), "°", 1) : "待定"],
      ["作业特征", p.feature === "wheel" ? "侧面 · " + p.wheel_id : "车身端面"],
      ["特征位置", pairXY(p.feature_position_m)],
      ["喷嘴到车身", displayN(p.working_distance_m)],
      ["喷嘴到特征", displayN(p.feature_distance_m)],
      ["最小净空", displayN(p.clearance_m)],
      [
        "地图 / 车辆净空",
        displayN(clear.static) + " / " + displayN(clear.vehicle),
      ],
      ["新增障碍净空", displayN(clear.dynamic)],
      [
        "未知栅格占比",
        displayN(
          p.coverage?.unknown_ratio == null
            ? null
            : 100 * p.coverage.unknown_ratio,
          "%",
          1,
        ),
      ],
    ]),
  );
  const notes = (p.reasons || []).map((r) => labelsForReason[r] || r);
  box.append(
    el(
      "p",
      notes.length ? notes.join("；") : "完整 footprint 位于已知自由空间。",
    ),
  );
  const sources = el("details");
  sources.id = "point-sources";
  sources.append(el("summary", "观测与生成来源"));
  const wheel = carData.packet.vehicle?.wheels.find((w) => w.id === p.wheel_id);
  const parameters = carData.packet.parameters;
  const tool = p.feature === "wheel" && parameters.parallel_side_tool
    ? parameters.parallel_side_tool : parameters.tool;
  const fields = [
    ["生成算法", p.source],
    ["目标车面", p.surface_evidence?.face ?? "未记录"],
    ["车面约束", p.surface_evidence?.dimension_source ?? "未记录"],
    ["机构参数", tool.source],
  ];
  if (wheel)
    fields.unshift(["轮位状态", wheel.status], ["轮位来源", wheel.source]);
  if (p.nearest_static_pixel_uv)
    fields.push(["最近占据格 (u, v)", p.nearest_static_pixel_uv.join(", ")]);
  if (p.nearest_dynamic_id) fields.push(["最近新增障碍", p.nearest_dynamic_id]);
  sources.append(infoTable(fields));
  box.append(sources);
}
function vehicleDetails() {
  const { packet, scans, tour } = carData,
    car = packet.vehicle,
    stats = $("car-stats");
  const binding = packet.bay_source === "simulation_fixture"
    ? ["独立测试工位", packet.bay_id]
    : ["人工已确认工位", packet.bay_id, `第 ${packet.bay_revision} 版`];
  if (packet.layout) binding.push("规划车身");
  $("car-binding").textContent = binding.join(" · ");
  const summary = $("car-summary");
  summary.replaceChildren();
  for (const [status, title] of Object.entries(stateNames)) {
    const span = el("span"),
      light = el("i");
    light.style.background = pointColors[status];
    span.append(
      light,
      document.createTextNode(title + " " + packet.summary[status + "_count"]),
    );
    summary.append(span);
  }
  stats.replaceChildren();
  if (tour) {
    const order = tour.order.length
      ? [...(tour.home_m ? ["HOME"] : []), ...tour.order].join(" → ") : "—";
    let status = tourNames[tour.status];
    if (tour.current === "HOME") {
      if (tour.status === "completed") status = "已返回 HOME";
      else if (["dispatching", "navigating"].includes(tour.status)) status = "返回 HOME 中";
    }
    stats.append(infoTable([
      ["六点巡航", status + " · " + tour.completed + " / 6"],
      ["起点", tour.home_m ? `HOME · ${pairXY(tour.home_m)}` : "—"],
      ["当前目标", tour.current || "—"],
      ["剩余停留", displayN(tour.remaining_s, " s", 1)],
      ["下一目标", tour.next || "—"],
      ["访问顺序", order],
    ]));
    if (tour.reason) stats.append(el("p", tour.reason, "status-note"));
  }
  if (car) {
    const details = [
      ["中心", pairXY(car.center_m)],
      ["长轴 · 模 180°", displayN(deg(car.yaw_rad), "°", 2)],
    ];
    if (!packet.layout) details.push(
      ["观测周长", displayN(car.fit_quality.visible_perimeter_ratio * 100, "%", 1)],
      ["拟合残差", displayN(car.fit_residual_m)],
      ["传感器来源", (packet.observation_view_count || scans.length) + " 个定位视点"],
    );
    stats.append(
      el(
        "p",
        displayN(car.length_m, "", 2) + " × " + displayN(car.width_m, " m", 2),
        "model-line",
      ),
      infoTable(details),
    );
    if (packet.layout) {
      if (packet.layout.body_reason)
        stats.append(el("p", labelsForReason[packet.layout.body_reason], "status-note"));
    } else {
      const note = car.fit_quality.uses_size_prior
        ? "部分尺寸采用乘用车先验，虚线表示估计轮廓。"
        : "实线表示有回波支持的车身段，虚线表示其余拟合轮廓。";
      stats.append(el("p", note, "status-note"));
    }
  } else
    stats.append(
      el("p", packet.perception_error === "vehicle_geometry_out_of_range"
        ? "车辆拟合尺寸超出作业点接口范围，本帧未生成作业点。"
        : "没有检出符合工位轮廓条件的新增物体。", "status-note"),
    );
  if (!packet.workpoints.some((p) => p.id === pointChoice))
    pointChoice = (
      packet.workpoints.find((p) => p.status === "valid") ||
      packet.workpoints[0]
    )?.id;
  pointDetails();
  draw();
}
let caseSeq = 0;
async function chooseCase(id) {
  const seq = ++caseSeq;
  carChoice = id;
  $("car-case").value = id;
  try {
    const data = await api("/api/vehicles/" + id);
    if (seq !== caseSeq || !vehicleView) return;
    carData = data;
    vehicleDetails();
    const url = new URL(location.href);
    url.searchParams.set("case", id);
    historyReplace(url);
  } catch (e) {
    if (seq === caseSeq && vehicleView) {
      carData = null;
      $("car-binding").textContent = "";
      $("car-stats").textContent = e.message;
      $("car-summary").replaceChildren();
      pointDetails();
      draw();
    }
  }
}
function historyReplace(url) {
  window.history.replaceState(null, "", url);
}
function publishConfirmedVehicleCase(caseId) {
  if (!caseId || caseId === "live") return;
  carChoice = caseId;
  vehicleWorkpointUpdates?.postMessage(caseId);
  if (vehicleView) openVehicleView();
}
let bayWorkpointSeq = 0,
  bayWorkpointBusy = false,
  bayWorkpoints = null;

function isBayLayout() {
  return $("bay-workpoint-mode").value === "layout";
}
function canSaveBayWorkpoints() {
  return !dirty && saved?.confirmation_status === "confirmed";
}
function updateBayWorkpointButton() {
  const button = $("calculate-workpoints");
  button.disabled = !selected || !$("bay-observation").value || loadingSave || bayWorkpointBusy;
  button.textContent = canSaveBayWorkpoints() ? "重算并保存六点" : "预览六点";
  $("confirm").disabled = $("draft").disabled = loadingSave || bayWorkpointBusy;
}
function showBayWorkpoints(packet, message) {
  bayWorkpoints = packet;
  const list = $("bay-workpoint-list");
  list.replaceChildren();
  if (packet) {
    const n = packet.summary.valid_count;
    const binding = packet.bay_source === "human_preview"
      ? "预览" : "已保存到工位第 " + packet.bay_revision + " 版";
    const status = [`${n} / 6 有效`, binding];
    if (packet.layout) {
      status.push("地图局部净空");
      status.push(`底盘加边 ${fmt(packet.parameters.footprint_padding_m * 100, 1)} cm`);
      if (packet.layout.body_reason) status.push(labelsForReason[packet.layout.body_reason]);
    } else if ($("bay-observation").value === "live") status.push("雷达快照");
    if (!packet.vehicle) status.push("框内未定位到车辆，请核对边界和观测");
    if (message) status.push(message);
    message = status.join(" · ");
    for (const p of packet.workpoints) {
      const li = el("li"), name = el("strong", p.id + " " + stateNames[p.status]);
      const pose = p.target_pose;
      const notes = p.reasons.map((reason) => labelsForReason[reason] || reason);
      li.dataset.point = p.id;
      li.dataset.status = p.status;
      if (pose) li.title = `${pairXY([pose.x, pose.y])} · ${displayN(deg(pose.yaw), "°", 1)}`;
      const shortApproach = packet.layout && p.status === "valid" && p.feature === "wheel" &&
        p.working_distance_m < packet.parameters.tool.working_distance_m - 1e-9;
      const detail = shortApproach
        ? `短距停位 · 喷嘴距车身 ${fmt(p.working_distance_m * 100, 1)} cm`
        : p.manually_adjusted ? "已调整" : p.adjusted_to_clearance ? "自动调整至有效位置" : "底盘位置可用";
      li.append(name, el("span", notes.join(" · ") || detail));
      list.append(li);
    }
  }
  $("bay-workpoint-status").textContent = message;
  $("bay-workpoint-hint").hidden = !packet?.workpoints.some((p) => p.target_pose);
  if (!vehicleView) $("map-tip").textContent = bayToolTip();
  updateBayWorkpointButton();
  draw();
}
function clearBayWorkpoints() {
  bayWorkpointSeq++;
  bayWorkpointBusy = false;
  showBayWorkpoints(null, "");
}
function drawBayWorkpoints() {
  if (!bayWorkpoints) return;
  vStroke(bayWorkpoints.vehicle?.corners_m, palette.vehicle, 2, true, [5, 3], "#21abb125");
  for (const o of bayWorkpoints.independent_obstacles)
    vStroke(o.corners_m, "#ac542e", 1, true, [], "#d77e47a1");
  const moving = drag?.kind === "workpoint" && drag.point;
  drawWorkpoints(bayWorkpoints.workpoints, {
    selected: moving?.id, sideNozzleArrows: Boolean(bayWorkpoints.layout),
  });
  if (moving && drag.moved) {
    const drop = workpointDrop(drag);
    vStroke([workpointXY(moving), drop], "#449fdb", 2, false, [4, 3]);
    carRing(drop, "#175e97", 7, "#d4edff");
  }
}
function workpointXY(point) {
  return [point.target_pose.x, point.target_pose.y];
}
function workpointDrop(d, at = d.end) {
  return add(workpointXY(d.point), sub(mapXY(at), d.xy));
}
function bayWorkpointAt(at) {
  let nearest = null, best = 12;
  for (const point of bayWorkpoints?.workpoints || []) {
    if (!point.target_pose) continue;
    const distance = length(sub(screen(workpointXY(point)), at));
    if (distance < best) {
      best = distance;
      nearest = point;
    }
  }
  return nearest;
}
function bayWorkpointBinding(packet) {
  return {
    case: $("bay-observation").value,
    bay_id: selected,
    snapshot: packet.snapshot,
    preview: packet.bay_source === "human_preview",
    layout: Boolean(packet.layout),
  };
}
async function moveBayWorkpoint(point, target) {
  const packet = bayWorkpoints;
  if (!packet?.workpoints.includes(point) || bayWorkpointBusy || loadingSave) return;
  const data = {
    ...bayWorkpointBinding(packet),
    revision: saved.revision,
    point_id: point.id,
    target_m: target,
  };
  const seq = ++bayWorkpointSeq;
  bayWorkpointBusy = true;
  showBayWorkpoints(packet, `正在为 ${point.id} 寻找有效落点…`);
  try {
    const updated = await api("/api/bay-workpoints/move", data);
    if (!data.preview && updated.snapshot !== packet.snapshot) publishConfirmedVehicleCase(data.case);
    if (seq === bayWorkpointSeq)
      showBayWorkpoints(updated, updated.snapshot === packet.snapshot
        ? `${point.id} 已在最近的有效位置` : `${point.id} 已调整至有效位置`);
  } catch (e) {
    if (seq === bayWorkpointSeq) showBayWorkpoints(packet, e.message);
  } finally {
    if (seq === bayWorkpointSeq) {
      bayWorkpointBusy = false;
      updateBayWorkpointButton();
    }
  }
}
async function loadSavedBayWorkpoints() {
  clearBayWorkpoints();
  const observation = $("bay-observation").value;
  if (!observation || !selected || loadingSave) return;
  const layout = isBayLayout();
  const seq = bayWorkpointSeq;
  if (canSaveBayWorkpoints()) {
    try {
      const query = layout ? "?layout=1" : "";
      const packet = await api(`/api/bay-workpoints/${observation}/${selected}${query}`);
      if (seq !== bayWorkpointSeq) return;
      if (packet?.bay_revision === saved.revision) {
        showBayWorkpoints(packet, "");
        return;
      }
    } catch (e) {
      if (seq === bayWorkpointSeq) showBayWorkpoints(null, e.message);
      return;
    }
  }
  if (layout) await calculateBayWorkpoints({ preview: true });
}
async function calculateBayWorkpoints({ preview = false } = {}) {
  const bay = selectedBay(), observation = $("bay-observation").value;
  if (!bay || !observation || bayWorkpointBusy || loadingSave) return;
  const layout = isBayLayout();
  const data = { case: observation, bay_id: bay.id, revision: saved.revision, layout };
  if (preview || !canSaveBayWorkpoints()) data.corners_m = bay.corners_m;
  const seq = ++bayWorkpointSeq;
  bayWorkpointBusy = true;
  showBayWorkpoints(null, layout ? "正在按工位框重算六点…" : "正在根据车辆雷达观测计算六点…");
  try {
    const packet = await api("/api/bay-workpoints", data);
    if (packet.bay_source === "human_confirmed") publishConfirmedVehicleCase(observation);
    if (seq === bayWorkpointSeq) showBayWorkpoints(packet, "");
  } catch (e) {
    if (seq === bayWorkpointSeq) showBayWorkpoints(null, e.message);
  } finally {
    if (seq === bayWorkpointSeq) {
      bayWorkpointBusy = false;
      updateBayWorkpointButton();
    }
  }
}
async function syncLive() {
  if (!vehicleView) return;
  try {
    liveFrame = await api("/api/vehicle-scan");
    const on = liveFrame.active,
      sel = $("car-case");
    const opt = sel.querySelector('option[value="live"]');
    if (opt) opt.disabled = !on;
    $("car-live").textContent = on
      ? "实时 LaserScan · " +
        liveFrame.case_id +
        " · 仿真 " +
        fmt(liveFrame.scan.stamp_ns / 1e9, 1) +
        " s"
      : "实时 LaserScan 离线 · 可查看已采集工况";
    if (carChoice === "live" && on) await chooseCase("live");
    else if (carChoice === "live" && !on) {
      carData = null;
      $("car-stats").textContent = "实时采集已停止";
      $("car-summary").replaceChildren();
      pointDetails();
    }
    draw();
  } catch (e) {
    $("car-live").textContent = e.message;
    liveFrame = null;
  }
}
function buildGallery() {
  for (const row of carIndex.gallery) {
    const btn = el("button", undefined, "frame"),
      img = el("img");
    img.src = "/vehicle-gallery/" + row.image.split("/").pop();
    img.loading = "lazy";
    img.alt = row.caption;
    const cap =
      row.max_detection_confidence == null
        ? "无检测框"
        : "分数 " + fmt(row.max_detection_confidence, 3);
    btn.title = row.caption + " · " + cap;
    btn.append(img, el("span", cap));
    btn.onclick = () => {
      const d = $("photo");
      d.querySelector("h2").textContent = row.caption;
      d.querySelector("img").src = img.src;
      d.querySelector("p").textContent =
        row.record_id + " · " + cap + " · 与当前雷达工况独立";
      d.showModal();
    };
    $("car-gallery").append(btn);
  }
  if (!carIndex.gallery.length)
    $("car-gallery").append(el("p", "未载入真实检测证据。", "status-note"));
}
function openVehicleView() {
  return switchView(true).catch((e) => ($("car-stats").textContent = e.message));
}
async function switchView(car) {
  vehicleView = car;
  document.body.classList.toggle("vehicle-mode", car);
  $("view-car").setAttribute("aria-pressed", String(car));
  $("view-bays").setAttribute("aria-pressed", String(!car));
  $("map-heading").textContent = car ? "车辆与局部作业空间" : "场地俯视图";
  $("map-tip").textContent = car
    ? "点击圆点查看详情 · 滚轮缩放 · 拖动平移"
    : bayToolTip();
  document.title = car ? "WashBot · 车辆与作业点" : "WashBot · 工位确认";
  map.setAttribute(
    "aria-label",
    car
      ? "车辆工况地图，点击作业点查看几何判定"
      : "工位地图，可框选边界、编辑角点或拖动作业点",
  );
  const url = new URL(location.href);
  if (car) {
    url.searchParams.set("view", "vehicle");
  } else {
    url.searchParams.delete("view");
    url.searchParams.delete("case");
  }
  historyReplace(url);
  draw();
  if (car) {
    const index = await api("/api/vehicles");
    if (!vehicleView) return;
    const firstLoad = !carIndex;
    carIndex = index;
    $("car-case").replaceChildren(
      ...carIndex.cases.map((c) => new Option(c.id + " · " + c.label, c.id)),
      new Option("实时车辆与巡点", "live"),
    );
    if (firstLoad) buildGallery();
    const selectedModel = $("bay-observation").value || url.searchParams.get("observation");
    const q = carChoice || url.searchParams.get("case") ||
      carIndex.cases.find((c) => c.id === selectedModel && c.confirmed)?.id;
    const which =
      q === "live" || carIndex.cases.some((c) => c.id === q)
        ? q
        : carIndex.cases.find((c) => c.id === "V13")?.id ||
          carIndex.cases[0]?.id ||
          "live";
    await chooseCase(which);
    await syncLive();
  }
}
async function initVehicleView() {
  $("car-resolution").textContent = fmt(bundle.resolution, 3) + " m";
  for (const [key, title, color] of carLayerList) {
    const row = el("div", undefined, "layer"),
      l = el("label"),
      input = el("input"),
      sw = el("i", undefined, "swatch");
    input.type = "checkbox";
    input.checked = carLayers[key] = !["truth"].includes(key);
    input.id = "layer-car-" + key;
    sw.style.background = color;
    l.append(input, sw, document.createTextNode(title));
    row.append(l);
    $("car-layers").append(row);
    input.onchange = () => {
      carLayers[key] = input.checked;
      draw();
    };
  }
  $("car-case").onchange = (e) => chooseCase(e.target.value);
  $("view-car").onclick = () => openVehicleView();
  $("view-bays").onclick = () => switchView(false);
  vehicleWorkpointUpdates?.addEventListener("message", () => {
    if (vehicleView && carChoice !== "live") openVehicleView();
  });
  if (new URL(location.href).searchParams.get("view") === "vehicle")
    await switchView(true);
  window.setInterval(syncLive, 1500);
}

async function initBayWorkpoints() {
  const select = $("bay-observation"), mode = $("bay-workpoint-mode");
  const { observations, live } = await api("/api/vehicles");
  const params = new URL(location.href).searchParams;
  const recorded = observations.map(({ id, label }) => [id, `${id} · ${label}`]);
  const vehicles = Object.entries(bundle.layout_vehicles).map(([id, model]) => [
    id, `${id} · ${fmt(model.length_m, 2)} × ${fmt(model.width_m, 2)} m`,
  ]);
  $("bay-workpoint-mode-control").hidden = !vehicles.length;
  mode.value = vehicles.length && params.get("layout") === "1" ? "layout" : "observation";
  function updateInputs() {
    const layout = isBayLayout();
    $("bay-observation-label").textContent = layout ? "规划车辆规格" : "车辆雷达观测";
    $("bay-vehicle-legend").textContent = layout ? "规划车身" : "雷达拟合车身";
    $("bay-layout-hint").hidden = !layout;
    const url = new URL(location.href);
    url.searchParams.set("observation", select.value);
    if (layout) url.searchParams.set("layout", "1");
    else url.searchParams.delete("layout");
    historyReplace(url);
    return loadSavedBayWorkpoints();
  }
  function setOptions(requested) {
    const layout = isBayLayout();
    const choices = layout ? vehicles : [...recorded, ["live", "实时雷达"]];
    const preferred = layout ? "V07" : live ? "live" : "V02";
    const selectedOption = choices.find(([id]) => id === requested) ||
      choices.find(([id]) => id === preferred) || choices[0];
    select.replaceChildren(...choices.map(([id, label]) => new Option(label, id)));
    select.value = selectedOption[0];
    return updateInputs();
  }
  select.onchange = updateInputs;
  mode.onchange = () => setOptions(select.value);
  $("calculate-workpoints").onclick = () => calculateBayWorkpoints();
  await setOptions(params.get("observation"));
}
