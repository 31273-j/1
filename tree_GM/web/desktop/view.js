/* Render original ROS geometry on the viewing computer, with explicit source freshness. */
const el = (id) => document.getElementById(id);
const assets = new Map();
let state = null, stateReceived = 0, sequence = -1, mode = "fusion";
let requestMs = 0, payloadBytes = 0, updates = 0, receivedRate = 0;
let renders = 0, renderRate = 0, lastFpsAt = performance.now();
let connected = false, lastError = "", pickingGoal = false;
const decoder = new TextDecoder();
const css = (node, name, enabled) => node.classList.toggle(name, enabled);
const esc = (value) => String(value ?? "").replace(/[&<>"']/g, (c) => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
const number = (value, digits = 1) => Number.isFinite(value) ? value.toFixed(digits) : "—";
const triple = (values, digits = 3) => (values || []).map((v) => number(v, digits)).join(" / ");
function angleDirection(degrees, positive, negative) {
  if (!Number.isFinite(degrees)) return "—";
  if (Math.abs(degrees) < 0.005) return "0.00°";
  return (degrees > 0 ? positive : negative) + " " + number(Math.abs(degrees), 2) + "°";
}
function attitudeReadout(offset) {
  if (!offset) return "";
  const values = [
    ["朝向", angleDirection(offset.heading_deg, "左转", "右转")],
    ["俯仰", angleDirection(offset.elevation_deg, "抬头", "低头")],
    ["侧倾", angleDirection(offset.roll_deg, "右侧低", "左侧低")],
    ["总旋转", number(offset.total_deg, 2) + "°"],
  ];
  return values.map(([label, value]) => "<div>" + label + " " + value + "</div>").join("");
}
const metric = (name) => state?.metrics?.[name]?.value;
const age = (item) => item && state ? (state.server_ros_time - item.stamp) * 1000 + performance.now() - stateReceived : Infinity;
const current = (item, limit = 2000) => !!item && age(item) >= 0 && age(item) <= limit;
const localizationMode = () => mode === "localization" || mode === "fusion";
const fusionInput = () => state?.assets?.fusion_cloud;

function fusionCameraView() {
  if (mode !== "fusion") return false;
  const pose = metric("localization");
  // Keep localization and its history in the observation frame even when
  // planning inputs stop. Local camera points use a different coordinate frame.
  return !pose?.origin_in_global || pose.reference_stamp === null;
}

function fusionRoute() {
  const marker = assets.get("fusion_route");
  const markerPathStamp = marker?.path_stamp ?? marker?.stamp;
  const route = assets.get("fusion_path");
  const latestPath = state?.assets?.fusion_path;
  const cloud = fusionInput();
  const pose = metric("localization");
  const goalStamp = metric("fusion_goal")?.stamp ?? 0;
  if (!pose?.valid || pose.fusion_ready === false || !current(pose, 500)) return null;
  if (state?.shared_fusion_display || marker) {
    if (!marker || marker.count < 2 || markerPathStamp < pose.reference_stamp || markerPathStamp < goalStamp) return null;
    if (marker.route_state === "live") {
      if (!cloud?.count || !current(cloud, 350)) return null;
      // Path and annotation use separate topics. A newer path can arrive before
      // its marker. Never carry the old green geometry into the new plan.
      if (marker.path_stamp !== undefined && latestPath?.stamp !== marker.path_stamp) return null;
      if (latestPath && (latestPath.route_state !== "moving" || !Number.isFinite(latestPath.end_stamp) ||
          age({stamp: latestPath.end_stamp}) >= 0)) return null;
    }
    return marker;
  }
  if (!cloud?.count || !current(cloud, 350)) return null;
  if (!route || route.count < 2 || route.route_state === "hold" || !current(route, Infinity) ||
      !Number.isFinite(route.end_stamp) || route.end_stamp <= route.stamp ||
      age({stamp: route.end_stamp}) >= 0 || route.stamp < goalStamp) return null;
  return route;
}

function fusionRouteStatus() {
  const shown = fusionRoute();
  if (shown?.route_state === "elapsed") return "灰色虚线为上次规划结果，已到期。";
  if (shown?.route_state === "interrupted") return "灰色虚线为上次规划结果，当前路线已失效。";
  if (shown) return "绿虚线显示 EGO 当前有效路线。";
  const pose = metric("localization");
  if (!pose) return "绿色通路等待定位初始化。";
  if (!pose.valid) return "绿色通路暂停，定位已失效，需要重启定位。";
  if (!current(pose, 500)) return "绿色通路暂停，定位数据已过期。";
  if (pose.fusion_ready === false)
    return "绿色通路等待规划输入。" + (pose.fusion_block_reason || "等待稳定的双目参照。");
  const cloud = fusionInput();
  if (!cloud?.count || !current(cloud, 350)) return "绿色通路等待有效的融合点云。";
  if (metric("fusion_start")?.occupied) return "规划起点与障碍安全边界重叠。";
  const goal = metric("fusion_goal");
  const path = state?.assets?.fusion_path ?? assets.get("fusion_path");
  if (!path || path.stamp < (goal?.stamp ?? 0)) {
    return goal ? "目标已发出，等待 EGO 生成路线。" : "等待规划目标。";
  }
  if (path.route_state === "cleared") return "规划器已撤销路线，请重新选择目标。";
  if (age({stamp: path.end_stamp}) >= 0) return "上条路线已到期，等待新的 EGO 路线。";
  if (path.route_state === "hold") return "EGO 当前输出保持位置。";
  return "等待有效的 EGO 路线。";
}

function unpack(buffer) {
  if (buffer.byteLength < 4) throw new Error("收到不完整的数据包");
  const length = new DataView(buffer).getUint32(0, true);
  if (length > buffer.byteLength - 4) throw new Error("数据包头长度错误");
  const metadata = JSON.parse(decoder.decode(new Uint8Array(buffer, 4, length)));
  const base = 4 + length;
  const sequenceReset = metadata.sequence < sequence && metadata.session === state?.session;
  if (metadata.session !== state?.session || sequenceReset) {
    for (const item of assets.values()) {
      if (item.url) URL.revokeObjectURL(item.url);
    }
    assets.clear();
  }
  for (const [name, value] of Object.entries(metadata.assets)) {
    if (value.offset === undefined) continue;
    if (!Number.isSafeInteger(value.length) || value.length < 0 || value.offset < 0 ||
        base + value.offset + value.length > buffer.byteLength) throw new Error("数据包内容长度错误");
    const bytes = buffer.slice(base + value.offset, base + value.offset + value.length);
    const old = assets.get(name);
    assets.set(name, {...value, bytes});
    if (value.kind === "image" && el(name)) {
      const url = URL.createObjectURL(new Blob([bytes], {type: value.mime}));
      const image = el(name);
      image.src = url;
      if (old?.url) URL.revokeObjectURL(old.url);
      assets.get(name).url = url;
    }
  }
  sequence = sequenceReset ? -1 : metadata.sequence;
  state = metadata;
  stateReceived = performance.now();
}

async function poll() {
  let lastView = null;
  while (true) {
    if (document.hidden) { await new Promise((r) => setTimeout(r, 500)); continue; }
    const started = performance.now();
    try {
      const view = fusionCameraView() ? "fusion_camera" : mode;
      const query = new URLSearchParams({view, after: view === lastView ? sequence : -1});
      if (state?.session) query.set("session", state.session);
      const response = await fetch("/api/frame?" + query, {cache:"no-store", signal:AbortSignal.timeout(5000)});
      if (!response.ok) throw new Error("服务器返回 " + response.status);
      const buffer = await response.arrayBuffer();
      requestMs = performance.now() - started;
      payloadBytes = Number(response.headers.get("Content-Length")) || buffer.byteLength;
      unpack(buffer);
      lastView = view;
      updates++;
      connected = true;
      lastError = "";
    } catch (error) {
      connected = false;
      lastError = error.message;
      await new Promise((r) => setTimeout(r, 1000));
    }
    // At most one in-flight request, and at most ten responses per second.
    await new Promise((r) => setTimeout(r, Math.max(0, 100 - (performance.now() - started))));
  }
}

function inspector() {
  const now = performance.now();
  if (now - lastFpsAt >= 1000) {
    receivedRate = updates * 1000 / (now - lastFpsAt);
    renderRate = renders * 1000 / (now - lastFpsAt);
    updates = 0; renders = 0; lastFpsAt = now;
  }
  const stopped = !state || now - stateReceived > 2500;
  el("link-state").textContent = connected && !stopped ? "已连接 Jetson" : "连接中断";
  el("link-detail").textContent = stopped ? (lastError || "等待板子响应") :
    "收包 " + number(receivedRate, 1) + " 次/秒 · 本机绘制 " + number(renderRate, 0) + " FPS";
  css(el("link-dot"), "ok", connected && !stopped);
  css(el("link-dot"), "bad", !connected || stopped);
  for (const name of ["camera", "depth"]) {
    const item = state?.assets?.[name];
    const usable = !stopped && current(item);
    const delayed = !current(item, 500);
    el(name).style.display = assets.has(name) && usable ? "block" : "none";
    css(el(name), "stale", delayed);
    el(name + "-empty").style.display = usable && assets.has(name) ? "none" : "block";
    el(name + "-empty").textContent = item ? "图像已过期，等待新帧" : "等待对应相机话题";
    el(name + "-age").textContent = item ? number(age(item), 0) + " ms" : "等待图像";
  }
  const d = metric("depth");
  if (Array.isArray(d?.display_range_m)) {
    const [near, far] = d.display_range_m;
    el("depth-near").textContent = "近 " + number(near, 2) + " m";
    el("depth-far").textContent = "远 " + number(far, 1) + " m";
  }
  const coverage = current(d) && Number.isFinite(d.in_range_fraction) && Number.isFinite(d.raw_valid_fraction)
    ? "显示范围内 " + number(d.in_range_fraction * 100, 0) + "% · 超出范围 " +
      number(Math.max(0, d.raw_valid_fraction - d.in_range_fraction) * 100, 0) + "% · 无测距 " +
      number(Math.max(0, 1 - d.raw_valid_fraction) * 100, 0) + "%"
    : "灰色包括超出显示范围和无可用深度的区域。";
  el("depth-coverage").textContent = coverage;
  const cloud = state?.assets?.obstacles;
  const depthSource = d?.stamp ?? cloud?.stamp;
  const depthAge = state && depthSource ? (state.server_ros_time - depthSource) * 1000 + now - stateReceived : Infinity;
  const pose = metric("localization");
  const poseAge = age(pose);
  const poseValid = !stopped && pose?.valid && poseAge >= 0 && poseAge <= 500;
  el("pick-goal").disabled = mode !== "fusion" || !poseValid ||
    pose.fusion_ready === false || !pose.origin_in_global || !current(fusionInput(), 350);
  const visual = metric("visual_quality");
  const visualCurrent = !stopped && current(visual, 1000);
  const visualTooClose = visualCurrent && visual.state === "too_close";
  const visualTooFar = visualCurrent && visual.state === "too_far";
  const visualWeak = visualCurrent && (visual.state === "weak" || visualTooClose || visualTooFar);
  const visualState = visualCurrent
    ? ({good:"有效距离内参照充足", weak:"视觉参照不足", too_close:"近物占据主要参照",
        too_far:"主要参照在远处", warming:"正在检查", unavailable:"暂不可用"})[visual.state]
    : (visual ? "数据已过期" : "等待双目数据");
  const warnings = [];
  if (mode === "simulation") warnings.push("当前显示模拟地图和模拟运动，请按仿真结果评估。");
  else if (mode === "obstacles") {
    if (!cloud) warnings.push("等待相机点云；需要板子上的深度程序运行。");
    else if (depthAge > 2000 || stopped) warnings.push("深度数据已过期，三维显示暂停。");
    else if (depthAge > 500 || depthAge < 0 || d?.state !== "valid") warnings.push("深度延迟或状态异常，当前数据不能作为及时的避障依据。");
    else warnings.push("正在显示真实深度。无效测距保留为空，不补成自由通路。");
  } else if (localizationMode()) {
    warnings.push(pose?.message || "等待定位程序输出。定位与避障分别运行。");
    if (visualTooClose) warnings.push("多数匹配点来自贴近镜头的物体。请后退，让镜头同时看见物体边缘和周围固定的纹理。");
    else if (visualTooFar) warnings.push("多数匹配点位于远处。请让镜头同时看见近处和远处的固定参照。");
    else if (visualWeak) warnings.push("有效距离内或持续跟踪的参照不足。请让镜头看见多处固定、有纹理的参照。");
    if (mode === "fusion") {
      warnings.push(fusionRouteStatus());
      const cameraView = fusionCameraView();
      el("path-key").textContent = cameraView
        ? "实时深度点云 · 相机前 / 左 / 上"
        : "蓝线 运动轨迹 · 红点 障碍 · 绿虚线 当前通路 · 灰虚线 历史通路";
      if (cameraView) {
        warnings.push(current(assets.get("obstacles"), 750)
          ? "当前显示相机坐标下的实时点云。"
          : "等待相机的实时深度点云。");
      } else if (!poseValid) {
        warnings.push(assets.get("localization_path")?.count
          ? "蓝线保留已收到的运动轨迹，实时定位已暂停。"
          : "网页尚未收到运动轨迹。重启定位后重新记录。");
      }
    }
  } else warnings.push("显示现有 EGO-Planner 的实际地图和 B 样条路线；等待规划话题时不生成示意路线。");
  const errors = Object.values(state?.errors || {});
  if (errors.length) warnings.push(errors.join("；"));
  el("notice").textContent = warnings.join(" ");
  css(el("notice"), "warning", stopped || errors.length > 0 ||
    (mode === "obstacles" && (!Number.isFinite(depthAge) || depthAge > 500)) ||
    (localizationMode() && (!poseValid || visualWeak)));
  const networkRows = [
    ["本次 HTTP 耗时", number(requestMs, 0) + " ms"],
    ["本次传输量", number(payloadBytes / 1024, 0) + " KB"],
  ];
  const rows = localizationMode() ? [
    ["定位帧龄", Number.isFinite(poseAge) ? number(poseAge, 0) + " ms" : "等待数据"],
    ["定位状态", poseValid ? "正在更新" : "等待或失效"],
    ["视觉参照", visualState],
    [visual?.reference_range_m ? "参照匹配 · " + visual.reference_range_m.join("～") + " 米" : "近处匹配 · 4 米内",
      visualCurrent ? number(visual.near_matches, 0) : "—"],
    ["连续跟踪的参照点", visualCurrent ? number(visual.stable_near_matches, 0) : "—"],
    ["参照点分布", visualCurrent ? number(visual.near_cells, 0) + " / 16 格" : "—"],
    ["过近匹配", visualCurrent ? number(visual.too_close_matches, 0) : "—"],
    ["匹配距离中位数", visualCurrent && Number.isFinite(visual.median_range_m) ? number(visual.median_range_m) + " m" : "—"],
    ...networkRows,
  ] : [
    ["源数据帧龄", Number.isFinite(depthAge) ? number(depthAge, 0) + " ms" : "等待数据"],
    ["采集→板端接收", cloud ? number(cloud.age_at_receive_ms, 0) + " ms" : "—"],
    ...networkRows,
    ["原始有效深度", d?.raw_valid_fraction !== undefined ? number(d.raw_valid_fraction * 100) + "%" : "—"],
    ["显示范围内像素", d?.in_range_fraction !== undefined ? number(d.in_range_fraction * 100) + "%" : "—"],
    ["过滤后可用像素", d?.filtered_fraction !== undefined ? number(d.filtered_fraction * 100) + "%" : "—"],
    ["数据状态", d?.state || "等待数据"],
  ];
  el("health").innerHTML = rows.map(([key, value]) => "<dt>" + esc(key) + "</dt><dd>" + esc(value) + "</dd>").join("");
  if (pose) {
    const status = !stopped && !pose.valid ? pose.message : "定位数据已过期";
    const angles = pose.attitude_offset_deg
      ? attitudeReadout(pose.attitude_offset_deg)
      : esc(triple(pose.roll_pitch_yaw_deg, 2));
    el("pose-metrics").innerHTML = poseValid ?
      "<div class='reading-title'>相对启动坐标 · 前 / 左 / 上（米）</div><div class='reading-values'>" + esc(triple(pose.position_start_m)) +
      "</div><div class='reading-title'>相对观察原点的姿态</div><div class='reading-values'>" + angles +
      "</div><div class='reading-title'>当前朝向速度 · 前 / 左 / 上（米/秒）</div><div class='reading-values'>" + esc(triple(pose.velocity_camera_mps)) +
      "</div><div>" + esc(pose.motion_direction || pose.message) + "</div><div class='good'>定位数据更新中 · " +
      number(poseAge, 0) + " ms</div>" : "<div class='warn'>" + esc(status) + "</div>";
    const run = pose.stationary;
    if (run) el("stationary").innerHTML =
      "<div>" + esc(({running:"采样中",completed:"采样完成",invalid:"采样失效"})[run.state] || run.state) + " · " + esc(number(run.duration_s)) +
      " 秒</div><div>位置偏移 " + esc(number(run.position_drift_cm, 2)) + " cm</div><div>最大位置偏移 " +
      esc(number(run.max_position_drift_cm, 2)) + " cm</div><div>姿态偏移 " + esc(number(run.angle_drift_deg, 2)) +
      "°</div><div>最大姿态偏移 " + esc(number(run.max_angle_drift_deg, 2)) + "°</div>" +
      (run.attitude_offset_deg ? "<div class='reading-title'>相对静止采样起点</div>" + attitudeReadout(run.attitude_offset_deg) : "") +
      "<div>" + esc(run.reason || "") + "</div>";
  } else {
    el("pose-metrics").textContent = "等待定位输出";
    el("stationary").textContent = "固定相机后开始采样";
  }
}

// Column-major matrices for WebGL. Optical XYZ (right, down, forward) → FLU.
const identity = () => new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]);
const optical = new Float32Array([0,-1,0,0, 0,0,-1,0, 1,0,0,0, 0,0,0,1]);
function multiply(a, b) {
  const result = new Float32Array(16);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++)
    for (let k = 0; k < 4; k++) result[c*4+r] += a[k*4+r] * b[c*4+k];
  return result;
}
const subtract = (a,b) => a.map((v,i) => v-b[i]);
const normalize = (v) => { const n=Math.hypot(...v); return v.map((x)=>x/(n||1)); };
const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const dot = (a,b) => a.reduce((v,x,i)=>v+x*b[i],0);
function viewAxes(eye, target) {
  const z=normalize(subtract(eye,target)), x=normalize(cross([0,0,1],z));
  return [x, cross(z,x), z];
}
function viewMatrix(eye, target) {
  const [x,y,z]=viewAxes(eye,target);
  return new Float32Array([x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,eye),-dot(y,eye),-dot(z,eye),1]);
}
function perspective(aspect) {
  const f=1/Math.tan(Math.PI/8), n=.01, far=1000;
  return new Float32Array([f/aspect,0,0,0,0,f,0,0,0,0,(far+n)/(n-far),-1,0,0,2*far*n/(n-far),0]);
}

function poseMatrix(position, quaternion) {
  const [x,y,z,w]=normalize(quaternion);
  return new Float32Array([
    1-2*(y*y+z*z),2*(x*y+z*w),2*(x*z-y*w),0,
    2*(x*y-z*w),1-2*(x*x+z*z),2*(y*z+x*w),0,
    2*(x*z+y*w),2*(y*z-x*w),1-2*(x*x+y*y),0,
    ...position,1,
  ]);
}

function globalToOrigin(origin) {
  if (!origin) return null;
  const [x,y,z,w] = origin.quaternion;
  const matrix = poseMatrix([0,0,0], [-x,-y,-z,w]);
  const [a,b,c] = origin.position;
  for (let row=0; row<3; row++) matrix[12+row] = -(matrix[row]*a + matrix[row+4]*b + matrix[row+8]*c);
  return matrix;
}

function dashedPath(path) {
  const points = new Float32Array(path.bytes);
  const segments = [];
  const segmentStarts = [];
  const dash = .16, gap = .10;
  let visible = true, remaining = dash;
  for (let i=3; i<points.length; i+=3) {
    const start = Array.from(points.subarray(i-3,i));
    const delta = subtract(Array.from(points.subarray(i,i+3)), start);
    const length = Math.hypot(...delta);
    for (let offset=0; offset < length-1e-8;) {
      const step = Math.min(remaining, length-offset);
      if (visible) {
        segmentStarts.push(i/3 - 1 + offset/length);
        segments.push(...start.map((v,k)=>v+delta[k]*offset/length));
        segments.push(...start.map((v,k)=>v+delta[k]*(offset+step)/length));
      }
      offset += step;
      remaining -= step;
      if (remaining < 1e-8) {
        visible = !visible;
        remaining = visible ? dash : gap;
      }
    }
  }
  const data = new Float32Array(segments);
  return {...path, kind:"dashed", bytes:data.buffer, count:data.length/3,
          segmentStarts, samples:path.count};
}

function firstFutureVertex(dashed, elapsedMs) {
  // The trajectory exporter samples the exact spline at uniform time intervals.
  const intervalMs = 1000 * (dashed.end_stamp - dashed.stamp) / (dashed.samples - 1);
  const progress = elapsedMs / intervalMs;
  const starts = dashed.segmentStarts;
  let first = 0, last = starts.length;
  while (first < last) {
    const mid = (first + last) >> 1;
    if (starts[mid] < progress) first = mid + 1;
    else last = mid;
  }
  return first * 2;
}

class Scene {
  constructor(canvas) {
    this.canvas = canvas;
    this.gl = canvas.getContext("webgl", {antialias:true, alpha:false});
    if (!this.gl) throw new Error("当前浏览器没有启用 WebGL，请在 Windows 浏览器开启硬件加速。");
    const gl=this.gl;
    const shader=(type, source)=>{
      const result=gl.createShader(type); gl.shaderSource(result,source); gl.compileShader(result);
      if(!gl.getShaderParameter(result,gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(result));
      return result;
    };
    this.program=gl.createProgram();
    gl.attachShader(this.program,shader(gl.VERTEX_SHADER,
      "attribute vec3 a_position; attribute vec3 a_color; uniform mat4 u_mvp; uniform vec2 u_shift; uniform float u_size; uniform float u_vertex_color; uniform vec3 u_color; varying vec3 v_color; void main(){gl_Position=u_mvp*vec4(a_position,1.0);gl_Position.xy+=u_shift*gl_Position.w;gl_PointSize=u_size;v_color=mix(u_color,a_color.bgr,u_vertex_color);}"));
    gl.attachShader(this.program,shader(gl.FRAGMENT_SHADER,
      "precision mediump float; varying vec3 v_color; uniform float u_alpha; void main(){gl_FragColor=vec4(v_color,u_alpha);}"));
    gl.linkProgram(this.program);
    if (!gl.getProgramParameter(this.program,gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(this.program));
    this.locations={};
    for(const key of ["mvp","size","vertex_color","color","alpha","shift"]) this.locations[key]=gl.getUniformLocation(this.program,"u_"+key);
    this.position=gl.getAttribLocation(this.program,"a_position");
    this.color=gl.getAttribLocation(this.program,"a_color");
    this.buffers=new Map();
    this.target=[1.5,0,0];this.distance=4;this.theta=Math.PI;this.pitch=.12;this.pointSize=3;
    this.grid=[];
    for(let i=-20;i<=20;i++) this.grid.push(-20,i,0,20,i,0,i,-20,0,i,20,0);
    this.staticBuffer("grid",new Float32Array(this.grid));
    this.staticBuffer("x",new Float32Array([0,0,0,.5,0,0]));
    this.staticBuffer("y",new Float32Array([0,0,0,0,.5,0]));
    this.staticBuffer("z",new Float32Array([0,0,0,0,0,.5]));
    this.bindEvents();
    gl.enable(gl.DEPTH_TEST);gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);
  }
  staticBuffer(name, values) {
    const gl=this.gl, buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,values,gl.STATIC_DRAW);
    this.buffers.set(name,{buffer,count:values.length/3,stride:12,version:0});
  }
  bindEvents() {
    const c=this.canvas;let drag=null;
    c.addEventListener("contextmenu",(e)=>e.preventDefault());
    c.addEventListener("pointerdown",(e)=>{
      if (mode === "fusion" && pickingGoal && e.button === 0 && !e.shiftKey) return;
      drag={x:e.clientX,y:e.clientY,button:e.button};c.setPointerCapture(e.pointerId);
    });
    c.addEventListener("pointerup",()=>{drag=null;});
    c.addEventListener("pointercancel",()=>{drag=null;});
    c.addEventListener("pointermove",(e)=>{
      if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;
      if(drag.button===2 || e.shiftKey){
        const scale=this.distance*.0016;
        this.target[0]+=Math.sin(this.theta)*dx*scale;this.target[1]-=Math.cos(this.theta)*dx*scale;this.target[2]+=dy*scale;
      }else{this.theta-=dx*.006;this.pitch=Math.max(-1.45,Math.min(1.53,this.pitch+dy*.006));}
      drag.x=e.clientX;drag.y=e.clientY;
    });
    c.addEventListener("wheel",(e)=>{e.preventDefault();this.distance=Math.max(.3,Math.min(250,this.distance*Math.exp(e.deltaY*.001)));},{passive:false});
  }
  preset(name) {
    this.theta=Math.PI;this.pitch=name==="top"?1.5:name==="orbit"?.5:.05;
    if(mode==="obstacles"){this.target=[1.5,0,0];this.distance=name==="top"?6:4;}
  }
  eye() {
    const horizontal = this.distance * Math.cos(this.pitch);
    return [this.target[0]+horizontal*Math.cos(this.theta),
            this.target[1]+horizontal*Math.sin(this.theta),
            this.target[2]+this.distance*Math.sin(this.pitch)];
  }
  pickGoal(x, y, aspect, origin) {
    const eye = this.eye();
    const [right, up, back] = viewAxes(eye, this.target);
    const spread = Math.tan(Math.PI / 8);
    const direction = back.map((v,i) => -v + spread*(right[i]*x*aspect + up[i]*y));
    const transform = poseMatrix(origin.position, origin.quaternion);
    const normal = [transform[2], transform[6], transform[10]];
    const distance = (1 - origin.position[2] - dot(normal, eye)) / dot(normal, direction);
    if (!Number.isFinite(distance) || distance <= 0) return null;
    return eye.map((v,i) => v + direction[i]*distance);
  }
  items() {
    if(mode==="obstacles" || fusionCameraView())return [["obstacles",[1,1,1]]];
    if(mode==="fusion")return [["fusion_obstacles",[1,.22,.20]],["localization_path",[.45,.62,.8]],["fusion_path",[.32,1,.35]],["camera_pose",[.4,.7,1]]];
    if(mode==="localization")return [["localization_path",[.25,.88,.62]],["camera_pose",[.4,.7,1]]];
    if(mode==="simulation")return [["simulation_map",[.48,.55,.64]],["simulation_inflated",[1,.66,.16]],["planned_path",[1,.9,.2]],["execution_path",[.25,.88,.44]],["simulation_pose",[.2,.6,1]]];
    return [["planning_map",[1,.66,.16]],["planned_path",[1,.9,.2]],["planning_pose",[.2,.6,1]]];
  }
  frame() {
    if (mode === "obstacles" || fusionCameraView()) return "oak_right_camera_optical_frame";
    return localizationMode() ? "localization_origin" : mode === "simulation" ? "world" : "global";
  }
  syncLocalizationReference() {
    const status = metric("localization");
    const cameraView = fusionCameraView();
    if (this.referenceStamp !== status?.reference_stamp || this.referenceSession !== state?.session ||
        this.referenceCameraView !== cameraView) {
      this.referenceStamp = status?.reference_stamp;
      this.referenceSession = state?.session;
      this.referenceCameraView = cameraView;
      this.localizationPath = null;
      this.target = cameraView ? [1.5, 0, 0] : mode === "fusion" ? [1, 0, 0] : [0, 0, 0];
      this.distance = cameraView ? 4 : 6;
    }
  }
  sceneItem(name) {
    const item = assets.get(name);
    if (!localizationMode()) return item;
    if (name === "obstacles") return current(item, 750) ? item : null;
    const status = metric("localization");
    if (name === "fusion_obstacles")
      return status?.valid && status.fusion_ready !== false &&
        current(status,500) && item?.count && current(item,750) ? item : null;
    if (name === "fusion_path") return fusionRoute();
    if (name === "camera_pose" && (!status?.valid || !current(status, 500))) return null;
    // Older publishers have no reference metadata.
    if (status?.reference_stamp === undefined) return item;
    const start = status.reference_stamp;
    if (!Number.isFinite(start)) return null;
    if (name === "camera_pose") {
      return {kind: "pose", frame: "localization_origin", stamp: status.stamp,
              position: status.position_start_m, quaternion: status.orientation_start_xyzw};
    }
    // ROS can deliver the path and status in either order. A path ahead of the
    // status may already belong to the next reference, so keep the last confirmed path.
    if (item && item.frame === this.frame() && item.stamp >= start && item.stamp <= status.stamp) {
      this.localizationPath = item;
    }
    return this.localizationPath;
  }
  fit() {
    if (localizationMode()) this.syncLocalizationReference();
    const low=[Infinity,Infinity,Infinity],high=[-Infinity,-Infinity,-Infinity];
    for(const [name] of this.items()){
      const item=this.sceneItem(name);if(!item || !["cloud","path"].includes(item.kind))continue;
      const transform=this.itemTransform(item);
      if (!transform) continue;
      const values=new DataView(item.bytes),step=item.stride;
      for(let i=0;i<item.count;i++){
        const p=[values.getFloat32(i*step,true),values.getFloat32(i*step+4,true),values.getFloat32(i*step+8,true)];
        const v=p.map((_,j)=>transform[j]*p[0]+transform[j+4]*p[1]+transform[j+8]*p[2]+transform[j+12]);
        v.forEach((x,j)=>{low[j]=Math.min(low[j],x);high[j]=Math.max(high[j],x);});
      }
    }
    if(!Number.isFinite(low[0]))return;
    this.target=low.map((v,i)=>(v+high[i])/2);
    this.distance=Math.max(1,Math.hypot(...subtract(high,low))*1.2);
  }
  itemTransform(item) {
    if (mode === "fusion" && item.frame === "global")
      return globalToOrigin(metric("localization")?.origin_in_global);
    if (item.frame !== this.frame()) return null;
    return item.frame === "oak_right_camera_optical_frame" ? optical : identity();
  }
  draw(name, item, matrix, color, alpha=1, first=0) {
    const gl=this.gl;
    let cached=this.buffers.get(name);
    if(item && cached?.data!==item.bytes){
      if(!cached)cached={buffer:gl.createBuffer()};
      gl.bindBuffer(gl.ARRAY_BUFFER,cached.buffer);gl.bufferData(gl.ARRAY_BUFFER,new Uint8Array(item.bytes),gl.DYNAMIC_DRAW);
      Object.assign(cached,{version:item.version,count:item.count,stride:item.stride,data:item.bytes});
      this.buffers.set(name,cached);
    }
    if(!cached || first >= cached.count)return;
    gl.bindBuffer(gl.ARRAY_BUFFER,cached.buffer);
    gl.enableVertexAttribArray(this.position);gl.vertexAttribPointer(this.position,3,gl.FLOAT,false,cached.stride,0);
    const colored=item?.kind==="cloud" && (name==="obstacles" || name==="fusion_obstacles");
    if(colored){gl.enableVertexAttribArray(this.color);gl.vertexAttribPointer(this.color,3,gl.UNSIGNED_BYTE,true,16,12);}
    else{gl.disableVertexAttribArray(this.color);gl.vertexAttrib3f(this.color,1,1,1);}
    gl.uniformMatrix4fv(this.locations.mvp,false,matrix);gl.uniform3fv(this.locations.color,color);
    gl.uniform1f(this.locations.vertex_color,colored?1:0);gl.uniform1f(this.locations.alpha,alpha);
    gl.uniform1f(this.locations.size,this.pointSize*Math.min(devicePixelRatio,2));
    const shifts=["path","dashed"].includes(item?.kind)?[[0,0],[1,0],[-1,0],[0,1],[0,-1]]:[[0,0]];
    for(const [x,y] of shifts){
      gl.uniform2f(this.locations.shift,2*x/this.viewportWidth,2*y/this.viewportHeight);
      gl.drawArrays(item?.kind==="cloud"?gl.POINTS:item?.kind==="path"?gl.LINE_STRIP:gl.LINES,first,cached.count-first);
    }
  }
  render() {
    if (localizationMode()) this.syncLocalizationReference();
    const gl=this.gl,c=this.canvas,ratio=Math.min(devicePixelRatio,2),w=Math.round(c.clientWidth*ratio),h=Math.round(c.clientHeight*ratio);
    if(c.width!==w || c.height!==h){c.width=w;c.height=h;}
    if (!w || !h) return;
    gl.clearColor(.062,.09,.13,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.useProgram(this.program);
    const matrix = multiply(perspective(w/h),viewMatrix(this.eye(),this.target));
    const {messages, pointCount, visible} = this.renderView(matrix, [0,0,w,h]);
    const message=visible?Array.from(new Set(messages)).join("；"):"等待当前模式的真实数据";
    el("scene-message").textContent=message;el("scene-message").style.display=message?"block":"none";
    el("point-count").textContent=pointCount.toLocaleString()+" 点";
    el("frame-name").textContent=mode==="fusion"
      ? (fusionCameraView() ? "当前相机坐标 · 米" : "启动时的相机坐标 · 米")
      : this.frame().replace("_optical_frame","")+(mode==="obstacles"?" → 前/左/上":"");
  }
  renderView(matrix, viewport) {
    this.gl.viewport(...viewport);
    [, , this.viewportWidth,this.viewportHeight]=viewport;
    this.draw("grid",null,matrix,[.19,.25,.34],.5);
    this.draw("x",null,matrix,[1,.25,.22]);this.draw("y",null,matrix,[.2,.85,.35]);this.draw("z",null,matrix,[.25,.5,1]);
    const messages=[];let pointCount=0,visible=0;
    for(const [name,color] of this.items()){
      const item=this.sceneItem(name),meta=localizationMode()?item:state?.assets?.[name];
      if(!item || !meta)continue;
      const transform=this.itemTransform(item);
      if(!transform){messages.push(name+" 坐标系不匹配");continue;}
      const isHistory=item.kind==="path" && name!=="fusion_path";
      const isMap=name==="simulation_map";
      // Planned paths are snapshots, not new measurements. Keep them with an explicit
      // warning when old; current obstacle clouds and poses expire after two seconds.
      if(!isHistory && !isMap && name!=="fusion_path" && !current(meta)){messages.push("数据已过期");continue;}
      // A continuous fade avoids flashing when frame age jitters around 500 ms.
      const alpha=isHistory || isMap || name==="fusion_path"?1:Math.max(.2,1-Math.max(0,age(meta)-500)/1900);
      if (isHistory && localizationMode() && !metric("localization")?.valid)
        messages.push("定位已失效 · 保留失效前的轨迹");
      else if(isHistory && age(meta)>2000)messages.push("轨迹为上次输出，未更新");
      if(item.kind==="pose" || item.kind==="odom"){
        const pm=multiply(matrix,poseMatrix(item.position,item.quaternion));
        this.draw("x",null,pm,[1,.25,.22],alpha);this.draw("y",null,pm,[.2,.85,.35],alpha);this.draw("z",null,pm,[.25,.5,1],alpha);
      } else if (name==="fusion_path") {
        if (item.kind === "dashed") {
          // These are the exact line endpoints and color sent to board-side RViz.
          this.draw(name,item,multiply(matrix,transform),item.color,item.alpha);
          visible++;
          continue;
        }
        if (this.dashedSource !== item.bytes) {
          this.dashedSource = item.bytes;
          this.dashedRoute = dashedPath(item);
        }
        if (!this.dashedRoute.count) {
          messages.push("规划器输出保持位置");
          continue;
        }
        const first = firstFutureVertex(this.dashedRoute, age(item));
        if (first >= this.dashedRoute.count) continue;
        this.draw(name,this.dashedRoute,multiply(matrix,transform),color,alpha,first);
      } else this.draw(name,item,multiply(matrix,transform),color,alpha);
      if(item.kind==="cloud")pointCount+=item.count;
      visible++;
      if(!current(meta,500) && !isHistory && !isMap && name!=="fusion_path")messages.push("显示带原时间戳的延迟帧");
    }
    return {messages,pointCount,visible};
  }
}

let scene;
try { scene=new Scene(el("cloud")); }
catch(error){el("scene-message").textContent=error.message;}
scene?.preset("orbit");
function selectGoal(enabled) {
  pickingGoal = enabled;
  el("pick-goal").setAttribute("aria-pressed", String(enabled));
  css(el("scene"), "pick-goal", enabled);
}
el("pick-goal").addEventListener("click", () => {
  selectGoal(!pickingGoal);
  if (pickingGoal) scene?.preset("top");
  el("goal-message").hidden = !pickingGoal;
  el("goal-message").textContent = "在视图里点击目标位置。规划高度为 1 米。";
});
el("cloud").addEventListener("click", async (event) => {
  if (!scene || mode !== "fusion" || !pickingGoal) return;
  const pose = metric("localization");
  if (!pose?.origin_in_global || fusionCameraView()) return;
  const rect = scene.canvas.getBoundingClientRect();
  if (!rect.width || !rect.height) return;
  const x = 2*(event.clientX-rect.left)/rect.width-1;
  const y = 1-2*(event.clientY-rect.top)/rect.height;
  const point = scene.pickGoal(x, y, rect.width/rect.height, pose.origin_in_global);
  if (!point) {
    el("goal-message").textContent = "这个视角没有对准目标高度，请切到俯视后再选点。";
    return;
  }
  const goal = {
    forward_m: point[0],
    left_m: point[1],
    reference_stamp: pose.reference_stamp,
  };
  selectGoal(false);
  el("goal-message").textContent = "正在提交规划目标…";
  try {
    const response = await fetch("/api/fusion/goal", {
      method:"POST", signal:AbortSignal.timeout(3000),
      headers:{"Content-Type":"application/json"}, body:JSON.stringify(goal),
    });
    const result = await response.json();
    el("goal-message").textContent = result.message;
  } catch (error) {
    el("goal-message").textContent = "目标提交失败 " + error.message;
  }
});
document.querySelectorAll("[data-view]").forEach((b)=>b.addEventListener("click",()=>scene?.preset(b.dataset.view)));
el("fit").addEventListener("click",()=>scene?.fit());
el("point-size").addEventListener("input",(e)=>{if(scene)scene.pointSize=Number(e.target.value);});
document.querySelectorAll("[data-service]").forEach((button)=>button.addEventListener("click",async()=>{
  if(button.dataset.service==="reference/reset" && !confirm("重设摄像机观察原点并清除显示轨迹？已有采样报告保留。"))return;
  if(button.dataset.service==="stationary/start" && !confirm("请先固定相机。现在开始静止漂移采样？"))return;
  button.disabled=true;
  try{
    const response=await fetch("/api/"+button.dataset.service,{method:"POST",signal:AbortSignal.timeout(3000)});
    const result=await response.json();alert(result.message || (result.success?"操作完成":"操作失败"));
  }catch(error){alert("服务调用失败："+error.message);}finally{button.disabled=false;}
}));
const drawInterval=1000/30;
let lastUi=0, lastDraw=performance.now()-drawInterval;
function animation(now){
  if(now-lastUi>200){inspector();lastUi=now;}
  if(scene && now-lastDraw>=drawInterval){
    scene.render();
    renders++;
    lastDraw=now-(now-lastDraw)%drawInterval;
  }
  requestAnimationFrame(animation);
}
requestAnimationFrame(animation);
poll();
