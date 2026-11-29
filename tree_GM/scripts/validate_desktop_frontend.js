/* Exercise the shipped frontend with ROS-shaped packets and a WebGL call recorder.
 * Does not claim to validate a physical GPU or live sensor accuracy. */
"use strict";
const fs=require("fs"),vm=require("vm"),assert=require("assert"),path=require("path");
const root=path.resolve(__dirname,"..");
let nextBuffer=0;
const draws=[],viewports=[],buffers=new Map(),uniforms={},attributes={};
const gl={
  VERTEX_SHADER:1,FRAGMENT_SHADER:2,COMPILE_STATUS:3,LINK_STATUS:4,ARRAY_BUFFER:5,
  STATIC_DRAW:6,DYNAMIC_DRAW:7,DEPTH_TEST:8,BLEND:9,SRC_ALPHA:10,ONE_MINUS_SRC_ALPHA:11,
  FLOAT:12,UNSIGNED_BYTE:13,POINTS:14,LINE_STRIP:15,LINES:16,COLOR_BUFFER_BIT:32,DEPTH_BUFFER_BIT:64,
  createShader:()=>({}),shaderSource:()=>{},compileShader:()=>{},getShaderParameter:()=>true,
  createProgram:()=>({}),attachShader:()=>{},linkProgram:()=>{},getProgramParameter:()=>true,
  getUniformLocation:(_p,name)=>name,getAttribLocation:(_p,name)=>name==="a_position"?0:1,
  createBuffer:()=>++nextBuffer,bindBuffer(_target,buffer){this.bound=buffer;},
  bufferData(_target,bytes){buffers.set(this.bound,new Uint8Array(bytes.buffer,bytes.byteOffset,bytes.byteLength).slice());},
  enable:()=>{},blendFunc:()=>{},enableVertexAttribArray:()=>{},disableVertexAttribArray:()=>{},
  vertexAttribPointer(index,size,type,normalized,stride,offset){attributes[index]={size,type,normalized,stride,offset};},
  vertexAttrib3f:()=>{},uniformMatrix4fv(_location,_transpose,value){uniforms.matrix=Array.from(value);},
  uniform3fv(location,value){uniforms[location]=Array.from(value);},uniform2f:()=>{},uniform1f(location,value){uniforms[location]=value;},
  drawArrays(type,first,count){draws.push({type,first,count,buffer:this.bound,uniforms:{...uniforms},attributes:structuredClone(attributes)});},
  viewport(...viewport){viewports.push(viewport);},clearColor:()=>{},clear:()=>{},useProgram:()=>{},
};
class Element{
  constructor(){this.style={};this.classList={toggle:()=>{}};this.dataset={};this.clientWidth=800;this.clientHeight=500;this.value="3";}
  addEventListener(){}
  setAttribute(){}
  getContext(){return gl;}
}
const elements=new Map();
const document={hidden:false,getElementById(id){if(!elements.has(id))elements.set(id,new Element());return elements.get(id);},querySelectorAll:()=>[]};
const context=vm.createContext({
  document,console,TextDecoder,Uint8Array,Float32Array,DataView,ArrayBuffer,Map,Set,URLSearchParams,
  performance:{now:()=>1000},devicePixelRatio:1,AbortSignal:{timeout:()=>({})},
  URL:{createObjectURL:()=>"",revokeObjectURL:()=>{}},Blob:class{},
  fetch:()=>new Promise(()=>{}),requestAnimationFrame:()=>{},setTimeout,
  confirm:()=>false,alert:()=>{}
});
const source=fs.readFileSync(path.join(root,"web/desktop/view.js"),"utf8");
vm.runInContext(source,context);
function evaluate(code){return vm.runInContext(code,context);}
const checks=[];
assert.equal(evaluate("mode"), "fusion");
const html=fs.readFileSync(path.join(root,"web/desktop/index.html"),"utf8");
assert(!html.includes("data-mode="));
checks.push("The page opens one combined localization and avoidance view without mode tabs");
evaluate('mode="obstacles"');
const raw=new ArrayBuffer(32),bytes=new DataView(raw);
for(const [i,value] of [1,2,3].entries())bytes.setFloat32(i*4,value,true);
bytes.setUint32(12,0x12ABEF,true);
for(const [i,value] of [-1,.5,2].entries())bytes.setFloat32(16+i*4,value,true);
bytes.setUint32(28,0xFF2010,true);
const metadata={sequence:1,server_ros_time:100.49,metrics:{depth:{value:{stamp:100,state:"valid",raw_valid_fraction:.8,in_range_fraction:.6,filtered_fraction:.5}}},
  errors:{},assets:{obstacles:{version:1,kind:"cloud",count:2,stride:16,frame:"oak_right_camera_optical_frame",stamp:100,offset:0,length:32,age_at_receive_ms:490}}};
function packet(meta,data=raw){
  const header=Buffer.from(JSON.stringify(meta)),out=new ArrayBuffer(4+header.length+data.byteLength),view=new DataView(out);
  view.setUint32(0,header.length,true);new Uint8Array(out,4,header.length).set(header);
  new Uint8Array(out,4+header.length).set(new Uint8Array(data));return out;
}
context.packet=packet(metadata);
evaluate("unpack(packet); scene.render(); inspector();");
let cloudDraw=draws.find(d=>d.type===gl.POINTS);
assert(cloudDraw && cloudDraw.count===2);
assert.deepStrictEqual([...buffers.get(cloudDraw.buffer)],[...new Uint8Array(raw)]);
assert.deepStrictEqual(cloudDraw.attributes[1],{size:3,type:gl.UNSIGNED_BYTE,normalized:true,stride:16,offset:12});
assert.equal(cloudDraw.uniforms.u_vertex_color,1);
assert(elements.get("depth-coverage").textContent.includes("显示范围内 60% · 超出范围 20% · 无测距 20%"));
evaluate("state.metrics.depth.value.display_range_m=[.22,6]; inspector();");
assert.equal(elements.get("depth-far").textContent, "远 6.0 m");
checks.push("Full shipped frontend decodes exact XYZ/RGB packet and submits unchanged bytes to GPU");
const optical=Array.from(evaluate("optical"));
const mapped=[0,1,2].map(r=>optical[r]*1+optical[4+r]*2+optical[8+r]*3);
assert.deepStrictEqual(mapped,[3,-1,-2]);
assert(cloudDraw.uniforms.matrix.every(Number.isFinite));
checks.push("Optical right/down/forward converts to camera forward/left/up without calibration distortion");
draws.length=0;
evaluate("state.server_ros_time=100.525; scene.render(); inspector();");
cloudDraw=draws.find(d=>d.type===gl.POINTS);
assert(cloudDraw && cloudDraw.uniforms.u_alpha>.98);
assert(elements.get("notice").textContent.includes("延迟"));
checks.push("525 ms measurements keep geometry with a warning and continuous fade, not flashing");
draws.length=0;
evaluate("state.server_ros_time=102.1; scene.render(); inspector();");
assert(!draws.some(d=>d.type===gl.POINTS));
assert(elements.get("scene-message").textContent.includes("等待"));
checks.push("Expired obstacle geometry is not drawn");
evaluate("state.server_ros_time=100.2; assets.get('obstacles').frame='wrong_frame';");
draws.length=0;evaluate("scene.render()");
assert(!draws.some(d=>d.type===gl.POINTS));
checks.push("Frame-mismatched point cloud is rejected");
assert.throws(()=>{context.packet=new ArrayBuffer(3);evaluate("unpack(packet)");});
checks.push("Truncated packet is rejected");
evaluate(`
  mode = "localization";
  state.metrics.localization = {value: {
    stamp: 100, valid: true, position_start_m: [1, 0, 0],
    attitude_offset_deg: {heading_deg: -45, elevation_deg: 15, roll_deg: null, total_deg: 47}
  }};
  inspector();
`);
assert(elements.get("pose-metrics").innerHTML.includes("右转 45.00°"));
assert(elements.get("pose-metrics").innerHTML.includes("抬头 15.00°"));
assert(elements.get("pose-metrics").innerHTML.includes("侧倾 —"));
evaluate(`
  Object.assign(state.metrics.localization.value, {valid: false, message: "定位跳变，请重启定位"});
  inspector();
`);
assert(elements.get("pose-metrics").innerHTML.includes("定位跳变"));
assert(!elements.get("pose-metrics").innerHTML.includes("45.00"));
checks.push("Localization labels signed camera angles and hides live readings after estimate rejection");
evaluate(`
  state.metrics.visual_quality = {value: {
    stamp: 100.2, state: "weak", near_matches: 43, stable_near_matches: 15, near_cells: 4, median_range_m: 6.93
  }};
  inspector();
`);
assert(elements.get("notice").textContent.includes("参照不足"));
assert(elements.get("health").innerHTML.includes("4 / 16 格"));
evaluate(`
  Object.assign(state.metrics.visual_quality.value,{
    state:"too_close", reference_range_m:[0.4,4], too_close_matches:68, near_matches:0
  });
  inspector();
`);
assert(elements.get("notice").textContent.includes("请后退"));
assert(elements.get("health").innerHTML.includes("0.4～4 米"));
evaluate('state.metrics.visual_quality.value.state="too_far"; inspector();');
assert(elements.get("notice").textContent.includes("位于远处"));
assert(!elements.get("notice").textContent.includes("请后退"));
evaluate("state.metrics.visual_quality.value.stamp=99; inspector();");
assert(!elements.get("notice").textContent.includes("位于远处"));
assert(elements.get("health").innerHTML.includes("数据已过期"));
checks.push("Visual-quality warnings and counts use current stereo data and expire with its timestamp");

function localizationFrame({session, sequence, start, stamp, pathStamp, valid = true}) {
  const geometry = new Float32Array([0, 0, 0, 4, 0, 0]);
  context.packet = packet({session, sequence, server_ros_time: 103, errors: {},
    metrics: {localization: {value: {reference_stamp: start, stamp, valid,
      position_start_m: [0, 0, 0], orientation_start_xyzw: [0, 0, 0, 1]}}},
    assets: {localization_path: {version: sequence, kind: "path", count: 2, stride: 12,
      frame: "localization_origin", stamp: pathStamp, offset: 0, length: geometry.byteLength}}
  }, geometry.buffer);
  draws.length = 0;
  evaluate("unpack(packet); scene.render()");
  return draws.some(d => d.type === gl.LINE_STRIP);
}
assert(localizationFrame({session: "first", sequence: 2, start: 99, stamp: 100, pathStamp: 100}));
evaluate("scene.fit()");
assert.equal(evaluate("scene.target[0]"), 2);
assert(localizationFrame({session: "first", sequence: 3, start: 99, stamp: 100, pathStamp: 103}));
assert.equal(evaluate("scene.localizationPath.stamp"), 100);
assert(!localizationFrame({session: "first", sequence: 4, start: null, pathStamp: 100, valid: false}));
assert.equal(evaluate("scene.target[0]"), 0);
assert(!localizationFrame({session: "first", sequence: 5, start: 102.9, stamp: 103, pathStamp: 100}));
assert(localizationFrame({session: "first", sequence: 6, start: 102.9, stamp: 103, pathStamp: 103}));
assert(localizationFrame({session: "first", sequence: 7, start: 102.9, stamp: 103, pathStamp: 104, valid: false}));
assert.equal(evaluate("scene.localizationPath.stamp"), 103);
assert(elements.get("scene-message").textContent.includes("保留失效前的轨迹"));
evaluate("scene.fit()");
assert.equal(evaluate("scene.target[0]"), 2);
assert(localizationFrame({session: "second", sequence: 7, start: 102.9, stamp: 103, pathStamp: 103}));
assert.equal(evaluate("scene.target[0]"), 0);
assert(!evaluate("assets.has('obstacles')"));
checks.push("Localization resets the view with its reference, excludes paths from other origins and preserves fault history");

const fusionData = new Float32Array([9, 9, 9, 0, 2, 4, 1, 0, 2, 3, 1, 2, 4, 1]);
context.packet = packet({
  session: "second", sequence: 8, server_ros_time: 103.2, errors: {},
  metrics: {localization: {value: {valid: true, stamp: 103.1, reference_stamp: 102.9,
    origin_in_global: {position: [2,3,1], quaternion: [0,0,Math.SQRT1_2,Math.SQRT1_2]},
    position_start_m: [0,0,0], orientation_start_xyzw: [0,0,0,1]}}},
  assets: {
    fusion_cloud: {version: 8, kind: "cloud", count: 1, stride: 16,
      frame: "global", stamp: 103.1},
    fusion_obstacles: {version: 8, kind: "cloud", count: 1, stride: 16,
      frame: "global", stamp: 103.1, offset: 16, length: 16},
    fusion_path: {version: 8, kind: "path", count: 2, stride: 12,
      frame: "global", stamp: 100, end_stamp: 110, offset: 32, length: 24},
  },
}, fusionData.buffer);
draws.length=0;viewports.length=0;
evaluate('mode="fusion"; unpack(packet); scene.render();');
assert.deepStrictEqual(viewports, [[0,0,800,500]]);
assert(!evaluate("assets.has('fusion_cloud')"));
assert.equal(draws.filter(d=>d.type===gl.POINTS && d.uniforms.u_color.join() === "1,0.22,0.2").length, 1);
const red = draws.find(d=>d.type===gl.POINTS);
assert.deepStrictEqual([...new Float32Array(buffers.get(red.buffer).buffer)], [2,4,1,0]);
assert.equal(red.uniforms.u_vertex_color, 1);
const green = draws.filter(d=>d.uniforms.u_color.join() === "0.32,1,0.35");
assert(green.length && green.every(d=>d.type===gl.LINES));
const segment = new Float32Array(buffers.get(green[0].buffer).buffer);
assert(Math.abs(segment[4]-3.16)<1e-6 && Math.abs(segment[7]-3.26)<1e-6);
assert(green.every(d=>d.first === 4)); // The 0.00 m and 0.26 m dashes have started.
assert.equal(evaluate("firstFutureVertex(scene.dashedRoute, 5300)"), 6);
evaluate("assets.get('fusion_path').route_state=state.assets.fusion_path.route_state='hold';");
assert(!evaluate("fusionRoute()"));
assert(evaluate("fusionRouteStatus()").includes("保持位置"));
evaluate("assets.get('fusion_path').route_state=state.assets.fusion_path.route_state='cleared'; assets.get('fusion_path').count=0;");
assert(!evaluate("fusionRoute()"));
assert(evaluate("fusionRouteStatus()").includes("撤销"));
evaluate(`assets.get('fusion_path').route_state=state.assets.fusion_path.route_state='moving'; assets.get('fusion_path').count=2;
  state.metrics.fusion_goal={value:{stamp:102}}`);
assert(!evaluate("fusionRoute()"));
assert(evaluate("fusionRouteStatus()").includes("目标已发出"));
evaluate("delete state.metrics.fusion_goal;");
const originTransform = Array.from(evaluate("globalToOrigin(metric('localization').origin_in_global)"));
const point = [2,4,1,1];
assert.deepStrictEqual([0,1,2].map(row=>Math.round(point.reduce((v,p,col)=>v+p*originTransform[row+4*col],0))), [1,0,0]);
draws.length=0;
evaluate(`Object.assign(state.metrics.localization.value, {fusion_ready:false,
    fusion_block_reason:"近处双目参照持续丢失"}); scene.render(); inspector();`);
assert(!draws.some(d=>d.type===gl.POINTS || d.uniforms.u_color.join() === "0.32,1,0.35"));
assert(elements.get("notice").textContent.includes("近处双目参照持续丢失"));
draws.length=0;
evaluate("state.metrics.localization.value.fusion_ready=true;");
evaluate("state.metrics.localization.value.valid=false; scene.render();");
assert(!draws.some(d=>d.type===gl.POINTS || d.uniforms.u_color.join() === "0.32,1,0.35"));
evaluate("state.metrics.localization.value.valid=true; assets.get('fusion_path').end_stamp=103.19;");
assert(!evaluate("fusionRoute()"));
checks.push("The single orbit view draws remaining dashes and clears them on new goals, hold, withdrawal or expiry");
const picked = evaluate(`(() => {
  scene.preset('top');
  const angle = Math.PI/8;
  const origin = {position:[2,3,.4],quaternion:[0,Math.sin(angle/2),0,Math.cos(angle/2)]};
  const p = scene.pickGoal(.15,-.2,1.6,origin);
  const basis = poseMatrix(origin.position,origin.quaternion);
  return basis[2]*p[0]+basis[6]*p[1]+basis[10]*p[2]+basis[14];
})()`);
assert(Math.abs(picked-1)<1e-8);
checks.push("Picking a goal in the single view intersects the original planning height even when the camera origin is tilted");

context.rawCameraCloud = raw;
evaluate(`assets.set('obstacles', {
  version: 9,kind: 'cloud',count: 2,stride: 16,frame: 'oak_right_camera_optical_frame',
  stamp: 103.1,bytes: rawCameraCloud
});
state.metrics.localization.value.valid=false;
state.metrics.localization.value.message='定位跳变';
assets.get('fusion_path').end_stamp=110;
assets.set('localization_path', {
  kind:'path',count:2,stride:12,frame:'localization_origin',stamp:103.1,
  bytes:new Float32Array([0,0,0,1,0,0]).buffer
});`);
draws.length=0;
evaluate("scene.render(); inspector();");
assert(draws.some(d => d.type === gl.LINE_STRIP));
assert(!draws.some(d => d.type === gl.POINTS));
assert(!draws.some(d => d.uniforms.u_color.join() === "0.32,1,0.35"));
assert(elements.get("frame-name").textContent.includes("启动时的相机坐标"));
assert(elements.get("notice").textContent.includes("定位跳变"));
assert(elements.get("notice").textContent.includes("绿色通路暂停"));
assert(elements.get("scene-message").textContent.includes("保留失效前的轨迹"));

draws.length=0;
evaluate(`state.metrics.localization.value.valid=true;
  state.metrics.localization.value.fusion_ready=false;
  scene.target=[2,3,4]; scene.render(); inspector();`);
assert(draws.some(d => d.type === gl.LINE_STRIP));
assert.equal(evaluate("scene.target.join()"), "2,3,4");
assert(!draws.some(d => d.type === gl.POINTS || d.uniforms.u_color.join() === "0.32,1,0.35"));
assert(elements.get("notice").textContent.includes("绿色通路等待规划输入"));
checks.push("Fusion preserves localization history and the viewpoint when planning inputs stop or localization fails");

draws.length=0;
evaluate("state.metrics.localization.value.fusion_ready=true; scene.render(); inspector();");
assert(elements.get("frame-name").textContent.includes("启动时的相机坐标"));
assert(draws.some(d => d.uniforms.u_color.join() === "0.32,1,0.35"));
assert(!draws.some(d => d.type === gl.POINTS && buffers.get(d.buffer).byteLength === raw.byteLength));

draws.length=0;
evaluate(`state.metrics.localization.value.reference_stamp=null;
  state.metrics.localization.value.origin_in_global=null;
  state.metrics.localization.value.valid=false;
  scene.render(); inspector();`);
const localCloud = draws.filter(d => d.type === gl.POINTS);
assert.equal(localCloud.length, 1);
assert(localCloud.every(d => d.uniforms.u_vertex_color === 1 &&
  buffers.get(d.buffer).byteLength === raw.byteLength));
assert(!draws.some(d => d.type === gl.LINE_STRIP || d.uniforms.u_color.join() === "0.32,1,0.35"));
assert(elements.get("frame-name").textContent.includes("当前相机坐标"));
assert(elements.get("notice").textContent.includes("相机坐标下的实时点云"));
draws.length=0;
evaluate("state.metrics.localization.value.valid=false; state.server_ros_time=104.0; scene.render();");
assert(!draws.some(d => d.type === gl.POINTS));
checks.push("Before a reference exists, fusion shows fresh measured camera points without mixing coordinate frames");

const markerPoints = new Float32Array([2,3,1,2.16,3,1,2.26,3,1,2.42,3,1]);
context.packet = packet({session:"rviz", sequence:1,server_ros_time:110.1,errors:{},shared_fusion_display:true,
  metrics:{localization:{value:{valid:true,stamp:110,reference_stamp:100,
    origin_in_global:{position:[2,3,1],quaternion:[0,0,0,1]},
    position_start_m:[0,0,0],orientation_start_xyzw:[0,0,0,1]}}},
  assets:{fusion_cloud:{stamp:110,count:1},fusion_path:{stamp:109.9,end_stamp:110.5,route_state:"moving"},
    fusion_route:{kind:"dashed",stride:12,count:4,
    frame:"global",stamp:110,path_stamp:109.9,route_state:"live",color:[.25,1,.3],alpha:1,
    offset:0,length:markerPoints.byteLength}}
}, markerPoints.buffer);
draws.length=0;
evaluate('mode="fusion"; unpack(packet); scene.render(); inspector();');
const markerDraw=draws.find(d=>d.uniforms.u_color.join()==="0.25,1,0.3");
assert(markerDraw && markerDraw.type===gl.LINES && markerDraw.first===0 && markerDraw.count===4);
assert.deepStrictEqual([...buffers.get(markerDraw.buffer)], [...new Uint8Array(markerPoints.buffer)]);
evaluate(`state.assets.fusion_path={stamp:110.05,route_state:'cleared'};`);
assert(!evaluate('fusionRoute()'));
evaluate(`state.assets.fusion_path={stamp:110.06,end_stamp:115,route_state:'moving'};`);
assert(!evaluate('fusionRoute()'));
evaluate(`assets.get('fusion_route').path_stamp=110.06;`);
assert(evaluate('fusionRoute()'));
evaluate(`state.assets.fusion_path.end_stamp=110.09;`);
assert(!evaluate('fusionRoute()'));
evaluate(`state.assets.fusion_path.end_stamp=115; state.metrics.fusion_goal={value:{stamp:110.07}};`);
assert(!evaluate('fusionRoute()'));
evaluate(`delete state.metrics.fusion_goal;`);
draws.length=0;
evaluate(`Object.assign(assets.get('fusion_route'), {route_state:'elapsed',color:[.55,.60,.66],alpha:.65});
  scene.render(); inspector();`);
assert(draws.some(d=>d.uniforms.u_color.join()==="0.55,0.6,0.66" && d.uniforms.u_alpha===.65));
assert(elements.get('notice').textContent.includes('灰色虚线'));
draws.length=0;
evaluate(`Object.assign(assets.get('fusion_route'), {count:0,route_state:'cleared'}); scene.render();`);
assert(!draws.some(d=>d.uniforms.u_color.join()==="0.55,0.6,0.66"));
evaluate(`assets.delete('fusion_route'); assets.set('fusion_path', {
  kind:'path',count:2,stamp:110,end_stamp:120,frame:'global',stride:12,
  bytes:new Float32Array([0,0,0,1,0,0]).buffer
});`);
assert(!evaluate('fusionRoute()'));
checks.push("Windows renders the RViz geometry and stops showing old green on a replacement, withdrawal, new goal or expiry");

const result={scope:"Shipped JS execution with WebGL call recording; no live GPU claim",checks,actual_windows_gpu:"not yet verified"};
fs.writeFileSync(path.join(root,"output/avoidance/desktop-frontend-validation.json"),JSON.stringify(result,null,2)+"\n");
console.log(JSON.stringify(result,null,2));
