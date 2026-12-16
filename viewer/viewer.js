// Azure Kinect live viewer: plain WebGL2, no libraries, nothing fetched from the internet.
// Frames come from kinect_viewer.py as raw binary: depth uint16 (mm), optional IR uint16,
// optional colour NV12. Points are unprojected on the GPU with the device's per-pixel rays,
// and coloured from the colour image with the factory depth-to-colour calibration.
'use strict';

const W = 640, H = 576, CW = 1280, CH = 720;
const $ = (id) => document.getElementById(id);
const canvas = $('gl');
const gl = canvas.getContext('webgl2', { antialias: false, alpha: false, preserveDrawingBuffer: false });
if (!gl) { document.body.innerHTML = '<p style="padding:20px">This page needs WebGL2.</p>'; throw new Error('no webgl2'); }

// ---------------------------------------------------------------- shaders
const COMMON = `#version 300 es
precision highp float; precision highp int; precision highp usampler2D;
uniform usampler2D uDepth; uniform usampler2D uIr; uniform sampler2D uY; uniform sampler2D uUV;
uniform float uNear, uFar, uIrMax;
// depth colormap: near = warm, far = cool (piecewise linear, own stops)
vec3 cmap(float t) {
  t = clamp(t, 0., 1.);
  const vec3 c0 = vec3(0.95, 0.20, 0.15), c1 = vec3(1.00, 0.70, 0.10), c2 = vec3(0.45, 0.90, 0.30),
             c3 = vec3(0.15, 0.80, 0.90), c4 = vec3(0.20, 0.35, 0.95), c5 = vec3(0.45, 0.20, 0.65);
  float s = t * 5.;
  if (s < 1.) return mix(c0, c1, s);
  if (s < 2.) return mix(c1, c2, s - 1.);
  if (s < 3.) return mix(c2, c3, s - 2.);
  if (s < 4.) return mix(c3, c4, s - 3.);
  return mix(c4, c5, s - 4.);
}
float irv(float v) { return sqrt(clamp(v / uIrMax, 0., 1.)); }
// NV12, video range, BT.709 (what AVFoundation delivers for 720p)
vec3 nv12(vec2 tc) {
  float y = (textureLod(uY, tc, 0.).r * 255. - 16.) / 219.;
  vec2 c = (textureLod(uUV, tc, 0.).rg * 255. - 128.) / 224.;
  return clamp(vec3(y + 1.5748 * c.y, y - 0.1873 * c.x - 0.4681 * c.y, y + 1.8556 * c.x), 0., 1.);
}
`;

// shared by the occlusion pass and the point pass
const PROJ = COMMON + `
uniform sampler2D uRays;
uniform mat3 uR; uniform vec3 uT; uniform vec4 uCK, uCD1, uCD2; uniform vec2 uCSize;
const float ZMAX = 20000.;                         // mm, range of the occlusion depth buffer
// depth-camera pixel -> point (mm, camera frame: x right, y down, z forward); false if no depth or clipped
bool pointAt(int id, out vec3 p, out ivec2 px) {
  px = ivec2(id % ${W}, id / ${W});
  float d = float(texelFetch(uDepth, px, 0).r);
  vec2 ray = texelFetch(uRays, px, 0).rg;
  p = vec3(ray * d, d);
  return !(d <= 0. || d < uNear || d > uFar || abs(ray.x) > 100.);
}
// depth-camera point -> colour texture coordinate (0..1) and colour-camera Z (mm), with the factory
// Brown-Conrady rational model as in the Azure Kinect SDK; false outside the colour image
bool toColor(vec3 p, out vec2 tc, out float zc) {
  vec3 c = uR * p + uT;
  zc = c.z;
  if (c.z <= 0.) return false;
  vec2 xy = c.xy / c.z;
  float r2 = dot(xy, xy);
  if (r2 > 2.89) return false;                     // the SDK's default metric radius, 1.7
  float a = 1. + r2 * (uCD1.x + r2 * (uCD1.y + r2 * uCD1.z));
  float b = 1. + r2 * (uCD1.w + r2 * (uCD2.x + r2 * uCD2.y));
  float k = b != 0. ? a / b : 1.;
  float p1 = uCD2.z, p2 = uCD2.w;
  vec2 xd = vec2(xy.x * k + 2. * p1 * xy.x * xy.y + p2 * (r2 + 2. * xy.x * xy.x),
                 xy.y * k + 2. * p2 * xy.x * xy.y + p1 * (r2 + 2. * xy.y * xy.y));
  tc = (xd * uCK.xy + uCK.zw + 0.5) / uCSize;
  return tc.x >= 0. && tc.x <= 1. && tc.y >= 0. && tc.y <= 1.;
}
`;

// pass 1 (RGB mode): splat every point into a depth buffer seen from the colour camera
const OCC_VS = PROJ + `
uniform float uOccSize;
void main() {
  vec3 p; ivec2 px; vec2 tc; float zc;
  if (!pointAt(gl_VertexID, p, px) || !toColor(p, tc, zc)) { gl_Position = vec4(2., 2., 2., 1.); gl_PointSize = 1.; return; }
  gl_Position = vec4(tc * 2. - 1., clamp(zc / ZMAX, 0., 1.) * 2. - 1., 1.);   // texel row = tc.y, as sampled below
  gl_PointSize = uOccSize;
}`;
const OCC_FS = `#version 300 es
precision mediump float; out vec4 o; void main() { o = vec4(1.); }`;

// pass 2: the point cloud
const POINT_VS = PROJ + `
uniform mat4 uMVP; uniform float uSize; uniform int uMode, uHaveColor;
uniform highp sampler2D uOcc;
out vec3 vColor;
void main() {
  vec3 p; ivec2 px;
  if (!pointAt(gl_VertexID, p, px)) { gl_Position = vec4(2., 2., 2., 1.); gl_PointSize = 1.; vColor = vec3(0.); return; }
  gl_Position = uMVP * vec4(p.x * 0.001, -p.y * 0.001, -p.z * 0.001, 1.);   // view: y up, looking down -z
  gl_PointSize = uSize;
  if (uMode == 0) vColor = cmap((p.z - uNear) / max(uFar - uNear, 1.));
  else if (uMode == 1) vColor = vec3(irv(float(texelFetch(uIr, px, 0).r)));
  else if (uMode == 2) {
    vec2 tc; float zc;
    vColor = vec3(0.3);                              // not seen by the colour camera
    if (uHaveColor == 1 && toColor(p, tc, zc)) {
      float front = textureLod(uOcc, tc, 0.).r * ZMAX;   // nearest surface the colour camera sees there
      if (zc <= front + 20. + 0.02 * zc) vColor = nv12(tc);
      else vColor = vec3(0.22, 0.2, 0.26);           // hidden from the colour camera (occluded)
    }
  } else vColor = vec3(0.92);
}`;

const POINT_FS = `#version 300 es
precision mediump float;
in vec3 vColor; uniform int uRound; out vec4 o;
void main() {
  if (uRound == 1 && length(gl_PointCoord - 0.5) > 0.5) discard;
  o = vec4(vColor, 1.);
}`;

const LINE_VS = `#version 300 es
in vec3 aPos; in vec3 aCol; uniform mat4 uMVP; out vec3 vColor;
void main() { gl_Position = uMVP * vec4(aPos, 1.); vColor = aCol; }`;
const LINE_FS = `#version 300 es
precision mediump float; in vec3 vColor; out vec4 o; void main() { o = vec4(vColor, 1.); }`;

const IMG_VS = `#version 300 es
in vec2 aPos; out vec2 vUV;
void main() { vUV = vec2(aPos.x * 0.5 + 0.5, 0.5 - aPos.y * 0.5); gl_Position = vec4(aPos, 0., 1.); }`;
const IMG_FS = COMMON + `
in vec2 vUV; uniform int uKind, uHaveColor; out vec4 o;
void main() {
  if (uKind == 2) { o = vec4(uHaveColor == 1 ? nv12(vUV) : vec3(0.08), 1.); return; }
  ivec2 px = clamp(ivec2(vUV * vec2(${W}., ${H}.)), ivec2(0), ivec2(${W - 1}, ${H - 1}));
  if (uKind == 0) {
    float d = float(texelFetch(uDepth, px, 0).r);
    vec3 c = d <= 0. ? vec3(0.) : cmap((d - uNear) / max(uFar - uNear, 1.));
    if (d > 0. && (d < uNear || d > uFar)) c *= 0.35;
    o = vec4(c, 1.);
  } else o = vec4(vec3(irv(float(texelFetch(uIr, px, 0).r))), 1.);
}`;

function compile(vs, fs) {
  const p = gl.createProgram();
  for (const [type, src] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs]]) {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    gl.attachShader(p, s);
  }
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
  const u = {};
  const n = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS);
  for (let i = 0; i < n; i++) { const name = gl.getActiveUniform(p, i).name; u[name] = gl.getUniformLocation(p, name); }
  return { p, u };
}
const progPts = compile(POINT_VS, POINT_FS);
const progLine = compile(LINE_VS, LINE_FS);
const progImg = compile(IMG_VS, IMG_FS);
const progOcc = compile(OCC_VS, OCC_FS);

// ---------------------------------------------------------------- textures
function tex(unit, ifmt, w, h, fmt, type, filter) {
  const t = gl.createTexture();
  gl.activeTexture(gl.TEXTURE0 + unit);
  gl.bindTexture(gl.TEXTURE_2D, t);
  gl.texStorage2D(gl.TEXTURE_2D, 1, ifmt, w, h);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, filter);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, filter);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  return { t, unit, w, h, fmt, type };
}
function upload(T, data) {
  gl.activeTexture(gl.TEXTURE0 + T.unit);
  gl.bindTexture(gl.TEXTURE_2D, T.t);
  gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, T.w, T.h, T.fmt, T.type, data);
}
gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
const texDepth = tex(0, gl.R16UI, W, H, gl.RED_INTEGER, gl.UNSIGNED_SHORT, gl.NEAREST);
const texIr = tex(1, gl.R16UI, W, H, gl.RED_INTEGER, gl.UNSIGNED_SHORT, gl.NEAREST);
const texRays = tex(2, gl.RG32F, W, H, gl.RG, gl.FLOAT, gl.NEAREST);
const texY = tex(3, gl.R8, CW, CH, gl.RED, gl.UNSIGNED_BYTE, gl.LINEAR);
const texUV = tex(4, gl.RG8, CW / 2, CH / 2, gl.RG, gl.UNSIGNED_BYTE, gl.LINEAR);
upload(texDepth, new Uint16Array(W * H));
upload(texIr, new Uint16Array(W * H));

// occlusion depth buffer at half the colour resolution
const OW = CW / 2, OH = CH / 2;
const texOcc = tex(5, gl.DEPTH_COMPONENT32F, OW, OH, gl.DEPTH_COMPONENT, gl.FLOAT, gl.NEAREST);
const occFbo = gl.createFramebuffer();
gl.bindFramebuffer(gl.FRAMEBUFFER, occFbo);
gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, texOcc.t, 0);
gl.drawBuffers([gl.NONE]); gl.readBuffer(gl.NONE);
gl.bindFramebuffer(gl.FRAMEBUFFER, null);

const emptyVao = gl.createVertexArray();
const quadVao = gl.createVertexArray();
gl.bindVertexArray(quadVao);
gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]), gl.STATIC_DRAW);
gl.enableVertexAttribArray(gl.getAttribLocation(progImg.p, 'aPos'));
gl.vertexAttribPointer(gl.getAttribLocation(progImg.p, 'aPos'), 2, gl.FLOAT, false, 0, 0);
const lineVao = gl.createVertexArray();
let lineCount = 0;
gl.bindVertexArray(null);

// ---------------------------------------------------------------- math (column-major 4x4)
function mul(a, b) {
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
    let s = 0;
    for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
    o[c * 4 + r] = s;
  }
  return o;
}
function perspective(fovy, aspect, n, f) {
  const t = 1 / Math.tan(fovy / 2), o = new Float32Array(16);
  o[0] = t / aspect; o[5] = t; o[10] = (f + n) / (n - f); o[11] = -1; o[14] = 2 * f * n / (n - f);
  return o;
}
const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
function lookAt(eye, target, up) {
  const f = norm(sub3(target, eye)), s = norm(cross(f, up)), u = cross(s, f);
  return new Float32Array([s[0], u[0], -f[0], 0, s[1], u[1], -f[1], 0, s[2], u[2], -f[2], 0,
    -dot3(s, eye), -dot3(u, eye), dot3(f, eye), 1]);
}

// ---------------------------------------------------------------- state
const FOV = 55 * Math.PI / 180;
const cam = { target: [0, 0, -1.5], dist: 1.5, yaw: 0, pitch: 0 };
let homeDepth = 1.5, homeSet = false;
const S = {
  info: null, rays: null, seq: 0, gen: 0, paused: false, depth: null, ir: null, haveColor: false, haveIr: false,
  meta: null, dirty: true, irMax: 1000, gaps: 0, frames: 0, arrivals: [], ages: [], serverAges: [], draws: [],
  colorDt: [], state: '',
};
function setView(kind) {
  const T = homeDepth;
  cam.target = [0, 0, -T];
  if (kind === 'top') { cam.dist = T * 1.6; cam.yaw = 0; cam.pitch = 80 * Math.PI / 180; }
  else if (kind === 'side') { cam.dist = T * 1.6; cam.yaw = Math.PI / 2; cam.pitch = 10 * Math.PI / 180; }
  else { cam.dist = T * 1.3; cam.yaw = 0; cam.pitch = 0; }  // from just behind the camera, looking along its axis
  S.dirty = true;
}
function eye() {
  const cp = Math.cos(cam.pitch);
  return [cam.target[0] + cam.dist * Math.sin(cam.yaw) * cp, cam.target[1] + cam.dist * Math.sin(cam.pitch),
    cam.target[2] + cam.dist * Math.cos(cam.yaw) * cp];
}

// ---------------------------------------------------------------- UI
const ui = {
  cmode: $('cmode'), psize: $('psize'), near: $('near'), far: $('far'), irgain: $('irgain'), axes: $('axes'),
  layout: $('layout-sel'), showDepth: $('show-depth'), showIr: $('show-ir'), showColor: $('show-color'),
};
function syncLabels() {
  $('psize-v').textContent = ui.psize.value + ' px';
  $('near-v').textContent = (ui.near.value / 1000).toFixed(2) + ' m';
  $('far-v').textContent = (ui.far.value / 1000).toFixed(2) + ' m';
  $('irgain-v').textContent = '×' + Math.pow(2, +ui.irgain.value).toFixed(2);
  document.body.classList.toggle('only3d', ui.layout.value === 'only3d');
  document.body.classList.toggle('only2d', ui.layout.value === 'only2d');
  $('p-depth').classList.toggle('hidden', !ui.showDepth.checked);
  $('p-ir').classList.toggle('hidden', !ui.showIr.checked);
  $('p-color').classList.toggle('hidden', !ui.showColor.checked);
  S.dirty = true; S.occDirty = true;
}
// optional URL settings, e.g. ?color=rgb&layout=only3d&size=3&near=300&far=2500
{
  const q = new URLSearchParams(location.search);
  const modes = { depth: '0', ir: '1', rgb: '2', white: '3' };
  if (modes[q.get('color')]) ui.cmode.value = modes[q.get('color')];
  if (['both', 'only3d', 'only2d'].includes(q.get('layout'))) ui.layout.value = q.get('layout');
  for (const [k, el] of [['size', ui.psize], ['near', ui.near], ['far', ui.far]]) if (q.get(k)) el.value = q.get(k);
}
for (const el of Object.values(ui)) el.addEventListener('input', syncLabels);
ui.near.addEventListener('input', () => { if (+ui.near.value >= +ui.far.value) ui.far.value = +ui.near.value + 100; syncLabels(); });
ui.far.addEventListener('input', () => { if (+ui.far.value <= +ui.near.value) ui.near.value = Math.max(0, +ui.far.value - 100); syncLabels(); });
function togglePause() { S.paused = !S.paused; S.resumed = true; $('pause').textContent = S.paused ? 'Resume' : 'Pause'; $('pause').classList.toggle('on', S.paused); }
$('pause').onclick = togglePause;
$('reset').onclick = () => setView('camera');
$('v-top').onclick = () => setView('top');
$('v-side').onclick = () => setView('side');
$('collapse').onclick = () => { const c = $('controls'); c.classList.toggle('collapsed'); $('collapse').textContent = c.classList.contains('collapsed') ? '+' : '–'; };
window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (e.key === ' ') { togglePause(); e.preventDefault(); }
  else if (e.key === 'r' || e.key === 'R' || e.key === '1') setView('camera');
  else if (e.key === '2') setView('top');
  else if (e.key === '3') setView('side');
});
window.addEventListener('resize', () => { S.dirty = true; });
syncLabels();

// orbit / pan / zoom on the 3D area
const v3 = $('view3d');
let drag = null;
v3.addEventListener('contextmenu', (e) => e.preventDefault());
v3.addEventListener('pointerdown', (e) => {
  drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.button === 1 || e.shiftKey };
  v3.setPointerCapture(e.pointerId); v3.classList.add('drag');
});
v3.addEventListener('pointerup', (e) => { drag = null; v3.releasePointerCapture(e.pointerId); v3.classList.remove('drag'); });
v3.addEventListener('pointermove', (e) => {
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) {
    const k = cam.dist * 2 * Math.tan(FOV / 2) / Math.max(1, v3.clientHeight);
    const f = norm(sub3(cam.target, eye())), s = norm(cross(f, [0, 1, 0])), u = cross(s, f);
    for (let i = 0; i < 3; i++) cam.target[i] += (-dx * s[i] + dy * u[i]) * k;
  } else {
    cam.yaw -= dx * 0.006;
    cam.pitch = Math.max(-1.55, Math.min(1.55, cam.pitch + dy * 0.006));
  }
  S.dirty = true;
});
v3.addEventListener('wheel', (e) => {
  e.preventDefault();
  const scale = e.deltaMode === 1 ? 30 : 1;
  cam.dist = Math.max(0.02, Math.min(50, cam.dist * Math.exp(e.deltaY * scale * (e.ctrlKey ? 0.01 : 0.0015))));
  S.dirty = true;
}, { passive: false });

// hover readout on the 2D panels
const hover = $('hover');
for (const id of ['p-depth', 'p-ir']) {
  const el = $(id);
  el.addEventListener('mousemove', (e) => {
    const r = el._img;
    if (!r || !S.depth) { hover.style.display = 'none'; return; }
    const u = Math.floor((e.clientX - r.x) / r.w * W), v = Math.floor((e.clientY - r.y) / r.h * H);
    if (u < 0 || v < 0 || u >= W || v >= H) { hover.style.display = 'none'; return; }
    const i = v * W + u, d = S.depth[i], rx = S.rays[2 * i], ry = S.rays[2 * i + 1];
    let t = `pixel (${u}, ${v})\n`;
    t += d && Math.abs(rx) < 100 ? `Z ${d} mm\nXYZ ${(rx * d).toFixed(0)}, ${(ry * d).toFixed(0)}, ${d} mm` : 'no depth';
    if (S.haveIr && S.ir) t += `\nIR ${S.ir[i]}`;
    hover.textContent = t;
    hover.style.left = (e.clientX + 14) + 'px'; hover.style.top = (e.clientY + 10) + 'px'; hover.style.display = 'block';
  });
  el.addEventListener('mouseleave', () => { hover.style.display = 'none'; });
}

// ---------------------------------------------------------------- data
function buildLines(K) {
  // camera axes (x red, y green, z blue; 0.2 m) and the depth camera's view frustum at 0.4 m
  const L = 0.2, Z = 0.4, v = [], c = (x, y, z) => [x, -y, -z];   // camera frame -> view frame
  const seg = (a, b, col) => { v.push(...a, ...col, ...b, ...col); };
  seg(c(0, 0, 0), c(L, 0, 0), [1, 0.3, 0.3]);
  seg(c(0, 0, 0), c(0, L, 0), [0.3, 1, 0.3]);
  seg(c(0, 0, 0), c(0, 0, L), [0.4, 0.6, 1]);
  const corners = [[0, 0], [W - 1, 0], [W - 1, H - 1], [0, H - 1]].map(([u, w]) =>
    c((u - K.cx) / K.fx * Z, (w - K.cy) / K.fy * Z, Z));
  const grey = [0.45, 0.5, 0.55];
  for (let i = 0; i < 4; i++) { seg(c(0, 0, 0), corners[i], grey); seg(corners[i], corners[(i + 1) % 4], grey); }
  const data = new Float32Array(v);
  lineCount = data.length / 6;
  gl.bindVertexArray(lineVao);
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
  gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
  const ap = gl.getAttribLocation(progLine.p, 'aPos'), ac = gl.getAttribLocation(progLine.p, 'aCol');
  gl.enableVertexAttribArray(ap); gl.vertexAttribPointer(ap, 3, gl.FLOAT, false, 24, 0);
  gl.enableVertexAttribArray(ac); gl.vertexAttribPointer(ac, 3, gl.FLOAT, false, 24, 12);
  gl.bindVertexArray(null);
}

async function init() {
  S.info = await (await fetch('info')).json();
  const raw = new Float32Array(await (await fetch('rays')).arrayBuffer());
  for (let i = 0; i < raw.length; i++) if (!Number.isFinite(raw[i])) raw[i] = 1000;   // no ray -> sentinel
  S.rays = raw;
  upload(texRays, raw);
  buildLines(S.info.depth);
  const cc = S.info.color_720p, e = S.info.depth_to_color;
  if (cc && e) {
    const R = e.rotation;   // row-major -> column-major for GLSL
    for (const P of [progPts, progOcc]) {
      gl.useProgram(P.p);
      gl.uniformMatrix3fv(P.u.uR, false, [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]]);
      gl.uniform3fv(P.u.uT, e.translation_mm);
      gl.uniform4f(P.u.uCK, cc.fx, cc.fy, cc.cx, cc.cy);
      gl.uniform4f(P.u.uCD1, cc.k1, cc.k2, cc.k3, cc.k4);
      gl.uniform4f(P.u.uCD2, cc.k5, cc.k6, cc.p1, cc.p2);
      gl.uniform2f(P.u.uCSize, CW, CH);
    }
    S.colorCal = true;
  }
  if (S.info.demo) document.title = 'Azure Kinect viewer (demo scene)';
  fetchLoop();
  setInterval(postStats, 1000);
  requestAnimationFrame(draw);
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
function wantIr() { return ui.cmode.value === '1' || (ui.layout.value !== 'only3d' && ui.showIr.checked); }
function wantColor() { return ui.cmode.value === '2' || (ui.layout.value !== 'only3d' && ui.showColor.checked); }

async function fetchLoop() {
  for (;;) {
    if (S.paused || document.hidden) { await sleep(100); continue; }   // a hidden tab takes no frames
    let resp;
    try {
      resp = await fetch(`frame?after=${S.gen}&ir=${wantIr() ? 1 : 0}&color=${wantColor() ? 1 : 0}`, { cache: 'no-store' });
    } catch (err) { banner('viewer server not reachable'); await sleep(1000); continue; }
    if (resp.status !== 200) {
      let j = {};
      try { j = await resp.json(); } catch (err) { /* ignore */ }
      banner(j.depth_state || ('waiting for frames (HTTP ' + resp.status + ')'));
      if (resp.status !== 503) await sleep(1000);
      continue;
    }
    const buf = await resp.arrayBuffer();
    if (S.paused) continue;
    onFrame(buf);
  }
}

function banner(text) { const b = $('banner'); b.textContent = text || ''; b.style.display = text ? 'block' : 'none'; }

function onFrame(buf) {
  const now = performance.now(), wall = Date.now();
  const n = new DataView(buf).getUint32(0, true);
  const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, n)));
  let off = 4 + n;
  const depth = new Uint16Array(buf, off, W * H); off += W * H * 2;
  upload(texDepth, depth);
  S.depth = depth;
  S.haveIr = meta.has_ir;
  if (meta.has_ir) { S.ir = new Uint16Array(buf, off, W * H); off += W * H * 2; upload(texIr, S.ir); }
  S.haveColor = meta.has_color;
  if (meta.has_color) {
    upload(texY, new Uint8Array(buf, off, CW * CH));
    upload(texUV, new Uint8Array(buf, off + CW * CH, CW * CH / 2));
    S.colorDt.push(meta.color_unix_ms - meta.unix_ms);
  }
  if (meta.ir_p99 > 0) S.irMax = 0.8 * S.irMax + 0.2 * meta.ir_p99;
  if (S.seq && !S.resumed && meta.seq > S.seq + 1) S.gaps += meta.seq - S.seq - 1;   // a restarted daemon counts from 1 again
  S.gen = meta.gen;
  S.resumed = false;
  if (!homeSet && meta.z_median > 0) { homeDepth = meta.z_median / 1000; homeSet = true; setView('camera'); }
  S.seq = meta.seq; S.meta = meta; S.frames++; S.occDirty = true;
  S.arrivals.push(now);
  S.ages.push(wall - meta.unix_ms);
  S.serverAges.push(meta.server_ms - meta.unix_ms);
  $('color-note').textContent = meta.has_color ? '' :
    (S.info.demo ? '' : 'no colour stream (scripts/view.sh --rgb)');
  banner(meta.depth_state && !meta.depth_state.startsWith('streaming') && meta.depth_state !== 'demo' ? meta.depth_state : '');
  S.dirty = true;
}

// ---------------------------------------------------------------- drawing
function rectOf(el) { const r = el.getBoundingClientRect(); return r.width > 2 && r.height > 2 ? r : null; }
function fit(r, aspect) {   // largest aspect-correct rect inside r, centred
  let w = r.width, h = w / aspect;
  if (h > r.height) { h = r.height; w = h * aspect; }
  return { x: r.left + (r.width - w) / 2, y: r.top + (r.height - h) / 2, w, h };
}
function viewport(r, dpr) {
  const x = Math.round(r.x * dpr), y = Math.round((canvas.clientHeight - r.y - r.h) * dpr);
  const w = Math.round(r.w * dpr), h = Math.round(r.h * dpr);
  gl.viewport(x, y, w, h); gl.scissor(x, y, w, h);
}

function draw() {
  requestAnimationFrame(draw);
  const dpr = window.devicePixelRatio || 1;
  const cw = Math.round(canvas.clientWidth * dpr), ch = Math.round(canvas.clientHeight * dpr);
  if (canvas.width !== cw || canvas.height !== ch) { canvas.width = cw; canvas.height = ch; S.dirty = true; }
  if (!S.dirty || !S.info) return;
  S.dirty = false;
  S.draws.push(performance.now());
  const near = +ui.near.value, far = +ui.far.value, irMax = Math.max(1, S.irMax / Math.pow(2, +ui.irgain.value));

  gl.disable(gl.SCISSOR_TEST);
  gl.viewport(0, 0, cw, ch);
  gl.clearColor(0.047, 0.055, 0.067, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.SCISSOR_TEST);

  const r3 = rectOf(v3);
  const rgbMode = ui.cmode.value === '2' && S.haveColor && S.colorCal;
  if (r3 && rgbMode && S.occDirty) {
    S.occDirty = false;
    gl.bindFramebuffer(gl.FRAMEBUFFER, occFbo);
    gl.disable(gl.SCISSOR_TEST);
    gl.viewport(0, 0, OW, OH);
    gl.clearDepth(1); gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LESS);
    const O = progOcc;
    gl.useProgram(O.p);
    gl.uniform1i(O.u.uDepth, 0); gl.uniform1i(O.u.uRays, 2);
    gl.uniform1f(O.u.uNear, near); gl.uniform1f(O.u.uFar, far);
    gl.uniform1f(O.u.uOccSize, 3);
    gl.bindVertexArray(emptyVao);
    gl.drawArrays(gl.POINTS, 0, W * H);
    gl.disable(gl.DEPTH_TEST);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.enable(gl.SCISSOR_TEST);
  }
  if (r3) {
    const r = { x: r3.left, y: r3.top, w: r3.width, h: r3.height };
    viewport(r, dpr);
    gl.clearColor(0.067, 0.078, 0.094, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    const mvp = mul(perspective(FOV, r.w / r.h, 0.01, 200), lookAt(eye(), cam.target, [0, 1, 0]));
    const P = progPts;
    gl.useProgram(P.p);
    gl.uniformMatrix4fv(P.u.uMVP, false, mvp);
    gl.uniform1i(P.u.uDepth, 0); gl.uniform1i(P.u.uIr, 1); gl.uniform1i(P.u.uRays, 2);
    gl.uniform1i(P.u.uY, 3); gl.uniform1i(P.u.uUV, 4); gl.uniform1i(P.u.uOcc, 5);
    gl.uniform1f(P.u.uNear, near); gl.uniform1f(P.u.uFar, far); gl.uniform1f(P.u.uIrMax, irMax);
    const size = +ui.psize.value * dpr;
    gl.uniform1f(P.u.uSize, size); gl.uniform1i(P.u.uRound, size >= 3 ? 1 : 0);
    gl.uniform1i(P.u.uMode, +ui.cmode.value);
    gl.uniform1i(P.u.uHaveColor, S.haveColor ? 1 : 0);
    gl.bindVertexArray(emptyVao);
    gl.drawArrays(gl.POINTS, 0, W * H);
    if (ui.axes.checked) {
      gl.useProgram(progLine.p);
      gl.uniformMatrix4fv(progLine.u.uMVP, false, mvp);
      gl.bindVertexArray(lineVao);
      gl.drawArrays(gl.LINES, 0, lineCount);
    }
    gl.disable(gl.DEPTH_TEST);
  }

  const I = progImg;
  gl.useProgram(I.p);
  gl.bindVertexArray(quadVao);
  gl.uniform1i(I.u.uDepth, 0); gl.uniform1i(I.u.uIr, 1); gl.uniform1i(I.u.uY, 3); gl.uniform1i(I.u.uUV, 4);
  gl.uniform1f(I.u.uNear, near); gl.uniform1f(I.u.uFar, far); gl.uniform1f(I.u.uIrMax, irMax);
  gl.uniform1i(I.u.uHaveColor, S.haveColor ? 1 : 0);
  for (const [id, kind, aspect] of [['p-depth', 0, W / H], ['p-ir', 1, W / H], ['p-color', 2, CW / CH]]) {
    const el = $(id), r = rectOf(el);
    el._img = null;
    if (!r) continue;
    const f = fit({ left: r.left + 1, top: r.top + 1, width: r.width - 2, height: r.height - 2 }, aspect);
    el._img = f;
    viewport(f, dpr);
    gl.uniform1i(I.u.uKind, kind);
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
  }
  gl.bindVertexArray(null);
}

// ---------------------------------------------------------------- stats
function windowed(arr, keep) { while (arr.length > keep) arr.shift(); return arr; }
function pct(a, p) { if (!a.length) return NaN; const s = [...a].sort((x, y) => x - y); return s[Math.min(s.length - 1, Math.floor(p * s.length))]; }
function rate(times) { const now = performance.now(); return times.filter((t) => now - t <= 1000).length; }
function postStats() {
  windowed(S.arrivals, 90); windowed(S.draws, 240); windowed(S.ages, 30); windowed(S.serverAges, 30); windowed(S.colorDt, 30);
  const m = S.meta || {};
  const st = {
    stream_fps: rate(S.arrivals), draw_fps: rate(S.draws), age_ms_p50: pct(S.ages, 0.5), age_ms_p95: pct(S.ages, 0.95),
    server_age_ms_p50: pct(S.serverAges, 0.5), color_dt_ms_p50: pct(S.colorDt, 0.5), frames: S.frames, gaps: S.gaps,
    seq: S.seq, paused: S.paused, mode: ui.cmode.value, layout: ui.layout.value, ir: S.haveIr, color: S.haveColor,
    canvas: [canvas.width, canvas.height], valid: m.valid, ua: navigator.userAgent,
  };
  const f = (v, d = 0) => (Number.isFinite(v) ? v.toFixed(d) : '–');
  let t = `${S.paused ? 'PAUSED  ' : ''}stream ${st.stream_fps} fps · draw ${st.draw_fps} fps\n` +
    `frame age ${f(st.age_ms_p50)} ms (p95 ${f(st.age_ms_p95)}; at server ${f(st.server_age_ms_p50)})\n` +
    `seq ${S.seq} · skipped ${S.gaps} · points ${m.valid !== undefined ? m.valid.toLocaleString() : '–'}`;
  if (S.haveColor) t += `\ncolour − depth time ${f(st.color_dt_ms_p50)} ms`;
  if (m.sensor_c) t += `\nsensor ${f(m.sensor_c, 1)} °C · laser ${f(m.laser_c, 1)} °C`;
  if (S.info && S.info.demo) t += '\ndemo scene (synthetic)';
  $('stats').textContent = t;
  fetch('stats', { method: 'POST', body: JSON.stringify(st) }).catch(() => {});
}

init().catch((e) => { banner('viewer error: ' + e.message); console.error(e); });
