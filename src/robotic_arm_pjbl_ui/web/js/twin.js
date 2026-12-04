// Digital twin 3D Robotic Arm PjBL (WebGL2 murni, tanpa library luar).
// - robot "aktual" digambar solid dari /joint_states
// - robot "target" (bayangan biru) = pose yang sedang diatur operator
// - robot "sim" (bayangan ungu) = animasi simulasi sequence
// Koordinat dunia = base_link (meter, sumbu Z ke atas), sama dengan RViz.

import {
  add, column, cross, deg, invert, length, lookAt, multiply, normalize, perspective, rad,
  scale, scaling, sub, toF32, transformPoint, translation,
} from './math.js';
import { forwardKinematics, linkTransforms, parseStl, parseUrdf } from './urdf.js';

const FOV = rad(40);

// Warna tiap bagian (regex nama link -> warna)
const PART_COLORS = [
  [/^base_link$/, '#3a4350'],
  [/^Tutup__Base/, '#cfd6de'],
  [/^mg996R|^MG90S_v/, '#1f242b'],
  [/^mg996_arm|Servo_Horn/, '#eef1f4'],
  [/^Link_2|^link_3/, '#f08a32'],
  [/^Mounting_Gripper/, '#cfd6de'],
  [/^Gripper_Paralel/, '#2a3039'],
  [/^gripper_gear/, '#eef1f4'],
  [/^gripper_finger|^gripper_link/, '#f08a32'],
];

const VIEWS = {
  iso: { az: 215, el: 22, dist: 1.02, center: [-0.07, 0.0, 0.17] },
  front: { az: 180, el: 5, dist: 1.0, center: [-0.05, 0.0, 0.2] },
  side: { az: 270, el: 5, dist: 1.0, center: [-0.05, 0.0, 0.2] },
  top: { az: 180, el: 89.4, dist: 1.15, center: [-0.08, 0.0, 0.0] },
};

const MESH_VS = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNormal;
uniform mat4 uModel;
uniform mat4 uViewProj;
out vec3 vN;
out vec3 vW;
void main() {
  vec4 w = uModel * vec4(aPos, 1.0);
  vW = w.xyz;
  vN = mat3(uModel) * aNormal;
  gl_Position = uViewProj * w;
}`;

const MESH_FS = `#version 300 es
precision highp float;
in vec3 vN;
in vec3 vW;
uniform vec3 uColor;
uniform float uAlpha;
uniform vec3 uEye;
uniform int uMode;
out vec4 outColor;
void main() {
  vec3 N = normalize(vN);
  vec3 V = normalize(uEye - vW);
  if (dot(N, V) < 0.0) N = -N;
  vec3 L = normalize(vec3(0.35, -0.5, 0.8));
  float key = max(dot(N, L), 0.0);
  float head = max(dot(N, V), 0.0);
  float hemi = 0.5 + 0.5 * N.z;
  vec3 ambient = mix(vec3(0.10, 0.11, 0.13), vec3(0.30, 0.33, 0.37), hemi);
  if (uMode == 0) {
    vec3 H = normalize(L + V);
    float spec = pow(max(dot(N, H), 0.0), 48.0);
    vec3 c = uColor * (ambient + 0.62 * key + 0.34 * head) + 0.20 * spec;
    outColor = vec4(c, 1.0);
  } else {
    float rim = pow(1.0 - head, 2.2);
    vec3 c = uColor * (0.30 + 0.35 * key + 0.25 * head) + uColor * rim * 0.9;
    outColor = vec4(c, clamp(uAlpha + rim * 0.5, 0.0, 0.95));
  }
}`;

const LINE_VS = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec4 aColor;
uniform mat4 uViewProj;
out vec4 vColor;
void main() {
  vColor = aColor;
  gl_Position = uViewProj * vec4(aPos, 1.0);
}`;

const LINE_FS = `#version 300 es
precision highp float;
in vec4 vColor;
out vec4 outColor;
void main() { outColor = vColor; }`;

const BG_VS = `#version 300 es
out vec2 vUv;
void main() {
  vec2 p = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
  vUv = p * 0.5 + 0.5;
  gl_Position = vec4(p, 0.999, 1.0);
}`;

const BG_FS = `#version 300 es
precision highp float;
in vec2 vUv;
out vec4 outColor;
void main() {
  vec3 top = vec3(0.075, 0.098, 0.13);
  vec3 bottom = vec3(0.035, 0.047, 0.063);
  float g = smoothstep(0.0, 1.0, vUv.y);
  vec2 d = vUv - vec2(0.5, 0.42);
  float vignette = 1.0 - 0.35 * dot(d, d);
  outColor = vec4(mix(bottom, top, g) * vignette, 1.0);
}`;

function hexToRgb(hex) {
  const v = parseInt(hex.replace('#', ''), 16);
  return [((v >> 16) & 255) / 255, ((v >> 8) & 255) / 255, (v & 255) / 255];
}

function colorFor(linkName) {
  for (const [re, color] of PART_COLORS) if (re.test(linkName)) return hexToRgb(color);
  return hexToRgb('#b8c0ca');
}

function compile(gl, vs, fs) {
  const make = (type, src) => {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    return s;
  };
  const p = gl.createProgram();
  gl.attachShader(p, make(gl.VERTEX_SHADER, vs));
  gl.attachShader(p, make(gl.FRAGMENT_SHADER, fs));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
  const uniforms = {};
  const n = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS);
  for (let i = 0; i < n; i++) {
    const info = gl.getActiveUniform(p, i);
    uniforms[info.name] = gl.getUniformLocation(p, info.name);
  }
  return { program: p, u: uniforms };
}

function makeSphere(rings = 12, segments = 18) {
  const pos = [];
  const vertex = (i, j) => {
    const th = (i / rings) * Math.PI, ph = (j / segments) * 2 * Math.PI;
    return [Math.sin(th) * Math.cos(ph), Math.sin(th) * Math.sin(ph), Math.cos(th)];
  };
  for (let i = 0; i < rings; i++) {
    for (let j = 0; j < segments; j++) {
      const a = vertex(i, j), b = vertex(i + 1, j), c = vertex(i + 1, j + 1), d = vertex(i, j + 1);
      pos.push(...a, ...b, ...c, ...a, ...c, ...d);
    }
  }
  const positions = new Float32Array(pos);
  return { positions, normals: positions.slice(), vertexCount: positions.length / 3 };
}

export class Twin {
  constructor(canvas, labelsEl, { tcpLink = 'gripper_tcp' } = {}) {
    this.canvas = canvas;
    this.labelsEl = labelsEl;
    this.tcpLink = tcpLink;
    const gl = canvas.getContext('webgl2', { antialias: true, alpha: false });
    if (!gl) throw new Error('Browser ini tidak mendukung WebGL2, digital twin tidak bisa ditampilkan.');
    this.gl = gl;
    this.model = null;
    this.parts = [];
    this.poses = { actual: null, ghost: null, sim: null };
    this.ghostColor = hexToRgb('#38bdf8');
    this.simColor = hexToRgb('#a78bfa');
    this.show = { ghost: true, trail: true, axes: true };
    this.markers = [];
    this.paths = [];
    this.trail = [];
    this.floorLines = new Float32Array(0);
    this.reach = null;
    this.cam = { ...VIEWS.iso, az: rad(VIEWS.iso.az), el: rad(VIEWS.iso.el), center: [...VIEWS.iso.center] };
    this._labelEls = new Map();
    this._pick = null;
    this._hoverCb = null;
    this._anim = null;
    this._dirty = true;
    this._initGl();
    this._bindInput();
    new ResizeObserver(() => this.requestRender()).observe(canvas);
    const loop = (t) => {
      if (this._anim) this._stepAnim(t);
      if (this._dirty) {
        this._dirty = false;
        this._render();
      }
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }

  // ------------------------------------------------------------------ setup
  _initGl() {
    const gl = this.gl;
    this.meshProg = compile(gl, MESH_VS, MESH_FS);
    this.lineProg = compile(gl, LINE_VS, LINE_FS);
    this.bgProg = compile(gl, BG_VS, BG_FS);
    this.bgVao = gl.createVertexArray();
    this.lineVao = gl.createVertexArray();
    this.lineBuf = gl.createBuffer();
    gl.bindVertexArray(this.lineVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuf);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 28, 12);
    gl.bindVertexArray(null);
    this.sphere = this._upload(makeSphere());
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
  }

  _upload({ positions, normals, vertexCount }) {
    const gl = this.gl;
    const data = new Float32Array(vertexCount * 6);
    for (let i = 0; i < vertexCount; i++) {
      data[i * 6] = positions[i * 3]; data[i * 6 + 1] = positions[i * 3 + 1]; data[i * 6 + 2] = positions[i * 3 + 2];
      data[i * 6 + 3] = normals[i * 3]; data[i * 6 + 4] = normals[i * 3 + 1]; data[i * 6 + 5] = normals[i * 3 + 2];
    }
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    const buf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buf);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
    gl.bindVertexArray(null);
    return { vao, count: vertexCount };
  }

  async load(urdfText, onProgress) {
    this.model = parseUrdf(urdfText);
    const urls = [...new Set([...this.model.links.values()].flatMap((l) => l.visuals.map((v) => v.url)))];
    const meshes = new Map();
    let done = 0;
    await Promise.all(urls.map(async (url) => {
      const res = await fetch(url);
      if (!res.ok) throw new Error(`Mesh ${url} gagal dimuat (HTTP ${res.status})`);
      meshes.set(url, this._upload(parseStl(await res.arrayBuffer())));
      if (onProgress) onProgress(++done, urls.length);
    }));
    this.parts = [];
    for (const link of this.model.links.values()) {
      for (const v of link.visuals) {
        this.parts.push({
          link: link.name, mesh: meshes.get(v.url), color: colorFor(link.name),
          local: multiply(v.origin, scaling(v.scale[0], v.scale[1], v.scale[2])),
        });
      }
    }
    this.reach = this._maxReach();
    this._buildFloor();
    this.requestRender();
  }

  // ---------------------------------------------------------------- publik
  requestRender() { this._dirty = true; }

  setPose(kind, values) {
    this.poses[kind] = values;
    this.requestRender();
  }

  setShow(key, value) {
    this.show[key] = value;
    this.requestRender();
  }

  setMarkers(markers) {
    this.markers = markers || [];
    this.requestRender();
  }

  setPaths(paths) {
    this.paths = paths || [];
    this.requestRender();
  }

  pushTrail(p) {
    const last = this.trail[this.trail.length - 1];
    if (last && length(sub(p, last)) < 0.0015) return;
    this.trail.push(p);
    if (this.trail.length > 900) this.trail.splice(0, this.trail.length - 900);
    this.requestRender();
  }

  clearTrail() {
    this.trail = [];
    this.requestRender();
  }

  // Forward kinematics dari URDF (sama dengan paket kinematika): values {nama joint: rad}
  fk(values) {
    return this.model ? forwardKinematics(this.model, values, this.tcpLink) : null;
  }

  setView(name, animate = true) {
    const v = VIEWS[name] || VIEWS.iso;
    const to = { az: rad(v.az), el: rad(v.el), dist: v.dist, center: [...v.center] };
    if (!animate) {
      this.cam = to;
      this.requestRender();
      return;
    }
    const from = { ...this.cam, center: [...this.cam.center] };
    let daz = (to.az - from.az) % (2 * Math.PI);
    if (daz > Math.PI) daz -= 2 * Math.PI;
    if (daz < -Math.PI) daz += 2 * Math.PI;
    this._anim = { from, to: { ...to, az: from.az + daz }, start: null, dur: 380 };
    this.requestRender();
  }

  // Mode pilih titik: klik di lantai (bidang z = z0) memanggil cb([x, y, z]) dalam meter
  setPickMode(cb, z0 = 0, hoverCb = null) {
    this._pick = cb ? { cb, z0 } : null;
    this._hoverCb = cb ? hoverCb : null;
  }

  // ---------------------------------------------------------------- kamera
  _stepAnim(t) {
    const a = this._anim;
    if (a.start === null) a.start = t;
    const u = Math.min(1, (t - a.start) / a.dur);
    const s = u * u * (3 - 2 * u);
    const lerp = (x, y) => x + (y - x) * s;
    this.cam = {
      az: lerp(a.from.az, a.to.az), el: lerp(a.from.el, a.to.el), dist: lerp(a.from.dist, a.to.dist),
      center: a.from.center.map((c, i) => lerp(c, a.to.center[i])),
    };
    if (u >= 1) this._anim = null;
    this._dirty = true;
  }

  _eye() {
    const { az, el, dist, center } = this.cam;
    return [center[0] + dist * Math.cos(el) * Math.cos(az), center[1] + dist * Math.cos(el) * Math.sin(az), center[2] + dist * Math.sin(el)];
  }

  _matrices() {
    const w = this.canvas.width, h = this.canvas.height;
    const eye = this._eye();
    const view = lookAt(eye, this.cam.center, [0, 0, 1]);
    const proj = perspective(FOV, w / Math.max(h, 1), 0.01, 20);
    return { eye, view, proj, viewProj: multiply(proj, view) };
  }

  _bindInput() {
    const c = this.canvas;
    const pointers = new Map();
    let press = null;
    let pinch = null;
    c.addEventListener('contextmenu', (e) => e.preventDefault());
    c.addEventListener('pointerdown', (e) => {
      c.setPointerCapture(e.pointerId);
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (pointers.size === 1) press = { x: e.clientX, y: e.clientY, button: e.button, pan: e.button !== 0 || e.shiftKey, moved: 0 };
      if (pointers.size === 2) pinch = null;
      this._anim = null;
      c.classList.add('dragging');
    });
    c.addEventListener('pointermove', (e) => {
      const p = pointers.get(e.pointerId);
      if (!p) {
        this._hover(e);
        return;
      }
      const dx = e.clientX - p.x, dy = e.clientY - p.y;
      p.x = e.clientX;
      p.y = e.clientY;
      if (press) press.moved += Math.abs(dx) + Math.abs(dy);
      if (pointers.size === 1 && press) {
        if (press.pan) this._pan(dx, dy);
        else this._rotate(dx, dy);
      } else if (pointers.size === 2) {
        const [a, b] = [...pointers.values()];
        const d = Math.hypot(a.x - b.x, a.y - b.y), mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2;
        if (pinch) {
          this.cam.dist = Math.min(4, Math.max(0.25, this.cam.dist * (pinch.d / Math.max(d, 1))));
          this._pan(mx - pinch.mx, my - pinch.my);
        }
        pinch = { d, mx, my };
        if (press) press.moved += 100;
      }
      this.requestRender();
    });
    const end = (e) => {
      if (!pointers.has(e.pointerId)) return;
      pointers.delete(e.pointerId);
      if (pointers.size === 0) {
        c.classList.remove('dragging');
        if (press && press.moved < 5 && press.button === 0 && this._pick && e.type === 'pointerup') {
          const hit = this._raycast(e);
          if (hit) this._pick.cb(hit);
        }
        press = null;
        pinch = null;
      }
    };
    c.addEventListener('pointerup', end);
    c.addEventListener('pointercancel', end);
    c.addEventListener('wheel', (e) => {
      e.preventDefault();
      this._anim = null;
      this.cam.dist = Math.min(4, Math.max(0.25, this.cam.dist * Math.exp(e.deltaY * 0.0012)));
      this.requestRender();
    }, { passive: false });
    c.addEventListener('dblclick', () => this.setView('iso'));
    c.addEventListener('pointerleave', () => { if (this._hoverCb) this._hoverCb(null); });
  }

  _rotate(dx, dy) {
    this.cam.az -= dx * 0.0075;
    this.cam.el = Math.min(rad(89.4), Math.max(rad(-8), this.cam.el + dy * 0.0075));
  }

  _pan(dx, dy) {
    const eye = this._eye();
    const forward = normalize(sub(this.cam.center, eye));
    const right = normalize(cross(forward, [0, 0, 1]));
    const up = cross(right, forward);
    const h = this.canvas.clientHeight || 1;
    const wpp = (2 * this.cam.dist * Math.tan(FOV / 2)) / h;
    this.cam.center = add(this.cam.center, add(scale(right, -dx * wpp), scale(up, dy * wpp)));
  }

  _raycast(e) {
    if (!this._pick) return null;
    const rect = this.canvas.getBoundingClientRect();
    const nx = ((e.clientX - rect.left) / rect.width) * 2 - 1;
    const ny = 1 - ((e.clientY - rect.top) / rect.height) * 2;
    const inv = invert(this._matrices().viewProj);
    const near = transformPoint(inv, [nx, ny, -1]);
    const far = transformPoint(inv, [nx, ny, 1]);
    const dir = normalize(sub(far, near));
    if (Math.abs(dir[2]) < 1e-6) return null;
    const t = (this._pick.z0 - near[2]) / dir[2];
    if (t <= 0) return null;
    return add(near, scale(dir, t));
  }

  _hover(e) {
    if (!this._hoverCb) return;
    this._hoverCb(this._raycast(e));
  }

  // ------------------------------------------------------------ geometri
  _maxReach() {
    // jangkauan horizontal maksimum TCP (sampel sudut shoulder/elbow/wrist tiap 10 derajat)
    let best = 0;
    const joints = ['shoulder', 'elbow', 'wrist'].map((n) => this.model.jointByName.get(n));
    if (joints.some((j) => !j)) return null;
    const range = (j) => {
      const out = [];
      for (let v = j.lower; v <= j.upper + 1e-9; v += rad(10)) out.push(v);
      return out;
    };
    for (const s of range(joints[0])) {
      for (const e of range(joints[1])) {
        for (const w of range(joints[2])) {
          const T = linkTransforms(this.model, { base: rad(90), shoulder: s, elbow: e, wrist: w }).linkT.get(this.tcpLink);
          if (T && T[14] >= 0) best = Math.max(best, Math.hypot(T[12], T[13]));
        }
      }
    }
    return best;
  }

  _buildFloor() {
    const L = [];
    const seg = (a, b, c, alpha) => L.push(...a, ...c, alpha, ...b, ...c, alpha);
    const grid = [0.55, 0.65, 0.78];
    const ext = 0.45;
    for (let i = -9; i <= 9; i++) {
      const v = i * 0.05;
      const alpha = i % 2 === 0 ? 0.15 : 0.06;
      seg([v, -ext, 0], [v, ext, 0], grid, alpha);
      seg([-ext, v, 0], [ext, v, 0], grid, alpha);
    }
    const z = 0.0008;
    seg([0, 0, z], [0.12, 0, z], [0.97, 0.44, 0.44], 0.95);
    seg([0, 0, z], [0, 0.12, z], [0.29, 0.87, 0.5], 0.95);
    seg([0, 0, 0], [0, 0, 0.12], [0.38, 0.65, 0.98], 0.95);
    if (this.reach) {
      // busur jangkauan: base 0..180 derajat = arah +Y lewat -X sampai -Y
      const r = this.reach;
      for (let a = 90; a < 270; a += 3) {
        const a0 = rad(a), a1 = rad(a + 3);
        seg([r * Math.cos(a0), r * Math.sin(a0), z], [r * Math.cos(a1), r * Math.sin(a1), z], [0.22, 0.74, 0.97], (a / 3) % 2 ? 0.08 : 0.45);
      }
      seg([0, r, z], [0, -r, z], [0.22, 0.74, 0.97], 0.12);
    }
    this.floorLines = new Float32Array(L);
  }

  // ----------------------------------------------------------------- gambar
  _resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.round(this.canvas.clientWidth * dpr));
    const h = Math.max(1, Math.round(this.canvas.clientHeight * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }
  }

  _render() {
    this._resize();
    const gl = this.gl;
    gl.viewport(0, 0, this.canvas.width, this.canvas.height);
    gl.clearColor(0.04, 0.055, 0.075, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.disable(gl.DEPTH_TEST);
    gl.useProgram(this.bgProg.program);
    gl.bindVertexArray(this.bgVao);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.enable(gl.DEPTH_TEST);

    const m = this._matrices();
    if (this.show.axes) this._lines(this.floorLines, m.viewProj, { depthWrite: false });

    if (this.model && this.poses.actual) this._robot(this.poses.actual, m, null);
    for (const mk of this.markers) this._marker(mk, m);

    const lines = [];
    if (this.show.trail && this.trail.length > 1) {
      const n = this.trail.length;
      for (let i = 1; i < n; i++) {
        const a = 0.15 + 0.75 * (i / n);
        lines.push(...this.trail[i - 1], 0.98, 0.75, 0.25, a, ...this.trail[i], 0.98, 0.75, 0.25, a);
      }
    }
    for (const path of this.paths) {
      const [r, g, b] = path.color;
      for (let i = 1; i < path.points.length; i++) {
        lines.push(...path.points[i - 1], r, g, b, path.alpha ?? 0.9, ...path.points[i], r, g, b, path.alpha ?? 0.9);
      }
    }
    if (lines.length) this._lines(new Float32Array(lines), m.viewProj, { depthWrite: false });

    if (this.model && this.poses.sim) this._robot(this.poses.sim, m, this.simColor);
    if (this.model && this.poses.ghost && this.show.ghost) this._robot(this.poses.ghost, m, this.ghostColor);

    if (this.model && this.poses.actual) {
      const f = this.fk(this.poses.actual);
      if (f) {
        const p = f.tcp, L = 0.03, tri = [];
        [[0, [0.97, 0.44, 0.44]], [1, [0.29, 0.87, 0.5]], [2, [0.38, 0.65, 0.98]]].forEach(([k, c]) => {
          tri.push(...p, ...c, 1, ...add(p, scale(column(f.T, k), L)), ...c, 1);
        });
        this._lines(new Float32Array(tri), m.viewProj, { depthTest: false });
      }
    }
    this._labels(m.viewProj);
  }

  _robot(values, m, ghostColor) {
    const gl = this.gl;
    const { linkT } = linkTransforms(this.model, values);
    // bayangan: bagian yang posisinya sama persis dengan robot aktual (mis. base) tidak digambar
    let skip = null;
    if (ghostColor && this.poses.actual) {
      const ref = linkTransforms(this.model, this.poses.actual).linkT;
      skip = new Set();
      for (const [name, T] of linkT) {
        const R = ref.get(name);
        if (R && T.every((v, i) => Math.abs(v - R[i]) < 1e-6)) skip.add(name);
      }
    }
    const P = this.meshProg;
    gl.useProgram(P.program);
    gl.uniformMatrix4fv(P.u.uViewProj, false, toF32(m.viewProj));
    gl.uniform3fv(P.u.uEye, new Float32Array(m.eye));
    const draw = (mode) => {
      gl.uniform1i(P.u.uMode, mode);
      for (const part of this.parts) {
        const T = linkT.get(part.link);
        if (!T || !part.mesh || (skip && skip.has(part.link))) continue;
        gl.uniformMatrix4fv(P.u.uModel, false, toF32(multiply(T, part.local)));
        if (mode === 0) gl.uniform3fv(P.u.uColor, part.color);
        gl.bindVertexArray(part.mesh.vao);
        gl.drawArrays(gl.TRIANGLES, 0, part.mesh.count);
      }
    };
    if (!ghostColor) {
      gl.disable(gl.BLEND);
      draw(0);
      return;
    }
    // bayangan: isi depth dulu agar hanya permukaan terdepan yang tampil (tanpa tumpukan transparan)
    gl.colorMask(false, false, false, false);
    gl.depthFunc(gl.LESS);
    draw(1);
    gl.colorMask(true, true, true, true);
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(false);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.uniform3fv(P.u.uColor, new Float32Array(ghostColor));
    gl.uniform1f(P.u.uAlpha, 0.2);
    draw(1);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
  }

  _marker(mk, m) {
    const gl = this.gl;
    const P = this.meshProg;
    const r = mk.radius || 0.008;
    gl.useProgram(P.program);
    gl.uniformMatrix4fv(P.u.uViewProj, false, toF32(m.viewProj));
    gl.uniform3fv(P.u.uEye, new Float32Array(m.eye));
    gl.uniform1i(P.u.uMode, 0);
    gl.uniform3fv(P.u.uColor, new Float32Array(mk.color));
    gl.uniformMatrix4fv(P.u.uModel, false, toF32(multiply(translation(...mk.pos), scaling(r, r, r))));
    gl.disable(gl.BLEND);
    gl.bindVertexArray(this.sphere.vao);
    gl.drawArrays(gl.TRIANGLES, 0, this.sphere.count);
    // garis bantu ke lantai dan silang di lantai
    const [x, y, z] = mk.pos, [cr, cg, cb] = mk.color, s = 0.012;
    const L = [x, y, z, cr, cg, cb, 0.6, x, y, 0, cr, cg, cb, 0.25,
      x - s, y, 0.001, cr, cg, cb, 0.8, x + s, y, 0.001, cr, cg, cb, 0.8,
      x, y - s, 0.001, cr, cg, cb, 0.8, x, y + s, 0.001, cr, cg, cb, 0.8];
    if (mk.to) L.push(x, y, z, cr, cg, cb, 0.7, ...mk.to, cr, cg, cb, 0.7);
    this._lines(new Float32Array(L), m.viewProj, { depthWrite: false });
  }

  _lines(data, viewProj, { depthTest = true, depthWrite = true } = {}) {
    if (!data.length) return;
    const gl = this.gl;
    gl.useProgram(this.lineProg.program);
    gl.uniformMatrix4fv(this.lineProg.u.uViewProj, false, toF32(viewProj));
    gl.bindVertexArray(this.lineVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuf);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    if (!depthTest) gl.disable(gl.DEPTH_TEST);
    gl.depthMask(depthWrite);
    gl.drawArrays(gl.LINES, 0, data.length / 7);
    gl.depthMask(true);
    gl.enable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
  }

  _labels(viewProj) {
    const items = [];
    if (this.show.axes) {
      items.push({ id: 'ax-x', pos: [0.135, 0, 0], text: 'X', cls: 'axis', color: '#f87171' });
      items.push({ id: 'ax-y', pos: [0, 0.135, 0], text: 'Y', cls: 'axis', color: '#4ade80' });
      items.push({ id: 'ax-z', pos: [0, 0, 0.135], text: 'Z', cls: 'axis', color: '#60a5fa' });
      if (this.reach) items.push({ id: 'reach', pos: [-this.reach * 0.92, -this.reach * 0.39, 0], text: `jangkauan ±${Math.round(this.reach * 1000)} mm`, cls: 'axis', color: 'rgba(56,189,248,0.75)' });
    }
    for (const [i, mk] of this.markers.entries()) {
      if (mk.label) items.push({ id: `mk-${i}-${mk.label}`, pos: mk.pos, text: mk.label, color: mk.css });
    }
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    const seen = new Set();
    for (const it of items) {
      const clip = transformPoint(viewProj, it.pos);
      const vis = clip[2] > -1 && clip[2] < 1 && Math.abs(clip[0]) < 1.2 && Math.abs(clip[1]) < 1.2;
      let el = this._labelEls.get(it.id);
      if (!el) {
        el = document.createElement('span');
        this.labelsEl.appendChild(el);
        this._labelEls.set(it.id, el);
      }
      seen.add(it.id);
      el.className = it.cls || '';
      el.textContent = it.text;
      el.style.color = it.color || '';
      el.style.display = vis ? '' : 'none';
      el.style.left = `${((clip[0] + 1) / 2) * w}px`;
      el.style.top = `${((1 - clip[1]) / 2) * h}px`;
    }
    for (const [id, el] of this._labelEls) {
      if (!seen.has(id)) {
        el.remove();
        this._labelEls.delete(id);
      }
    }
  }
}

export { deg, rad };
