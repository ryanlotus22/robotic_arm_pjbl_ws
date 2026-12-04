// Pembaca URDF dan STL untuk digital twin.
// Rantai link/joint dibaca dari URDF yang sama dengan RViz dan paket kinematika,
// jadi posisi TCP di panel identik dengan hasil FK paket robotic_arm_pjbl_kinematics.

import {
  axisAngle, column, fromXyzRpy, identity, length, multiply, normalize, position, sub, translation,
} from './math.js';

const ARM_JOINTS = ['base', 'shoulder', 'elbow', 'wrist'];
const FINGER_GAP_OFFSET_MM = 19.95;  // jarak pivot jari saat gripper menutup rapat (dari mesh)

const nums = (text, fallback) => (text || fallback).trim().split(/\s+/).map(Number);
const directChildren = (el, tag) => Array.from(el.children).filter((c) => c.tagName === tag);
const firstChild = (el, tag) => directChildren(el, tag)[0] || null;

function parseOrigin(el) {
  return el ? fromXyzRpy(nums(el.getAttribute('xyz'), '0 0 0'), nums(el.getAttribute('rpy'), '0 0 0'))
    : identity();
}

// package://paket/path -> /pkg/paket/path (dilayani server panel)
export function meshUrl(filename) {
  const m = /^package:\/\/([^/]+)\/(.+)$/.exec(filename || '');
  return m ? `/pkg/${m[1]}/${m[2]}` : null;
}

export function parseUrdf(text) {
  const doc = new DOMParser().parseFromString(text, 'application/xml');
  if (doc.getElementsByTagName('parsererror').length) throw new Error('URDF tidak valid');
  const robot = doc.documentElement;
  const materials = {};
  for (const m of directChildren(robot, 'material')) {
    const c = firstChild(m, 'color');
    if (c) materials[m.getAttribute('name')] = nums(c.getAttribute('rgba'), '0.7 0.7 0.7 1');
  }
  const links = new Map();
  for (const l of directChildren(robot, 'link')) {
    const visuals = [];
    for (const v of directChildren(l, 'visual')) {
      const geometry = firstChild(v, 'geometry');
      const mesh = geometry && firstChild(geometry, 'mesh');
      if (!mesh) continue;
      const url = meshUrl(mesh.getAttribute('filename'));
      if (!url) continue;
      const matEl = firstChild(v, 'material');
      let color = null;
      if (matEl) {
        const c = firstChild(matEl, 'color');
        color = c ? nums(c.getAttribute('rgba'), '0.7 0.7 0.7 1') : materials[matEl.getAttribute('name')] || null;
      }
      visuals.push({ url, origin: parseOrigin(firstChild(v, 'origin')), scale: nums(mesh.getAttribute('scale'), '1 1 1'), color });
    }
    links.set(l.getAttribute('name'), { name: l.getAttribute('name'), visuals });
  }
  // hanya <joint> anak langsung <robot>: <ros2_control> juga punya tag <joint>
  const joints = directChildren(robot, 'joint').map((j) => {
    const axisEl = firstChild(j, 'axis');
    const limit = firstChild(j, 'limit');
    const mimic = firstChild(j, 'mimic');
    return {
      name: j.getAttribute('name'),
      type: j.getAttribute('type'),
      parent: firstChild(j, 'parent').getAttribute('link'),
      child: firstChild(j, 'child').getAttribute('link'),
      origin: parseOrigin(firstChild(j, 'origin')),
      axis: normalize(nums(axisEl && axisEl.getAttribute('xyz'), '1 0 0')),
      lower: limit ? Number(limit.getAttribute('lower') || 0) : -Infinity,
      upper: limit ? Number(limit.getAttribute('upper') || 0) : Infinity,
      mimic: mimic ? {
        joint: mimic.getAttribute('joint'),
        multiplier: Number(mimic.getAttribute('multiplier') ?? 1),
        offset: Number(mimic.getAttribute('offset') ?? 0),
      } : null,
    };
  });
  const childJoints = new Map();
  const isChild = new Set();
  for (const j of joints) {
    if (!childJoints.has(j.parent)) childJoints.set(j.parent, []);
    childJoints.get(j.parent).push(j);
    isChild.add(j.child);
  }
  const root = [...links.keys()].find((name) => !isChild.has(name));
  return { links, joints, childJoints, root, jointByName: new Map(joints.map((j) => [j.name, j])) };
}

// Pose semua link (dan frame tiap joint sebelum diputar) untuk sudut joint values {nama: rad}
export function linkTransforms(model, values) {
  const linkT = new Map();
  const jointT = new Map();
  const stack = [[model.root, identity()]];
  while (stack.length) {
    const [link, T] = stack.pop();
    linkT.set(link, T);
    for (const j of model.childJoints.get(link) || []) {
      const frame = multiply(T, j.origin);
      jointT.set(j.name, frame);
      let childT = frame;
      if (j.type === 'revolute' || j.type === 'continuous' || j.type === 'prismatic') {
        const q = j.mimic ? (values[j.mimic.joint] ?? 0) * j.mimic.multiplier + j.mimic.offset : (values[j.name] ?? 0);
        childT = multiply(frame, j.type === 'prismatic'
          ? translation(j.axis[0] * q, j.axis[1] * q, j.axis[2] * q) : axisAngle(j.axis, q));
      }
      stack.push([j.child, childT]);
    }
  }
  return { linkT, jointT };
}

// Forward kinematics untuk panel (meter dan radian), sama dengan paket robotic_arm_pjbl_kinematics:
// tcp = posisi TCP, pitch = sudut sumbu Z TCP terhadap bidang horizontal (arah menjauhi base),
// lowest = titik terendah di antara frame joint lengan dan TCP, gap = celah jari gripper (mm).
export function forwardKinematics(model, values, tcpLink = 'gripper_tcp') {
  const { linkT, jointT } = linkTransforms(model, values);
  const T = linkT.get(tcpLink);
  if (!T) return null;
  const tcp = position(T);
  const approach = column(T, 2);
  const r = Math.hypot(tcp[0], tcp[1]);
  const horizontal = r < 1e-9 ? Math.hypot(approach[0], approach[1])
    : (approach[0] * tcp[0] + approach[1] * tcp[1]) / r;
  let lowest = tcp[2];
  for (const name of ARM_JOINTS) {
    const F = jointT.get(name);
    if (F) lowest = Math.min(lowest, F[14]);
  }
  const left = linkT.get('gripper_finger_left_1');
  const right = linkT.get('gripper_finger_right_1');
  const gap = left && right
    ? Math.max(0, length(sub(position(left), position(right))) * 1000 - FINGER_GAP_OFFSET_MM) : null;
  return { tcp, pitch: Math.atan2(approach[2], horizontal), lowest, gap, T };
}

// STL biner (atau ASCII) -> posisi dan normal per vertex (normal dihitung ulang dari segitiga)
export function parseStl(buffer) {
  const view = new DataView(buffer);
  const count = buffer.byteLength >= 84 ? view.getUint32(80, true) : 0;
  let positions;
  if (count > 0 && 84 + count * 50 === buffer.byteLength) {
    positions = new Float32Array(count * 9);
    for (let i = 0; i < count; i++) {
      const base = 84 + i * 50 + 12;
      for (let k = 0; k < 9; k++) positions[i * 9 + k] = view.getFloat32(base + k * 4, true);
    }
  } else {
    const text = new TextDecoder().decode(buffer);
    const values = [];
    const re = /vertex\s+(\S+)\s+(\S+)\s+(\S+)/g;
    let m;
    while ((m = re.exec(text))) values.push(+m[1], +m[2], +m[3]);
    positions = new Float32Array(values);
  }
  const normals = new Float32Array(positions.length);
  for (let i = 0; i < positions.length; i += 9) {
    const ax = positions[i + 3] - positions[i], ay = positions[i + 4] - positions[i + 1], az = positions[i + 5] - positions[i + 2];
    const bx = positions[i + 6] - positions[i], by = positions[i + 7] - positions[i + 1], bz = positions[i + 8] - positions[i + 2];
    let nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
    const l = Math.hypot(nx, ny, nz) || 1;
    nx /= l; ny /= l; nz /= l;
    for (let k = 0; k < 3; k++) {
      normals[i + k * 3] = nx; normals[i + k * 3 + 1] = ny; normals[i + k * 3 + 2] = nz;
    }
  }
  return { positions, normals, vertexCount: positions.length / 3 };
}
