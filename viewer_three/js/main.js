import * as THREE from 'three';
import { GLTFLoader } from '../vendor/GLTFLoader.js';

const params = new URLSearchParams(location.search);
let sceneUrl = params.get('scene');

const state = {
  data: null,
  frames: [],
  t0: 0,
  t1: 1,
  time: 0,
  seg: 0,
  playing: true,
  speed: 1,
  view: 'chase',
  showLane: true,
  roadLimited: true,
  pipSrc: null,
  bevSrc: null,
  hudAt: 0,
};

const el = (id) => document.getElementById(id);
const hud = {
  title: el('title'),
  meta: el('meta'),
  road: el('hud-road'),
  mode: el('hud-mode'),
  speed: el('hud-speed'),
  target: el('hud-target'),
  gap: el('hud-gap'),
  ttc: el('hud-ttc'),
  pip: el('pip'),
  bev: el('bev'),
  play: el('btn-play'),
  viewChase: el('btn-chase'),
  viewBird: el('btn-bird'),
  viewFree: el('btn-free'),
  speedBtn: el('btn-speed'),
  laneBtn: el('btn-lane'),
  rangeBtn: el('btn-range'),
  progress: el('progress-bar'),
  error: el('error'),
};

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
el('app').appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b0f14);
scene.fog = new THREE.Fog(0x0b0f14, 120, 340);

const camera = new THREE.PerspectiveCamera(
  55, window.innerWidth / window.innerHeight, 0.5, 900);
camera.up.set(0, 0, 1);

const camEye = new THREE.Vector3(0, -14, 6);
const camLook = new THREE.Vector3(0, 0, 0.8);
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const free = {
  target: new THREE.Vector3(), radius: 30, theta: 0, phi: 1.1,
  drag: null, x: 0, y: 0,
};
const overview = {
  eye: new THREE.Vector3(), look: new THREE.Vector3(), ready: false,
};
let fullReturnView = 'chase';

const hemi = new THREE.HemisphereLight(0xdfeaff, 0x222833, 1.7);
scene.add(hemi);
const sun = new THREE.DirectionalLight(0xffffff, 2.4);
sun.position.set(40, 30, 80);
scene.add(sun);

const ground = new THREE.Mesh(
  new THREE.PlaneGeometry(900, 900),
  new THREE.MeshStandardMaterial({ color: 0x161c23, roughness: 1.0 }),
);
ground.position.z = -0.02;
scene.add(ground);

const egoGroup = new THREE.Group();
const bodyMat = new THREE.MeshStandardMaterial({ color: 0xe8f6ff, roughness: 0.45,
  metalness: 0.1 });
const glassMat = new THREE.MeshStandardMaterial({ color: 0x2b6f99, roughness: 0.25,
  metalness: 0.2 });
const body = new THREE.Mesh(new THREE.BoxGeometry(4.6, 1.9, 1.0), bodyMat);
body.position.z = 0.75;
const cabin = new THREE.Mesh(new THREE.BoxGeometry(2.2, 1.65, 0.55), glassMat);
cabin.position.set(-0.15, 0, 1.42);
const nose = new THREE.Mesh(new THREE.BoxGeometry(0.35, 1.2, 0.35),
  new THREE.MeshStandardMaterial({ color: 0x5ad1ff, emissive: 0x1d6f8c }));
nose.position.set(2.35, 0, 0.55);
egoGroup.add(body, cabin, nose);
scene.add(egoGroup);

const LANE_N = 24;
const laneBand = new THREE.Mesh(new THREE.BufferGeometry(),
  new THREE.MeshBasicMaterial({ color: 0x9fe8ff, transparent: true,
    opacity: 0.18, depthWrite: false, side: THREE.DoubleSide }));
laneBand.renderOrder = 2;
const laneEdgeMat = new THREE.LineBasicMaterial({ color: 0xcdf4ff,
  transparent: true, opacity: 0.6 });
const laneLeft = new THREE.Line(new THREE.BufferGeometry(), laneEdgeMat);
const laneRight = new THREE.Line(new THREE.BufferGeometry(), laneEdgeMat);
laneBand.visible = false;
laneLeft.visible = false;
laneRight.visible = false;
const laneMeshPos = new Float32Array((LANE_N - 1) * 6 * 3);
const laneEdgeL = new Float32Array(LANE_N * 3);
const laneEdgeR = new Float32Array(LANE_N * 3);
laneBand.geometry.setAttribute('position',
  new THREE.BufferAttribute(laneMeshPos, 3));
laneLeft.geometry.setAttribute('position',
  new THREE.BufferAttribute(laneEdgeL, 3));
laneRight.geometry.setAttribute('position',
  new THREE.BufferAttribute(laneEdgeR, 3));
egoGroup.add(laneBand, laneLeft, laneRight);

const lineMat = (color, opacity) => new THREE.LineBasicMaterial({
  color, transparent: true, opacity });

let centerline = null;
let centerlineDrawn = 0;

const radarMax = 96;
const radarGeo = new THREE.BufferGeometry();
const radarPos = new Float32Array(radarMax * 3);
const radarCol = new Float32Array(radarMax * 3);
radarGeo.setAttribute('position', new THREE.BufferAttribute(radarPos, 3));
radarGeo.setAttribute('color', new THREE.BufferAttribute(radarCol, 3));
radarGeo.setDrawRange(0, 0);
const radarPoints = new THREE.Points(radarGeo, new THREE.PointsMaterial({
  size: 0.55, sizeAttenuation: true, vertexColors: true,
  transparent: true, opacity: 0.95, depthWrite: false,
}));
scene.add(radarPoints);

const trackPool = [];
const trackGeo = new THREE.BoxGeometry(1, 1, 1);
const KIND_COLORS = { car: 0x5ad1ff, cone: 0xffb347, unknown: 0xffd166 };
const trackColor = (kind) => KIND_COLORS[kind] || 0x9b8cff;

function ensureTracks(count) {
  while (trackPool.length < count) {
    const mesh = new THREE.Mesh(trackGeo, new THREE.MeshStandardMaterial({
      color: 0xffffff, roughness: 0.6, transparent: true, opacity: 0.85 }));
    mesh.visible = false;
    scene.add(mesh);
    trackPool.push(mesh);
  }
}

function lerpAngle(a, b, t) {
  let d = (b - a) % (Math.PI * 2);
  if (d > Math.PI) d -= Math.PI * 2;
  if (d < -Math.PI) d += Math.PI * 2;
  return a + d * t;
}

function findSegment(t) {
  const frames = state.frames;
  let i = Math.min(Math.max(state.seg, 0), frames.length - 1);
  while (i + 1 < frames.length && frames[i + 1].t <= t) i += 1;
  while (i > 0 && frames[i].t > t) i -= 1;
  state.seg = i;
  return i;
}

function egoAt(t) {
  const i = findSegment(t);
  const a = state.frames[i];
  const b = state.frames[Math.min(i + 1, state.frames.length - 1)];
  const span = Math.max(1e-6, b.t - a.t);
  const f = Math.min(1, Math.max(0, (t - a.t) / span));
  return {
    frame: a,
    next: b,
    x: a.ego.x + (b.ego.x - a.ego.x) * f,
    y: a.ego.y + (b.ego.y - a.ego.y) * f,
    yaw: lerpAngle(a.ego.yaw, b.ego.yaw, f),
    v: a.ego.v + (b.ego.v - a.ego.v) * f,
  };
}

function setLine(line, points, material, dashed = false) {
  const geo = new THREE.BufferGeometry().setFromPoints(points);
  if (line) { line.geometry.dispose(); line.geometry = geo; return line; }
  const created = new THREE.Line(geo, material);
  if (dashed) created.computeLineDistances();
  created.frustumCulled = false;
  scene.add(created);
  return created;
}

function buildRibbon(left, right, color, yOffset = 0) {
  const positions = [];
  const count = Math.min(left.length, right.length);
  if (count < 3) return;
  for (let i = 0; i < count; i += 1) {
    const j = (i + 1) % count;
    const l0 = left[i];
    const r0 = right[i];
    const l1 = left[j];
    const r1 = right[j];
    const z = yOffset;
    positions.push(l0.x, l0.y, l0.z + z, r0.x, r0.y, r0.z + z,
      r1.x, r1.y, r1.z + z);
    positions.push(l0.x, l0.y, l0.z + z, r1.x, r1.y, r1.z + z,
      l1.x, l1.y, l1.z + z);
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.computeVertexNormals();
  const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({
    color, roughness: 1.0, metalness: 0.0,
    side: THREE.DoubleSide, polygonOffset: true,
    polygonOffsetFactor: 1, polygonOffsetUnits: 1,
  }));
  scene.add(mesh);
}

const ROAD_AHEAD_M = 80;
const ROAD_BEHIND_M = 40;
const FADE_AHEAD = [55, 75];
const FADE_BEHIND = [12, 24];
const tracedRoads = [];
const surfaceSegs = [];

const smoothstep = (edge0, edge1, x) => {
  const t = Math.min(1, Math.max(0, (x - edge0) / (edge1 - edge0)));
  return t * t * (3 - 2 * t);
};

function setRoadAlpha(road, from, to, sEgo) {
  const colors = road.mesh.geometry.attributes.color;
  const sArr = road.sArr;
  const end = to ?? sArr.length - 1;
  for (let i = from; i < end; i += 1) {
    const ds = sArr[i] - sEgo;
    const [inner, outer] = ds >= 0 ? FADE_AHEAD : FADE_BEHIND;
    const alpha = 1 - smoothstep(inner, outer, Math.abs(ds));
    const base = i * 6 * 4 + 3;
    for (let k = 0; k < 6; k += 1) colors.array[base + k * 4] = alpha;
  }
  colors.needsUpdate = true;
}

function setAllAlpha(road, alpha) {
  const colors = road.mesh.geometry.attributes.color;
  for (let i = 3; i < colors.array.length; i += 4) colors.array[i] = alpha;
  colors.needsUpdate = true;
}

const propGroup = new THREE.Group();
scene.add(propGroup);
const propInstances = [];
const _propTmp = new THREE.Matrix4();
const _propScale = new THREE.Matrix4();
const roadTiles = [];
const ROAD_TILE_RANGE = 78;
// Scaling to ~0 instead of 0 keeps the normal matrix invertible.
const HIDDEN_MATRIX = new THREE.Matrix4().makeScale(1e-4, 1e-4, 1e-4);
// glTF assets are Y-up with the front on -Z; the world is Z-up. One fixed
// rotation plus `yaw - 90 deg` puts the front along the yaw direction.
const PROP_ROT_X = new THREE.Quaternion().setFromAxisAngle(
  new THREE.Vector3(1, 0, 0), Math.PI / 2,
);

async function buildProps(props, scenePath) {
  if (!props || !props.length) return;
  const base = new URL('models/', new URL(scenePath, location.href));
  const byModel = new Map();
  for (const prop of props) {
    if (!byModel.has(prop.model)) byModel.set(prop.model, []);
    byModel.get(prop.model).push(prop);
  }
  const loader = new GLTFLoader();
  const dummy = new THREE.Object3D();
  const qz = new THREE.Quaternion();
  const zAxis = new THREE.Vector3(0, 0, 1);
  let loaded = 0;
  for (const [model, items] of byModel) {
    let gltf = null;
    try {
      gltf = await loader.loadAsync(new URL(`${model}.glb`, base).href);
    } catch (err) {
      console.warn(`prop ${model} failed: ${err.message}`);
      continue;
    }
    // The kit's road tiles carry six materials; only the ones named in
    // `parts` are kept, so a run of `asfalto_reta` renders as asphalt without
    // its toy-scale pavement, kerb and centre line.
    const parts = items[0].parts;
    const sources = [];
    gltf.scene.traverse((node) => {
      if (!node.isMesh) return;
      if (Array.isArray(parts) && parts.length
        && !parts.includes(node.material?.name)) return;
      sources.push(node);
    });
    if (!sources.length) continue;
    const matrices = items.map((prop) => {
      dummy.position.set(prop.x, prop.y, prop.z ?? 0);
      qz.setFromAxisAngle(zAxis, (prop.yaw ?? 0) - Math.PI / 2);
      dummy.quaternion.copy(qz).multiply(PROP_ROT_X);
      dummy.scale.setScalar(prop.scale ?? 1);
      dummy.updateMatrix();
      return dummy.matrix.clone();
    });
    for (const source of sources) {
      const mesh = new THREE.InstancedMesh(source.geometry, source.material,
        items.length);
      mesh.frustumCulled = false;
      const isRoad = items[0].kind === 'road';
      items.forEach((prop, i) => {
        if (isRoad) {
          mesh.setMatrixAt(i, matrices[i]);
          return;
        }
        // Start hidden; updateProps() reveals it once it enters the camera's
        // recognition range.
        mesh.setMatrixAt(i, HIDDEN_MATRIX);
        propInstances.push({
          mesh,
          index: i,
          base: matrices[i].clone(),
          id: Number.isFinite(prop.id) ? prop.id : null,
          x: Number(prop.x) || 0,
          y: Number(prop.y) || 0,
          f: 0,
          last: -1,
        });
      });
      mesh.instanceMatrix.needsUpdate = true;
      propGroup.add(mesh);
      if (isRoad) {
        roadTiles.push({
          mesh,
          items,
          base: matrices,
          shown: new Array(items.length).fill(true),
        });
      }
    }
    loaded += items.length;
  }
  updateProps(egoAt(state.time), 0.05);
  if (window.__sr) window.__sr.props = { requested: props.length, loaded };
}

// A prop is drawn only while it sits inside the camera's recognition volume:
// within `recognition_range_m` and inside the horizontal field of view ahead.
// Scenery therefore scans in as the ego approaches and drops out once passed,
// instead of being revealed once and staying. The instance grows from the
// ground about its own anchor.
const _propDir = new THREE.Vector2();
function updateProps(ego, dt) {
  const sensors = (state.data.meta || {}).sensors || {};
  const range = Number(sensors.recognition_range_m ?? 80);
  const halfFov = Number(sensors.camera_hfov_rad ?? 1.2) / 2 + 0.10;
  const cosFov = Math.cos(halfFov);
  const fwdX = Math.cos(ego.yaw);
  const fwdY = Math.sin(ego.yaw);
  const step = Math.max(dt, 1e-3);
  const ramp = 1 - Math.exp(-step / 0.15);
  const dirty = new Set();
  const full = !state.roadLimited;
  for (const inst of propInstances) {
    let want = 1;
    if (inst.id != null && !full) {
      _propDir.set(inst.x - ego.x, inst.y - ego.y);
      const d = _propDir.length();
      if (d > range) {
        want = 0;
      } else if (d > 8) {
        // Inside the forward cone (plus a small margin), or very close.
        const cos = (_propDir.x * fwdX + _propDir.y * fwdY) / d;
        if (cos < cosFov) want = 0;
      }
    }
    let f = inst.f + (want - inst.f) * ramp;
    if (want === 0 && f < 0.05) f = 0;
    if (want === 1 && f > 0.98) f = 1;
    if (Math.abs(f - inst.last) < 0.004) continue;
    inst.f = f;
    inst.last = f;
    const s = f > 0 ? f : 1e-4;
    _propScale.makeScale(s, s, s);
    _propTmp.multiplyMatrices(inst.base, _propScale);
    inst.mesh.setMatrixAt(inst.index, _propTmp);
    dirty.add(inst.mesh);
  }
  for (const mesh of dirty) mesh.instanceMatrix.needsUpdate = true;
}

const egoBoxParts = [body, cabin, nose];

// Replace the blocky ego with the kit model the simulator used. glTF is
// Y-up with the front along -Z; inside egoGroup (which carries the yaw) the
// front must point along +X, so Rx(+90) then Rz(-90).
async function buildEgoModel(sceneUrl, meta) {
  const model = meta?.ego_model;
  if (!model) { window.__egoModel = 'none'; return; }
  window.__egoModel = 'loading';
  const target = Number(meta?.ego_length_m) || 4.6;
  const base = new URL('models/', new URL(sceneUrl, location.href));
  try {
    const gltf = await new GLTFLoader().loadAsync(
      new URL(`${model}.glb`, base).href);
    const holder = new THREE.Group();
    holder.add(gltf.scene);
    holder.quaternion
      .setFromAxisAngle(new THREE.Vector3(0, 0, 1), -Math.PI / 2)
      .multiply(PROP_ROT_X);
    let box = new THREE.Box3().setFromObject(holder);
    const size = box.getSize(new THREE.Vector3());
    holder.scale.setScalar(target / Math.max(size.x, 1e-6));
    box = new THREE.Box3().setFromObject(holder);
    const centre = box.getCenter(new THREE.Vector3());
    holder.position.set(-centre.x, -centre.y, -box.min.z);
    egoGroup.add(holder);
    for (const part of egoBoxParts) part.visible = false;
    window.__egoModel = 'ok';
  } catch (err) {
    window.__egoModel = `fail: ${err.message}`;
    console.warn(`ego model ${model} failed: ${err.message}`);
  }
}

function updateRoadTiles(ego) {
  // Tiles are laid along the whole reconstructed centreline; only the ones
  // inside the same window as the ribbon are kept, so the road does not
  // stretch to the horizon in a mode that is meant to focus near the car.
  for (const group of roadTiles) {
    let dirty = false;
    group.items.forEach((prop, i) => {
      const d = Math.hypot(prop.x - ego.x, prop.y - ego.y);
      const show = !state.roadLimited || d <= ROAD_TILE_RANGE;
      if (group.shown[i] === show) return;
      group.shown[i] = show;
      group.mesh.setMatrixAt(i, show ? group.base[i] : HIDDEN_MATRIX);
      dirty = true;
    });
    if (dirty) group.mesh.instanceMatrix.needsUpdate = true;
  }
}

const ROAD_STYLE = {
  asphalt: 0x2b3138,
  marking: 0xc9a227,
  kerb: 0x8b9096,
  pavement: 0x6e7378,
  grass: 0x2c4a2a,
};

function buildRoadSurface(road, traced) {
  const profile = road?.profile;
  const segs = traced?.segments;
  if (!Array.isArray(profile) || profile.length < 2 || !segs?.length) return;
  const materials = new Map();
  const matFor = (kind) => {
    if (!materials.has(kind)) {
      const paint = kind === 'marking';
      materials.set(kind, new THREE.MeshStandardMaterial({
        color: ROAD_STYLE[kind] ?? 0x555555, roughness: 1.0, metalness: 0.0,
        side: THREE.DoubleSide, polygonOffset: true,
        polygonOffsetFactor: paint ? -3 : 1,
        polygonOffsetUnits: paint ? -3 : 1,
      }));
    }
    return materials.get(kind);
  };
  for (const raw of segs) {
    if (raw.length < 2) continue;
    const gap = Math.hypot(raw[0][0] - raw[raw.length - 1][0],
      raw[0][1] - raw[raw.length - 1][1]);
    const closed = gap <= 5.0 && raw.length > 20;
    // Wrap the segment forward over the seam so a window around the ego can
    // cross the loop start without the road vanishing; the duplicated tail is
    // excluded from the full-path draw.
    const extra = closed
      ? Math.min(raw.length - 2, Math.ceil(ROAD_AHEAD_M / 0.5)) : 0;
    const seg = closed ? raw.concat(raw.slice(0, extra)) : raw;
    const fullSamples = closed ? raw.length : seg.length - 1;
    const sArr = [0];
    for (let i = 1; i < seg.length; i += 1) {
      sArr.push(sArr[i - 1] + Math.hypot(seg[i][0] - seg[i - 1][0],
        seg[i][1] - seg[i - 1][1]));
    }
    // World position of one profile point at lane sample i.
    const at = (i, off, h) => {
      const [x, y, heading] = seg[i];
      const nx = -Math.sin(heading);
      const ny = Math.cos(heading);
      return [x + nx * off, y + ny * off, h];
    };
    const kinds = new Map();
    for (let i = 0; i < seg.length - 1; i += 1) {
      for (let k = 0; k < profile.length - 1; k += 1) {
        const [o0, h0, kind] = profile[k];
        const [o1, h1] = profile[k + 1];
        let band = kinds.get(kind);
        if (!band) {
          band = { positions: [], starts: [] };
          kinds.set(kind, band);
        }
        if (band.starts.length === i) band.starts.push(band.positions.length);
        const a = at(i, o0, h0);
        const b = at(i, o1, h1);
        const c = at(i + 1, o1, h1);
        const d = at(i + 1, o0, h0);
        band.positions.push(...a, ...b, ...c, ...a, ...c, ...d);
      }
    }
    const entry = { seg, sArr, meshes: [] };
    for (const [kind, band] of kinds) {
      band.starts.push(band.positions.length);
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position',
        new THREE.Float32BufferAttribute(band.positions, 3));
      const mesh = new THREE.Mesh(geo, matFor(kind));
      mesh.frustumCulled = false;
      scene.add(mesh);
      entry.meshes.push({ mesh, starts: band.starts,
        fullEnd: band.starts[fullSamples] });
    }
    surfaceSegs.push(entry);
  }
}

function updateRoadSurface(ego) {
  if (!surfaceSegs.length) return;
  for (const entry of surfaceSegs) {
    if (!state.roadLimited) {
      for (const m of entry.meshes) {
        m.mesh.geometry.setDrawRange(0, m.fullEnd / 3);
      }
      continue;
    }
    let best = 0;
    let bestD = Infinity;
    for (let i = 0; i < entry.seg.length; i += 1) {
      const d = (entry.seg[i][0] - ego.x) ** 2
        + (entry.seg[i][1] - ego.y) ** 2;
      if (d < bestD) { bestD = d; best = i; }
    }
    // Pieces across a short hole are part of the same road and stay visible;
    // a fragment on the far side of the loop is not.
    if (bestD > (ROAD_AHEAD_M + 20) ** 2) {
      for (const m of entry.meshes) m.mesh.geometry.setDrawRange(0, 0);
      continue;
    }
    const s0 = entry.sArr[best];
    let i0 = best;
    let i1 = best;
    while (i0 > 0 && entry.sArr[i0] > s0 - ROAD_BEHIND_M) i0 -= 1;
    while (i1 < entry.seg.length - 2
      && entry.sArr[i1] < s0 + ROAD_AHEAD_M) i1 += 1;
    for (const m of entry.meshes) {
      const start = m.starts[i0];
      const end = m.starts[i1];
      m.mesh.geometry.setDrawRange(start / 3, Math.max(0, (end - start) / 3));
    }
  }
}

function buildTracedRoad(traced, laneWidth) {
  const segs = traced.segments || [];
  if (!segs.length) return;
  const half = laneWidth / 2;
  const z = 0.03;
  const dim = new THREE.Color(0x20262c);
  const lit = new THREE.Color(0x39434f);
  const mix = new THREE.Color();
  // segments are ordered lane-centre lines resampled and locally fitted by the
  // exporter; the normal comes from the fitted heading, and brightness encodes
  // how many frames observed that stretch. A break in the data stays a break.
  for (const raw of segs) {
    if (raw.length < 2) continue;
    // A closed loop is wrapped forward so a window around the ego can cross
    // the seam without the road vanishing.
    let seg = raw;
    const gap = Math.hypot(raw[0][0] - raw[raw.length - 1][0],
      raw[0][1] - raw[raw.length - 1][1]);
    const closed = gap <= 5.0 && raw.length > 20;
    if (closed) {
      const extra = Math.min(raw.length - 2,
        Math.ceil(ROAD_AHEAD_M / 0.5));
      seg = raw.concat(raw.slice(0, extra));
    }
    const fullVerts = closed ? raw.length * 6 : (raw.length - 1) * 6;
    const fullEdgeVerts = closed ? raw.length * 2 : (raw.length - 1) * 2;
    const positions = [];
    const colors = [];
    const edgeL = [];
    const edgeR = [];
    const sArr = [0];
    for (let i = 0; i < seg.length; i += 1) {
      const [x, y, heading, n] = seg[i];
      const nx = -Math.sin(heading);
      const ny = Math.cos(heading);
      if (i > 0) {
        sArr.push(sArr[i - 1] + Math.hypot(x - seg[i - 1][0],
          y - seg[i - 1][1]));
      }
      if (i === seg.length - 1) break;
      const [x1, y1] = seg[i + 1];
      const h1 = seg[i + 1][2];
      const nx1 = -Math.sin(h1);
      const ny1 = Math.cos(h1);
      const l0 = [x + nx * half, y + ny * half];
      const r0 = [x - nx * half, y - ny * half];
      const l1 = [x1 + nx1 * half, y1 + ny1 * half];
      const r1 = [x1 - nx1 * half, y1 - ny1 * half];
      positions.push(l0[0], l0[1], z, r0[0], r0[1], z, r1[0], r1[1], z);
      positions.push(l0[0], l0[1], z, r1[0], r1[1], z, l1[0], l1[1], z);
      mix.copy(dim).lerp(lit, Math.min(1, ((n + seg[i + 1][3]) / 2 - 1) / 12));
      // alpha starts at 1 and is rewritten per frame by the range fade
      for (let k = 0; k < 6; k += 1) colors.push(mix.r, mix.g, mix.b, 1);
      edgeL.push(l0[0], l0[1], z + 0.002, l1[0], l1[1], z + 0.002);
      edgeR.push(r0[0], r0[1], z + 0.002, r1[0], r1[1], z + 0.002);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 4));
    const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({
      vertexColors: true, roughness: 1.0, metalness: 0.0,
      side: THREE.DoubleSide, transparent: true, depthWrite: false,
      polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1,
    }));
    mesh.renderOrder = -1;
    scene.add(mesh);
    const edgeGeo = (arr) => {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(arr, 3));
      return g;
    };
    const mat = lineMat(0x9fb4c6, 0.5);
    const eL = new THREE.LineSegments(edgeGeo(edgeL), mat);
    const eR = new THREE.LineSegments(edgeGeo(edgeR), mat);
    scene.add(eL, eR);
    tracedRoads.push({ mesh, edges: [eL, eR], sArr, seg, fullAlpha: true,
      fullVerts, fullEdgeVerts });
  }
}

function updateTracedRange(ego) {
  if (!tracedRoads.length) return;
  for (const road of tracedRoads) {
    // The ribbon is a coverage overlay on top of the swept road surface, not
    // the road itself: it shows how often each stretch was observed, so it
    // rides the lane-band toggle instead of always being on.
    road.mesh.visible = state.showLane;
    for (const edge of road.edges) edge.visible = state.showLane;
    if (!state.showLane) continue;
    if (!state.roadLimited) {
      road.mesh.geometry.setDrawRange(0, road.fullVerts);
      for (const edge of road.edges) {
        edge.geometry.setDrawRange(0, road.fullEdgeVerts);
      }
      if (!road.fullAlpha) {
        setAllAlpha(road, 1);
        road.fullAlpha = true;
      }
      continue;
    }
    road.fullAlpha = false;
    const { seg, sArr } = road;
    let best = 0;
    let bestD = Infinity;
    for (let i = 0; i < seg.length; i += 1) {
      const d = (seg[i][0] - ego.x) ** 2 + (seg[i][1] - ego.y) ** 2;
      if (d < bestD) { bestD = d; best = i; }
    }
    const s0 = sArr[best];
    if (bestD > (ROAD_AHEAD_M + 20) ** 2) {
      road.mesh.geometry.setDrawRange(0, 0);
      for (const edge of road.edges) edge.geometry.setDrawRange(0, 0);
      continue;
    }
    let i0 = best;
    let i1 = best;
    while (i0 > 0 && sArr[i0] > s0 - ROAD_BEHIND_M) i0 -= 1;
    while (i1 < seg.length - 2 && sArr[i1] < s0 + ROAD_AHEAD_M) i1 += 1;
    const quads = Math.max(0, i1 - i0);
    road.mesh.geometry.setDrawRange(i0 * 6, quads * 6);
    for (const edge of road.edges) edge.geometry.setDrawRange(i0 * 2, quads * 2);
    // Fade both ends inside the drawn window so the cut edge never shows.
    setRoadAlpha(road, i0, i1, s0);
  }
}

function buildStatic(data) {
  const vec = (p) => new THREE.Vector3(p[0], p[1], p[2] ?? 0.02);
  const center = (data.static?.centerline || []).map(vec);
  const left = (data.static?.road_left || []).map(vec);
  const right = (data.static?.road_right || []).map(vec);
  const shoulderLeft = (data.static?.shoulder_left || []).map(vec);
  const shoulderRight = (data.static?.shoulder_right || []).map(vec);
  if (data.static?.traced) {
    buildRoadSurface(data.static.road, data.static.traced);
    buildTracedRoad(data.static.traced, data.meta?.lane_width_m ?? 3.5);
  }
  if (shoulderLeft.length && shoulderRight.length) {
    buildRibbon(shoulderLeft, left, 0x1b2a20, -0.01);
    buildRibbon(right, shoulderRight, 0x1b2a20, -0.01);
  }
  buildRibbon(left, right, 0x2b3138, 0);
  if (center.length) {
    centerline = setLine(null, center, new THREE.LineDashedMaterial({
      color: 0xe8eef5, dashSize: 2.5, gapSize: 2.0,
      transparent: true, opacity: 0.85 }), true);
  }
  setLine(null, left, lineMat(0xb9c6d4, 0.65));
  setLine(null, right, lineMat(0xb9c6d4, 0.65));
  centerlineDrawn = center.length;
}

function updateRadar(frame) {
  const items = frame.radar || [];
  const n = Math.min(items.length, radarMax);
  for (let i = 0; i < n; i += 1) {
    const p = items[i];
    radarPos[i * 3] = p.x;
    radarPos[i * 3 + 1] = p.y;
    radarPos[i * 3 + 2] = p.z;
    const rate = p.rate ?? 0;
    const c = rate < -0.3 ? [1.0, 0.42, 0.42] : (rate > 0.3 ? [0.45, 0.75, 1.0]
      : [0.85, 0.88, 0.92]);
    radarCol.set(c, i * 3);
  }
  radarGeo.attributes.position.needsUpdate = true;
  radarGeo.attributes.color.needsUpdate = true;
  radarGeo.setDrawRange(0, n);
}

function updateTracks(frame, nextFrame, mix) {
  const items = frame.tracks || [];
  ensureTracks(items.length);
  const nextById = new Map();
  for (const item of nextFrame?.tracks || []) nextById.set(item.id, item);
  trackPool.forEach((mesh, i) => {
    if (i >= items.length) { mesh.visible = false; return; }
    const item = items[i];
    const n = nextById.get(item.id);
    const x = n ? item.x + (n.x - item.x) * mix : item.x;
    const y = n ? item.y + (n.y - item.y) * mix : item.y;
    const yaw = n ? lerpAngle(item.yaw, n.yaw, mix) : item.yaw;
    mesh.visible = true;
    mesh.position.set(x, y, Math.max(0.3, item.h / 2));
    mesh.rotation.set(0, 0, yaw);
    mesh.scale.set(Math.max(0.4, item.len), Math.max(0.3, item.w),
      Math.max(0.4, item.h));
    mesh.material.color.setHex(trackColor(item.kind));
    mesh.material.opacity = item.kind === 'unknown' ? 0.55 : 0.9;
  });
}

const laneSmooth = { e: 0, psi: 0, kappa: 0, valid: false, lost: 0 };

// The per-frame lane model is noisy at 20 Hz, and `e/psi/kappa` are read at a
// point 7 m ahead, so drawing the raw sample makes the band shake and the far
// end wag. Interpolate between frames, then low-pass with a short time
// constant; `kappa` is smoothed hardest because the 22 m tail amplifies it.
function laneTarget(frame, next, mix) {
  const a = frame?.lane;
  const b = next?.lane;
  if (a?.valid && b?.valid) {
    return {
      e: a.e + (b.e - a.e) * mix,
      psi: a.psi + (b.psi - a.psi) * mix,
      kappa: a.kappa + (b.kappa - a.kappa) * mix,
    };
  }
  if (a?.valid) return { e: a.e, psi: a.psi, kappa: a.kappa };
  if (b?.valid) return { e: b.e, psi: b.psi, kappa: b.kappa };
  return null;
}

function updateLaneBand(frame, next, mix, dt) {
  const target = laneTarget(frame, next, mix);
  if (target) {
    if (!laneSmooth.valid) {
      laneSmooth.e = target.e;
      laneSmooth.psi = target.psi;
      laneSmooth.kappa = target.kappa;
      laneSmooth.valid = true;
    } else {
      const step = Math.max(dt, 1e-3);
      laneSmooth.e += (target.e - laneSmooth.e) * (1 - Math.exp(-step / 0.10));
      laneSmooth.psi += (target.psi - laneSmooth.psi)
        * (1 - Math.exp(-step / 0.14));
      laneSmooth.kappa += (target.kappa - laneSmooth.kappa)
        * (1 - Math.exp(-step / 0.20));
    }
    laneSmooth.lost = 0;
  } else {
    laneSmooth.lost += Math.max(dt, 0);
    // After a real dropout, snap to the new model on return instead of
    // sweeping from a stale one across the screen.
    if (laneSmooth.lost >= 0.3) laneSmooth.valid = false;
  }
  // Hold briefly through dropouts instead of blinking off every lost frame.
  const show = state.showLane && laneSmooth.valid && laneSmooth.lost < 0.3;
  laneBand.visible = show;
  laneLeft.visible = show;
  laneRight.visible = show;
  if (!show) return;
  const meta = state.data.meta || {};
  const half = (meta.lane_width_m ?? 4.0) / 2;
  const ref = meta.lane_reference_m ?? 7.0;
  const span = 22;
  const step = span / (LANE_N - 1);
  const kappa = laneSmooth.kappa;
  // Integrate the lane as an arc: `e + tan(psi)*ds + 0.5*kappa*ds^2` is a
  // sideways polynomial in s, fine over the fit window but it swings off the
  // road if used to extrapolate 22 m into a 15 m bend.
  let x = ref;
  let y = laneSmooth.e;
  let heading = laneSmooth.psi;
  const left = [];
  const right = [];
  for (let i = 0; i < LANE_N; i += 1) {
    const nx = -Math.sin(heading);
    const ny = Math.cos(heading);
    left.push([x + nx * half, y + ny * half, 0.09]);
    right.push([x - nx * half, y - ny * half, 0.09]);
    const mid = heading + 0.5 * kappa * step;
    x += step * Math.cos(mid);
    y += step * Math.sin(mid);
    heading += kappa * step;
  }
  let offset = 0;
  for (let i = 0; i < LANE_N - 1; i += 1) {
    const l0 = left[i];
    const r0 = right[i];
    const l1 = left[i + 1];
    const r1 = right[i + 1];
    laneMeshPos.set([...l0, ...r0, ...r1], offset);
    offset += 9;
    laneMeshPos.set([...l0, ...r1, ...l1], offset);
    offset += 9;
  }
  for (let i = 0; i < LANE_N; i += 1) {
    laneEdgeL.set(left[i], i * 3);
    laneEdgeR.set(right[i], i * 3);
  }
  laneBand.geometry.attributes.position.needsUpdate = true;
  laneLeft.geometry.attributes.position.needsUpdate = true;
  laneRight.geometry.attributes.position.needsUpdate = true;
  laneBand.geometry.computeBoundingSphere();
  laneLeft.geometry.computeBoundingSphere();
  laneRight.geometry.computeBoundingSphere();
}

function updateHud(frame, ego, now) {
  if (now - state.hudAt < 90) return;
  state.hudAt = now;
  const h = frame.hud || {};
  hud.mode.textContent = h.mode || '—';
  hud.speed.textContent = `${(ego.v ?? 0).toFixed(2)} m/s`;
  hud.target.textContent = h.target == null ? '—' : `${Number(h.target).toFixed(2)} m/s`;
  hud.gap.textContent = h.gap == null ? '—' : `${Number(h.gap).toFixed(2)} m`;
  hud.ttc.textContent = h.ttc == null ? '—' : `${Number(h.ttc).toFixed(2)} s`;
  if (frame.camera && frame.camera !== state.pipSrc) {
    state.pipSrc = frame.camera;
    hud.pip.src = new URL(frame.camera, new URL(sceneUrl, location.href)).href;
    hud.pip.classList.remove('hidden');
  } else if (!frame.camera) {
    hud.pip.classList.add('hidden');
  }
  const bev = frame.surround || frame.bev;
  if (bev && bev !== state.bevSrc) {
    state.bevSrc = bev;
    hud.bev.src = new URL(bev, new URL(sceneUrl, location.href)).href;
    hud.bev.classList.remove('hidden');
  } else if (!bev) {
    hud.bev.classList.add('hidden');
  }
  const total = Math.max(1e-6, state.t1 - state.t0);
  hud.progress.style.width = `${((state.time - state.t0) / total) * 100}%`;
}

function enterFree() {
  const off = new THREE.Vector3().subVectors(camEye, camLook);
  const len = off.length();
  free.target.copy(camLook);
  free.radius = clamp(len || 30, 2.5, 500);
  if (len > 1e-3) {
    free.phi = clamp(Math.acos(clamp(off.z / len, -1, 1)), 0.06, 1.55);
    free.theta = Math.atan2(off.y, off.x);
  }
}

function fitOverview() {
  const pts = [];
  for (const seg of state.data?.static?.traced?.segments || []) {
    for (const p of seg) pts.push(p);
  }
  if (!pts.length) {
    for (const p of state.data?.static?.path || []) pts.push(p);
  }
  if (!pts.length) return false;
  let minX = Infinity;
  let minY = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  for (const p of pts) {
    minX = Math.min(minX, p[0]);
    maxX = Math.max(maxX, p[0]);
    minY = Math.min(minY, p[1]);
    maxY = Math.max(maxY, p[1]);
  }
  const cx = (minX + maxX) / 2;
  const cy = (minY + maxY) / 2;
  let radius = 0;
  for (const p of pts) {
    radius = Math.max(radius, Math.hypot(p[0] - cx, p[1] - cy));
  }
  radius = Math.max(radius, 8);
  const vFov = (camera.fov * Math.PI) / 180;
  const hFov = 2 * Math.atan(Math.tan(vFov / 2) * camera.aspect);
  const dist = radius / Math.sin(Math.min(vFov, hFov) / 2) * 1.12;
  const el = 0.92;
  const az = -2.18;
  camera.far = Math.max(900, dist * 2.2);
  camera.updateProjectionMatrix();
  overview.look.set(cx, cy, 0);
  overview.eye.set(
    cx + dist * Math.cos(el) * Math.cos(az),
    cy + dist * Math.cos(el) * Math.sin(az),
    dist * Math.sin(el),
  );
  overview.ready = true;
  return true;
}

function updateFog(ego) {
  const fog = scene.fog;
  if (!state.roadLimited) {
    fog.near = 1e6;
    fog.far = 2e6;
    return;
  }
  const camDist = Math.hypot(
    camera.position.x - ego.x,
    camera.position.y - ego.y,
    camera.position.z,
  );
  if (state.view === 'bird') {
    // The top-down frustum only sees ~30 m around the ego, so the cut is
    // already outside the frame; keep the visible strip clear.
    fog.near = Math.max(30, camDist - 10);
    fog.far = camDist + 120;
  } else {
    fog.near = Math.max(25, camDist + 20);
    fog.far = Math.max(fog.near + 30, camDist + 78);
  }
}

function chasePose(ego, eye, look) {
  const back = 10.0;
  const side = 1.8;
  eye.set(ego.x - Math.cos(ego.yaw) * back - Math.sin(ego.yaw) * side,
    ego.y - Math.sin(ego.yaw) * back + Math.cos(ego.yaw) * side, 5.4);
  look.set(ego.x + Math.cos(ego.yaw) * 7.0,
    ego.y + Math.sin(ego.yaw) * 7.0, 0.9);
}

function updateCamera(ego, dt) {
  const eye = new THREE.Vector3();
  const look = new THREE.Vector3();
  if (state.view === 'overview' && overview.ready) {
    camera.up.set(0, 0, 1);
    const k = 1 - Math.exp(-4 * dt);
    camEye.lerp(overview.eye, k);
    camLook.lerp(overview.look, k);
    camera.position.copy(camEye);
    camera.lookAt(camLook);
    return;
  }
  if (state.view === 'free') {
    camera.up.set(0, 0, 1);
    const s = Math.sin(free.phi);
    camEye.set(
      free.target.x + free.radius * s * Math.cos(free.theta),
      free.target.y + free.radius * s * Math.sin(free.theta),
      free.target.z + free.radius * Math.cos(free.phi),
    );
    camLook.copy(free.target);
    camera.position.copy(camEye);
    camera.lookAt(camLook);
    return;
  }
  if (state.view === 'bird') {
    eye.set(ego.x, ego.y, 55);
    look.set(ego.x, ego.y, 0);
    camera.up.set(0, 1, 0);
  } else {
    chasePose(ego, eye, look);
    camera.up.set(0, 0, 1);
  }
  const k = 1 - Math.exp(-(state.view === 'bird' ? 9 : 5) * dt);
  camEye.lerp(eye, k);
  camLook.lerp(look, k);
  camera.position.copy(camEye);
  camera.lookAt(camLook);
}

function renderFrame(dt) {
  const ego = egoAt(state.time);
  egoGroup.position.set(ego.x, ego.y, 0.02);
  egoGroup.rotation.set(0, 0, ego.yaw);
  const span = Math.max(1e-6, ego.next.t - ego.frame.t);
  const mix = Math.min(1, Math.max(0, (state.time - ego.frame.t) / span));
  updateRadar(ego.frame);
  updateTracks(ego.frame, ego.next, mix);
  updateLaneBand(ego.frame, ego.next, mix, dt);
  updateProps(ego, dt);
  updateTracedRange(ego);
  updateRoadTiles(ego);
  updateRoadSurface(ego);
  return ego;
}

function tick(now) {
  const dt = Math.min(0.1, (now - (tick.last ?? now)) / 1000);
  tick.last = now;
  if (state.playing) {
    state.time += dt * state.speed;
    if (state.time > state.t1) state.time = state.t0;
  }
  const ego = renderFrame(dt);
  updateCamera(ego, dt);
  updateFog(ego);
  updateHud(ego.frame, ego, now);
  renderer.render(scene, camera);
  requestAnimationFrame(tick);
}

function syncRangeButton() {
  hud.rangeBtn.textContent = state.roadLimited ? '全路径' : '返回局部';
  hud.rangeBtn.classList.toggle('active', !state.roadLimited);
}

function setView(view) {
  const wasOverview = state.view === 'overview';
  if (view === 'free' && state.view !== 'free') enterFree();
  if (view !== 'free') free.drag = null;
  if (view === 'overview') {
    fitOverview();
    state.roadLimited = false;
  } else {
    state.roadLimited = true;
    camera.far = 900;
    camera.updateProjectionMatrix();
  }
  state.view = view;
  if (wasOverview && view !== 'overview') {
    const ego = egoAt(state.time);
    if (view === 'bird') {
      camEye.set(ego.x, ego.y, 55);
      camLook.set(ego.x, ego.y, 0);
    } else {
      chasePose(ego, camEye, camLook);
      if (view === 'free') enterFree();
    }
  }
  hud.viewChase.classList.toggle('active', view === 'chase');
  hud.viewBird.classList.toggle('active', view === 'bird');
  hud.viewFree.classList.toggle('active', view === 'free');
  renderer.domElement.style.cursor = view === 'free' ? 'grab' : '';
  syncRangeButton();
}

function toggleFullPath() {
  if (state.roadLimited) {
    if (['chase', 'bird', 'free'].includes(state.view)) {
      fullReturnView = state.view;
    }
    setView('overview');
  } else {
    setView(fullReturnView || 'chase');
  }
}

function setPlaying(playing) {
  state.playing = playing;
  hud.play.textContent = playing ? '暂停' : '播放';
}

function step(delta) {
  setPlaying(false);
  state.time = Math.min(state.t1, Math.max(state.t0,
    state.time + delta * 0.05));
}

function bindUi() {
  hud.viewChase.onclick = () => setView('chase');
  hud.viewBird.onclick = () => setView('bird');
  hud.viewFree.onclick = () => setView('free');
  syncRangeButton();
  hud.play.onclick = () => setPlaying(!state.playing);
  hud.speedBtn.onclick = () => {
    state.speed = state.speed === 1 ? 2 : 1;
    hud.speedBtn.textContent = `${state.speed}×`;
  };
  hud.laneBtn.onclick = () => {
    state.showLane = !state.showLane;
    hud.laneBtn.classList.toggle('active', state.showLane);
  };
  hud.rangeBtn.onclick = toggleFullPath;
  window.addEventListener('keydown', (event) => {
    if (event.code === 'Space') { event.preventDefault(); setPlaying(!state.playing); }
    if (event.key === '1') setView('chase');
    if (event.key === '2') setView('bird');
    if (event.key === '3') setView('free');
    if (event.key === 'l' || event.key === 'L') hud.laneBtn.onclick();
    if (event.key === 'r' || event.key === 'R') hud.rangeBtn.onclick();
    if (event.key === 'ArrowLeft') step(-1);
    if (event.key === 'ArrowRight') step(1);
  });
  const canvas = renderer.domElement;
  canvas.addEventListener('contextmenu', (event) => {
    if (state.view === 'free') event.preventDefault();
  });
  canvas.addEventListener('pointerdown', (event) => {
    if (state.view !== 'free') return;
    event.preventDefault();
    canvas.setPointerCapture(event.pointerId);
    free.drag = event.button === 2 || event.shiftKey ? 'pan' : 'orbit';
    free.x = event.clientX;
    free.y = event.clientY;
    canvas.style.cursor = 'grabbing';
  });
  canvas.addEventListener('pointermove', (event) => {
    if (!free.drag) return;
    const dx = event.clientX - free.x;
    const dy = event.clientY - free.y;
    free.x = event.clientX;
    free.y = event.clientY;
    if (free.drag === 'orbit') {
      free.theta -= dx * 0.006;
      free.phi = clamp(free.phi + dy * 0.006, 0.06, 1.55);
      return;
    }
    const h = Math.max(1, canvas.clientHeight);
    const scale = 2 * free.radius * Math.tan((camera.fov * Math.PI) / 360) / h;
    const right = new THREE.Vector3(1, 0, 0).applyQuaternion(camera.quaternion);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(camera.quaternion);
    free.target.addScaledVector(right, -dx * scale);
    free.target.addScaledVector(up, dy * scale);
  });
  const endDrag = (event) => {
    if (!free.drag) return;
    free.drag = null;
    canvas.style.cursor = state.view === 'free' ? 'grab' : '';
    if (canvas.hasPointerCapture(event.pointerId)) {
      canvas.releasePointerCapture(event.pointerId);
    }
  };
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);
  canvas.addEventListener('wheel', (event) => {
    if (state.view !== 'free') return;
    event.preventDefault();
    free.radius = clamp(free.radius * Math.exp(event.deltaY * 0.0012), 2.5, 500);
  }, { passive: false });
  window.addEventListener('resize', () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
    if (state.view === 'overview') fitOverview();
  });
}

async function pickLatestScene() {
  // Without ?scene= the viewer falls back to whatever the exporter last
  // registered, so opening the bare page works instead of 404ing on a
  // placeholder path.
  try {
    const response = await fetch('data/index.json', { cache: 'no-store' });
    if (response.ok) {
      const { runs } = await response.json();
      if (Array.isArray(runs) && runs.length) return `data/${runs[0].scene}`;
    }
  } catch (err) {
    // fall through to the explicit message below
  }
  throw new Error('no exported run yet: run "make sr-export SR_RUN=server/artifacts/run_..." first');
}

async function main() {
  try {
    if (!sceneUrl) sceneUrl = await pickLatestScene();
    const response = await fetch(sceneUrl, { cache: 'no-store' });
    if (!response.ok) throw new Error(`${response.status} ${sceneUrl}`);
    const data = await response.json();
    if (!Array.isArray(data.frames) || data.frames.length < 2) {
      throw new Error('scene.json has too few frames');
    }
    state.data = data;
    laneSmooth.valid = false;
    laneSmooth.lost = 0;
    state.frames = data.frames;
    state.t0 = data.frames[0].t;
    state.t1 = data.frames[data.frames.length - 1].t;
    state.time = state.t0;
    hud.title.textContent = `SR HMI · ${data.meta?.run ?? ''}`;
    hud.meta.textContent = `${data.meta?.frames ?? data.frames.length} samples · `
      + `${data.meta?.coordinate ?? ''}`;
    const roadSource = data.meta?.road_source ?? (data.static?.traced
      ? 'sensor' : 'map');
    hud.road.textContent = roadSource === 'sensor'
      ? `perception · ${data.static?.traced?.cells?.length ?? 0} cells`
      : 'map (track.json)';
    buildStatic(data);
    buildProps(data.static?.props || [], sceneUrl);
    buildEgoModel(sceneUrl, data.meta || {});
    bindUi();
    const ego0 = data.frames[0].ego;
    chasePose(ego0, camEye, camLook);
    window.__sr = { state, scene, camera, renderer, egoGroup, trackPool, free };
    requestAnimationFrame(tick);
  } catch (error) {
    hud.error.textContent = `load failed: ${error.message}`;
    hud.error.classList.remove('hidden');
  }
}

main();
