import * as THREE from 'three';

const params = new URLSearchParams(location.search);
const sceneUrl = params.get('scene') || 'data/run/scene.json';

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
  pipSrc: null,
  hudAt: 0,
};

const el = (id) => document.getElementById(id);
const hud = {
  title: el('title'),
  meta: el('meta'),
  mode: el('hud-mode'),
  speed: el('hud-speed'),
  target: el('hud-target'),
  gap: el('hud-gap'),
  ttc: el('hud-ttc'),
  pip: el('pip'),
  play: el('btn-play'),
  viewChase: el('btn-chase'),
  viewBird: el('btn-bird'),
  speedBtn: el('btn-speed'),
  laneBtn: el('btn-lane'),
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

function sectorFan(hfov, inner, outer, color, opacity) {
  const segments = 28;
  const positions = [];
  const point = (r, a) => [r * Math.cos(a), r * Math.sin(a), 0.055];
  for (let i = 0; i < segments; i += 1) {
    const a0 = -hfov / 2 + (hfov * i) / segments;
    const a1 = -hfov / 2 + (hfov * (i + 1)) / segments;
    const i0 = point(inner, a0);
    const o0 = point(outer, a0);
    const o1 = point(outer, a1);
    const i1 = point(inner, a1);
    positions.push(...i0, ...o0, ...o1, ...i0, ...o1, ...i1);
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  const mesh = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({
    color, transparent: true, opacity, depthWrite: false,
    side: THREE.DoubleSide,
  }));
  mesh.renderOrder = 1;
  return mesh;
}

const sensorGroup = new THREE.Group();
egoGroup.add(sensorGroup);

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
let egoPath = null;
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

function buildSensors(meta) {
  const sensors = meta.sensors || {};
  const camera = sensors.camera_hfov_rad ?? 1.2;
  const radar = sensors.radar_hfov_rad ?? 1.6;
  const range = sensors.radar_range_m ?? 80;
  sensorGroup.add(sectorFan(camera, 2.2, Math.min(30, range),
    0x4fc3ff, 0.07));
  sensorGroup.add(sectorFan(radar, 2.2, Math.min(46, range),
    0xb18cff, 0.035));
}

function buildStatic(data) {
  const vec = (p) => new THREE.Vector3(p[0], p[1], p[2] ?? 0.02);
  const center = (data.static?.centerline || []).map(vec);
  const left = (data.static?.road_left || []).map(vec);
  const right = (data.static?.road_right || []).map(vec);
  const shoulderLeft = (data.static?.shoulder_left || []).map(vec);
  const shoulderRight = (data.static?.shoulder_right || []).map(vec);
  const path = (data.static?.path || []).map(vec);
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
  egoPath = setLine(null, path, lineMat(0x2b9cff, 0.22));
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

function updateLaneBand(frame) {
  const lane = frame.lane;
  const show = state.showLane && lane && lane.valid;
  laneBand.visible = show;
  laneLeft.visible = show;
  laneRight.visible = show;
  if (!show) return;
  const meta = state.data.meta || {};
  const half = (meta.lane_width_m ?? 4.0) / 2;
  const ref = meta.lane_reference_m ?? 7.0;
  const s1 = ref + 28;
  const tanPsi = Math.tan(lane.psi || 0);
  const left = [];
  const right = [];
  for (let i = 0; i < LANE_N; i += 1) {
    const s = ref + (s1 - ref) * (i / (LANE_N - 1));
    const ds = s - ref;
    const center = (lane.e || 0) + tanPsi * ds
      + 0.5 * (lane.kappa || 0) * ds * ds;
    left.push([s, center + half, 0.09]);
    right.push([s, center - half, 0.09]);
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
  const total = Math.max(1e-6, state.t1 - state.t0);
  hud.progress.style.width = `${((state.time - state.t0) / total) * 100}%`;
}

function updateCamera(ego, dt) {
  const eye = new THREE.Vector3();
  const look = new THREE.Vector3();
  if (state.view === 'bird') {
    eye.set(ego.x, ego.y, 55);
    look.set(ego.x, ego.y, 0);
    camera.up.set(0, 1, 0);
  } else {
    const back = 10.0;
    const side = 1.8;
    eye.set(ego.x - Math.cos(ego.yaw) * back - Math.sin(ego.yaw) * side,
      ego.y - Math.sin(ego.yaw) * back + Math.cos(ego.yaw) * side, 5.4);
    look.set(ego.x + Math.cos(ego.yaw) * 7.0,
      ego.y + Math.sin(ego.yaw) * 7.0, 0.9);
    camera.up.set(0, 0, 1);
  }
  const k = 1 - Math.exp(-(state.view === 'bird' ? 9 : 5) * dt);
  camEye.lerp(eye, k);
  camLook.lerp(look, k);
  camera.position.copy(camEye);
  camera.lookAt(camLook);
}

function renderFrame() {
  const ego = egoAt(state.time);
  egoGroup.position.set(ego.x, ego.y, 0.02);
  egoGroup.rotation.set(0, 0, ego.yaw);
  const span = Math.max(1e-6, ego.next.t - ego.frame.t);
  const mix = Math.min(1, Math.max(0, (state.time - ego.frame.t) / span));
  updateRadar(ego.frame);
  updateTracks(ego.frame, ego.next, mix);
  updateLaneBand(ego.frame);
  return ego;
}

function tick(now) {
  const dt = Math.min(0.1, (now - (tick.last ?? now)) / 1000);
  tick.last = now;
  if (state.playing) {
    state.time += dt * state.speed;
    if (state.time > state.t1) state.time = state.t0;
  }
  const ego = renderFrame();
  updateCamera(ego, dt);
  updateHud(ego.frame, ego, now);
  renderer.render(scene, camera);
  requestAnimationFrame(tick);
}

function setView(view) {
  state.view = view;
  hud.viewChase.classList.toggle('active', view === 'chase');
  hud.viewBird.classList.toggle('active', view === 'bird');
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
  hud.play.onclick = () => setPlaying(!state.playing);
  hud.speedBtn.onclick = () => {
    state.speed = state.speed === 1 ? 2 : 1;
    hud.speedBtn.textContent = `${state.speed}×`;
  };
  hud.laneBtn.onclick = () => {
    state.showLane = !state.showLane;
    hud.laneBtn.classList.toggle('active', state.showLane);
  };
  window.addEventListener('keydown', (event) => {
    if (event.code === 'Space') { event.preventDefault(); setPlaying(!state.playing); }
    if (event.key === '1') setView('chase');
    if (event.key === '2') setView('bird');
    if (event.key === 'l' || event.key === 'L') hud.laneBtn.onclick();
    if (event.key === 'ArrowLeft') step(-1);
    if (event.key === 'ArrowRight') step(1);
  });
  window.addEventListener('resize', () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
  });
}

async function main() {
  try {
    const response = await fetch(sceneUrl);
    if (!response.ok) throw new Error(`${response.status} ${sceneUrl}`);
    const data = await response.json();
    if (!Array.isArray(data.frames) || data.frames.length < 2) {
      throw new Error('scene.json has too few frames');
    }
    state.data = data;
    state.frames = data.frames;
    state.t0 = data.frames[0].t;
    state.t1 = data.frames[data.frames.length - 1].t;
    state.time = state.t0;
    hud.title.textContent = `SR HMI · ${data.meta?.run ?? ''}`;
    hud.meta.textContent = `${data.meta?.frames ?? data.frames.length} samples · `
      + `${data.meta?.coordinate ?? ''}`;
    buildStatic(data);
    buildSensors(data.meta || {});
    bindUi();
    const ego0 = data.frames[0].ego;
    camEye.set(ego0.x - Math.cos(ego0.yaw) * 10 - Math.sin(ego0.yaw) * 1.8,
      ego0.y - Math.sin(ego0.yaw) * 10 + Math.cos(ego0.yaw) * 1.8, 5.4);
    camLook.set(ego0.x + Math.cos(ego0.yaw) * 7,
      ego0.y + Math.sin(ego0.yaw) * 7, 0.9);
    window.__sr = { state, scene, camera, renderer, egoGroup, trackPool };
    requestAnimationFrame(tick);
  } catch (error) {
    hud.error.textContent = `load failed: ${error.message}`;
    hud.error.classList.remove('hidden');
  }
}

main();
