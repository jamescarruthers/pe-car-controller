// Draws what the WebAssembly module simulates. No physics here: JavaScript
// sends the keys, asks for one frame, and reads poses and gauges back.
import * as THREE from 'three';
import init, { Demo } from './pkg/pe_car_demo.js';

await init();

const $ = (id) => document.getElementById(id);
const canvas = $('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x9db8cf);
scene.fog = new THREE.Fog(0x9db8cf, 120, 420);
const camera = new THREE.PerspectiveCamera(55, 1, 0.1, 800);

scene.add(new THREE.HemisphereLight(0xdfeaf5, 0x4a5058, 1.1));
const sun = new THREE.DirectionalLight(0xfff2dd, 2.2);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -40, right: 40, top: 40, bottom: -40, near: 1, far: 200 });
scene.add(sun, sun.target);

// The controller's frame is left-handed (x right, y up, z forward); three.js
// is right-handed. Mirroring x on the way out shows the simulation as it is,
// so steer +1 still turns right on screen and nothing in the physics changes.
const setPosition = (object, x, y, z) => object.position.set(-x, y, z);
const setRotation = (object, x, y, z, w) => object.quaternion.set(x, -y, -z, w);

function checker(light, dark, cells) {
  const c = document.createElement('canvas');
  c.width = c.height = 256;
  const g = c.getContext('2d');
  const size = 256 / cells;
  for (let i = 0; i < cells; i++) for (let j = 0; j < cells; j++) {
    g.fillStyle = (i + j) % 2 ? light : dark;
    g.fillRect(i * size, j * size, size, size);
  }
  const texture = new THREE.CanvasTexture(c);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
}

const looks = {
  asphalt: { color: 0xffffff, map: ['#565c62', '#4d5359'], tile: 10 },
  ice: { color: 0xcfeaf7, roughness: 0.15 },
  gravel: { color: 0xa89678, map: ['#b3a184', '#9c8a6d'], tile: 1 },
  wet: { color: 0x39424a, roughness: 0.25 },
  ramp: { color: 0xd9b45a },
  kerb: { color: 0xd65a4a },
  turntable: { color: 0x6c8fb5, map: ['#7f9fc2', '#5f82a8'], tile: 3 },
  shuttle: { color: 0x7fb58a, map: ['#8fc49a', '#6ea679'], tile: 3 },
  crate: { color: 0xb98a55 },
  car: { color: 0xd8413a, roughness: 0.35, metalness: 0.3 },
};

function material(name, half) {
  const look = looks[name] ?? { color: 0x888888 };
  const m = new THREE.MeshStandardMaterial({
    color: look.color, roughness: look.roughness ?? 0.9, metalness: look.metalness ?? 0,
  });
  if (look.map) {
    m.map = checker(look.map[0], look.map[1], 2);
    m.map.repeat.set(half[0] / look.tile, half[2] / look.tile);
  }
  return m;
}

let demo, world, wheelMeshes, moving, description;
let carLength = 2.2;

// The car as drawn: a hull, a cabin and lights, inside the collider's box.
// The wheels stand outside it, where they can be seen.
function carBody(box) {
  const [hx, hy, hz] = box.half;
  const body = new THREE.Group();
  setPosition(body, ...box.offset);
  const paint = material('car', box.half);
  const glass = new THREE.MeshStandardMaterial({ color: 0x1d262e, roughness: 0.2, metalness: 0.5 });
  const tall = hy > 0.75; // a van or a truck: the cabin runs nearly the whole length
  const part = (w, h, l, y, z, m) => {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, l), m);
    mesh.position.set(0, y, z);
    mesh.castShadow = true;
    body.add(mesh);
    return mesh;
  };
  const hull = hy * (tall ? 0.7 : 1.0);
  part(hx * 2, hull, hz * 2, -hy + hull / 2, 0, paint);
  const cabin = hy * 2 - hull;
  if (tall) {
    part(hx * 1.9, cabin, hz * 0.45, -hy + hull + cabin / 2, hz * 0.5, glass);
    part(hx * 2, cabin, hz * 1.3, -hy + hull + cabin / 2, -hz * 0.33, paint);
  } else {
    part(hx * 1.8, cabin, hz * 0.95, -hy + hull + cabin / 2, -hz * 0.12, glass);
  }
  const lamp = (color, z) => {
    for (const side of [-1, 1]) {
      const mesh = part(hx * 0.45, hull * 0.25, 0.06, -hy + hull * 0.7, z, new THREE.MeshBasicMaterial({ color }));
      mesh.position.x = side * hx * 0.62;
      mesh.castShadow = false;
    }
  };
  lamp(0xfff4c8, hz);
  lamp(0xd01818, -hz);
  return body;
}
const wheelBoxes = [];

function build(vehicle, electric) {
  demo?.free();
  if (world) scene.remove(world);
  demo = new Demo(vehicle, electric);
  description = JSON.parse(demo.scene());
  world = new THREE.Group();
  scene.add(world);
  moving = new Array(description.movers).fill(null);

  for (const box of description.boxes) {
    const [hx, hy, hz] = box.half;
    const group = new THREE.Group();
    setPosition(group, ...box.position);
    setRotation(group, ...box.rotation);
    if (box.color === 'car') {
      group.add(carBody(box));
      carLength = hz;
    } else {
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(hx * 2, hy * 2, hz * 2), material(box.color, box.half));
      mesh.receiveShadow = true;
      mesh.castShadow = box.color !== 'asphalt' && hy > 0.05;
      group.add(mesh);
    }
    if (box.moving >= 0) moving[box.moving] = group;
    world.add(group);
  }

  wheelMeshes = description.wheels.map((wheel) => {
    const group = new THREE.Group();
    const tire = new THREE.Mesh(
      new THREE.CylinderGeometry(wheel.radius, wheel.radius, wheel.width, 28),
      new THREE.MeshStandardMaterial({ color: 0x15181b, roughness: 0.85 }));
    tire.rotation.z = Math.PI / 2; // the cylinder's axis onto the axle, x
    tire.castShadow = true;
    const rim = new THREE.Mesh(
      new THREE.BoxGeometry(wheel.width * 1.04, wheel.radius * 1.3, wheel.radius * 0.3),
      new THREE.MeshStandardMaterial({ color: 0xc9d1d8, roughness: 0.4, metalness: 0.6 }));
    const rim2 = rim.clone();
    rim2.rotation.x = Math.PI / 2;
    group.add(tire, rim, rim2);
    world.add(group);
    return group;
  });

  const grid = $('wheels');
  grid.replaceChildren();
  wheelBoxes.length = 0;
  for (let i = 0; i < description.wheels.length; i++) {
    const div = document.createElement('div');
    grid.append(div);
    wheelBoxes.push(div);
  }
  applyAssists();
  marks.count = 0;
  nextMark = 0;
}

// Tire marks: flat dark squares where a tire slides, reused in a ring.
const MARKS = 4000;
const marks = new THREE.InstancedMesh(
  new THREE.PlaneGeometry(0.24, 0.3).rotateX(-Math.PI / 2),
  new THREE.MeshBasicMaterial({ color: 0x111111, transparent: true, opacity: 0.35, depthWrite: false }),
  MARKS);
marks.count = 0;
marks.frustumCulled = false;
scene.add(marks);
let nextMark = 0;
const markMatrix = new THREE.Matrix4();

function addMark(x, y, z) {
  markMatrix.makeTranslation(-x, y + 0.03, z);
  marks.setMatrixAt(nextMark, markMatrix);
  nextMark = (nextMark + 1) % MARKS;
  marks.count = Math.min(marks.count + 1, MARKS);
  marks.instanceMatrix.needsUpdate = true;
}

// --- Options ---
const vehicleSelect = $('vehicle');
Demo.vehicle_names().split('\n').forEach((name, i) => vehicleSelect.add(new Option(name, i)));
const rebuild = () => build(Number(vehicleSelect.value), $('drive').value === '1');
vehicleSelect.onchange = rebuild;
$('drive').onchange = rebuild;

function applyAssists() {
  const on = (id) => ($(id).checked ? 1 : 0);
  demo.set_assists(on('a-steering'), on('a-traction'), on('a-drift'), on('a-brakes'));
  demo.set_pedal_ramps($('a-ramps').checked);
}
for (const id of ['a-steering', 'a-traction', 'a-drift', 'a-brakes', 'a-ramps']) $(id).onchange = applyAssists;
for (const element of document.querySelectorAll('select, input')) {
  element.addEventListener('keydown', (e) => e.stopPropagation()); // arrow keys drive, not the menus
  element.addEventListener('change', () => element.blur());
}

// --- Input ---
const keys = new Set();
let cameraMode = 0;
addEventListener('keydown', (e) => {
  if (e.repeat) return;
  keys.add(e.code);
  if (e.code === 'KeyR') demo.reset(false);
  if (e.code === 'Backspace') demo.reset(true);
  if (e.code === 'KeyC') cameraMode = (cameraMode + 1) % 3;
  if (e.code === 'KeyH') $('panel').classList.toggle('hidden');
  if (['Space', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'Backspace'].includes(e.code)) e.preventDefault();
});
addEventListener('keyup', (e) => keys.delete(e.code));
addEventListener('blur', () => keys.clear());
const down = (...codes) => (codes.some((c) => keys.has(c)) ? 1 : 0);

// --- Touch: a pad to steer, pedals to hold. Pointer events, so several fingers work at once. ---
const touch = { accelerator: 0, brake: 0, handbrake: 0, steer: 0 };
const STEER_TRAVEL = 70; // px of drag for full lock

function enableTouch() {
  if (document.body.classList.contains('touch')) return;
  document.body.classList.add('touch');
  $('panel').classList.add('hidden'); // the options start closed; the menu button opens them
}
if (matchMedia('(pointer: coarse)').matches) enableTouch();
addEventListener('touchstart', enableTouch, { once: true, passive: true });

for (const pedal of document.querySelectorAll('[data-hold]')) {
  const set = (value) => (e) => {
    e.preventDefault();
    if (value) pedal.setPointerCapture(e.pointerId);
    touch[pedal.dataset.hold] = value;
    pedal.classList.toggle('held', value > 0);
  };
  pedal.addEventListener('pointerdown', set(1));
  pedal.addEventListener('pointerup', set(0));
  pedal.addEventListener('pointercancel', set(0));
  pedal.addEventListener('lostpointercapture', set(0));
}

// The pad steers by how far the finger has moved from where it came down,
// so it does not matter where on the pad the thumb lands.
const steerPad = $('steer-pad');
const steerKnob = $('steer-knob');
let steerPointer = null;
let steerOrigin = 0;
const steerTo = (value) => {
  touch.steer = value;
  steerKnob.style.transform = `translateX(${value * STEER_TRAVEL}px)`;
};
steerPad.addEventListener('pointerdown', (e) => {
  e.preventDefault();
  steerPad.setPointerCapture(e.pointerId);
  steerPointer = e.pointerId;
  steerOrigin = e.clientX;
  steerPad.classList.add('held');
  steerTo(0);
});
steerPad.addEventListener('pointermove', (e) => {
  if (e.pointerId !== steerPointer) return;
  steerTo(Math.max(-1, Math.min(1, (e.clientX - steerOrigin) / STEER_TRAVEL)));
});
const steerEnd = (e) => {
  if (e.pointerId !== steerPointer) return;
  steerPointer = null;
  steerPad.classList.remove('held');
  steerTo(0);
};
steerPad.addEventListener('pointerup', steerEnd);
steerPad.addEventListener('pointercancel', steerEnd);
steerPad.addEventListener('lostpointercapture', steerEnd);

const touchActions = {
  menu: () => $('panel').classList.toggle('hidden'),
  camera: () => (cameraMode = (cameraMode + 1) % 3),
  right: () => demo.reset(false),
  start: () => demo.reset(true),
};
for (const button of document.querySelectorAll('#touch [data-action]')) {
  button.addEventListener('click', () => touchActions[button.dataset.action]());
}
// No long-press menu, no pinch zoom, no double-tap zoom while driving.
for (const type of ['contextmenu', 'gesturestart', 'dblclick']) {
  addEventListener(type, (e) => document.body.classList.contains('touch') && e.preventDefault());
}

function readControls() {
  let accelerator = down('KeyW', 'ArrowUp');
  let brake = down('KeyS', 'ArrowDown');
  let handbrake = down('Space');
  let steer = down('KeyD', 'ArrowRight') - down('KeyA', 'ArrowLeft');
  const pad = navigator.getGamepads?.().find((p) => p && p.connected);
  if (pad) {
    const dead = (v) => (Math.abs(v) < 0.08 ? 0 : v);
    accelerator = Math.max(accelerator, pad.buttons[7]?.value ?? 0);
    brake = Math.max(brake, pad.buttons[6]?.value ?? 0);
    handbrake = Math.max(handbrake, pad.buttons[0]?.value ?? 0);
    if (steer === 0) steer = dead(pad.axes[0] ?? 0);
  }
  accelerator = Math.max(accelerator, touch.accelerator);
  brake = Math.max(brake, touch.brake);
  handbrake = Math.max(handbrake, touch.handbrake);
  if (steer === 0) steer = touch.steer;
  demo.set_controls(accelerator, brake, handbrake, steer);
}

// --- Camera ---
const eye = new THREE.Vector3(0, 4, -9);
const look = new THREE.Vector3();
const forward = new THREE.Vector3();
const wanted = new THREE.Vector3();

function updateCamera(car, frameTime, snap) {
  forward.set(0, 0, 1).applyQuaternion(car.quaternion).setY(0).normalize();
  if (cameraMode === 2) {
    wanted.copy(car.position).add(new THREE.Vector3(0, 34, -0.01));
  } else {
    const scale = carLength / 2.2;
    const [back, up] = cameraMode === 0 ? [8.5 * scale, 3.2 * scale] : [4.6 * scale, 1.9 * scale];
    wanted.copy(car.position).addScaledVector(forward, -back).add(new THREE.Vector3(0, up, 0));
  }
  eye.lerp(wanted, snap ? 1 : 1 - Math.exp(-frameTime * 5));
  look.copy(car.position).add(new THREE.Vector3(0, 1.0, 0));
  camera.position.copy(eye);
  camera.lookAt(look);
  sun.position.copy(car.position).add(new THREE.Vector3(30, 60, -20));
  sun.target.position.copy(car.position);
}

function resize() {
  const { clientWidth: w, clientHeight: h } = canvas;
  if (canvas.width !== Math.round(w * renderer.getPixelRatio()) || canvas.height !== Math.round(h * renderer.getPixelRatio())) {
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    // A tall window keeps the sideways view of a wide one, so the car does not fill a phone held upright.
    camera.fov = w >= h ? 55 : Math.min(100, (2 * Math.atan(Math.tan((55 * Math.PI) / 360) * 1.3 * (h / w)) * 180) / Math.PI);
    camera.updateProjectionMatrix();
  }
}

// --- Gauges ---
const surfaceName = (grip) =>
  grip > 0.97 ? 'dry asphalt' : grip > 0.69 && grip < 0.71 ? 'wet / gravel' : grip < 0.2 ? 'ice' : `grip ${grip.toFixed(2)}`;

function updateHud(t) {
  $('speed').textContent = Math.round(Math.abs(t[0]));
  $('gear').textContent = t[2] < 0 ? 'R' : t[2] === 0 ? '–' : t[2];
  $('rpm').style.width = `${Math.min(100, (t[1] / description.maxRpm) * 100)}%`;
  $('rpm-text').textContent = Math.round(t[1] / 10) * 10;
  $('throttle').style.height = `${Math.abs(t[3]) * 100}%`;
  $('brake').style.height = `${Math.max(t[4], t[6]) * 100}%`;
  $('steer').style.left = `${50 + t[5] * 50}%`;
  let lowestGrip = 1;
  wheelBoxes.forEach((div, i) => {
    const w = 12 + i * 8;
    const flags = t[w];
    const grounded = flags & 1;
    div.className = !grounded ? 'air' : flags & 4 ? 'lock' : flags & 2 ? 'spin' : flags & 8 ? 'abs' : 'grip';
    div.textContent = grounded ? `slip ${Math.round(t[w + 1] * 100) || 0}% · ${Math.round(t[w + 2])}°` : 'in the air';
    if (grounded) lowestGrip = Math.min(lowestGrip, t[w + 4]);
    const sliding = (flags & 6) || (Math.abs(t[w + 2]) > 9 && Math.abs(t[0]) > 15);
    if (grounded && sliding && Math.abs(t[0]) > 2) addMark(t[w + 5], t[w + 6], t[w + 7]);
  });
  const state = t[11] < 0.3 ? 'on its roof: press R' : t[8] > 0.5 ? `drift ${t[7].toFixed(0)}°` : surfaceName(lowestGrip);
  $('state').textContent = state;
}

// --- The loop ---
build(0, false);
$('loading').remove();
let last = performance.now();
let first = true;

function frame(now) {
  const frameTime = Math.min((now - last) / 1000, 0.25);
  last = now;
  resize();
  readControls();
  demo.frame(frameTime); // fixed 50 Hz steps inside; the rest is carried over

  const poses = demo.poses();
  const place = (object, i) => {
    const o = i * 7;
    setPosition(object, poses[o], poses[o + 1], poses[o + 2]);
    setRotation(object, poses[o + 3], poses[o + 4], poses[o + 5], poses[o + 6]);
  };
  moving.forEach((group, i) => group && place(group, i));
  wheelMeshes.forEach((mesh, i) => place(mesh, moving.length + i));

  updateHud(demo.telemetry());
  updateCamera(moving[0], frameTime, first);
  first = false;
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);

// For the console and for tests.
window.demo = () => demo;
