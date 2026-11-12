// Replay viewer for the robotics simulator.
// Sim frame: inches, +x right, +y up the map, +z up, heading in degrees CCW from +x.
// Three.js is Y-up, so everything lives in one "root" group rotated -90 degrees about X.

import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const $ = (id) => document.getElementById(id);
const rad = (deg) => (deg * Math.PI) / 180;

// ---------------------------------------------------------------- constants (inches)
const TAG_SIZE = 8.5; // 10 modules of 0.85"
const PLATE_RADIUS = 5.22;
const PLATE_THICK = 0.78;
const STEM_RADIUS = 0.42;
const STEM_HEIGHT = 5;
const MEAL_SIZE = 5;
const DISC_THICK = 0.75; // plywood base
const PLYWOOD = 0xcfa972;
const ARM_SPREAD = 5; // claw tubes sit this far left/right of the robot's center line
const ARM_RADIUS = 0.5;
const TABLE_TOP_Z = 3.625;
const CAM_PX = 2; // camera panel is drawn at 2x the 320x240 sensor
const EVENT_COLORS = {
  button: "#7c8aa5", entered: "#2563eb", exited: "#7c3aed", collision: "#ea580c",
  release: "#0891b2", score: "#16a34a", "no score": "#dc2626", penalty: "#dc2626",
  note: "#98a2b3", error: "#dc2626",
};

// ---------------------------------------------------------------- scene
const root = new THREE.Group();
root.rotation.x = -Math.PI / 2; // sim (x, y, z) -> three (x, z, -y)

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xdfe3e8);
scene.add(root);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f98, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.8);
sun.position.set(60, 150, 80);
scene.add(sun);

const floor = new THREE.Mesh(
  new THREE.PlaneGeometry(360, 360),
  new THREE.MeshStandardMaterial({ color: 0x3a3d42, roughness: 1 })
);
floor.position.z = -0.05; // plane faces +z already (sim frame)
root.add(floor);

// Everything that depends on the loaded replay lives in here, so a new replay can replace it.
let runGroup = new THREE.Group();
root.add(runGroup);

// ---------------------------------------------------------------- main 3D view
const view3d = $("view3d");
const renderer = new THREE.WebGLRenderer({ antialias: true });
view3d.prepend(renderer.domElement);

const orbitCam = new THREE.PerspectiveCamera(50, 1, 1, 1500);
orbitCam.position.set(0, 110, 130); // sim (0, -130, 110): in front of the room, looking in
const controls = new OrbitControls(orbitCam, renderer.domElement);
controls.target.set(0, 0, 0);
controls.update();

function resizeMain() {
  const w = view3d.clientWidth, h = view3d.clientHeight;
  renderer.setSize(w, h, false);
  orbitCam.aspect = w / Math.max(h, 1);
  orbitCam.updateProjectionMatrix();
}
new ResizeObserver(resizeMain).observe(view3d);

// ---------------------------------------------------------------- robot camera view (640x480)
const camRenderer = new THREE.WebGLRenderer({ antialias: true });
camRenderer.setPixelRatio(1);
camRenderer.setSize(320 * CAM_PX, 240 * CAM_PX, false);
$("camBox").prepend(camRenderer.domElement);
const simCam = new THREE.PerspectiveCamera(60, 4 / 3, 0.5, 600);
const overlay = $("overlay");
const octx = overlay.getContext("2d");

// Sim-frame vector (x, y, z) -> three.js world vector (x, z, -y).
function toThree(v) {
  return new THREE.Vector3(v[0], v[2], -v[1]);
}

// Same math as sim/camera.py camera_pose(). distortion_k1 is 0 so lens distortion is ignored here.
function cameraPose(x, y, headingDeg, cam) {
  const h = rad(headingDeg);
  const pos = [
    x + cam.forward * Math.cos(h) - cam.left * Math.sin(h),
    y + cam.forward * Math.sin(h) + cam.left * Math.cos(h),
    cam.height,
  ];
  const yaw = h + rad(cam.yaw_left);
  const p = rad(cam.pitch_down);
  const fwd = [Math.cos(yaw) * Math.cos(p), Math.sin(yaw) * Math.cos(p), -Math.sin(p)];
  const right = [Math.sin(yaw), -Math.cos(yaw), 0];
  const down = [
    fwd[1] * right[2] - fwd[2] * right[1],
    fwd[2] * right[0] - fwd[0] * right[2],
    fwd[0] * right[1] - fwd[1] * right[0],
  ];
  return { pos, fwd, right, down };
}

// Place the three.js camera so its +X = right, +Y = up (-down), +Z = backwards (-fwd).
function aimSimCamera(pose, cam) {
  const basis = new THREE.Matrix4().makeBasis(
    toThree(pose.right),
    toThree(pose.down).negate(),
    toThree(pose.fwd).negate()
  );
  simCam.position.copy(toThree(pose.pos));
  simCam.quaternion.setFromRotationMatrix(basis);
  simCam.fov = (2 * Math.atan(cam.image_height / 2 / cam.focal_px) * 180) / Math.PI;
  simCam.aspect = cam.image_width / cam.image_height;
  simCam.updateProjectionMatrix();
  simCam.updateMatrixWorld(true);
}

// ---------------------------------------------------------------- field model
const fieldLoader = new GLTFLoader();
fieldLoader.load(
  "./assets/field.glb",
  (gltf) => root.add(gltf.scene),
  undefined,
  () => showToast("Could not load assets/field.glb (tags and robot still work).")
);

// ---------------------------------------------------------------- building run objects
let run = null; // the loaded replay JSON
let robot = null; // pieces of the robot, see buildRobot()
let tagLabels = []; // sprites, so they can be toggled
let heldPlate = null;
let releasedPlate = null;
let cameraBody = null; // small box + frustum, parented to the robot

function mat(color) {
  return new THREE.MeshStandardMaterial({ color, roughness: 0.7 });
}

function box(sx, sy, sz, color) {
  return new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat(color));
}

// Cylinder whose axis is +Z (sim up). Origin is at the bottom center.
function cylinder(radius, height, color) {
  const geo = new THREE.CylinderGeometry(radius, radius, height, 32);
  geo.rotateX(Math.PI / 2);
  geo.translate(0, 0, height / 2);
  return new THREE.Mesh(geo, mat(color));
}

// A plate with its stem and a meal on top. Origin = bottom center of the plate.
function buildPlate(mealHeight) {
  const group = new THREE.Group();
  group.add(cylinder(PLATE_RADIUS, PLATE_THICK, 0xf5f5f5));

  const stem = cylinder(STEM_RADIUS, STEM_HEIGHT, 0xcccccc);
  stem.position.z = PLATE_THICK;
  group.add(stem);

  const meal = box(MEAL_SIZE, MEAL_SIZE, mealHeight, 0xe8863a);
  meal.position.z = PLATE_THICK + mealHeight / 2;
  group.add(meal);
  return group;
}

// AprilTag texture: 10x10 modules (9x9 pattern + half a module of white margin), 2 px per module.
function tagTexture(pattern) {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 20;
  const ctx = canvas.getContext("2d");
  ctx.fillStyle = "#fff";
  ctx.fillRect(0, 0, 20, 20);
  ctx.fillStyle = "#000";
  pattern.forEach((row, r) => {
    [...row].forEach((cell, c) => {
      if (cell === "1") ctx.fillRect(1 + c * 2, 1 + r * 2, 2, 2);
    });
  });
  const texture = new THREE.CanvasTexture(canvas);
  texture.magFilter = THREE.NearestFilter;
  texture.minFilter = THREE.NearestFilter;
  texture.generateMipmaps = false;
  return texture;
}

function labelSprite(text) {
  const canvas = document.createElement("canvas");
  canvas.width = 128;
  canvas.height = 64;
  const ctx = canvas.getContext("2d");
  ctx.fillStyle = "rgba(255,255,255,0.9)";
  ctx.fillRect(0, 0, 128, 64);
  ctx.fillStyle = "#111";
  ctx.font = "bold 44px sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, 64, 34);
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(canvas) }));
  sprite.scale.set(4, 2, 1);
  return sprite;
}

function buildTags(tags) {
  tagLabels = [];
  for (const tag of tags) {
    const normal = new THREE.Vector3(...tag.normal);
    const up = new THREE.Vector3(...tag.up);
    const side = new THREE.Vector3().crossVectors(up, normal); // plane local +X
    const mesh = new THREE.Mesh(
      new THREE.PlaneGeometry(TAG_SIZE, TAG_SIZE),
      new THREE.MeshBasicMaterial({ map: tagTexture(tag.pattern) })
    );
    mesh.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(side, up, normal));
    mesh.position.set(...tag.center).addScaledVector(normal, 0.03);
    runGroup.add(mesh);

    const label = labelSprite(String(tag.id));
    label.position.set(...tag.center).addScaledVector(normal, 1).addScaledVector(up, 6);
    runGroup.add(label);
    tagLabels.push(label);
  }
}

// A thin cylinder from point a to point b (sim frame). Call placeTube again to move it.
function tube(radius, color) {
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, 1, 12), mat(color));
  mesh.userData.up = new THREE.Vector3(0, 1, 0); // CylinderGeometry's axis is +Y
  return mesh;
}

function placeTube(mesh, a, b) {
  const from = new THREE.Vector3(...a), to = new THREE.Vector3(...b);
  mesh.position.copy(from).add(to).multiplyScalar(0.5);
  mesh.scale.y = from.distanceTo(to);
  mesh.quaternion.setFromUnitVectors(mesh.userData.up, to.sub(from).normalize());
}

// Builds the robot from cfg.parts: circle -> plywood disc, "*wheel*" rect -> wooden wheel,
// other rect -> dark box. Then adds the camera post, brain box and the white claw arm.
function buildRobot(cfg, cam) {
  const group = new THREE.Group();
  const parts = { group, reach: cfg.claw_reach };

  let baseRadius = 9;
  let discTop = 0;
  for (const part of cfg.parts) {
    const [z0, z1] = part.z;
    if (part.shape === "circle") {
      const disc = cylinder(part.r, DISC_THICK, PLYWOOD);
      disc.position.set(part.x, part.y, z0);
      group.add(disc);
      baseRadius = part.r;
      discTop = z0 + DISC_THICK;
    } else if (part.name.includes("wheel")) {
      // CylinderGeometry's axis is already +Y, which is the robot's axle direction.
      const wheel = new THREE.Mesh(
        new THREE.CylinderGeometry(part.length / 2, part.length / 2, part.width, 40), mat(PLYWOOD));
      wheel.position.set(part.x, part.y, z0 + part.length / 2);
      group.add(wheel);
    } else {
      const block = box(part.length, part.width, z1 - z0, 0x222222);
      block.position.set(part.x, part.y, (z0 + z1) / 2);
      group.add(block);
    }
  }
  parts.size = baseRadius;

  // VEX brain near the back edge, on top of the disc.
  const brain = box(5, 3.5, 1.5, 0x1d1d1f);
  brain.position.set(-(baseRadius - 4), 0, discTop + 0.75);
  group.add(brain);

  // Camera post: from the disc up to the camera body (at the disc's edge when the camera
  // hangs out past it, over the plate).
  const postHeight = cam.height - discTop;
  const post = box(1, 1, postHeight, 0x1d1d1f);
  const onDisc = Math.min(1, (baseRadius - 1) / Math.hypot(cam.forward, cam.left));
  post.position.set(cam.forward * onDisc, cam.left * onDisc, discTop + postHeight / 2);
  group.add(post);

  // Claw arm: two white tubes. Each goes from a pivot on the disc up and forward to an elbow,
  // then down to the plate. The elbow follows the lift height (see updateRobot).
  parts.arm = [-1, 1].map((side) => ({
    y: side * ARM_SPREAD,
    upper: tube(ARM_RADIUS, 0xf2f2f2),
    lower: tube(ARM_RADIUS, 0xf2f2f2),
  }));
  parts.arm.forEach((a) => group.add(a.upper, a.lower));
  parts.pivotX = -2;
  parts.discTop = discTop;

  heldPlate = buildPlate(cfg.meal_height);
  group.add(heldPlate);

  // Camera body, with a frustum drawn 30" out.
  cameraBody = new THREE.Group();
  cameraBody.position.set(cam.forward, cam.left, cam.height);
  cameraBody.rotation.order = "ZYX";
  cameraBody.rotation.set(0, rad(cam.pitch_down), rad(cam.yaw_left));
  cameraBody.add(box(1.5, 2.5, 1.5, 0x111111));
  cameraBody.add(buildFrustum(cam, 30));
  group.add(cameraBody);
  return parts;
}

// Lines from the camera to the four image corners. Camera-local frame: +x forward, +y left, +z up.
function buildFrustum(cam, distance) {
  const corners = [[0, 0], [cam.image_width, 0], [cam.image_width, cam.image_height], [0, cam.image_height]];
  const points = [];
  const ends = corners.map(([u, v]) => new THREE.Vector3(
    distance,
    (-distance * (u - cam.image_width / 2)) / cam.focal_px,
    (-distance * (v - cam.image_height / 2)) / cam.focal_px
  ));
  ends.forEach((end, i) => {
    points.push(new THREE.Vector3(), end, end, ends[(i + 1) % 4]);
  });
  const lines = new THREE.LineSegments(
    new THREE.BufferGeometry().setFromPoints(points),
    new THREE.LineBasicMaterial({ color: 0xff2d95 })
  );
  lines.name = "frustum";
  lines.visible = $("chkFrustum").checked;
  return lines;
}

function disposeGroup(group) {
  group.traverse((obj) => {
    obj.geometry?.dispose();
    const material = obj.material;
    if (material) {
      material.map?.dispose();
      material.dispose();
    }
  });
}

function buildRun(data) {
  root.remove(runGroup);
  disposeGroup(runGroup);
  runGroup = new THREE.Group();
  root.add(runGroup);

  buildTags(data.tags);
  robot = buildRobot(data.robot, data.camera);
  runGroup.add(robot.group);

  // The robot's own plate after release.
  releasedPlate = buildPlate(data.robot.meal_height);
  releasedPlate.visible = false;
  if (data.plate_pos) releasedPlate.position.set(...data.plate_pos);
  runGroup.add(releasedPlate);

  // Other teams' meals that were on the tables from the start.
  for (const [x, y] of data.placed) {
    const isOurs = data.plate_pos && Math.hypot(x - data.plate_pos[0], y - data.plate_pos[1]) < 0.05;
    if (isOurs) continue;
    const plate = buildPlate(data.robot.meal_height);
    plate.position.set(x, y, TABLE_TOP_Z);
    runGroup.add(plate);
  }
  applyToggles();
}

// ---------------------------------------------------------------- reading the replay at time t
function sampleAt(t) {
  const s = run.samples;
  let lo = 0, hi = s.length - 1;
  while (lo < hi) { // last sample with time <= t
    const mid = (lo + hi + 1) >> 1;
    if (s[mid][0] <= t) lo = mid; else hi = mid - 1;
  }
  const a = s[lo], b = s[Math.min(lo + 1, s.length - 1)];
  const span = b[0] - a[0];
  const k = span > 0 ? Math.min(Math.max((t - a[0]) / span, 0), 1) : 0;
  const mix = (p, q) => p + (q - p) * k;
  const turn = ((b[3] - a[3] + 540) % 360) - 180; // shortest way around
  return {
    x: mix(a[1], b[1]), y: mix(a[2], b[2]), heading: a[3] + turn * k,
    lift: mix(a[4], b[4]), claw: mix(a[5], b[5]), plate: a[6],
  };
}

// The newest camera frame the robot code could have read by time t.
function latestFrame(t) {
  let best = null;
  for (const frame of run.frames) {
    if (frame.avail <= t && (!best || frame.avail >= best.avail)) best = frame;
  }
  return best;
}

// ---------------------------------------------------------------- per-frame updates
let time = 0;
let duration = 0;
let playing = false;
let cameraDirty = true;
let viewMode = "free";

function updateRobot(s) {
  const r = robot;
  r.group.position.set(s.x, s.y, 0);
  r.group.rotation.z = rad(s.heading);

  // Elbow sits above the plate and halfway back to the pivot; the hand end meets the plate stem.
  const elbowX = (r.pivotX + r.reach) / 2;
  const elbowZ = s.lift + STEM_HEIGHT + 4;
  for (const arm of r.arm) {
    placeTube(arm.upper, [r.pivotX, arm.y, r.discTop], [elbowX, arm.y, elbowZ]);
    placeTube(arm.lower, [elbowX, arm.y, elbowZ], [r.reach, arm.y * 0.4, s.lift + PLATE_THICK + STEM_HEIGHT]);
  }

  const held = s.plate === "held" || !run.plate_pos;
  heldPlate.visible = held;
  heldPlate.position.set(r.reach, 0, s.lift);
  releasedPlate.visible = !held;
}

function updateHud(s) {
  $("hud").textContent =
    `t ${time.toFixed(2)} s\n` +
    `x ${s.x.toFixed(1)}  y ${s.y.toFixed(1)}  heading ${s.heading.toFixed(1)}\n` +
    `lift ${s.lift.toFixed(2)}"  claw ${s.claw.toFixed(0)} deg\n` +
    `plate: ${s.plate}`;
}

function updateCameraView(s) {
  const pose = cameraPose(s.x, s.y, s.heading, run.camera);
  aimSimCamera(pose, run.camera);

  // Hide things the real camera wouldn't show (its own body, our debug labels). The claw arm
  // is hidden too: the sim blocks the part of the image the real arm covers (camera.self_mask),
  // shaded in drawDetections.
  const hidden = [cameraBody, ...robot.arm.flatMap((a) => [a.upper, a.lower])];
  hidden.forEach((o) => (o.visible = false));
  tagLabels.forEach((l) => (l.visible = false));
  camRenderer.render(scene, simCam);
  hidden.forEach((o) => (o.visible = true));
  tagLabels.forEach((l) => (l.visible = $("chkLabels").checked));

  drawDetections(latestFrame(time));
}

function drawDetections(frame) {
  octx.clearRect(0, 0, overlay.width, overlay.height);
  // Where our own claw arm covers the real camera's view (tags there are never detected).
  octx.fillStyle = "rgba(120, 120, 120, 0.75)";
  for (const [u0, v0, u1, v1] of run.camera.self_mask || []) {
    octx.fillRect(u0 * CAM_PX, v0 * CAM_PX, (u1 - u0) * CAM_PX, (v1 - v0) * CAM_PX);
  }
  const rows = $("detections");
  const rejected = $("rejected");
  rows.innerHTML = "";
  rejected.innerHTML = "";

  if (!frame) {
    $("frameInfo").textContent = "No camera frame available to the robot code yet.";
    return;
  }
  $("frameInfo").textContent =
    `Frame captured at ${frame.t.toFixed(2)} s, readable from ${frame.avail.toFixed(2)} s ` +
    `(${(time - frame.avail).toFixed(2)} s old)`;

  octx.font = "bold 16px sans-serif";
  octx.textBaseline = "bottom";
  for (const o of frame.objects) {
    const S = CAM_PX;
    octx.lineWidth = 2;

    octx.strokeStyle = "#ffd400"; // bounding box
    octx.strokeRect(o.originX * S, o.originY * S, o.width * S, o.height * S);

    octx.strokeStyle = "#22ff66"; // tag corners
    octx.beginPath();
    o.tag_x.forEach((px, i) => {
      if (i === 0) octx.moveTo(px * S, o.tag_y[i] * S); else octx.lineTo(px * S, o.tag_y[i] * S);
    });
    octx.closePath();
    octx.stroke();

    const label = `id ${o.id}`;
    const labelY = Math.max(o.originY * S, 20);
    octx.fillStyle = "rgba(0,0,0,0.7)";
    octx.fillRect(o.originX * S, labelY - 18, octx.measureText(label).width + 8, 18);
    octx.fillStyle = "#ffd400";
    octx.fillText(label, o.originX * S + 4, labelY);

    const cells = [o.id, o.centerX, o.centerY, o.width, o.height, o.angle, o._true_distance];
    rows.insertAdjacentHTML("beforeend", `<tr>${cells.map((c) => `<td>${c ?? "-"}</td>`).join("")}</tr>`);
  }
  if (frame.objects.length === 0) {
    rows.innerHTML = `<tr><td colspan="7">no tags detected</td></tr>`;
  }
  for (const [id, reason] of frame.rejected) {
    const item = document.createElement("li");
    item.textContent = `tag ${id}: ${reason}`;
    rejected.append(item);
  }
}

function followRobot(s) {
  const target = new THREE.Vector3(s.x, 0, -s.y);
  const shift = target.clone().sub(controls.target);
  controls.target.copy(target);
  orbitCam.position.add(shift);
}

function setTime(t) {
  time = Math.min(Math.max(t, 0), duration);
  $("scrubber").value = time;
  $("timeText").textContent = `${time.toFixed(2)} / ${duration.toFixed(2)} s`;
  cameraDirty = true;
}

let lastStamp = 0;
function animate(stamp) {
  requestAnimationFrame(animate);
  const dt = Math.min((stamp - lastStamp) / 1000, 0.1);
  lastStamp = stamp;
  if (!run) return;

  if (playing) {
    setTime(time + dt * Number($("speed").value));
    if (time >= duration) setPlaying(false);
  }

  const s = sampleAt(time);
  updateRobot(s);
  updateHud(s);
  if (viewMode === "follow") followRobot(s);
  controls.update();
  renderer.render(scene, orbitCam);

  if (cameraDirty) {
    updateCameraView(s);
    cameraDirty = false;
  }
}

// ---------------------------------------------------------------- UI: timeline, lists, banner
function setPlaying(value) {
  if (value && time >= duration) setTime(0);
  playing = value;
  $("btnPlay").textContent = playing ? "Pause" : "Play";
}

function fillTimeline() {
  const markers = $("markers");
  markers.innerHTML = "";
  for (const e of run.events) {
    const m = document.createElement("div");
    m.className = "marker";
    m.style.left = `${(e.t / duration) * 100}%`;
    m.style.background = EVENT_COLORS[e.type] ?? "#999";
    m.title = `${e.t.toFixed(2)} s  ${e.type}: ${e.text}`;
    m.onclick = () => setTime(e.t);
    markers.append(m);
  }
}

function fillList(container, items, makeRow) {
  container.innerHTML = "";
  if (items.length === 0) container.innerHTML = `<div class="empty">nothing here</div>`;
  for (const item of items) {
    const row = document.createElement("div");
    row.className = "row";
    row.innerHTML = makeRow(item);
    row.onclick = () => setTime(item.t);
    container.append(row);
  }
}

function escapeHtml(text) {
  return String(text).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
}

function fillBanner() {
  const r = run.result;
  const result = $("result");
  if (r.error) {
    result.textContent = `CRASHED: ${r.error}`;
    result.className = "bad";
  } else if (r.points > 0) {
    result.textContent = `SCORED +${r.points} on table ${r.placed_on}${r.covers_tag ? " (covers tag)" : ""}`;
    result.className = "good";
  } else {
    result.textContent = "No score";
    result.className = "bad";
  }
  $("meta").textContent =
    `${run.program}  |  seed ${run.seed}  |  ${r.time}s  |  ${r.collisions} collision(s)`;
}

function loadRun(data) {
  if (!data || !Array.isArray(data.samples) || data.samples.length === 0) {
    showMessage("That file doesn't look like a replay (no samples).");
    return;
  }
  run = data;
  duration = run.samples[run.samples.length - 1][0];
  $("scrubber").max = duration;
  $("message").style.display = "none";
  buildRun(run);
  fillBanner();
  fillTimeline();
  fillList($("events"), run.events, (e) =>
    `<span class="time">${e.t.toFixed(2)}</span><span class="type" style="color:${EVENT_COLORS[e.type] ?? "#999"}">${e.type}</span><span>${escapeHtml(e.text)}</span>`);
  fillList($("log"), run.log, (l) =>
    `<span class="time">${l.t.toFixed(2)}</span><span>${escapeHtml(l.text)}</span>`);
  setPlaying(false);
  setTime(0);
}

function showMessage(text) {
  const box = $("message");
  box.textContent = text;
  box.style.display = "flex";
  $("result").textContent = "No replay loaded";
}

function showToast(text) {
  $("meta").textContent = text;
}

function applyToggles() {
  const showLabels = $("chkLabels").checked;
  tagLabels.forEach((l) => (l.visible = showLabels));
  const frustum = cameraBody?.getObjectByName("frustum");
  if (frustum) frustum.visible = $("chkFrustum").checked;
}

// ---------------------------------------------------------------- view buttons
function setView(mode) {
  viewMode = mode;
  for (const [id, name] of [["btnTop", "top"], ["btnFollow", "follow"], ["btnFree", "free"]]) {
    $(id).classList.toggle("active", name === mode);
  }
  if (mode === "top") {
    controls.target.set(0, 0, 0);
    orbitCam.position.set(0, 220, 0.01); // straight down, sim +y is screen up
  }
  if (mode === "follow" && run) {
    const s = sampleAt(time);
    controls.target.set(s.x, 0, -s.y);
    const behind = rad(s.heading + 180);
    const back = robot.size * 5; // keep the whole robot in view whatever its size
    orbitCam.position.set(s.x + back * Math.cos(behind), back * 0.9, -(s.y + back * Math.sin(behind)));
  }
  controls.update();
}

$("btnTop").onclick = () => setView("top");
$("btnFollow").onclick = () => setView("follow");
$("btnFree").onclick = () => setView("free");
$("chkLabels").onchange = applyToggles;
$("chkFrustum").onchange = applyToggles;

// ---------------------------------------------------------------- UI: playback controls
$("btnPlay").onclick = () => setPlaying(!playing);
$("scrubber").oninput = (e) => setTime(Number(e.target.value));
window.addEventListener("keydown", (e) => {
  if (e.code !== "Space") return;
  const tag = e.target.tagName;
  if (tag === "SELECT" || (tag === "INPUT" && e.target.type === "file")) return;
  e.preventDefault();
  if (tag === "BUTTON") e.target.blur(); // otherwise Space would also "click" the button
  setPlaying(!playing);
});

// ---------------------------------------------------------------- loading replays
async function loadFromUrl(url) {
  try {
    const response = await fetch(url);
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    loadRun(await response.json());
  } catch (err) {
    showMessage(
      `Could not load ${url} (${err.message}). ` +
      `Run "python3 -m http.server 8000" from the repo root and open http://localhost:8000/viewer/ ` +
      `(or drop a replay JSON onto this page).`
    );
  }
}

async function loadFromFile(file) {
  try {
    loadRun(JSON.parse(await file.text()));
  } catch (err) {
    showMessage(`Could not read ${file.name}: ${err.message}`);
  }
}

$("fileInput").onchange = (e) => e.target.files[0] && loadFromFile(e.target.files[0]);
window.addEventListener("dragover", (e) => e.preventDefault());
window.addEventListener("drop", (e) => {
  e.preventDefault();
  if (e.dataTransfer.files[0]) loadFromFile(e.dataTransfer.files[0]);
});

// For debugging in the browser console.
window.viewer = { setTime, get run() { return run; } };

loadFromUrl(new URLSearchParams(location.search).get("run") ?? "../runs/latest.json");
requestAnimationFrame(animate);
