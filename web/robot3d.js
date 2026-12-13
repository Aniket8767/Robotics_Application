// Live 3D view of the simulated UR5e (bonus dashboard).
// Draws ONLY what the robot publishes: joint frames computed from the real
// /joint_states (robot/sim/scene, from pick_place_node) and the finger opening
// from the gripper status (tg200/pd/in). Z is up, like ROS base_link.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { CSS2DRenderer, CSS2DObject } from "three/addons/renderers/CSS2DRenderer.js";

const box = document.getElementById("view3d");
const note = document.getElementById("view3d-note");
const css = getComputedStyle(document.documentElement);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
box.appendChild(renderer.domElement);
const labels = new CSS2DRenderer();
labels.domElement.className = "labels3d";
box.appendChild(labels.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(css.getPropertyValue("--card").trim() || "#1d2129");
const camera = new THREE.PerspectiveCamera(45, 1, 0.01, 20);
camera.up.set(0, 0, 1);
camera.position.set(1.35, -1.15, 0.95);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0.3, 0.05, 0.2);
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(1, -1, 2);
scene.add(sun);

// Table and grid (z = 0 is the robot base plane).
const table = new THREE.Mesh(new THREE.BoxGeometry(1.8, 1.6, 0.02),
  new THREE.MeshStandardMaterial({ color: 0x8a8f98, roughness: 0.9 }));
table.position.set(0.3, 0, -0.011);
scene.add(table);
const grid = new THREE.GridHelper(1.6, 16, 0x5a606b, 0x6c727d);
grid.rotation.x = Math.PI / 2;
grid.position.set(0.3, 0, 0.001);
scene.add(grid);
scene.add(new THREE.AxesHelper(0.15));

const armMat = new THREE.MeshStandardMaterial({ color: 0xdfe3e8, roughness: 0.45, metalness: 0.2 });
const jointMat = new THREE.MeshStandardMaterial({ color: 0x2f6fb3, roughness: 0.4 });
const gripMat = new THREE.MeshStandardMaterial({ color: 0x333840, roughness: 0.5 });
const unitCyl = new THREE.CylinderGeometry(1, 1, 1, 24);   // along +Y, scaled per use
const Y = new THREE.Vector3(0, 1, 0);

const base = new THREE.Mesh(unitCyl, armMat);
base.scale.set(0.075, 0.09, 0.075);
base.quaternion.setFromUnitVectors(Y, new THREE.Vector3(0, 0, 1));
base.position.set(0, 0, 0.045);
scene.add(base);

const links = [0.05, 0.05, 0.045, 0.038, 0.038, 0.035].map((r) => {
  const m = new THREE.Mesh(unitCyl, armMat); m.userData.r = r; scene.add(m); return m;
});
const joints = [0.06, 0.06, 0.052, 0.045, 0.045, 0.042].map((r) => {
  const m = new THREE.Mesh(unitCyl, jointMat); m.scale.set(r, r * 2.2, r); scene.add(m); return m;
});

// Gripper in tool0 coordinates: Z out of the flange, fingers open along Y.
const gripper = new THREE.Group();
const body = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.09, 0.08), gripMat);
body.position.z = 0.04;
const fingerGeo = new THREE.BoxGeometry(0.02, 0.012, 0.06);
const fingers = [1, -1].map((side) => {
  const f = new THREE.Mesh(fingerGeo, gripMat); f.userData.side = side; f.position.z = 0.11; gripper.add(f); return f;
});
gripper.add(body);
scene.add(gripper);
let opening = 1;   // 0 closed .. 1 open, from the gripper status

const COLORS = { pending: 0x4a90d9, active: 0xe0a100, held: 0x2fbf71, placed: 0x2fbf71,
                 rejected: 0xc0392b, aborted: 0x7a1f1f };
const boxGeo = new THREE.BoxGeometry(0.04, 0.04, 0.04);
const boxes = new Map();

function v(a) { return new THREE.Vector3(a[0], a[1], a[2]); }

function placeCylinder(mesh, a, b, r) {
  const dir = new THREE.Vector3().subVectors(b, a);
  const len = dir.length();
  mesh.visible = len > 1e-4;
  if (!mesh.visible) return;
  mesh.position.copy(a).addScaledVector(dir, 0.5);
  mesh.quaternion.setFromUnitVectors(Y, dir.normalize());
  mesh.scale.set(r, len, r);
}

function updateScene(s) {
  const f = s.frames;
  for (let i = 0; i < 6; i++) {
    placeCylinder(links[i], v(f[i].p), v(f[i + 1].p), links[i].userData.r);
    joints[i].position.copy(v(f[i].p));
    joints[i].quaternion.setFromUnitVectors(Y, v(f[i].z).normalize());
  }
  const tool = f[6];
  gripper.position.copy(v(tool.p));
  gripper.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(v(tool.x), v(tool.y), v(tool.z)));

  const seen = new Set();
  for (const o of s.objects) {
    seen.add(o.id);
    let m = boxes.get(o.id);
    if (!m) {
      m = new THREE.Mesh(boxGeo, new THREE.MeshStandardMaterial({ roughness: 0.6, transparent: true }));
      const tag = document.createElement("div");
      tag.className = "tag3d";
      tag.textContent = o.id;
      const label = new CSS2DObject(tag);
      label.position.set(0, 0, 0.045);
      m.add(label);
      m.userData.tag = tag;
      scene.add(m);
      boxes.set(o.id, m);
    }
    m.position.copy(v(o.p));
    m.material.color.setHex(COLORS[o.state] ?? 0x999999);
    m.material.opacity = o.state === "rejected" ? 0.45 : 1;
    m.userData.tag.textContent = `${o.id} · ${o.state}`;
  }
  for (const [id, m] of boxes) m.visible = seen.has(id);
}

function updateFingers() {
  const s = 0.006 + opening * 0.06;
  for (const f of fingers) f.position.y = f.userData.side * s;
}

const client = mqtt.connect(`ws://${location.hostname || "localhost"}:9001`, { reconnectPeriod: 2000 });
client.on("connect", () => client.subscribe(["robot/sim/scene", "tg200/pd/in"]));
client.on("message", (topic, buf) => {
  let d; try { d = JSON.parse(buf.toString()); } catch { return; }
  if (topic === "robot/sim/scene" && Array.isArray(d.frames) && d.frames.length === 7) {
    note.textContent = "live: drawn from /joint_states · drag to rotate, scroll to zoom";
    updateScene(d);
  } else if (topic === "tg200/pd/in" && typeof d.position === "number") {
    opening = Math.min(1, Math.max(0, d.position));
    updateFingers();
  }
});
updateFingers();

function resize() {
  const w = box.clientWidth, h = box.clientHeight;
  renderer.setSize(w, h);
  labels.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(box);
resize();

renderer.setAnimationLoop(() => {
  controls.update();
  renderer.render(scene, camera);
  labels.render(scene, camera);
});
