// arm-sim 3D front end: Three.js scene setup, arm mesh rendering, and
// slider / click-to-target interaction.

import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const container = document.getElementById("viewer-container");
const WIDTH = 640;
const HEIGHT = 520;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0a0e17);

const camera = new THREE.PerspectiveCamera(50, WIDTH / HEIGHT, 0.1, 100);
camera.position.set(5, 4, 6);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(WIDTH, HEIGHT);
container.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 1, 0);
controls.enableDamping = true;

scene.add(new THREE.AmbientLight(0xffffff, 0.6));
const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
dirLight.position.set(5, 8, 5);
scene.add(dirLight);

// Ground grid doubles as the click-to-target plane.
const grid = new THREE.GridHelper(10, 20, 0x2b7f76, 0x1a2133);
scene.add(grid);
const groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);

// ---------------------------------------------------------------------
// Arm mesh: rebuilt each time the joint configuration changes.
// ---------------------------------------------------------------------

const jointMaterial = new THREE.MeshStandardMaterial({ color: 0xe6e9f0 });
const linkMaterial = new THREE.MeshStandardMaterial({ color: 0x4fd1c5 });
const targetMaterial = new THREE.MeshStandardMaterial({ color: 0xf56565 });

let armGroup = new THREE.Group();
scene.add(armGroup);
let targetMesh = null;

function rebuildArm(points) {
  scene.remove(armGroup);
  armGroup = new THREE.Group();

  points.forEach(([x, y, z]) => {
    const sphere = new THREE.Mesh(new THREE.SphereGeometry(0.08, 16, 16), jointMaterial);
    sphere.position.set(x, z, y); // swap y/z: kinematics uses z-up, three.js uses y-up
    armGroup.add(sphere);
  });

  for (let i = 0; i < points.length - 1; i++) {
    const [x1, y1, z1] = points[i];
    const [x2, y2, z2] = points[i + 1];
    const start = new THREE.Vector3(x1, z1, y1);
    const end = new THREE.Vector3(x2, z2, y2);
    const length = start.distanceTo(end);

    const cylinder = new THREE.Mesh(
      new THREE.CylinderGeometry(0.05, 0.05, length, 12),
      linkMaterial
    );
    cylinder.position.copy(start).lerp(end, 0.5);
    cylinder.lookAt(end);
    cylinder.rotateX(Math.PI / 2);
    armGroup.add(cylinder);
  }

  scene.add(armGroup);
}

function setTargetMarker(target) {
  if (targetMesh) scene.remove(targetMesh);
  if (!target) return;
  const [x, y, z] = target;
  targetMesh = new THREE.Mesh(new THREE.SphereGeometry(0.1, 12, 12), targetMaterial);
  targetMesh.position.set(x, z, y);
  scene.add(targetMesh);
}

function animate() {
  requestAnimationFrame(animate);
  controls.update();
  renderer.render(scene, camera);
}
animate();

// ---------------------------------------------------------------------
// Application state + interaction wiring
// ---------------------------------------------------------------------

const dhLinks = JSON.parse(document.getElementById("default-links").textContent);
let jointAngles = dhLinks.map(() => 0);
let lastTarget = null;

const slidersContainer = document.getElementById("joint-sliders");
const eePosLabel = document.getElementById("ee-pos");
const ikStatusLabel = document.getElementById("ik-status");

const JOINT_NAMES = ["Base yaw", "Shoulder", "Elbow", "Wrist"];

function buildSliders() {
  slidersContainer.innerHTML = "";
  dhLinks.forEach((_, i) => {
    const row = document.createElement("div");
    row.className = "joint-row";

    const label = document.createElement("label");
    const nameSpan = document.createElement("span");
    nameSpan.textContent = JOINT_NAMES[i] || `Joint ${i + 1}`;
    const valueSpan = document.createElement("span");
    valueSpan.id = `joint-value-${i}`;
    valueSpan.textContent = "0°";
    label.appendChild(nameSpan);
    label.appendChild(valueSpan);

    const slider = document.createElement("input");
    slider.type = "range";
    slider.min = "-180";
    slider.max = "180";
    slider.value = "0";
    slider.addEventListener("input", () => {
      jointAngles[i] = (parseFloat(slider.value) * Math.PI) / 180;
      valueSpan.textContent = `${slider.value}°`;
      renderFromLocalState();
    });

    row.appendChild(label);
    row.appendChild(slider);
    slidersContainer.appendChild(row);
  });
}

function syncSlidersToAngles() {
  jointAngles.forEach((angle, i) => {
    const slider = slidersContainer.children[i].querySelector("input");
    const valueSpan = document.getElementById(`joint-value-${i}`);
    const deg = Math.round((angle * 180) / Math.PI);
    slider.value = String(deg);
    valueSpan.textContent = `${deg}°`;
  });
}

async function renderFromLocalState() {
  const res = await fetch("/api/forward3d", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ dh_links: dhLinks, joint_angles: jointAngles }),
  });
  const data = await res.json();
  rebuildArm(data.points);
  setTargetMarker(lastTarget);
  const [ex, ey, ez] = data.points[data.points.length - 1];
  eePosLabel.textContent = `(${ex.toFixed(2)}, ${ey.toFixed(2)}, ${ez.toFixed(2)})`;
}

async function sendToTarget(x, y, z) {
  lastTarget = [x, y, z];
  const res = await fetch("/api/inverse3d", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ dh_links: dhLinks, joint_angles: jointAngles, target: [x, y, z] }),
  });
  const data = await res.json();
  if (data.error) {
    ikStatusLabel.textContent = `error: ${data.error}`;
    return;
  }
  jointAngles = data.joint_angles;
  syncSlidersToAngles();
  rebuildArm(data.points);
  setTargetMarker(lastTarget);
  ikStatusLabel.textContent = data.converged ? "yes" : "no (target out of reach)";
  const [ex, ey, ez] = data.points[data.points.length - 1];
  eePosLabel.textContent = `(${ex.toFixed(2)}, ${ey.toFixed(2)}, ${ez.toFixed(2)})`;
}

const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();

renderer.domElement.addEventListener("click", (event) => {
  const rect = renderer.domElement.getBoundingClientRect();
  pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
  pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;

  raycaster.setFromCamera(pointer, camera);
  const hit = new THREE.Vector3();
  const didHit = raycaster.ray.intersectPlane(groundPlane, hit);
  if (didHit) {
    // Lift the target slightly above the ground plane so it's a
    // reachable, visible point rather than sitting exactly at z=0.
    sendToTarget(hit.x, hit.z, 0.5);
  }
});

buildSliders();
renderFromLocalState();
