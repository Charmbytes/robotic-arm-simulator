// arm-sim pick-and-place simulation: joystick-jog the arm over a crate,
// close the gripper to grab it, then drive to the marked bin and open the
// gripper to drop it. Reuses the realistic arm viewer and jog controller
// from the plain 3D page.

import * as THREE from "three";
import { createArmViewer } from "./armViewer.js";
import { createJogController } from "./jogController.js";
import { forwardKinematics, inverseKinematics } from "./arm3dApi.js";

const container = document.getElementById("viewer-container");
const viewer = createArmViewer(container, { width: 640, height: 520 });

const dhLinks = JSON.parse(document.getElementById("default-links").textContent);
let jointAngles = dhLinks.map(() => 0);
let lastTarget = null;
let lastPoints = null;
let lastEE = null;

const eePosLabel = document.getElementById("ee-pos");
const ikStatusLabel = document.getElementById("ik-status");
const heldLabel = document.getElementById("held-label");
const scoreLabel = document.getElementById("score-label");
const totalLabel = document.getElementById("total-label");

// ---------------------------------------------------------------------
// Pickable crates + drop bin
// ---------------------------------------------------------------------

const CRATE_SIZE = 0.3;
const PICK_RADIUS = 0.4;
const BIN_RADIUS = 0.5;
const GRAVITY = 4.0;
const BIN_CENTER = [2.4, -1.8];

const crateMaterials = [0xf0b429, 0x68d391, 0x63b3ed];

const crates = [
  { name: "Orange crate", worldPos: [1.8, 0.6, CRATE_SIZE / 2], colorIndex: 0 },
  { name: "Green crate", worldPos: [-1.5, 1.4, CRATE_SIZE / 2], colorIndex: 1 },
  { name: "Blue crate", worldPos: [0.4, -2.0, CRATE_SIZE / 2], colorIndex: 2 },
].map((c) => ({ ...c, vz: 0, held: false, placed: false }));

crates.forEach((crate) => {
  const material = new THREE.MeshStandardMaterial({
    color: crateMaterials[crate.colorIndex],
    metalness: 0.1,
    roughness: 0.7,
  });
  crate.mesh = new THREE.Mesh(new THREE.BoxGeometry(CRATE_SIZE, CRATE_SIZE, CRATE_SIZE), material);
  crate.mesh.castShadow = true;
  crate.mesh.position.copy(viewer.worldToThree(crate.worldPos));
  viewer.scene.add(crate.mesh);
});

const binRing = new THREE.Mesh(
  new THREE.TorusGeometry(BIN_RADIUS, 0.03, 12, 32).rotateX(-Math.PI / 2),
  new THREE.MeshStandardMaterial({ color: 0xf0b429, emissive: 0x3a2900 })
);
binRing.position.copy(viewer.worldToThree([BIN_CENTER[0], BIN_CENTER[1], 0.01]));
viewer.scene.add(binRing);

const binFloor = new THREE.Mesh(
  new THREE.CircleGeometry(BIN_RADIUS, 32).rotateX(-Math.PI / 2),
  new THREE.MeshStandardMaterial({ color: 0xf0b429, transparent: true, opacity: 0.12 })
);
binFloor.position.copy(viewer.worldToThree([BIN_CENTER[0], BIN_CENTER[1], 0.005]));
viewer.scene.add(binFloor);

totalLabel.textContent = String(crates.length);
let score = 0;
let heldCrate = null;

function updateHeldLabel() {
  heldLabel.textContent = heldCrate ? heldCrate.name : "nothing";
}

function updateScoreLabel() {
  scoreLabel.textContent = String(score);
}

// ---------------------------------------------------------------------
// Arm rendering + IK/FK wiring
// ---------------------------------------------------------------------

function updateStatus(points) {
  lastPoints = points;
  lastEE = points[points.length - 1];
  viewer.rebuildArm(points, jog.isGripperOpen() ? 1 : 0);
  viewer.setTargetMarker(lastTarget);
  const [ex, ey, ez] = lastEE;
  eePosLabel.textContent = `(${ex.toFixed(2)}, ${ey.toFixed(2)}, ${ez.toFixed(2)})`;
}

async function renderFromLocalState() {
  const data = await forwardKinematics(dhLinks, jointAngles);
  updateStatus(data.points);
  jog.setTarget(lastEE);
}

async function sendToTarget(x, y, z) {
  lastTarget = [x, y, z];
  const data = await inverseKinematics(dhLinks, jointAngles, [x, y, z]);
  if (data.error) {
    ikStatusLabel.textContent = `error: ${data.error}`;
    return null;
  }
  jointAngles = data.joint_angles;
  updateStatus(data.points);
  ikStatusLabel.textContent = data.converged ? "yes" : "no (target out of reach)";
  return data.points;
}

viewer.renderer.domElement.addEventListener("click", async (event) => {
  const hit = viewer.raycastGround(event);
  if (hit) {
    const points = await sendToTarget(hit.x, hit.z, 0.5);
    // Resync the jog controller's internal target to where the arm
    // actually ended up. Only done here (not inside sendToTarget) so
    // jog-driven calls don't fight their own continuously-incrementing
    // target with a lagging achieved position.
    if (points) jog.setTarget(points[points.length - 1]);
  }
});

// ---------------------------------------------------------------------
// Grip / pick / place logic
// ---------------------------------------------------------------------

function tryPickUp() {
  if (heldCrate || !lastEE) return;
  let nearest = null;
  let nearestDist = Infinity;
  crates.forEach((crate) => {
    if (crate.held || crate.placed) return;
    const dist = Math.hypot(
      crate.worldPos[0] - lastEE[0],
      crate.worldPos[1] - lastEE[1],
      crate.worldPos[2] - lastEE[2]
    );
    if (dist < PICK_RADIUS && dist < nearestDist) {
      nearest = crate;
      nearestDist = dist;
    }
  });
  if (nearest) {
    heldCrate = nearest;
    heldCrate.held = true;
    heldCrate.vz = 0;
    updateHeldLabel();
  }
}

function releaseCrate() {
  if (!heldCrate) return;
  heldCrate.held = false;
  heldCrate.vz = 0;
  heldCrate = null;
  updateHeldLabel();
}

const jog = createJogController({
  joystickContainer: document.getElementById("joystick"),
  upButton: document.getElementById("jog-up"),
  downButton: document.getElementById("jog-down"),
  gripButton: document.getElementById("jog-grip"),
  initialTarget: [2.0, 0.0, 1.0],
  onGripChange: (open) => {
    if (open) releaseCrate();
    else tryPickUp();
    if (lastPoints) viewer.rebuildArm(lastPoints, open ? 1 : 0);
  },
});

// ---------------------------------------------------------------------
// Per-frame updates: jogging (throttled IK calls) + crate physics
// ---------------------------------------------------------------------

const JOG_INTERVAL = 1 / 15;
let jogAccumulator = 0;

function updateCrates(dt) {
  crates.forEach((crate) => {
    if (crate === heldCrate) {
      crate.worldPos = [...lastEE];
      crate.mesh.position.copy(viewer.worldToThree(crate.worldPos));
      return;
    }

    const restHeight = CRATE_SIZE / 2;
    if (crate.worldPos[2] > restHeight) {
      crate.vz -= GRAVITY * dt;
      crate.worldPos[2] = Math.max(restHeight, crate.worldPos[2] + crate.vz * dt);
      if (crate.worldPos[2] <= restHeight) {
        crate.worldPos[2] = restHeight;
        crate.vz = 0;
        if (!crate.placed) {
          const dx = crate.worldPos[0] - BIN_CENTER[0];
          const dy = crate.worldPos[1] - BIN_CENTER[1];
          if (Math.hypot(dx, dy) < BIN_RADIUS) {
            crate.placed = true;
            score += 1;
            updateScoreLabel();
          }
        }
      }
      crate.mesh.position.copy(viewer.worldToThree(crate.worldPos));
    }
  });
}

viewer.addUpdateCallback((dt) => {
  const { target, jogging } = jog.update(dt);
  jogAccumulator += dt;
  if (jogging && jogAccumulator >= JOG_INTERVAL) {
    jogAccumulator = 0;
    sendToTarget(target[0], target[1], target[2]);
  }
  updateCrates(dt);
});

renderFromLocalState();
