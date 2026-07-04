// arm-sim 3D front end: realistic arm rendering (armViewer.js), joystick
// jogging (jogController.js), joint sliders, and click-to-target IK.

import { createArmViewer } from "./armViewer.js";
import { createJogController } from "./jogController.js";
import { forwardKinematics, inverseKinematics } from "./arm3dApi.js";

const container = document.getElementById("viewer-container");
const viewer = createArmViewer(container, { width: 640, height: 520 });

// ---------------------------------------------------------------------
// Application state + interaction wiring
// ---------------------------------------------------------------------

const dhLinks = JSON.parse(document.getElementById("default-links").textContent);
let jointAngles = dhLinks.map(() => 0);
let lastTarget = null;
let gripperOpen = 1;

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

let lastPoints = null;

function updateStatus(points) {
  lastPoints = points;
  viewer.rebuildArm(points, gripperOpen);
  viewer.setTargetMarker(lastTarget);
  const [ex, ey, ez] = points[points.length - 1];
  eePosLabel.textContent = `(${ex.toFixed(2)}, ${ey.toFixed(2)}, ${ez.toFixed(2)})`;
  return [ex, ey, ez];
}

async function renderFromLocalState() {
  const data = await forwardKinematics(dhLinks, jointAngles);
  const ee = updateStatus(data.points);
  jog.setTarget(ee);
}

async function sendToTarget(x, y, z) {
  lastTarget = [x, y, z];
  const data = await inverseKinematics(dhLinks, jointAngles, [x, y, z]);
  if (data.error) {
    ikStatusLabel.textContent = `error: ${data.error}`;
    return null;
  }
  jointAngles = data.joint_angles;
  syncSlidersToAngles();
  updateStatus(data.points);
  ikStatusLabel.textContent = data.converged ? "yes" : "no (target out of reach)";
  return data.points;
}

viewer.renderer.domElement.addEventListener("click", async (event) => {
  const hit = viewer.raycastGround(event);
  if (hit) {
    // Lift the target slightly above the ground plane so it's a
    // reachable, visible point rather than sitting exactly at z=0.
    const points = await sendToTarget(hit.x, hit.z, 0.5);
    // Resync the jog controller's internal target to where the arm
    // actually ended up, so the next joystick nudge continues from
    // reality instead of jumping from a stale pre-click position. Only
    // done here (not inside sendToTarget) so jog-driven calls don't
    // fight their own continuously-incrementing target.
    if (points) jog.setTarget(points[points.length - 1]);
  }
});

// ---------------------------------------------------------------------
// Joystick jogging
// ---------------------------------------------------------------------

const jog = createJogController({
  joystickContainer: document.getElementById("joystick"),
  upButton: document.getElementById("jog-up"),
  downButton: document.getElementById("jog-down"),
  gripButton: document.getElementById("jog-grip"),
  initialTarget: [2.0, 0.0, 1.0],
  onGripChange: (open) => {
    gripperOpen = open ? 1 : 0;
    if (lastPoints) viewer.rebuildArm(lastPoints, gripperOpen);
  },
});

const JOG_INTERVAL = 1 / 15; // send IK requests at ~15Hz while jogging
let jogAccumulator = 0;

viewer.addUpdateCallback((dt) => {
  const { target, jogging } = jog.update(dt);
  jogAccumulator += dt;
  if (jogging && jogAccumulator >= JOG_INTERVAL) {
    jogAccumulator = 0;
    sendToTarget(target[0], target[1], target[2]);
  }
});

buildSliders();
renderFromLocalState();
