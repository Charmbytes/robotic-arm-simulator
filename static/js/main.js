// arm-sim front end: canvas rendering + coordinate transforms.

const canvas = document.getElementById("arm-canvas");
const ctx = canvas.getContext("2d");

// World-to-screen transform: world origin sits at the base of the arm,
// which we draw near the bottom-center of the canvas. Y is flipped since
// screen coordinates grow downward but our kinematics use a standard
// math orientation (Y up).
const SCALE = 80; // pixels per world unit
const ORIGIN_X = canvas.width / 2;
const ORIGIN_Y = canvas.height - 60;

function worldToScreen(x, y) {
  return [ORIGIN_X + x * SCALE, ORIGIN_Y - y * SCALE];
}

function screenToWorld(sx, sy) {
  return [(sx - ORIGIN_X) / SCALE, (ORIGIN_Y - sy) / SCALE];
}

function drawGrid() {
  ctx.strokeStyle = "#1a2133";
  ctx.lineWidth = 1;
  const step = SCALE / 2;
  for (let x = 0; x <= canvas.width; x += step) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, canvas.height);
    ctx.stroke();
  }
  for (let y = 0; y <= canvas.height; y += step) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(canvas.width, y);
    ctx.stroke();
  }
}

function drawArm(points, target) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  drawGrid();

  // Links
  ctx.strokeStyle = "#4fd1c5";
  ctx.lineWidth = 6;
  ctx.lineCap = "round";
  ctx.beginPath();
  points.forEach(([x, y], i) => {
    const [sx, sy] = worldToScreen(x, y);
    if (i === 0) ctx.moveTo(sx, sy);
    else ctx.lineTo(sx, sy);
  });
  ctx.stroke();

  // Joints
  points.forEach(([x, y], i) => {
    const [sx, sy] = worldToScreen(x, y);
    ctx.beginPath();
    ctx.fillStyle = i === 0 ? "#e6e9f0" : "#171d2b";
    ctx.strokeStyle = "#4fd1c5";
    ctx.lineWidth = 3;
    ctx.arc(sx, sy, i === points.length - 1 ? 9 : 7, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  });

  // Target marker
  if (target) {
    const [tx, ty] = worldToScreen(target[0], target[1]);
    ctx.strokeStyle = "#f56565";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(tx - 8, ty);
    ctx.lineTo(tx + 8, ty);
    ctx.moveTo(tx, ty - 8);
    ctx.lineTo(tx, ty + 8);
    ctx.stroke();
  }
}

// ---------------------------------------------------------------------
// Application state + interaction wiring
// ---------------------------------------------------------------------

const linkLengths = JSON.parse(document.getElementById("default-links").textContent);
let jointAngles = linkLengths.map(() => 0);
let lastTarget = null;

const slidersContainer = document.getElementById("joint-sliders");
const eePosLabel = document.getElementById("ee-pos");
const ikStatusLabel = document.getElementById("ik-status");

function buildSliders() {
  slidersContainer.innerHTML = "";
  linkLengths.forEach((_, i) => {
    const row = document.createElement("div");
    row.className = "joint-row";

    const label = document.createElement("label");
    const nameSpan = document.createElement("span");
    nameSpan.textContent = `Joint ${i + 1}`;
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
  const res = await fetch("/api/forward", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ link_lengths: linkLengths, joint_angles: jointAngles }),
  });
  const data = await res.json();
  drawArm(data.points, lastTarget);
  const [ex, ey] = data.points[data.points.length - 1];
  eePosLabel.textContent = `(${ex.toFixed(2)}, ${ey.toFixed(2)})`;
}

async function sendToTarget(worldX, worldY) {
  lastTarget = [worldX, worldY];
  const res = await fetch("/api/inverse", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      link_lengths: linkLengths,
      joint_angles: jointAngles,
      target: [worldX, worldY],
    }),
  });
  const data = await res.json();
  if (data.error) {
    ikStatusLabel.textContent = `error: ${data.error}`;
    return;
  }
  jointAngles = data.joint_angles;
  syncSlidersToAngles();
  drawArm(data.points, lastTarget);
  ikStatusLabel.textContent = data.converged ? "yes" : "no (target out of reach)";
  const [ex, ey] = data.points[data.points.length - 1];
  eePosLabel.textContent = `(${ex.toFixed(2)}, ${ey.toFixed(2)})`;
}

canvas.addEventListener("click", (event) => {
  const rect = canvas.getBoundingClientRect();
  const sx = event.clientX - rect.left;
  const sy = event.clientY - rect.top;
  const [wx, wy] = screenToWorld(sx, sy);
  sendToTarget(wx, wy);
});

buildSliders();
renderFromLocalState();
