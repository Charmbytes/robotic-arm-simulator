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
