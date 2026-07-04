// Wires a Joystick plus up/down/grip buttons into a jog controller: an
// incrementally-updated (x, y, z) target and a gripper open/closed state.
// Shared between the plain 3D arm page and the pick-and-place simulation
// so both "drive the end effector by hand" experiences behave the same.

import { Joystick } from "./joystick.js";

export function createJogController({
  joystickContainer,
  upButton,
  downButton,
  gripButton,
  initialTarget,
  speed = 1.2,
  zBounds = [0.1, 3.0],
  onGripChange,
}) {
  const joystick = new Joystick(joystickContainer);
  const target = [...initialTarget];
  let gripperOpen = true;
  let upHeld = false;
  let downHeld = false;

  const holdHandlers = (button, setHeld) => {
    button.addEventListener("pointerdown", () => setHeld(true));
    button.addEventListener("pointerup", () => setHeld(false));
    button.addEventListener("pointerleave", () => setHeld(false));
    button.addEventListener("pointercancel", () => setHeld(false));
  };
  holdHandlers(upButton, (v) => (upHeld = v));
  holdHandlers(downButton, (v) => (downHeld = v));

  function setGripLabel() {
    gripButton.textContent = gripperOpen ? "Gripper: Open" : "Gripper: Closed";
    gripButton.classList.toggle("gripper-closed", !gripperOpen);
  }
  setGripLabel();

  gripButton.addEventListener("click", () => {
    gripperOpen = !gripperOpen;
    setGripLabel();
    if (onGripChange) onGripChange(gripperOpen);
  });

  function update(dt) {
    const { x, y } = joystick.getVector();
    const jogging = Math.abs(x) > 0.05 || Math.abs(y) > 0.05 || upHeld || downHeld;

    target[0] += x * speed * dt;
    target[1] += y * speed * dt;
    if (upHeld) target[2] += speed * dt;
    if (downHeld) target[2] -= speed * dt;
    target[2] = Math.min(zBounds[1], Math.max(zBounds[0], target[2]));

    return { target, jogging, gripperOpen };
  }

  return {
    update,
    getTarget: () => [...target],
    setTarget: (t) => {
      target[0] = t[0];
      target[1] = t[1];
      target[2] = t[2];
    },
    isGripperOpen: () => gripperOpen,
  };
}
