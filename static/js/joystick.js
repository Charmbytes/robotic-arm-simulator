// A small reusable on-screen virtual joystick. Works with mouse and touch
// via Pointer Events. Exposes a normalized (x, y) vector in [-1, 1], where
// y is positive when the knob is dragged up.

export class Joystick {
  constructor(container, { radius = 50 } = {}) {
    this.radius = radius;
    this.vector = { x: 0, y: 0 };
    this.active = false;

    this.base = document.createElement("div");
    this.base.className = "joystick-base";
    this.base.style.width = `${radius * 2}px`;
    this.base.style.height = `${radius * 2}px`;

    this.knob = document.createElement("div");
    this.knob.className = "joystick-knob";
    this.base.appendChild(this.knob);
    container.appendChild(this.base);

    this._onPointerDown = this._onPointerDown.bind(this);
    this._onPointerMove = this._onPointerMove.bind(this);
    this._onPointerUp = this._onPointerUp.bind(this);

    this.base.addEventListener("pointerdown", this._onPointerDown);
  }

  _onPointerDown(event) {
    this.active = true;
    this.base.setPointerCapture(event.pointerId);
    this.base.addEventListener("pointermove", this._onPointerMove);
    this.base.addEventListener("pointerup", this._onPointerUp);
    this.base.addEventListener("pointercancel", this._onPointerUp);
    this._updateFromEvent(event);
  }

  _onPointerMove(event) {
    if (!this.active) return;
    this._updateFromEvent(event);
  }

  _onPointerUp(event) {
    this.active = false;
    this.vector = { x: 0, y: 0 };
    this.knob.style.transform = "translate(-50%, -50%)";
    this.base.removeEventListener("pointermove", this._onPointerMove);
    this.base.removeEventListener("pointerup", this._onPointerUp);
    this.base.removeEventListener("pointercancel", this._onPointerUp);
  }

  _updateFromEvent(event) {
    const rect = this.base.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    let dx = event.clientX - cx;
    let dy = event.clientY - cy;
    const dist = Math.hypot(dx, dy);
    if (dist > this.radius) {
      dx = (dx / dist) * this.radius;
      dy = (dy / dist) * this.radius;
    }
    this.vector = { x: dx / this.radius, y: -dy / this.radius };
    this.knob.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;
  }

  getVector() {
    return this.vector;
  }
}
