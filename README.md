# arm-sim

A robotic arm motion simulator: a Python kinematics engine paired with a
browser-based visualization, so you can explore forward and inverse
kinematics interactively with no physical hardware required.

## Features

- **Forward kinematics** for an N-link planar revolute arm (any number of
  joints, not just 2 or 3).
- **Inverse kinematics** via Cyclic Coordinate Descent (CCD) — an
  iterative solver that works for arbitrary chain lengths, unlike
  closed-form solutions which only exist for 2-link arms.
- **Interactive web UI**: drag joint sliders to pose the arm manually, or
  click anywhere on the canvas to have the end effector solve its way
  there.
- Clean separation between the math (`arm_sim/kinematics.py`, fully unit
  tested) and the Flask API/UI layer.

## Project structure

```
arm-sim/
├── arm_sim/
│   ├── __init__.py
│   └── kinematics.py      # ArmChain: forward_kinematics(), inverse_kinematics()
├── tests/
│   └── test_kinematics.py
├── templates/
│   └── index.html
├── static/
│   ├── css/style.css
│   └── js/main.js         # canvas rendering + slider/click interaction
├── app.py                 # Flask app + /api/forward, /api/inverse
├── requirements.txt
└── LICENSE
```

## Getting started

```bash
python -m venv venv
source venv/bin/activate      # Windows: venv\Scripts\activate
pip install -r requirements.txt

python app.py
```

Then open `http://localhost:5000` in your browser.

## Running tests

```bash
python -m pytest tests/ -v
```

## How the kinematics work

**Forward kinematics** walks the chain link by link, accumulating each
joint's *relative* angle (the way a real servo chain works — each joint
angle is relative to the previous link's orientation, not an absolute
world angle) and projecting the next link's endpoint with basic
trigonometry.

**Inverse kinematics** uses CCD: starting from the last joint and working
back to the base, each joint rotates just enough to point the remaining
chain as directly at the target as possible. Repeating this sweep
converges quickly for most reachable targets. If a target is outside the
arm's total reach, the solver instead points the whole arm straight at it
and reports non-convergence, rather than leaving it in an arbitrary pose.

## Extending it

Ideas for going further:
- 3D kinematics (add a second rotation axis per joint, or a full
  Denavit–Hartenberg parameterization)
- Joint angle limits (physical servos usually can't do a full ±180°)
- Collision/self-intersection checks
- Path playback: record a sequence of target points and animate the arm
  moving through them
- Swap CCD for a Jacobian-transpose or damped least-squares IK solver for
  smoother convergence

## License

MIT — see [LICENSE](LICENSE).
