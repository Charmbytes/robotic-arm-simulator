# Robotic Arm Simulator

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
- **Full 3D mode** (`/3d`): a 4-DOF arm defined by standard
  Denavit-Hartenberg parameters, rendered with Three.js. Orbit the camera
  freely and click anywhere on the ground grid to drive the end effector
  there via a damped least-squares Jacobian IK solver.
- Clean separation between the math (`arm_sim/kinematics.py` and
  `arm_sim/kinematics3d.py`, fully unit tested) and the Flask API/UI
  layer.

## Project structure

```
arm-sim/
├── arm_sim/
│   ├── __init__.py
│   ├── kinematics.py       # 2D ArmChain: FK + CCD-based IK
│   └── kinematics3d.py     # 3D ArmChain3D: DH-parameter FK + damped least-squares IK
├── tests/
│   ├── test_kinematics.py
│   └── test_kinematics3d.py
├── templates/
│   ├── index.html          # 2D canvas UI
│   └── index3d.html        # 3D Three.js UI
├── static/
│   ├── css/style.css
│   └── js/
│       ├── main.js         # 2D canvas rendering + interaction
│       └── main3d.js       # 3D Three.js rendering + interaction
├── app.py                  # Flask app: /api/forward, /api/inverse, /api/forward3d, /api/inverse3d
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

## How the 3D kinematics work

The 3D arm (`/3d`) is defined using standard **Denavit-Hartenberg (DH)
parameters** — the same convention used to describe real industrial
robot geometry (`a`, `alpha`, `d`, `theta` per joint). Forward kinematics
chains together each joint's 4x4 homogeneous transform to find every
joint's position in space.

Inverse kinematics uses a **damped least-squares (Levenberg-Marquardt
style) Jacobian solver**: a numerical (finite-difference) Jacobian maps
small joint changes to small end-effector movements, and each iteration
takes a damped step toward the target. The damping term keeps the solver
stable near singularities (e.g. a fully outstretched arm), where CCD's
plane-based geometry no longer generalizes but a plain Jacobian inverse
would blow up.

## Extending it

Ideas for going further:
- Joint angle limits (physical servos usually can't do a full ±180°)
- Collision/self-intersection checks
- Path playback: record a sequence of target points and animate the arm
  moving through them
- Smoothed motion (ease-in/out interpolation between poses) instead of
  snapping instantly
- Analytical (closed-form) Jacobian for the 3D arm instead of finite
  differences, for faster IK on more complex chains

## License

MIT — see [LICENSE](LICENSE).
