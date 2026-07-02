"""
arm-sim Flask backend.

Exposes a small JSON API around the ArmChain kinematics engine so the
browser UI can request forward/inverse kinematics without re-implementing
the math in JavaScript.
"""

from __future__ import annotations

from flask import Flask, jsonify, render_template, request

from arm_sim.kinematics import ArmChain

app = Flask(__name__)

DEFAULT_LINK_LENGTHS = [2.0, 1.5, 1.0]


@app.route("/")
def index():
    return render_template("index.html", default_links=DEFAULT_LINK_LENGTHS)


@app.route("/api/forward", methods=["POST"])
def forward():
    """
    Request body: { "link_lengths": [..], "joint_angles": [..] }  (radians)
    Response: { "points": [[x, y], ...] }
    """
    data = request.get_json(force=True)
    link_lengths = data.get("link_lengths", DEFAULT_LINK_LENGTHS)
    joint_angles = data.get("joint_angles", [0.0] * len(link_lengths))

    try:
        arm = ArmChain(link_lengths=link_lengths, joint_angles=joint_angles)
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400

    return jsonify({"points": arm.forward_kinematics()})


@app.route("/api/inverse", methods=["POST"])
def inverse():
    """
    Request body:
      { "link_lengths": [..], "joint_angles": [..], "target": [x, y] }
    Response: { "points": [...], "joint_angles": [...], "converged": bool }
    """
    data = request.get_json(force=True)
    link_lengths = data.get("link_lengths", DEFAULT_LINK_LENGTHS)
    joint_angles = data.get("joint_angles", [0.0] * len(link_lengths))
    target = data.get("target")

    if target is None or len(target) != 2:
        return jsonify({"error": "target must be an [x, y] pair"}), 400

    try:
        arm = ArmChain(link_lengths=link_lengths, joint_angles=joint_angles)
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400

    angles, converged = arm.inverse_kinematics(tuple(target))

    return jsonify(
        {
            "points": arm.forward_kinematics(),
            "joint_angles": angles,
            "converged": converged,
        }
    )


if __name__ == "__main__":
    app.run(debug=True, port=5000)
