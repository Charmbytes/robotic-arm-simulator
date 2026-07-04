"""
arm-sim Flask backend.

Exposes a small JSON API around the ArmChain kinematics engine so the
browser UI can request forward/inverse kinematics without re-implementing
the math in JavaScript.
"""

from __future__ import annotations

from flask import Flask, jsonify, render_template, request

from arm_sim.kinematics import ArmChain
from arm_sim.kinematics3d import DHLink, default_arm_4dof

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


@app.route("/3d")
def index_3d():
    default_links = [
        {"a": link.a, "alpha": link.alpha, "d": link.d, "theta_offset": link.theta_offset}
        for link in default_arm_4dof().links
    ]
    return render_template("index3d.html", default_links=default_links)


@app.route("/pickplace")
def pickplace():
    default_links = [
        {"a": link.a, "alpha": link.alpha, "d": link.d, "theta_offset": link.theta_offset}
        for link in default_arm_4dof().links
    ]
    return render_template("pickplace.html", default_links=default_links)


def _build_arm_3d(data: dict):
    dh_links_data = data.get("dh_links")
    if dh_links_data:
        links = [
            DHLink(
                a=l.get("a", 0.0),
                alpha=l.get("alpha", 0.0),
                d=l.get("d", 0.0),
                theta_offset=l.get("theta_offset", 0.0),
            )
            for l in dh_links_data
        ]
    else:
        links = default_arm_4dof().links

    joint_angles = data.get("joint_angles", [0.0] * len(links))
    from arm_sim.kinematics3d import ArmChain3D

    return ArmChain3D(links=links, joint_angles=joint_angles)


@app.route("/api/forward3d", methods=["POST"])
def forward_3d():
    """
    Request body: { "joint_angles": [..], "dh_links": [optional] }
    Response: { "points": [[x, y, z], ...] }
    """
    data = request.get_json(force=True)
    try:
        arm = _build_arm_3d(data)
    except ValueError as exc:
        return jsonify({"error": str(exc)}), 400

    return jsonify({"points": arm.forward_kinematics()})


@app.route("/api/inverse3d", methods=["POST"])
def inverse_3d():
    """
    Request body:
      { "joint_angles": [..], "target": [x, y, z], "dh_links": [optional] }
    Response: { "points": [...], "joint_angles": [...], "converged": bool }
    """
    data = request.get_json(force=True)
    target = data.get("target")
    if target is None or len(target) != 3:
        return jsonify({"error": "target must be an [x, y, z] triple"}), 400

    try:
        arm = _build_arm_3d(data)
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
