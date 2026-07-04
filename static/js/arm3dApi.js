// Thin wrapper around the /api/forward3d and /api/inverse3d endpoints,
// shared by the plain 3D arm page and the pick-and-place simulation.

export async function forwardKinematics(dhLinks, jointAngles) {
  const res = await fetch("/api/forward3d", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ dh_links: dhLinks, joint_angles: jointAngles }),
  });
  return res.json();
}

export async function inverseKinematics(dhLinks, jointAngles, target) {
  const res = await fetch("/api/inverse3d", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ dh_links: dhLinks, joint_angles: jointAngles, target }),
  });
  return res.json();
}
