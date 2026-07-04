// arm-sim shared 3D viewer: scene/camera/lighting setup, a more realistic
// tapered-link arm mesh with metallic materials and cast shadows, and a
// two-finger gripper attached at the end effector. Used by both the plain
// 3D arm page and the pick-and-place simulation so the two stay visually
// and behaviorally consistent.

import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const jointMaterial = new THREE.MeshStandardMaterial({ color: 0xe6e9f0, metalness: 0.65, roughness: 0.3 });
const linkMaterial = new THREE.MeshStandardMaterial({ color: 0x4fd1c5, metalness: 0.4, roughness: 0.45 });
const baseMaterial = new THREE.MeshStandardMaterial({ color: 0x2b7f76, metalness: 0.5, roughness: 0.4 });
const fingerMaterial = new THREE.MeshStandardMaterial({ color: 0xf0b429, metalness: 0.35, roughness: 0.45 });
const targetMaterial = new THREE.MeshStandardMaterial({ color: 0xf56565, emissive: 0x330000 });

// kinematics uses z-up; three.js uses y-up, so every world point (x, y, z)
// coming from the API is placed in the scene as (x, z, y).
export function worldToThree([x, y, z]) {
  return new THREE.Vector3(x, z, y);
}

export function createArmViewer(container, { width = 640, height = 520 } = {}) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0a0e17);
  scene.fog = new THREE.Fog(0x0a0e17, 14, 32);

  const camera = new THREE.PerspectiveCamera(50, width / height, 0.1, 100);
  camera.position.set(5, 4, 6);

  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setSize(width, height);
  renderer.shadowMap.enabled = true;
  container.appendChild(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 1, 0);
  controls.enableDamping = true;

  scene.add(new THREE.AmbientLight(0xffffff, 0.55));
  const dirLight = new THREE.DirectionalLight(0xffffff, 0.9);
  dirLight.position.set(5, 8, 5);
  dirLight.castShadow = true;
  dirLight.shadow.mapSize.set(1024, 1024);
  scene.add(dirLight);

  // Ground grid doubles as the click-to-target plane.
  const grid = new THREE.GridHelper(10, 20, 0x2b7f76, 0x1a2133);
  scene.add(grid);
  const groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);

  const groundShadowCatcher = new THREE.Mesh(
    new THREE.CircleGeometry(6, 32).rotateX(-Math.PI / 2),
    new THREE.ShadowMaterial({ opacity: 0.35 })
  );
  groundShadowCatcher.receiveShadow = true;
  scene.add(groundShadowCatcher);

  // Fixed base platform the arm's first joint sits on.
  const base = new THREE.Mesh(new THREE.CylinderGeometry(0.5, 0.55, 0.2, 24), baseMaterial);
  base.position.y = 0.1;
  base.castShadow = true;
  scene.add(base);

  let armGroup = new THREE.Group();
  scene.add(armGroup);
  let targetMesh = null;

  function rebuildArm(points, gripperOpen = 1) {
    scene.remove(armGroup);
    armGroup = new THREE.Group();

    // Joints, tapering slightly toward the wrist for a more mechanical look.
    points.forEach(([x, y, z], i) => {
      const radius = i === 0 ? 0.15 : Math.max(0.06, 0.11 - i * 0.015);
      const sphere = new THREE.Mesh(new THREE.SphereGeometry(radius, 20, 20), jointMaterial);
      sphere.position.copy(worldToThree([x, y, z]));
      sphere.castShadow = true;
      armGroup.add(sphere);
    });

    // Tapered links between consecutive joints.
    for (let i = 0; i < points.length - 1; i++) {
      const start = worldToThree(points[i]);
      const end = worldToThree(points[i + 1]);
      const length = start.distanceTo(end);
      const topR = Math.max(0.045, 0.09 - i * 0.012);
      const botR = Math.max(0.055, 0.11 - i * 0.012);

      const cylinder = new THREE.Mesh(new THREE.CylinderGeometry(topR, botR, length, 16), linkMaterial);
      cylinder.position.copy(start).lerp(end, 0.5);
      cylinder.lookAt(end);
      cylinder.rotateX(Math.PI / 2);
      cylinder.castShadow = true;
      armGroup.add(cylinder);
    }

    if (points.length >= 2) {
      addGripper(points[points.length - 2], points[points.length - 1], gripperOpen);
    }

    scene.add(armGroup);
  }

  function addGripper(wristPoint, tipPoint, gripperOpen) {
    const wrist = worldToThree(wristPoint);
    const tip = worldToThree(tipPoint);
    const forward = tip.clone().sub(wrist);
    if (forward.lengthSq() < 1e-8) forward.set(0, 0, 1);
    forward.normalize();

    let right = new THREE.Vector3().crossVectors(forward, new THREE.Vector3(0, 1, 0));
    if (right.lengthSq() < 1e-6) right = new THREE.Vector3().crossVectors(forward, new THREE.Vector3(1, 0, 0));
    right.normalize();

    const palm = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.1, 0.14), jointMaterial);
    palm.position.copy(tip);
    palm.lookAt(tip.clone().add(forward));
    palm.castShadow = true;
    armGroup.add(palm);

    const separation = 0.035 + gripperOpen * 0.1; // distance of each finger from centerline
    const fingerLen = 0.22;
    [1, -1].forEach((side) => {
      const finger = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.045, fingerLen), fingerMaterial);
      const pos = tip
        .clone()
        .add(right.clone().multiplyScalar(side * separation))
        .add(forward.clone().multiplyScalar(fingerLen / 2 + 0.05));
      finger.position.copy(pos);
      finger.lookAt(pos.clone().add(forward));
      finger.castShadow = true;
      armGroup.add(finger);
    });
  }

  function setTargetMarker(target) {
    if (targetMesh) scene.remove(targetMesh);
    if (!target) return;
    const [x, y, z] = target;
    targetMesh = new THREE.Mesh(new THREE.SphereGeometry(0.1, 12, 12), targetMaterial);
    targetMesh.position.copy(worldToThree([x, y, z]));
    scene.add(targetMesh);
  }

  function raycastGround(event) {
    const rect = renderer.domElement.getBoundingClientRect();
    const pointer = new THREE.Vector2(
      ((event.clientX - rect.left) / rect.width) * 2 - 1,
      -((event.clientY - rect.top) / rect.height) * 2 + 1
    );
    const raycaster = new THREE.Raycaster();
    raycaster.setFromCamera(pointer, camera);
    const hit = new THREE.Vector3();
    return raycaster.ray.intersectPlane(groundPlane, hit) ? hit : null;
  }

  const updateCallbacks = [];
  function addUpdateCallback(fn) {
    updateCallbacks.push(fn);
  }

  const clock = new THREE.Clock();
  function animate() {
    requestAnimationFrame(animate);
    const dt = clock.getDelta();
    updateCallbacks.forEach((fn) => fn(dt));
    controls.update();
    renderer.render(scene, camera);
  }
  animate();

  return {
    scene,
    camera,
    renderer,
    controls,
    rebuildArm,
    setTargetMarker,
    raycastGround,
    addUpdateCallback,
    worldToThree,
  };
}
