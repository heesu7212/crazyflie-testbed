// 3D flight view for the testbed console (three.js, vendored, works offline).
// Look follows MuJoCo's default scene: gradient sky, blue checker floor.
// World frame is ENU (x forward, y left, z up); three.js is y-up: (x, y, z) -> (x, z, -y).
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const toThree = (p) => new THREE.Vector3(p[0], p[2], -p[1]);

function skyTexture() {
  const c = document.createElement('canvas'); c.width = 4; c.height = 256;
  const g = c.getContext('2d'), grad = g.createLinearGradient(0, 0, 0, 256);
  grad.addColorStop(0, '#4d80b3'); grad.addColorStop(0.55, '#284766'); grad.addColorStop(1, '#05080c');
  g.fillStyle = grad; g.fillRect(0, 0, 4, 256);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
}

function checkerTexture() {
  const n = 256, c = document.createElement('canvas'); c.width = c.height = n;
  const g = c.getContext('2d');
  const a = '#334d66', b = '#1a334d';           // MuJoCo groundplane rgb1 / rgb2
  g.fillStyle = a; g.fillRect(0, 0, n, n);
  g.fillStyle = b; g.fillRect(0, 0, n / 2, n / 2); g.fillRect(n / 2, n / 2, n / 2, n / 2);
  g.strokeStyle = 'rgba(205,215,230,0.35)'; g.lineWidth = 2; g.strokeRect(1, 1, n - 2, n - 2);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8; return t;
}

function buildDrone() {
  const drone = new THREE.Group();
  const pcb = new THREE.MeshStandardMaterial({ color: 0x1c1f24, roughness: 0.55, metalness: 0.2 });
  const frame = new THREE.MeshStandardMaterial({ color: 0xe9ecef, roughness: 0.6 });
  const motor = new THREE.MeshStandardMaterial({ color: 0x2d3136, roughness: 0.35, metalness: 0.7 });
  const battery = new THREE.MeshStandardMaterial({ color: 0x9aa3ad, roughness: 0.4, metalness: 0.5 });
  const shadowy = (m) => { m.castShadow = true; return m; };

  drone.add(shadowy(new THREE.Mesh(new THREE.BoxGeometry(0.034, 0.0035, 0.034), pcb)));
  const bat = shadowy(new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.009, 0.021), battery));
  bat.position.y = 0.007; drone.add(bat);
  const deck = shadowy(new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.003, 0.018), pcb));
  deck.position.y = -0.004; drone.add(deck);

  const props = [];
  const arm = 0.046;                                  // center to motor (Crazyflie 2.x)
  [[1, 1], [1, -1], [-1, -1], [-1, 1]].forEach(([fx, fz], i) => {
    const ang = Math.atan2(fz, fx);
    const a = shadowy(new THREE.Mesh(new THREE.BoxGeometry(arm, 0.003, 0.006), frame));
    a.position.set(Math.cos(ang) * arm / 2, 0, Math.sin(ang) * arm / 2); a.rotation.y = -ang; drone.add(a);
    const m = shadowy(new THREE.Mesh(new THREE.CylinderGeometry(0.0055, 0.0055, 0.011, 20), motor));
    m.position.set(Math.cos(ang) * arm, 0.004, Math.sin(ang) * arm); drone.add(m);
    const blade = new THREE.Group();
    const bmat = new THREE.MeshStandardMaterial({ color: 0x3a3f46, roughness: 0.6, transparent: true, opacity: 0.85 });
    for (const r of [0, Math.PI]) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.0008, 0.0055), bmat);
      b.position.x = Math.cos(r) * 0.013; b.position.z = Math.sin(r) * 0.013; b.rotation.y = -r; blade.add(b);
    }
    const disc = new THREE.Mesh(new THREE.CylinderGeometry(0.0275, 0.0275, 0.0005, 32),
      new THREE.MeshBasicMaterial({ color: 0xc9d2dc, transparent: true, opacity: 0, depthWrite: false }));
    blade.add(disc);
    blade.position.set(Math.cos(ang) * arm, 0.0105, Math.sin(ang) * arm);
    blade.userData = { dir: i % 2 ? 1 : -1, disc };
    drone.add(blade); props.push(blade);
    if (fx > 0) {                                     // front LEDs: red right, green left
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.0022, 10, 10),
        new THREE.MeshBasicMaterial({ color: fz > 0 ? 0xff3344 : 0x33ff77 }));
      led.position.set(Math.cos(ang) * (arm - 0.008), -0.002, Math.sin(ang) * (arm - 0.008)); drone.add(led);
    }
  });
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.004, 0.012, 12),
    new THREE.MeshBasicMaterial({ color: 0x6ea2ff }));
  nose.rotation.z = -Math.PI / 2; nose.position.set(0.024, 0.004, 0); drone.add(nose);
  return { drone, props };
}

export function createScene(container, opts = {}) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: !!opts.preserve });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  container.appendChild(renderer.domElement);
  renderer.domElement.style.display = 'block';

  const scene = new THREE.Scene();
  scene.background = skyTexture();
  const camera = new THREE.PerspectiveCamera(42, 1, 0.01, 60);
  camera.position.set(-0.42, 0.52, 0.42);

  scene.add(new THREE.HemisphereLight(0xcfe0ff, 0x1a2633, 1.1));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(1.5, 4, 1.0); sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -2, right: 2, top: 2, bottom: -2, near: 0.5, far: 10 });
  sun.shadow.bias = -0.0004; scene.add(sun); scene.add(sun.target);

  const tex = checkerTexture(); tex.repeat.set(12, 12);       // 0.5 m squares on a 6 m floor
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(6, 6), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.9 }));
  floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; scene.add(floor);
  const axes = new THREE.AxesHelper(0.15); axes.position.y = 0.001; scene.add(axes);   // red x, green z-up, blue -y

  const { drone, props } = buildDrone();
  scene.add(drone);
  const drop = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
    new THREE.LineDashedMaterial({ color: 0xbcd0e6, dashSize: 0.02, gapSize: 0.015, transparent: true, opacity: 0.6 }));
  scene.add(drop);
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.035, 0.045, 40), new THREE.MeshBasicMaterial({ color: 0x6ea2ff, transparent: true, opacity: 0.55, side: THREE.DoubleSide }));
  ring.rotation.x = -Math.PI / 2; ring.position.y = 0.002; scene.add(ring);

  const target = new THREE.Group();
  target.add(new THREE.Mesh(new THREE.SphereGeometry(0.012, 16, 16), new THREE.MeshBasicMaterial({ color: 0xffffff })));
  target.add(new THREE.Mesh(new THREE.TorusGeometry(0.03, 0.0015, 8, 40), new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.7 })));
  target.visible = false; scene.add(target);

  const MAXPTS = 4000;
  function makeLine(color, dashed) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAXPTS * 3), 3));
    geo.setDrawRange(0, 0);
    const mat = dashed ? new THREE.LineDashedMaterial({ color, dashSize: 0.03, gapSize: 0.02, transparent: true, opacity: 0.75 })
                       : new THREE.LineBasicMaterial({ color });
    const line = new THREE.Line(geo, mat); line.frustumCulled = false; scene.add(line); return line;
  }
  const trail = makeLine(0x9cc4ff, false), refLine = makeLine(0xffffff, true);
  function setLine(line, pts) {
    const arr = line.geometry.attributes.position.array, n = Math.min(pts.length, MAXPTS), off = pts.length - n;
    for (let i = 0; i < n; i++) { const v = toThree(pts[off + i]); arr.set([v.x, v.y, v.z], i * 3); }
    line.geometry.attributes.position.needsUpdate = true; line.geometry.setDrawRange(0, n);
    line.geometry.computeBoundingSphere();
    if (line.material.isLineDashedMaterial) line.computeLineDistances();
  }

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0.25, 0); controls.enableDamping = true; controls.minDistance = 0.15; controls.maxDistance = 8;
  controls.maxPolarAngle = Math.PI * 0.495;

  const goal = { pos: new THREE.Vector3(), quat: new THREE.Quaternion(), spin: 0 };
  let follow = opts.follow ?? true, lastT = performance.now(), visible = true;

  function setDrone(posEnu, rpyFrameworkDeg, spin) {
    // framework attitude uses the Crazyflie legacy pitch sign: physical pitch = -pitch
    const r = rpyFrameworkDeg[0] * Math.PI / 180, p = -rpyFrameworkDeg[1] * Math.PI / 180, y = rpyFrameworkDeg[2] * Math.PI / 180;
    const cr = Math.cos(r / 2), sr = Math.sin(r / 2), cp = Math.cos(p / 2), sp = Math.sin(p / 2), cy = Math.cos(y / 2), sy = Math.sin(y / 2);
    const qw = cr * cp * cy + sr * sp * sy, qx = sr * cp * cy - cr * sp * sy, qy = cr * sp * cy + sr * cp * sy, qz = cr * cp * sy - sr * sp * cy;
    goal.quat.set(qx, qz, -qy, qw);
    goal.pos.copy(toThree(posEnu));
    goal.spin = spin;
  }
  function snap() { drone.position.copy(goal.pos); drone.quaternion.copy(goal.quat); }

  function resize() {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false); renderer.domElement.style.width = w + 'px'; renderer.domElement.style.height = h + 'px';
    camera.aspect = w / h; camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(container); resize();

  function frame(now) {
    const dt = Math.min(0.1, (now - lastT) / 1000); lastT = now;
    const k = 1 - Math.exp(-dt * 14);
    drone.position.lerp(goal.pos, k); drone.quaternion.slerp(goal.quat, k);
    for (const b of props) {
      b.rotation.y += b.userData.dir * goal.spin * dt * 90;
      b.userData.disc.material.opacity = Math.min(0.28, goal.spin * 0.28);
      b.children.forEach(c => { if (c !== b.userData.disc) c.visible = goal.spin < 0.6; });
    }
    const ground = drone.position.clone(); ground.y = 0.001;
    drop.geometry.setFromPoints([drone.position, ground]); drop.computeLineDistances();
    ring.position.set(drone.position.x, 0.002, drone.position.z);
    if (follow) {
      const step = drone.position.clone().sub(controls.target).multiplyScalar(k * 0.5);
      controls.target.add(step); camera.position.add(step);   // keep the viewing offset
    }
    controls.update();
    if (visible) renderer.render(scene, camera);
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);

  return {
    setDrone, snap, setTrail: (pts) => setLine(trail, pts), setTargetPath: (pts) => setLine(refLine, pts),
    setTarget(p) { target.visible = !!p; if (p) target.position.copy(toThree(p)); },
    setFollow(on) { follow = on; },
    setVisible(on) { visible = on; if (on) resize(); },
    frameAll(pts) {                                    // overview camera that fits a whole flight
      if (!pts.length) return;
      const box = new THREE.Box3(); pts.forEach(p => box.expandByPoint(toThree(p)));
      const c = box.getCenter(new THREE.Vector3()), size = box.getSize(new THREE.Vector3()).length();
      const d = Math.max(0.6, size * 1.4);
      controls.target.copy(c); camera.position.copy(c).add(new THREE.Vector3(-0.7, 0.55, 0.7).multiplyScalar(d));
    },
    resetView() { controls.target.copy(drone.position); camera.position.copy(drone.position).add(new THREE.Vector3(-0.42, 0.24, 0.42)); },
    renderer,
  };
}
