import * as THREE from 'three';
import { OrbitControls } from '../vendor/OrbitControls.js';

// Phase 4 palette: graphite world, telemetry teal for the actual state,
// kinetic red for fault/loss, titanium for structure.
const COLORS = {
  actual: 0x2dd4bf, target: 0xe8eef4, path: 0x5b9cf0, force: 0xe34848, moment: 0xc77dff,
  link: 0xc7d3df, joint: 0x1f8c92, tool: 0xf0a54c, stable: 0x57c78b, acquire: 0xf0a54c,
  loss: 0xe34848, approach: 0x5b9cf0,
};
const BACKGROUND = 0x111820;

function matrixFromRT(R, p) {
  const m = new THREE.Matrix4();
  if (R && R.length === 9) {
    m.set(
      R[0], R[3], R[6], p[0],
      R[1], R[4], R[7], p[1],
      R[2], R[5], R[8], p[2],
      0, 0, 0, 1
    );
  } else {
    m.makeTranslation(p[0], p[1], p[2]);
  }
  return m;
}

function axesTriad(length = 0.12, opacity = 0.95) {
  const g = new THREE.Group();
  const defs = [[[1, 0, 0], 0xff5d6c], [[0, 1, 0], 0x4ade80], [[0, 0, 1], 0x60a5fa]];
  for (const [d, c] of defs) {
    const geom = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(d[0] * length, d[1] * length, d[2] * length),
    ]);
    const mat = new THREE.LineBasicMaterial({ color: c, transparent: true, opacity, depthTest: false });
    const line = new THREE.Line(geom, mat);
    line.renderOrder = 10;
    g.add(line);
  }
  return g;
}

// A recorded TCP point, or null when the field is missing/invalid.
// Callers skip the frame rather than drawing it at the origin.
function vec3OrNull(v) {
  if (!Array.isArray(v) || v.length < 3) return null;
  if (!Number.isFinite(v[0]) || !Number.isFinite(v[1]) || !Number.isFinite(v[2])) return null;
  return new THREE.Vector3(v[0], v[1], v[2]);
}

function disposeObject(obj) {
  obj.traverse((o) => {
    if (o.geometry) o.geometry.dispose();
    if (o.material) {
      if (Array.isArray(o.material)) o.material.forEach((m) => m.dispose());
      else o.material.dispose();
    }
  });
}

export class KinetraScene {
  constructor(container) {
    this.container = container;
    this.options = { trajectory: true, target: true, force: true, frames: true, trail: true };
    this.data = null;
    this.frameIndex = 0;
    this.active = true;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(BACKGROUND);
    this.scene.fog = new THREE.Fog(BACKGROUND, 3.6, 8.5);
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.01, 30);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(1.75, -1.65, 1.15);
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(this.renderer.domElement);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0.38, 0, 0.30);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.55;
    this.controls.maxDistance = 5.5;
    this.controls.update();

    this._buildLights();
    this._buildStaticWorld();
    this._buildRobot();
    this._buildVectors();
    this._buildTrajectories();
    this._resizeObserver = new ResizeObserver(() => this.resize());
    this._resizeObserver.observe(container);
    this.resize();
    this._animate = this._animate.bind(this);
    requestAnimationFrame(this._animate);
  }
  _buildLights() {
    this.scene.add(new THREE.HemisphereLight(0xbfe5ff, 0x121820, 1.45));
    const key = new THREE.DirectionalLight(0xffffff, 2.1);
    key.position.set(1.5, -1.8, 2.6);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    key.shadow.camera.near = 0.1;
    key.shadow.camera.far = 8;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.left = -2.2;
    key.shadow.camera.right = 2.2;
    key.shadow.camera.top = 2.2;
    key.shadow.camera.bottom = -2.2;
    key.shadow.bias = -0.00025;
    key.shadow.camera.updateProjectionMatrix();
    this.scene.add(key);
    const fill = new THREE.DirectionalLight(0xd8e0e6, 0.58);
    fill.position.set(-2.0, 1.2, 1.5);
    this.scene.add(fill);
    const rim = new THREE.DirectionalLight(0xe1c9b0, 0.28);
    rim.position.set(0.2, 2.5, 1.2);
    this.scene.add(rim);
  }

  _buildStaticWorld() {
    this.staticGroup = new THREE.Group();
    this.scene.add(this.staticGroup);
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(8, 8),
      new THREE.ShadowMaterial({ color: 0x05080b, opacity: 0.38 })
    );
    ground.position.z = -0.006;
    ground.receiveShadow = true;
    this.staticGroup.add(ground);
    const grid = new THREE.GridHelper(4.0, 40, 0x344657, 0x202d38);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0.002;
    grid.material.transparent = true;
    grid.material.opacity = 0.48;
    this.staticGroup.add(grid);
    // Scale ticks and labels make the 0.1 m minor grid and 0.5 m majors legible.
    const scaleMat = new THREE.LineBasicMaterial({ color: 0x667887, transparent: true, opacity: 0.65 });
    const scaleGroup = new THREE.Group();
    for (let i = -2; i <= 2; i++) {
      const x = i * 0.5;
      const geom = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(x, -0.045, 0.004), new THREE.Vector3(x, 0.045, 0.004),
      ]);
      scaleGroup.add(new THREE.Line(geom, scaleMat));
    }
    this.staticGroup.add(scaleGroup);
    // World frame triad at the robot base.
    const worldAxes = axesTriad(0.24, 0.85);
    this.staticGroup.add(worldAxes);
  }

  resize() {
    const w = this.container.clientWidth || 1;
    const h = this.container.clientHeight || 1;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  resetCamera() {
    this.camera.position.set(1.75, -1.65, 1.15);
    this.controls.target.set(0.38, 0, 0.30);
    this.controls.update();
  }

  // When the viewport is hidden (another tab is open) rendering is skipped
  // but the data and frame index are kept so switching back is instant.
  setActive(active) {
    this.active = !!active;
    if (this.active) this.resize();
  }

  setOptions(options) {
    this.options = options;
    if (this.actualPath) this.actualPath.visible = options.trajectory;
    if (this.refPath) this.refPath.visible = options.trajectory && options.target;
    if (this.trailLine) this.trailLine.visible = options.trail;
    if (this.forceArrow) this.forceArrow.visible = options.force;
    if (this.normalArrow) this.normalArrow.visible = options.force;
    if (this.targetGroup) this.targetGroup.visible = options.target;
    if (this.actualFrame) this.actualFrame.visible = options.frames;
  }

  _animate() {
    requestAnimationFrame(this._animate);
    if (!this.active) return;
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
  _buildRobot() {
    this.robotGroup = new THREE.Group();
    this.scene.add(this.robotGroup);

    // Industrial material system: brushed titanium links, satin graphite
    // housings/tools, and the KINETRA kinetic-red rotary actuator.
    const mats = {
      shell: new THREE.MeshStandardMaterial({ color: 0xd5dde4, metalness: 0.68, roughness: 0.39 }),
      shellDark: new THREE.MeshStandardMaterial({ color: 0x87939f, metalness: 0.62, roughness: 0.45 }),
      housing: new THREE.MeshStandardMaterial({ color: 0x303b46, metalness: 0.48, roughness: 0.48 }),
      accent: new THREE.MeshStandardMaterial({ color: 0xe34848, metalness: 0.38, roughness: 0.43 }),
      fastener: new THREE.MeshStandardMaterial({ color: 0x6d7883, metalness: 0.72, roughness: 0.38 }),
      tool: new THREE.MeshStandardMaterial({ color: 0x303b46, metalness: 0.48, roughness: 0.48 }),
    };
    // A subtle anisotropic highlight conveys a machined/brushed finish without
    // an external texture or UV dependency. Supported by Three.js r160.
    mats.shell.anisotropy = 0.28;
    mats.shell.anisotropyRotation = Math.PI / 2;
    mats.shellDark.anisotropy = 0.18;
    mats.shellDark.anisotropyRotation = Math.PI / 2;
    this.robotMats = mats;

    const addMesh = (parent, geom, mat, shadow = true) => {
      const m = new THREE.Mesh(geom, mat);
      m.castShadow = shadow;
      m.receiveShadow = shadow;
      parent.add(m);
      return m;
    };

    // Closed annular sleeve revolved around local +Y (mapped to +Z on the
    // wrist axis by the mesh's x rotation). The profile includes a small
    // edge chamfer so the hollow parts read as machined rings rather than
    // solid cylinders, and leaves a real radial clearance around link 7.
    const annularSleeve = (innerR, outerR, height, chamfer = 0.0008, segments = 48) => {
      const y0 = -height / 2, y1 = height / 2;
      const c = Math.max(0, Math.min(chamfer, (outerR - innerR) * 0.25, height * 0.25));
      const pts = [];
      if (c > 0) {
        pts.push(
          new THREE.Vector2(outerR - c, y0), new THREE.Vector2(outerR, y0 + c),
          new THREE.Vector2(outerR, y1 - c), new THREE.Vector2(outerR - c, y1),
          new THREE.Vector2(innerR + c, y1), new THREE.Vector2(innerR, y1 - c),
          new THREE.Vector2(innerR, y0 + c), new THREE.Vector2(innerR + c, y0)
        );
      } else {
        pts.push(new THREE.Vector2(outerR, y0), new THREE.Vector2(outerR, y1),
          new THREE.Vector2(innerR, y1), new THREE.Vector2(innerR, y0));
      }
      pts.push(pts[0].clone());
      return new THREE.LatheGeometry(pts, segments);
    };
    const makeWristMarkTexture = (kind) => {
      const canvas = document.createElement('canvas');
      canvas.width = 512;
      canvas.height = 64;
      const ctx = canvas.getContext('2d');
      if (kind === 'housing') {
        ctx.fillStyle = '#d5dde4';
        ctx.fillRect(0, 0, canvas.width, canvas.height);
        ctx.fillStyle = '#303b46';
        ctx.fillRect(254, 14, 4, 36);
      } else {
        ctx.fillStyle = '#e34848';
        ctx.fillRect(0, 0, canvas.width, canvas.height);
        ctx.fillStyle = '#ffffff';
        for (let deg = -15; deg <= 15; deg += 2.5) {
          const x = 256 + deg * (512 / 360);
          const major = Math.abs(deg % 5) < 0.001;
          const h = major ? 34 : 19;
          ctx.fillRect(Math.round(x - 1), 64 - h, major ? 2 : 1, h);
        }
        // The triangular center index is a visual witness, not a numeric scale.
        ctx.beginPath();
        ctx.moveTo(256, 4);
        ctx.lineTo(246, 20);
        ctx.lineTo(266, 20);
        ctx.closePath();
        ctx.fill();
      }
      const texture = new THREE.CanvasTexture(canvas);
      texture.colorSpace = THREE.SRGBColorSpace;
      texture.wrapS = THREE.ClampToEdgeWrapping;
      texture.wrapT = THREE.ClampToEdgeWrapping;
      texture.generateMipmaps = false;
      texture.minFilter = THREE.LinearFilter;
      texture.magFilter = THREE.LinearFilter;
      return texture;
    };
    const housingMarkTexture = makeWristMarkTexture('housing');
    const ringMarkTexture = makeWristMarkTexture('ring');
    this.wristIndicatorTextures = { housing: housingMarkTexture, ring: ringMarkTexture };
    mats.wristHousing = mats.shell.clone();
    mats.wristHousing.map = housingMarkTexture;
    mats.wristHousing.color.set(0xffffff);
    mats.wristHousing.needsUpdate = true;
    mats.wristRing = mats.accent.clone();
    mats.wristRing.map = ringMarkTexture;
    mats.wristRing.color.set(0xffffff);
    mats.wristRing.needsUpdate = true;
    mats.accent.color.set(0xe34848);
    mats.accent.needsUpdate = true;

    // Pedestal: machined base plate with bolt ring, plinth and shoulder column.
    const base = new THREE.Group();
    this.robotGroup.add(base);
    const plate = addMesh(base, new THREE.CylinderGeometry(0.135, 0.14, 0.022, 40), mats.housing);
    plate.rotation.x = Math.PI / 2;
    plate.position.z = 0.011;
    const plinth = addMesh(base, new THREE.CylinderGeometry(0.105, 0.122, 0.06, 36), mats.shellDark);
    plinth.rotation.x = Math.PI / 2;
    plinth.position.z = 0.052;
    const collar = addMesh(base, new THREE.CylinderGeometry(0.098, 0.104, 0.016, 36), mats.accent);
    collar.rotation.x = Math.PI / 2;
    collar.position.z = 0.088;
    const column = addMesh(base, new THREE.CylinderGeometry(0.086, 0.096, 0.055, 28), mats.shell);
    column.rotation.x = Math.PI / 2;
    column.position.z = 0.122;
    const boltGeom = new THREE.CylinderGeometry(0.0075, 0.0075, 0.03, 10);
    for (let i = 0; i < 8; i++) {
      const a = (i / 8) * Math.PI * 2;
      const bolt = addMesh(base, boltGeom, mats.fastener, false);
      bolt.rotation.x = Math.PI / 2;
      bolt.position.set(Math.cos(a) * 0.118, Math.sin(a) * 0.118, 0.026);
    }

    // Link shells: tapered housings stretched between successive FK points.
    // Seven of them, one per joint segment, as the recorded links array gives.
    const shellGeom = [
      new THREE.CylinderGeometry(0.062, 0.072, 1, 24),
      new THREE.CylinderGeometry(0.050, 0.060, 1, 24),
      new THREE.CylinderGeometry(0.042, 0.050, 1, 24),
      new THREE.CylinderGeometry(0.036, 0.042, 1, 22),
      new THREE.CylinderGeometry(0.030, 0.036, 1, 20),
      new THREE.CylinderGeometry(0.024, 0.030, 1, 18),
      new THREE.CylinderGeometry(0.018, 0.024, 1, 16),
    ];
    this.linkGroups = [];
    this.linkMeshes = shellGeom.map((geom, i) => {
      const linkGroup = new THREE.Group();
      this.robotGroup.add(linkGroup);
      const mesh = addMesh(linkGroup, geom, i === 6 ? mats.tool : mats.shell);
      linkGroup.visible = false;
      this.linkGroups.push(linkGroup);
      return mesh;
    });

    // Replays expose FK origins but not per-joint world orientations. Use
    // axis-free spherical pods: they mark joints without implying unsupported
    // rotating flanges or creating moving cap/housing intersections.
    this.jointMeshes = [];
    const jointRadii = [0.078, 0.066, 0.060, 0.055, 0.048, 0.040, 0.032];
    jointRadii.forEach((r, i) => {
      const joint = addMesh(this.robotGroup, new THREE.SphereGeometry(r, 24, 18), i % 2 ? mats.shellDark : mats.housing);
      this.jointMeshes.push(joint);
    });
    this.jointMeshes.forEach((jointGroup) => { jointGroup.visible = false; });
    // Link visibility is gated by linkGroups only; hiding the child meshes here
    // would keep them invisible even after setFrame() enables their parent.
    this.linkGroups.forEach((group) => { group.visible = false; });

    // Distal wrist-roll actuator. KR7 joints 6 and 7 share the wrist origin
    // 0.20 m behind the TCP; joint 7 turns about the tool's own +Z axis.
    // The upstream titanium housing belongs to link 6 (orientation
    // R_tcp * Rz(-q7)), while the red actuator ring and graphite output
    // flange rotate with the recorded TCP/Rz(q7) downstream assembly.
    // All three are hollow annuli centred on local x=y=0. Radial clearances
    // are measured against link 7's tapered shell (r = 0.018 - 0.030*z):
    //   housing  z [-0.123,-0.095]   bore 0.0245  outer 0.0340
    //   ring     z [-0.0935,-0.0795] bore 0.0235  outer 0.0315
    //   flange   z [-0.078,-0.062]   bore 0.0225  outer 0.0300
    // giving >2.1 mm radial clearance to the link shell and 1.5 mm axial
    // running gaps between the stationary housing and rotating parts.
    this.wristHousingGroup = new THREE.Group();
    this.robotGroup.add(this.wristHousingGroup);
    this.wristHousingGroup.visible = false;
    const wristHousing = addMesh(this.wristHousingGroup, annularSleeve(0.0245, 0.034, 0.028), mats.wristHousing);
    wristHousing.material = mats.wristHousing;
    wristHousing.name = 'wristHousing';
    wristHousing.position.z = -0.109;
    wristHousing.rotation.x = Math.PI / 2;
    this.wristHousing = wristHousing;
    this.wristHousingMaterial = mats.wristHousing;
    this.wristFixedReferenceMaterial = mats.wristHousing;
    // Wrist tool flange and end effector. Geometry is laid out along the
    // tool's own axis (local -Z toward the flange, tip at the origin/TCP)
    // so that applying the recorded TCP rotation places the body on the
    // physical tool axis instead of sideways through the work surface.
    this.toolGroup = new THREE.Group();
    this.robotGroup.add(this.toolGroup);
    this.stylusGroup = new THREE.Group();
    this.pegGroup = new THREE.Group();
    this.toolGroup.add(this.stylusGroup, this.pegGroup);

    const wristRing = addMesh(this.toolGroup, annularSleeve(0.0235, 0.0315, 0.014), mats.wristRing);
    wristRing.name = 'wristActuatorRing';
    wristRing.position.z = -0.0865;
    wristRing.rotation.x = Math.PI / 2;
    this.wristRing = wristRing;
    // Single asymmetric graphite timing key seated in the red ring so the
    // recorded wrist roll (q7) is visible; the red ring itself is annular.
    const wristIndexKey = addMesh(this.toolGroup, new THREE.BoxGeometry(0.0012, 0.0036, 0.008), mats.housing);
    wristIndexKey.name = 'wristRingIndexKey';
    wristIndexKey.position.set(0.0312, 0, -0.0865);
    this.wristIndexKey = wristIndexKey;
    const wristOutputFlange = addMesh(this.toolGroup, annularSleeve(0.0225, 0.030, 0.016), mats.housing);
    wristOutputFlange.name = 'wristOutputFlange';
    wristOutputFlange.position.z = -0.070;
    wristOutputFlange.rotation.x = Math.PI / 2;
    this.wristOutputFlange = wristOutputFlange;

    const stylus = addMesh(this.stylusGroup, new THREE.CylinderGeometry(0.0035, 0.0055, 0.044, 14), mats.tool);
    stylus.position.z = -0.034;
    stylus.rotation.x = Math.PI / 2;
    const tip = addMesh(this.stylusGroup, new THREE.ConeGeometry(0.0035, 0.012, 12), mats.accent);
    tip.position.z = -0.006;
    tip.rotation.x = Math.PI / 2;
    const toolCollar = addMesh(this.stylusGroup, new THREE.CylinderGeometry(0.017, 0.02, 0.01, 20), mats.shellDark);
    toolCollar.position.z = -0.061;
    toolCollar.rotation.x = Math.PI / 2;

    // Peg variant matching the MuJoCo peg tool: shaft plus peg block.
    // The shared graphite output flange replaces the old peg flange.
    const pegShaft = addMesh(this.pegGroup, new THREE.CylinderGeometry(0.012, 0.012, 0.07, 18), mats.tool);
    pegShaft.position.z = -0.085;
    pegShaft.rotation.x = Math.PI / 2;
    const pegBlock = addMesh(this.pegGroup, new THREE.BoxGeometry(0.02, 0.02, 0.05), mats.accent);
    pegBlock.position.z = -0.025;
    this.pegGroup.visible = false;
    this.tcpMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.024, 22, 16),
      new THREE.MeshStandardMaterial({ color: COLORS.actual, emissive: 0x0b6664, emissiveIntensity: 1.4, metalness: 0.25, roughness: 0.25 })
    );
    this.robotGroup.add(this.tcpMarker);
    this.contactRing = new THREE.Mesh(
      new THREE.SphereGeometry(0.044, 18, 12),
      new THREE.MeshBasicMaterial({ color: COLORS.approach, wireframe: true, transparent: true, opacity: 0.72 })
    );
    this.robotGroup.add(this.contactRing);
    this.actualFrame = axesTriad(0.135, 0.95);
    this.scene.add(this.actualFrame);
    this.targetGroup = new THREE.Group();
    this.targetGroup.add(axesTriad(0.155, 0.82));
    const tgt = new THREE.Mesh(
      new THREE.SphereGeometry(0.019, 14, 10),
      new THREE.MeshBasicMaterial({ color: COLORS.target, wireframe: true, transparent: true, opacity: 0.75 })
    );
    this.targetGroup.add(tgt);
    this.scene.add(this.targetGroup);
  }

  _buildVectors() {
    this.forceArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.1, COLORS.force, 0.035, 0.02);
    this.normalArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.1, COLORS.approach, 0.026, 0.014);
    this.forceArrow.visible = false;
    this.normalArrow.visible = false;
    this.scene.add(this.forceArrow, this.normalArrow);
  }

  _buildTrajectories() {
    const mkLine = (color, opacity, dashed = false) => {
      const mat = dashed
        ? new THREE.LineDashedMaterial({ color, transparent: true, opacity, dashSize: 0.025, gapSize: 0.018 })
        : new THREE.LineBasicMaterial({ color, transparent: true, opacity });
      const line = new THREE.Line(new THREE.BufferGeometry(), mat);
      this.scene.add(line);
      return line;
    };
    this.actualPath = mkLine(COLORS.path, 0.35);
    this.refPath = mkLine(COLORS.target, 0.55, true);
    this.trailLine = mkLine(COLORS.actual, 0.95);
  }
  _clearObstacles() {
    while (this.staticGroup.children.length > 2) {
      const o = this.staticGroup.children.pop();
      disposeObject(o);
    }
  }

  _boxMesh(half, color, opacity = 1.0) {
    const geom = new THREE.BoxGeometry(half[0] * 2, half[1] * 2, half[2] * 2);
    const mat = new THREE.MeshStandardMaterial({
      color, metalness: 0.28, roughness: 0.72, transparent: opacity < 1, opacity,
    });
    const mesh = new THREE.Mesh(geom, mat);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(geom),
      new THREE.LineBasicMaterial({ color: 0x6b9ab5, transparent: true, opacity: 0.48 })
    );
    mesh.add(edges);
    return mesh;
  }

  loadRecording(data) {
    this.data = data;
    this._clearObstacles();
    const scene = data.scene || {};
    const toolType = (data.provenance && data.provenance.scenario && data.provenance.scenario.tool) || 'stylus';
    this.toolType = toolType;
    if (this.stylusGroup) this.stylusGroup.visible = toolType !== 'peg';
    if (this.pegGroup) this.pegGroup.visible = toolType === 'peg';
    const boxColors = { floor: 0x0b1118, table: 0x17222d, barrier: 0x9a3f2f, work_surface: 0x1e6870 };
    for (const b of scene.boxes || []) {
      if (b.name === 'floor') continue;
      const color = b.surface ? 0x1c6a72 : (boxColors[b.name] || 0x263646);
      const mesh = this._boxMesh(b.half, color, b.name === 'table' ? 0.86 : 0.94);
      mesh.matrixAutoUpdate = false;
      mesh.matrix.copy(matrixFromRT(b.R, b.pos));
      this.staticGroup.add(mesh);
    }
    for (const s of scene.spheres || []) {
      const mesh = new THREE.Mesh(
        new THREE.SphereGeometry(s.radius, 28, 20),
        new THREE.MeshStandardMaterial({ color: 0xb85a3a, metalness: 0.2, roughness: 0.65, transparent: true, opacity: 0.82 })
      );
      mesh.position.set(s.center[0], s.center[1], s.center[2]);
      mesh.castShadow = true;
      this.staticGroup.add(mesh);
      const wire = new THREE.LineSegments(
        new THREE.EdgesGeometry(new THREE.SphereGeometry(s.radius * 1.002, 14, 10)),
        new THREE.LineBasicMaterial({ color: 0xf19b6b, transparent: true, opacity: 0.4 })
      );
      wire.position.copy(mesh.position);
      this.staticGroup.add(wire);
    }
    const fx = scene.fixture;
    if (fx && fx.enabled) {
      const group = new THREE.Group();
      group.matrixAutoUpdate = false;
      group.matrix.copy(matrixFromRT(fx.R, fx.pos));
      const h = fx.hole_side * 0.5, w = fx.wall, d = fx.depth * 0.5;
      const wallMat = 0x7e91a3;
      const walls = [
        { p: [h + w, 0, -d], half: [w, h + w, d], color: wallMat },
        { p: [-(h + w), 0, -d], half: [w, h + w, d], color: wallMat },
        { p: [0, h + w, -d], half: [h, w, d], color: wallMat },
        { p: [0, -(h + w), -d], half: [h, w, d], color: wallMat },
        { p: [0, 0, -fx.depth - 0.01], half: [h + w, h + w, 0.01], color: 0x4a5968 },
      ];
      for (const wd of walls) {
        const m = this._boxMesh(wd.half, wd.color, 0.98);
        m.matrixAutoUpdate = false;
        m.matrix.copy(matrixFromRT(null, wd.p));
        group.add(m);
      }
      const mouth = new THREE.LineSegments(
        new THREE.EdgesGeometry(new THREE.BoxGeometry(fx.hole_side, fx.hole_side, fx.depth)),
        new THREE.LineBasicMaterial({ color: 0x4ade80, transparent: true, opacity: 0.8 })
      );
      mouth.position.set(0, 0, -fx.depth * 0.5);
      group.add(mouth);
      this.staticGroup.add(group);
    }

    const frames = data.frames || [];
    const actualPts = [];
    const refPts = [];
    for (const f of frames) {
      const p = vec3OrNull(f.tcp);
      if (!p) continue;
      actualPts.push(p);
      const r = vec3OrNull(f.ref) || p;
      refPts.push(r);
    }
    this.actualPath.geometry.dispose();
    this.actualPath.geometry = new THREE.BufferGeometry().setFromPoints(actualPts);
    this.refPath.geometry.dispose();
    this.refPath.geometry = new THREE.BufferGeometry().setFromPoints(refPts);
    this.refPath.computeLineDistances();
    const posArr = new Float32Array(actualPts.length * 3);
    actualPts.forEach((p, i) => { posArr[3 * i] = p.x; posArr[3 * i + 1] = p.y; posArr[3 * i + 2] = p.z; });
    this.trailLine.geometry.dispose();
    const trailGeom = new THREE.BufferGeometry();
    trailGeom.setAttribute('position', new THREE.BufferAttribute(posArr, 3));
    this.trailLine.geometry = trailGeom;
    this.setOptions(this.options);
    if (frames.length === 0) {
      // Nothing valid to display: hide every moving element rather than
      // leaving the previous recording frozen in the viewport.
      this.tcpMarker.visible = false;
      if (this.toolGroup) this.toolGroup.visible = false;
      if (this.wristHousingGroup) this.wristHousingGroup.visible = false;
      this.contactRing.visible = false;
      this.forceArrow.visible = false;
      this.normalArrow.visible = false;
      this.actualFrame.visible = false;
      this.targetGroup.visible = false;
      for (const g of this.linkGroups) g.visible = false;
      for (const g of this.jointMeshes) g.visible = false;
      return;
    }
    this.setFrame(0);
  }
  setFrame(index) {
    if (!this.data || !this.data.frames || !this.data.frames.length) return;
    const n = this.data.frames.length;
    const idx = Math.max(0, Math.min(n - 1, index));
    this.frameIndex = idx;
    const f = this.data.frames[idx];
    const tcp = vec3OrNull(f.tcp);
    if (!tcp) {
      // No TCP in this frame: hide moving elements instead of drawing at origin.
      this.tcpMarker.visible = false;
      if (this.toolGroup) this.toolGroup.visible = false;
      if (this.wristHousingGroup) this.wristHousingGroup.visible = false;
      this.contactRing.visible = false;
      this.forceArrow.visible = false;
      this.normalArrow.visible = false;
      this.actualFrame.visible = false;
      this.targetGroup.visible = false;
      for (const g of this.linkGroups) g.visible = false;
      for (const g of this.jointMeshes) g.visible = false;
      return;
    }
    this.tcpMarker.visible = true;

    const pts = [];
    for (const p of f.links || []) {
      const v = vec3OrNull(p);
      if (v) pts.push(v);
    }
    pts.push(tcp);
    for (let i = 0; i < this.linkMeshes.length; i++) {
      const mesh = this.linkMeshes[i];
      const linkGroup = this.linkGroups[i];
      if (i + 1 >= pts.length) { linkGroup.visible = false; continue; }
      const a = pts[i], b = pts[i + 1];
      const d = new THREE.Vector3().subVectors(b, a);
      const len = d.length();
      if (len < 1e-5) { linkGroup.visible = false; continue; }
      linkGroup.visible = true;
      linkGroup.position.copy(a);
      linkGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.clone().normalize());
      mesh.position.set(0, len * 0.5, 0);
      mesh.scale.set(1, len, 1);
    }
    for (let i = 0; i < this.jointMeshes.length; i++) {
      const group = this.jointMeshes[i];
      const point = pts[i];
      if (!point || i >= this.linkMeshes.length) {
        group.visible = false;
        continue;
      }
      group.visible = true;
      group.position.copy(point);
    }
    this.tcpMarker.position.copy(tcp);

    const R = f.R && f.R.length === 9 ? f.R : [1, 0, 0, 0, 1, 0, 0, 0, 1];
    const zeroP = [0, 0, 0];
    const qAct = new THREE.Quaternion().setFromRotationMatrix(matrixFromRT(R, zeroP));
    if (this.toolGroup) {
      this.toolGroup.position.copy(tcp);
      this.toolGroup.quaternion.copy(qAct);
      this.toolGroup.visible = true;
    }
    if (this.wristHousingGroup) {
      // Recorded q[6] is joint 7 about local +Z. Remove that roll from the
      // recorded TCP orientation to recover the upstream link-6/housing
      // frame; the downstream toolGroup retains the full recorded R_tcp,
      // so its relative rotation to the housing is exactly Rz(q[6]).
      const q7Finite = Array.isArray(f.q) && f.q.length > 6 && Number.isFinite(f.q[6]);
      const q7 = q7Finite ? f.q[6] : 0;
      const rollInv = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -q7);
      this.wristHousingGroup.position.copy(tcp);
      this.wristHousingGroup.quaternion.copy(qAct).multiply(rollInv).normalize();
      this.wristHousingGroup.visible = true;
    }
    this.actualFrame.position.copy(tcp);
    this.actualFrame.quaternion.copy(qAct);
    this.actualFrame.visible = this.options.frames;

    const rp = vec3OrNull(f.ref) || tcp;
    const refR = f.refR && f.refR.length === 9 ? f.refR : R;
    this.targetGroup.position.copy(rp);
    this.targetGroup.quaternion.setFromRotationMatrix(matrixFromRT(refR, zeroP));
    this.targetGroup.visible = this.options.target;

    const cs = f.cs || 0;
    const stateColors = [0x60a5fa, COLORS.approach, COLORS.acquire, COLORS.stable, COLORS.loss, COLORS.moment, COLORS.loss];
    this.contactRing.position.copy(tcp);
    this.contactRing.material.color.setHex(stateColors[cs] || COLORS.approach);
    const showContact = (f.contacts || 0) > 0 || cs === 2 || cs === 3 || cs === 4;
    this.contactRing.visible = showContact;
    if (cs === 3) {
      const s = 1.0 + 0.07 * Math.sin(performance.now() / 140);
      this.contactRing.scale.setScalar(s);
    } else this.contactRing.scale.setScalar(1.0);

    const fe = Array.isArray(f.fe) && f.fe.length === 3 ? f.fe : [0, 0, 0];
    const fn = Math.hypot(fe[0], fe[1], fe[2]);
    if (this.options.force && fn > 0.05) {
      const dir = new THREE.Vector3(fe[0] / fn, fe[1] / fn, fe[2] / fn);
      this.forceArrow.position.copy(tcp);
      this.forceArrow.setDirection(dir);
      this.forceArrow.setLength(Math.min(0.40, Math.max(0.025, fn * 0.013)), 0.035, 0.019);
      this.forceArrow.visible = true;
    } else this.forceArrow.visible = false;

    // f.ne is estimated contact normal force (N), not a torque vector.
    const ne = Array.isArray(f.ne) && f.ne.length === 3 ? f.ne : [0, 0, 0];
    const nn = Math.hypot(ne[0], ne[1], ne[2]);
    if (this.options.force && nn > 0.05) {
      const dir = new THREE.Vector3(ne[0] / nn, ne[1] / nn, ne[2] / nn);
      this.normalArrow.position.copy(tcp);
      this.normalArrow.setDirection(dir);
      this.normalArrow.setLength(Math.min(0.26, Math.max(0.02, nn * 0.013)), 0.026, 0.014);
      this.normalArrow.visible = true;
    } else this.normalArrow.visible = false;

    if (this.trailLine) {
      this.trailLine.geometry.setDrawRange(0, idx + 1);
      this.trailLine.visible = this.options.trail;
    }
    if (this.actualPath) this.actualPath.visible = this.options.trajectory;
    if (this.refPath) this.refPath.visible = this.options.trajectory && this.options.target;
  }
}

