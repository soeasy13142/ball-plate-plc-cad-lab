/**
 * 60 FPS 3D Ball-and-Plate Digital Twin Viewer.
 *
 * Strategy:
 *   1) Attempts to load Three.js + GLTFLoader + OrbitControls and mounts the real
 *      SolidWorks-exported PBR .glb meshes from /meshes/*.glb with exact 1:1 kinematics.
 *   2) If offline or CDN unavailable, seamlessly renders a crisp 60 FPS shaded 3D
 *      perspective Canvas twin (base, pillar, U-joint, dual R-S-S servos/cranks/tie-rods,
 *      400x400 balance plate, and steel ball) with mouse-drag orbit camera!
 */

const DEG2RAD = Math.PI / 180.0;
const PIVOT_Y = 0.180;
const PLATE_TOP_LOC = 0.032;
const BALL_R = 0.0125;
const L_A = 0.135;
const R_C = 0.055;
const SERVO_Y = 0.080;
const SERVO_X_POS = [0.080, 0.080, 0.0];
const SERVO_Y_POS = [0.0, 0.080, -0.080];

export class BallPlate3DViewer {
  constructor(container, badgeEl) {
    this.container = container;
    this.badgeEl = badgeEl;
    this.pose = {
      theta_x_deg: 0,
      theta_y_deg: 0,
      beta_x_deg: 0,
      beta_y_deg: 0,
      ball_x_mm: 0,
      ball_y_mm: 0,
      sp_x_mm: 0,
      sp_y_mm: 0,
    };
    this.mode = "fallback";
    this._initFallbackCanvas();
    this._tryUpgradeThreeJS();
  }

  setPose(p) {
    Object.assign(this.pose, p);
  }

  _initFallbackCanvas() {
    const canvas = document.createElement("canvas");
    canvas.width = 640;
    canvas.height = 520;
    this.container.innerHTML = "";
    this.container.appendChild(canvas);
    this._fbCanvas = canvas;
    this._fbCtx = canvas.getContext("2d");
    this._yaw = -0.68;
    this._pitch = 0.44;
    let dragging = false;
    let lx = 0, ly = 0;
    canvas.addEventListener("pointerdown", (e) => { dragging = true; lx = e.clientX; ly = e.clientY; });
    window.addEventListener("pointerup", () => { dragging = false; });
    window.addEventListener("pointermove", (e) => {
      if (!dragging || this.mode !== "fallback") return;
      this._yaw += (e.clientX - lx) * 0.008;
      this._pitch = Math.max(0.08, Math.min(1.25, this._pitch + (e.clientY - ly) * 0.008));
      lx = e.clientX; ly = e.clientY;
    });
    if (this.badgeEl) this.badgeEl.textContent = "3D Canvas Twin (60 FPS)";
    const loop = () => {
      if (this.mode === "fallback") this._drawFallback();
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }

  _rotX(p, a) {
    const c = Math.cos(a), s = Math.sin(a);
    return [p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]];
  }
  _rotZ(p, a) {
    const c = Math.cos(a), s = Math.sin(a);
    return [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]];
  }
  _plateToWorld(loc, tx, ty) {
    // R = Rx(-ty) * Rz(-tx) around pivot (0, PIVOT_Y, 0)
    const p1 = this._rotZ(loc, -tx);
    const p2 = this._rotX(p1, -ty);
    return [p2[0], p2[1] + PIVOT_Y, p2[2]];
  }
  _project(pt, w, h) {
    // Center camera around (0, 0.14, 0)
    const x = pt[0], y = pt[1] - 0.135, z = pt[2];
    const cy = Math.cos(this._yaw), sy = Math.sin(this._yaw);
    const x1 = cy * x + sy * z;
    const z1 = -sy * x + cy * z;
    const cp = Math.cos(this._pitch), sp = Math.sin(this._pitch);
    const y2 = cp * y - sp * z1;
    const z2 = sp * y + cp * z1;
    const fov = 950;
    const dist = 0.85;
    const s = fov / (dist + z2);
    return [w * 0.5 + x1 * s, h * 0.52 - y2 * s, z2];
  }

  _drawFallback() {
    const c = this._fbCanvas;
    const ctx = this._fbCtx;
    const rect = this.container.getBoundingClientRect();
    if (rect.width > 50 && rect.height > 50 && (c.width !== Math.round(rect.width) || c.height !== Math.round(rect.height))) {
      c.width = Math.round(rect.width);
      c.height = Math.round(rect.height);
    }
    const w = c.width, h = c.height;
    ctx.clearRect(0, 0, w, h);

    const tx = this.pose.theta_x_deg * DEG2RAD;
    const ty = this.pose.theta_y_deg * DEG2RAD;
    const bx = this.pose.beta_x_deg * DEG2RAD;
    const by = this.pose.beta_y_deg * DEG2RAD;

    const poly = (pts, fill, stroke) => {
      const pr = pts.map((p) => this._project(p, w, h));
      ctx.beginPath();
      ctx.moveTo(pr[0][0], pr[0][1]);
      for (let i = 1; i < pr.length; i++) ctx.lineTo(pr[i][0], pr[i][1]);
      ctx.closePath();
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1.4; ctx.stroke(); }
    };
    const seg = (a, b, color, width = 4) => {
      const pa = this._project(a, w, h), pb = this._project(b, w, h);
      ctx.beginPath(); ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]);
      ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineCap = "round"; ctx.stroke();
    };

    // BasePlate
    poly([[-0.21, 0.015, -0.21], [0.21, 0.015, -0.21], [0.21, 0.015, 0.21], [-0.21, 0.015, 0.21]], "#1f2937", "#475569");
    // Center Pillar & U-Joint
    seg([0, 0.015, 0], [0, PIVOT_Y, 0], "#94a3b8", 12);
    const pPiv = this._project([0, PIVOT_Y, 0], w, h);
    ctx.beginPath(); ctx.arc(pPiv[0], pPiv[1], 7, 0, Math.PI * 2); ctx.fillStyle = "#f59e0b"; ctx.fill();

    // X-Channel Servo + Crank + TieRod
    const cxTip = [SERVO_X_POS[0] + R_C * Math.cos(bx), SERVO_Y + R_C * Math.sin(bx), 0];
    const jxW = this._plateToWorld([L_A, 0, 0], tx, ty);
    seg([SERVO_X_POS[0], 0.015, -0.025], [SERVO_X_POS[0], SERVO_Y, -0.025], "#334155", 10);
    seg(SERVO_X_POS, cxTip, "#38bdf8", 6);
    seg(cxTip, jxW, "#e2e8f0", 4);

    // Y-Channel Servo + Crank + TieRod
    const cyTip = [0, SERVO_Y + R_C * Math.sin(by), SERVO_Y_POS[2] - R_C * Math.cos(by)];
    const jyW = this._plateToWorld([0, 0, -L_A], tx, ty);
    seg([-0.025, 0.015, SERVO_Y_POS[2]], [-0.025, SERVO_Y, SERVO_Y_POS[2]], "#334155", 10);
    seg(SERVO_Y_POS, cyTip, "#38bdf8", 6);
    seg(cyTip, jyW, "#e2e8f0", 4);

    // BalancePlate 400x400 top surface + rim outline
    const platePts = [
      this._plateToWorld([-0.20, PLATE_TOP_LOC, -0.20], tx, ty),
      this._plateToWorld([0.20, PLATE_TOP_LOC, -0.20], tx, ty),
      this._plateToWorld([0.20, PLATE_TOP_LOC, 0.20], tx, ty),
      this._plateToWorld([-0.20, PLATE_TOP_LOC, 0.20], tx, ty),
    ];
    poly(platePts, "rgba(186, 204, 224, 0.72)", "#e2e8f0");

    // Crosshair grid on plate
    seg(this._plateToWorld([-0.20, PLATE_TOP_LOC, 0], tx, ty), this._plateToWorld([0.20, PLATE_TOP_LOC, 0], tx, ty), "rgba(34,211,238,0.35)", 1);
    seg(this._plateToWorld([0, PLATE_TOP_LOC, -0.20], tx, ty), this._plateToWorld([0, PLATE_TOP_LOC, 0.20], tx, ty), "rgba(34,211,238,0.35)", 1);

    // Setpoint marker on plate
    const spW = this._plateToWorld([this.pose.sp_x_mm / 1000, PLATE_TOP_LOC + 0.002, -this.pose.sp_y_mm / 1000], tx, ty);
    const pSp = this._project(spW, w, h);
    ctx.beginPath(); ctx.arc(pSp[0], pSp[1], 6, 0, Math.PI * 2);
    ctx.strokeStyle = "#22d3ee"; ctx.lineWidth = 2; ctx.stroke();

    // SteelBall
    const ballW = this._plateToWorld([this.pose.ball_x_mm / 1000, PLATE_TOP_LOC + BALL_R, -this.pose.ball_y_mm / 1000], tx, ty);
    const pBall = this._project(ballW, w, h);
    const grad = ctx.createRadialGradient(pBall[0] - 4, pBall[1] - 4, 2, pBall[0], pBall[1], 13);
    grad.addColorStop(0, "#fda4af");
    grad.addColorStop(0.5, "#f43f5e");
    grad.addColorStop(1, "#881337");
    ctx.beginPath(); ctx.arc(pBall[0], pBall[1], 13, 0, Math.PI * 2);
    ctx.fillStyle = grad; ctx.fill();
  }

  async _tryUpgradeThreeJS() {
    try {
      const [THREE, { OrbitControls }, { GLTFLoader }] = await Promise.all([
        import("https://esm.sh/three@0.168.0"),
        import("https://esm.sh/three@0.168.0/examples/jsm/controls/OrbitControls.js"),
        import("https://esm.sh/three@0.168.0/examples/jsm/loaders/GLTFLoader.js"),
      ]);

      const scene = new THREE.Scene();
      scene.background = new THREE.Color(0x0c131d);

      const rect = this.container.getBoundingClientRect();
      const camera = new THREE.PerspectiveCamera(42, Math.max(1, rect.width) / Math.max(1, rect.height), 0.01, 10);
      camera.position.set(0.56, 0.48, 0.60);

      const renderer = new THREE.WebGLRenderer({ antialias: true });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.setSize(Math.max(300, rect.width), Math.max(300, rect.height));
      renderer.toneMapping = THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = 1.15;

      const controls = new OrbitControls(camera, renderer.domElement);
      controls.target.set(0, 0.14, 0);
      controls.enableDamping = true;

      scene.add(new THREE.AmbientLight(0xffffff, 0.65));
      const d1 = new THREE.DirectionalLight(0xffffff, 1.35);
      d1.position.set(0.8, 1.4, 0.9);
      scene.add(d1);
      const d2 = new THREE.DirectionalLight(0x60a5fa, 0.55);
      d2.position.set(-0.8, 0.6, -0.7);
      scene.add(d2);
      scene.add(new THREE.GridHelper(0.8, 16, 0x263447, 0x16202e));

      const loader = new GLTFLoader();
      const loadGlb = (name) =>
        new Promise((resolve) => {
          loader.load(`/meshes/${name}.glb`, (gltf) => resolve(gltf.scene), undefined, () => resolve(null));
        });

      const names = [
        "BasePlate", "CenterPillar", "UJ_LowerYoke", "UJ_CrossSpider",
        "UJ_UpperYoke", "BalancePlate", "SteelBall",
        "ServoBracket", "ServoBody", "ServoCrank", "TieRod",
      ];
      const loaded = await Promise.all(names.map(loadGlb));
      const m = Object.fromEntries(names.map((n, i) => [n, loaded[i]]));
      if (!m.BasePlate || !m.BalancePlate || !m.SteelBall) {
        renderer.dispose();
        return; // keep fallback
      }

      // Static chassis
      scene.add(m.BasePlate);
      if (m.CenterPillar) scene.add(m.CenterPillar);
      if (m.UJ_LowerYoke) {
        m.UJ_LowerYoke.position.set(0, PIVOT_Y, 0);
        scene.add(m.UJ_LowerYoke);
      }
      // Servo X & Y brackets and bodies
      if (m.ServoBracket) {
        const bx = m.ServoBracket.clone(); bx.position.set(...SERVO_X_POS); scene.add(bx);
        const by = m.ServoBracket.clone(); by.position.set(...SERVO_Y_POS); by.rotation.y = Math.PI / 2; scene.add(by);
      }
      if (m.ServoBody) {
        const sx = m.ServoBody.clone(); sx.position.set(...SERVO_X_POS); scene.add(sx);
        const sy = m.ServoBody.clone(); sy.position.set(...SERVO_Y_POS); sy.rotation.y = Math.PI / 2; scene.add(sy);
      }

      // 2-DOF Cardan hierarchy: ujGroup (Rx -ty) -> plateGroup (Rz -tx) -> ball + target
      const ujGroup = new THREE.Group();
      ujGroup.position.set(0, PIVOT_Y, 0);
      if (m.UJ_CrossSpider) ujGroup.add(m.UJ_CrossSpider);
      scene.add(ujGroup);

      const plateGroup = new THREE.Group();
      if (m.UJ_UpperYoke) plateGroup.add(m.UJ_UpperYoke);
      plateGroup.add(m.BalancePlate);
      ujGroup.add(plateGroup);

      const ballObj = m.SteelBall;
      plateGroup.add(ballObj);

      const spRing = new THREE.Mesh(
        new THREE.RingGeometry(0.008, 0.012, 24),
        new THREE.MeshBasicMaterial({ color: 0x22d3ee, side: THREE.DoubleSide })
      );
      spRing.rotation.x = -Math.PI / 2;
      plateGroup.add(spRing);

      // Cranks & TieRods
      const crankX = m.ServoCrank ? m.ServoCrank.clone() : new THREE.Group();
      crankX.position.set(...SERVO_X_POS);
      scene.add(crankX);

      const crankY = m.ServoCrank ? m.ServoCrank.clone() : new THREE.Group();
      crankY.position.set(...SERVO_Y_POS);
      crankY.rotation.order = "YXZ";
      scene.add(crankY);

      const rodX = m.TieRod ? m.TieRod.clone() : new THREE.Group();
      const rodY = m.TieRod ? m.TieRod.clone() : new THREE.Group();
      scene.add(rodX);
      scene.add(rodY);

      // Switch DOM to Three.js canvas
      this.mode = "threejs";
      this.container.innerHTML = "";
      this.container.appendChild(renderer.domElement);
      if (this.badgeEl) this.badgeEl.textContent = "Three.js PBR · SW GLB (60 FPS)";

      const vUp = new THREE.Vector3(0, 1, 0);
      const orientRod = (rod, p0, p1) => {
        rod.position.copy(p0);
        const dir = new THREE.Vector3().subVectors(p1, p0).normalize();
        rod.quaternion.setFromUnitVectors(vUp, dir);
      };

      const animate = () => {
        requestAnimationFrame(animate);
        const r = this.container.getBoundingClientRect();
        if (r.width > 50 && r.height > 50) {
          camera.aspect = r.width / r.height;
          camera.updateProjectionMatrix();
          renderer.setSize(r.width, r.height, false);
        }
        const tx = this.pose.theta_x_deg * DEG2RAD;
        const ty = this.pose.theta_y_deg * DEG2RAD;
        const bx = this.pose.beta_x_deg * DEG2RAD;
        const by = this.pose.beta_y_deg * DEG2RAD;

        ujGroup.rotation.set(-ty, 0, 0);
        plateGroup.rotation.set(0, 0, -tx);
        ballObj.position.set(this.pose.ball_x_mm / 1000, PLATE_TOP_LOC + BALL_R, -this.pose.ball_y_mm / 1000);
        spRing.position.set(this.pose.sp_x_mm / 1000, PLATE_TOP_LOC + 0.001, -this.pose.sp_y_mm / 1000);

        crankX.rotation.z = bx;
        crankY.rotation.set(0, Math.PI / 2, by);

        plateGroup.updateMatrixWorld(true);
        const jxW = new THREE.Vector3(L_A, 0, 0).applyMatrix4(plateGroup.matrixWorld);
        const jyW = new THREE.Vector3(0, 0, -L_A).applyMatrix4(plateGroup.matrixWorld);
        const cxTip = new THREE.Vector3(SERVO_X_POS[0] + R_C * Math.cos(bx), SERVO_Y + R_C * Math.sin(bx), 0);
        const cyTip = new THREE.Vector3(0, SERVO_Y + R_C * Math.sin(by), SERVO_Y_POS[2] - R_C * Math.cos(by));
        orientRod(rodX, cxTip, jxW);
        orientRod(rodY, cyTip, jyW);

        controls.update();
        renderer.render(scene, camera);
      };
      animate();
    } catch (_err) {
      // Offline / CDN blocked: fallback 3D Canvas remains active smoothly
    }
  }
}
