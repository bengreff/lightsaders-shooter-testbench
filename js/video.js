// The demo-video mode of the testbench (?video): the SAME page, physics and drawing, stepped frame by frame by a script instead of
// the wall clock, so every frame of a 60 fps video is one exact slice of simulated time (slow motion = a smaller slice per frame).
// A driver (Chrome over the DevTools protocol) calls app.video.begin(shot), then app.video.next() once per frame and grabs the frame.
//
// What is physics here and what is only drawn:
//   - every turret shot, the hood servo, the flywheel loop, the funnel and the FLOWER lobs: the page's own MuJoCo scene and controllers.
//   - the robot base, the field and the HIVE: drawn only (assets/video/field.glb, the variant's robot.glb). The robot moves on a scripted
//     (kinematic) path; the turret yaws on it (drawn). A HIVE shot is the testbench shot in the turret's frame (fired in TARGET mode at
//     the exit speed and angle the plan asks for); at its exit the ball's state is carried into the field frame with the robot's pose,
//     velocity and turn rate added, then flown with the page's air law (drag + Magnus, js/air.js), by the same integrator the plan uses.
//     The plan (aim + speed compensation for the robot's motion) solves the turret yaw and exit speed so that flight hits the CELL.
//   - the exploded view: the build pack's assembly (out/turret_cad/v5/build_pack asm.glb / asm_x.glb, copied next to the driver).

import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const FPS = 60;
const rad = (d) => d * Math.PI / 180, deg = (r) => r * 180 / Math.PI;
const clamp = (x, a = 0, b = 1) => Math.max(a, Math.min(b, x));
const ss = (x) => { x = clamp(x); return x * x * (3 - 2 * x); };                      // smoothstep
const lerp = (a, b, t) => a + (b - a) * t;
const lerp3 = (a, b, t) => [lerp(a[0], b[0], t), lerp(a[1], b[1], t), lerp(a[2], b[2], t)];
const f = (x, d = 0) => (x == null || !isFinite(x) ? '-' : (+x).toFixed(d));
const sg = (x, d = 0) => (x == null || !isFinite(x) ? '-' : (x >= 0 ? '+' : '') + (+x).toFixed(d));
const raf = () => new Promise((r) => requestAnimationFrame(() => r()));

// the blue alliance's scoring CELL in the staged HIVE (sim/mechanism/models/field/field_info.json, world_staged)
const CELL = { c: [0.324, 0.40959, 1.51649], n: [0, 0.86603, 0.5], a: [1, 0, 0], b: [0, -0.5, 0.86603], ha: 0.256, hb: 0.179 };
const FLOWER0 = [0.594, -1.728];       // field flower0 (field.xml), the one the robot backs up to
const SITE = 'bengreff.github.io/lightsaders-shooter-testbench';                   // the public testbench (tools/publish.py)

const CSS = `
body.video #panel, body.video .overlay, body.video #hint, body.video #loading { display: none !important; }
body.video #app { display: block; }
body.video #stage { position: fixed; left: 0; top: 0; width: 1920px; height: 1080px; }
#vhud h1, #vhud h2, #vhud h4 { text-transform: none; color: inherit; }
#vhud { position: fixed; left: 0; top: 0; width: 1920px; height: 1080px; pointer-events: none; font-family: "Inter", system-ui, -apple-system, sans-serif; color: #f2f4f7; }
#vhud .vcap { position: absolute; left: 72px; bottom: 70px; max-width: 1150px; }
#vhud .vcap b { display: block; font-size: 44px; font-weight: 700; letter-spacing: -0.5px; text-shadow: 0 2px 12px rgba(0,0,0,.55); }
#vhud .vcap > span { display: block; font-size: 26px; font-weight: 450; color: #c9d1db; margin-top: 8px; text-shadow: 0 2px 10px rgba(0,0,0,.6); }
#vhud .vtag { position: absolute; left: 72px; top: 56px; font-size: 20px; font-weight: 650; letter-spacing: 2.5px; color: #ffb347; text-transform: uppercase; }
#vhud .vtag i { font-style: normal; color: #9aa6b4; margin-left: 14px; letter-spacing: 1px; }
#vhud .vstats { display: none; position: absolute; right: 56px; top: 56px; width: 380px; background: rgba(14,17,23,.74); border: 1px solid rgba(255,255,255,.08);
  border-radius: 14px; padding: 18px 22px; font-size: 19px; backdrop-filter: blur(6px); }
#vhud .vstats h4 { margin: 0 0 10px; font-size: 14px; letter-spacing: 2px; color: #8f9bab; text-transform: uppercase; font-weight: 650; }
#vhud .vstats .r { display: flex; justify-content: space-between; padding: 4px 0; border-bottom: 1px solid rgba(255,255,255,.05); }
#vhud .vstats .r:last-child { border-bottom: 0; }
#vhud .vstats .r span { color: #aab4c1; } #vhud .vstats .r b { font-family: "JetBrains Mono", ui-monospace, Menlo, monospace; font-weight: 600; }
#vhud .vstats .sep { height: 10px; }
#vhud .good { color: #5fd38d; } #vhud .warn { color: #f5c451; } #vhud .bad { color: #ff6b5b; } #vhud .pol { color: #ffd84a; } #vhud .nec { color: #7cc4ff; }
#vhud .vcard { position: absolute; inset: 0; display: none; flex-direction: column; justify-content: center; align-items: center; text-align: center; }
#vhud .vcard h1 { font-size: 112px; margin: 0; letter-spacing: -2px; font-weight: 800; }
#vhud .vcard h2 { font-size: 34px; margin: 18px 0 0; font-weight: 450; color: #c9d1db; letter-spacing: 0; }
#vhud .vcard .grid { display: grid; grid-template-columns: repeat(3, 420px); gap: 26px; margin-top: 46px; }
#vhud .vcard .grid div { background: rgba(255,255,255,.05); border-radius: 16px; padding: 24px; text-align: left; }
#vhud .vcard .grid b { display: block; font-size: 46px; font-weight: 750; font-family: "JetBrains Mono", ui-monospace, Menlo, monospace; }
#vhud .vcard .grid span { display: block; font-size: 20px; color: #aab4c1; margin-top: 8px; line-height: 1.35; }
#vhud .vcard .team { margin-top: 54px; font-size: 40px; font-weight: 700; letter-spacing: 1px; }
#vhud .vcard .note { margin-top: 14px; font-size: 18px; color: #8f9bab; }
#vhud .vfade { position: absolute; inset: 0; background: #000; opacity: 0; }
#vhud .vlbl { position: absolute; transform: translate(-50%, -100%); font-size: 20px; font-weight: 650; padding: 4px 10px; border-radius: 8px;
  background: rgba(14,17,23,.72); white-space: nowrap; }
`;

export class Video {
  constructor(app, fn) { this.app = app; this.fn = fn; this.log = { shots: [], bursts: [], hive: [], lobs: [] }; this.k = 0; this.budget = 0; }

  async init() {
    const app = this.app, V = app.view;
    const st = document.createElement('style'); st.textContent = CSS; document.head.appendChild(st);
    document.body.classList.add('video');
    const hud = this.hud = document.createElement('div'); hud.id = 'vhud';
    hud.innerHTML = '<div class="vtag"></div><div class="vstats"></div><div class="vcap"></div><div class="vcard"></div><div class="vlbls"></div><div class="vfade"></div>';
    document.body.appendChild(hud);
    this.el = { tag: hud.querySelector('.vtag'), stats: hud.querySelector('.vstats'), cap: hud.querySelector('.vcap'), card: hud.querySelector('.vcard'),
      fade: hud.querySelector('.vfade'), lbls: hud.querySelector('.vlbls') };
    V.resize();
    this.fn.setCad(false);
    const R = V.renderer; R.localClippingEnabled = true; R.setPixelRatio(1);
    V.key.shadow.mapSize.set(4096, 4096); V.key.shadow.map?.dispose(); V.key.shadow.map = null;
    // the turret (every MuJoCo geom) rides on a carrier: robot pose x turret yaw; the robot glb on the robot pose; the field fixed
    this.carrier = new THREE.Group(); this.carrier.matrixAutoUpdate = false;
    V.scene.remove(V.root); this.carrier.add(V.root); V.scene.add(this.carrier);
    this.robotG = new THREE.Group(); this.robotG.matrixAutoUpdate = false; V.scene.add(this.robotG);
    const M = app.manifest, gl = new GLTFLoader();
    const robot = await gl.loadAsync(new URL(M.robot.file, app.base).href);
    const o = this.robot = robot.scene; o.scale.setScalar(M.robot.scale); o.rotation.z = rad(M.robot.rot_z_deg); o.position.set(...M.robot.pos);
    o.traverse((x) => { if (x.isMesh) { x.castShadow = true; x.receiveShadow = true; } });
    app._robotLoading = true;                                  // the page's own FLOWER-mode robot is never loaded here
    this.robotG.add(o);
    const field = await gl.loadAsync(new URL('assets/video/field.glb', document.baseURI).href);
    this.field = field.scene; this.field.traverse((x) => { if (x.isMesh) { x.receiveShadow = true; x.castShadow = !x.name.startsWith('tiles'); } });
    V.scene.add(this.field);
    this.flower0 = []; this.field.traverse((x) => { if (x.isMesh && /^flower0/.test(x.name)) this.flower0.push(x); });
    // the swivel axis (page frame): v5 frame origin = ext + (0, swivel_y, gear_top_z) mm
    const fr = M.design.v5_mech.frame, ext = app.sim.bodyPos('ext');
    this.A = [ext[0], ext[1] + fr.swivel_y / 1000, ext[2] + fr.gear_top_z / 1000];
    // world balls (HIVE shots): a pool of spheres + trails
    this.wballs = [];
    for (let i = 0; i < 12; i++) {
      const s = new THREE.Mesh(new THREE.SphereGeometry(1, 32, 20), new THREE.MeshStandardMaterial({ color: 0xffd84a, roughness: 0.55 }));
      s.castShadow = true; s.visible = false; V.scene.add(s);
      const pos = new Float32Array(3 * 600), geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
      const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0xffd84a, transparent: true, opacity: 0.85 })); line.frustumCulled = false; line.visible = false;
      V.scene.add(line);
      this.wballs.push({ s, line, pos, n: 0, on: false });
    }
    this.ballGeoms = new Set(app.shooter.balls.map((b) => b.geom));
    this.hookStep = { preStep: () => this._preStep() };
    app.sim.addHook(this.hookStep, true);                      // before the page's firing hook
    this.clip = new THREE.Plane(new THREE.Vector3(-1, 0, 0), 0);
    this.loader = gl;
    this.setScene({ field: false, robot: false });
    return true;
  }

  // ------------------------------------------------------------------ scene state
  setScene({ field = false, robot = false, robotOpacity = 1, turret = true, floor = !field }) {
    const V = this.app.view;
    this.field.visible = field; this.robotG.visible = robot; this.carrier.visible = turret;
    if (V.floor) V.floor.visible = floor; if (V.grid) V.grid.visible = floor;
    this.setRobotOpacity(robotOpacity);
  }
  setRobotOpacity(a) {
    if (this._robA === a) return; this._robA = a;
    this.robot.traverse((x) => { if (x.isMesh) { const t = a < 0.999; if (x.material.transparent !== t) x.material.needsUpdate = true; x.material.transparent = t; x.material.opacity = a; x.material.depthWrite = !t; x.castShadow = a > 0.5; } });
  }
  hideFunnel(on) {                                  // the FLOWER funnel (its swing assembly) out of the way of the feed / mechanism shots
    const ids = new Set(['swing', 'railmid', 'fun', 'rod', 'swingpin'].filter((n) => this.app.sim.names.body.map.has(n)).map((n) => this.app.sim.bodyId(n)));
    for (const m of this.app.view.geoms) if (ids.has(m.userData.body) && !m.userData.collision) m.visible = !on;
    this.funnelHidden = on;
  }
  setClip(on, nx = -1, c = 0) {
    this.clip.normal.set(nx, 0, 0); this.clip.constant = c;
    if (this._clipOn === on) return; this._clipOn = on;
    for (const m of this.app.view.geoms) {
      if (this.ballGeoms.has(m.userData.geom)) continue;
      m.material.clippingPlanes = on ? [this.clip] : null; m.material.clipShadows = on; m.material.side = on ? THREE.DoubleSide : (m.material.opacity < 1 ? THREE.DoubleSide : THREE.FrontSide);
      m.material.needsUpdate = true;
    }
  }
  /** robot pose in the field: {x, y, psi} and the turret yaw phi (rad, relative to the robot) */
  place(P, phi = 0) {
    const A = this.A, c = Math.cos(P.psi), s = Math.sin(P.psi);
    const MR = new THREE.Matrix4().makeRotationZ(P.psi).setPosition(P.x, P.y, 0);
    this.robotG.matrix.copy(MR); this.robotG.matrixWorldNeedsUpdate = true;
    const MT = MR.clone().multiply(new THREE.Matrix4().makeTranslation(A[0], A[1], 0)).multiply(new THREE.Matrix4().makeRotationZ(phi))
      .multiply(new THREE.Matrix4().makeTranslation(-A[0], -A[1], 0));
    this.carrier.matrix.copy(MT); this.carrier.matrixWorldNeedsUpdate = true;
    this.pose = { ...P, phi };
    void c; void s;
  }
  /** a page-frame point -> field frame, at pose P with turret yaw phi */
  toWorld(p, P, phi) {
    const A = this.A, cp = Math.cos(phi), sp = Math.sin(phi);
    const dx = p[0] - A[0], dy = p[1] - A[1];
    const q = [A[0] + cp * dx - sp * dy, A[1] + sp * dx + cp * dy, p[2]];
    const c = Math.cos(P.psi), s = Math.sin(P.psi);
    return [P.x + c * q[0] - s * q[1], P.y + s * q[0] + c * q[1], q[2]];
  }
  rotW(v, P, phi) { const a = P.psi + phi, c = Math.cos(a), s = Math.sin(a); return [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]; }

  light(focus, half = 0.8) {
    const V = this.app.view, k = V.key;
    k.target.position.set(...focus); k.position.set(focus[0] + 1.2, focus[1] - 1.6, focus[2] + 2.4);
    const sc = k.shadow.camera; sc.left = -half; sc.right = half; sc.top = half; sc.bottom = -half; sc.far = 8; sc.updateProjectionMatrix();
  }
  cam(pos, target, fov = 40, near = 0.01) {
    const C = this.app.view.camera;
    C.position.set(...pos); C.up.set(0, 0, 1); C.lookAt(new THREE.Vector3(...target));
    if (C.fov !== fov || C.near !== near) { C.fov = fov; C.near = near; C.far = 60; C.updateProjectionMatrix(); }
    this.app.view.controls.target.set(...target);
  }
  /** keyframed camera: [[t, pos, target, fov]], eased between */
  camPath(K, t, near) {
    let i = 0; while (i < K.length - 2 && t > K[i + 1][0]) i++;
    const a = K[i], b = K[Math.min(i + 1, K.length - 1)], u = b[0] > a[0] ? ss((t - a[0]) / (b[0] - a[0])) : 1;
    this.cam(lerp3(a[1], b[1], u), lerp3(a[2], b[2], u), lerp(a[3] ?? 40, b[3] ?? 40, u), near);
  }
  hudSet({ tag, cap, sub, stats, card, fade } = {}) {
    const E = this.el;
    if (tag !== undefined) E.tag.innerHTML = tag;
    if (cap !== undefined) E.cap.innerHTML = cap ? `<b>${cap}</b>${sub ? `<span>${sub}</span>` : ''}` : '';
    if (stats !== undefined) { E.stats.style.display = stats ? 'block' : 'none'; if (stats) E.stats.innerHTML = stats; }
    if (card !== undefined) { E.card.style.display = card ? 'flex' : 'none'; if (card) E.card.innerHTML = card; }
    if (fade !== undefined) E.fade.style.opacity = String(clamp(fade));
  }
  statsHtml(title, rows) {
    return `<h4>${title}</h4>` + rows.map((r) => (r === '-' ? '<div class="sep"></div>' : `<div class="r"><span>${r[0]}</span><b class="${r[2] || ''}">${r[1]}</b></div>`)).join('');
  }
  labels(list) {   // [[text, worldPos, cls]] -> screen labels
    const C = this.app.view.camera, out = [];
    for (const [txt, p, cls] of list) {
      const v = new THREE.Vector3(...p).project(C);
      if (v.z > 1) continue;
      out.push(`<div class="vlbl ${cls || ''}" style="left:${(0.5 + 0.5 * v.x) * 1920}px;top:${(0.5 - 0.5 * v.y) * 1080}px">${txt}</div>`);
    }
    this.el.lbls.innerHTML = out.join('');
  }

  // ------------------------------------------------------------------ physics, one video frame at a time
  resetSim() {
    const app = this.app, B = app.shooter;
    B.reset(); app.view.clearTrails();
    app.tracker = null; app.queue = 0; app.mixed = null; app.rburst = null; app.recov = null; app.lastFeed = null; app.queueActive = false;
    app.s.auto = false; app.s.paused = false; app.holdServo = undefined; app.s.flower = false; app.s.deploy = false;
    this.fn.flowerApply();
    this.budget = 0; this.hidden = new Set(); this.nShots = app.shots.length; this.preStepFn = null;
    for (const w of this.wballs) { w.on = false; w.s.visible = false; w.line.visible = false; w.n = 0; }
  }
  _preStep() { if (this.preStepFn) this.preStepFn(); }
  /** dt seconds of simulated time, exactly (to the 0.1 ms step); the page's per-frame calls around it */
  step(dt) {
    const app = this.app, sim = app.sim, B = app.shooter, V = app.view, ts = sim.timestep;
    this.fn.apply(); B.poseMocaps();
    this.budget += dt;
    const n = Math.floor(this.budget / ts + 1e-6);
    for (let i = 0; i < n; i++) { sim.step(1); if ((i + 1) % 25 === 0) V.sampleTrails(sim); }
    V.sampleTrails(sim); this.budget -= n * ts;
    B.parkAllFlown(); this.fn.flowerLive();
    // new shot results since the last frame
    while (this.nShots < app.shots.length) { const r = app.shots[this.nShots++]; this.onResult?.(r); this.log.shots.push(this.slim(r)); }
  }
  slim(r) {
    return { type: r.type, jam: !!r.jam, speed: r.speed, elevation: r.elevation, speed_err: r.speed_err, elev_err: r.elev_err, t: r.t, t_exit: r.t_exit,
      rpm_target: r.rpm_target, mixed: r.mixed ?? null, shot: this.shotName };
  }
  preroll(sec) { const t0 = this.app.sim.time; while (this.app.sim.time - t0 < sec) this.step(1 / FPS); }
  render() {
    const app = this.app, V = app.view;
    V.sync(app.sim);
    if (this.hideTrails) for (const tr of V.trails) tr.line.visible = false;
    for (const m of V.geoms) if (this.ballGeoms.has(m.userData.geom)) m.visible = !this.ballHidden(m.userData.body);
    V.renderer.render(V.scene, V.camera);
  }
  ballHidden(body) {
    if (this.hidden && this.hidden.has(body)) return true;
    if (!this.hideFar) return false;
    const X = this.app.sim.xpos; return Math.hypot(X[3 * body], X[3 * body + 1] - 0.1, X[3 * body + 2] - 0.4) > this.hideFar;
  }

  // ------------------------------------------------------------------ driver API
  async begin(name) {
    this.shotName = name; this.k = 0;
    this.hudSet({ tag: '', cap: '', stats: '', card: '', fade: 0 }); this.el.lbls.innerHTML = ''; this.el.card.style.cssText = '';
    this.app.view.scene.background.set(0x14171d);
    this._clipOn = null; this.setClip(false); this.hideFunnel(false); this.app.shooter.D.gate_tol = this.app.manifest.design.gate_tol; this.hideTrails = false; this.hideFar = 0; this.onResult = null;
    if (this.asm) this.asm.visible = false;
    this.resetSim();
    this.place({ x: 0, y: 0, psi: 0 }, 0);
    this.light([0, 0, 0.3], 0.8);
    this.shot = SHOTS[name](this);
    if (this.shot.setup) await this.shot.setup();
    return true;
  }
  async next() {
    const t = this.k / FPS;
    const done = this.shot.frame(t, this.k);
    this.render(); this.k++;
    await raf(); await raf();
    return { done: !!done, k: this.k, t: +this.app.sim.time.toFixed(4) };
  }
  /** for the driver's preview: one frame's state without advancing much */
  getLog() { return JSON.stringify(this.log); }
  setLog(s) { this.log = JSON.parse(s); return true; }

  // ------------------------------------------------------------------ HIVE shots: the plan and the world flight
  ballSpec(bt) {
    const M = this.app.manifest, b = M.balls.find((x) => x.type === bt), A = M.air;
    const r = b.radius, m = b.mass;
    return { r, m, kd: A.rho * A.blunt * Math.PI * r * r / m, km: 0.5 * A.magnus * A.rho * 4 / 3 * Math.PI * r * r * r / m };
  }
  /** fly a ball in the field frame (drag + Magnus as js/air.js, gravity) for T s or until stop(p, v) */
  fly(p, v, w, S, T, stop, dt = 0.002) {
    p = p.slice(); v = v.slice();
    for (let t = 0; t < T; t += dt) {
      const sp = Math.hypot(v[0], v[1], v[2]);
      const a = [S.km * (w[1] * v[2] - w[2] * v[1]) - S.kd * sp * v[0], S.km * (w[2] * v[0] - w[0] * v[2]) - S.kd * sp * v[1],
        S.km * (w[0] * v[1] - w[1] * v[0]) - S.kd * sp * v[2] - 9.81];
      const pn = [p[0] + v[0] * dt + 0.5 * a[0] * dt * dt, p[1] + v[1] * dt + 0.5 * a[1] * dt * dt, p[2] + v[2] * dt + 0.5 * a[2] * dt * dt];
      v = [v[0] + a[0] * dt, v[1] + a[1] * dt, v[2] + a[2] * dt];
      if (stop && stop(p, pn, v)) return { p: pn, v, t: t + dt, hit: true };
      p = pn;
    }
    return { p, v, t: T, hit: false };
  }
  /** world exit state of a turret-frame exit (page frame p, v, w) at robot state P (with vx, vy, w) and turret yaw phi */
  exitWorld(p, v, w, P, phi) {
    const pw = this.toWorld(p, P, phi), vr = this.rotW(v, P, phi), wr = this.rotW(w, P, phi);
    const rx = pw[0] - P.x, ry = pw[1] - P.y;
    return { p: pw, v: [vr[0] + P.vx - P.w * ry, vr[1] + P.vy + P.w * rx, vr[2]], w: wr };
  }
  /** where a world flight crosses the CELL's mouth plane coming in: {a, b} (m, in the mouth), or null */
  crossMouth(p0, v0, w0, S) {
    const C = CELL, d = (p) => (p[0] - C.c[0]) * C.n[0] + (p[1] - C.c[1]) * C.n[1] + (p[2] - C.c[2]) * C.n[2];
    let hit = null;
    this.fly(p0, v0, w0, S, 3, (p, pn, v) => {
      if (pn[2] < 0) return true;
      if (d(p) > 0 && d(pn) <= 0 && v[2] < 0) {
        const u = d(p) / (d(p) - d(pn)), x = lerp3(p, pn, u), r = [x[0] - C.c[0], x[1] - C.c[1], x[2] - C.c[2]];
        hit = { a: r[0] * C.a[0] + r[1] * C.a[1] + r[2] * C.a[2], b: r[0] * C.b[0] + r[1] * C.b[1] + r[2] * C.b[2], x };
        return true;
      }
      return false;
    });
    return hit;
  }
  /** aim: turret yaw phi and exit speed s (at exit angle e) so the flight passes through the CELL target, robot state P at the exit */
  planOK(bt, P, guess) {                          // the first exit angle (70, then either side) whose speed the TARGET map can solve
    let best = null;
    for (const e of [70, 66, 74, 62, 78, 58]) {
      const q = this.plan(bt, P, e, guess && guess.e === e ? guess : null);
      const ok = q.miss < 0.01 && this.app.map.solve(bt, q.s, e)[2];
      if (ok) return q;
      if (!best || q.miss < best.miss) best = q;
    }
    return best;
  }
  plan(bt, P, e, guess) {
    const S = this.ballSpec(bt), rel = this.rel[bt], spin = this.spin[bt];
    const T = [CELL.c[0] - 0.06 * CELL.n[0], CELL.c[1] - 0.06 * CELL.n[1], CELL.c[2] - 0.06 * CELL.n[2]];
    const err = (phi, s) => {
      const v = [0, s * Math.cos(rad(e)), s * Math.sin(rad(e))], X = this.exitWorld(rel, v, spin, P, phi);
      let best = null;
      this.fly(X.p, X.v, X.w, S, 2.5, (p, pn, vv) => {
        if (vv[2] < 0 && p[2] >= T[2] && pn[2] < T[2]) { const u = (p[2] - T[2]) / (p[2] - pn[2]); best = lerp3(p, pn, u); return true; }
        return pn[2] < 0;
      });
      if (!best) return [1, 1];
      // error in a frame along / across the shot direction (horizontal)
      return [best[0] - T[0], best[1] - T[1]];
    };
    const p0 = this.toWorld(rel, P, 0);
    let phi = guess ? guess.phi : Math.atan2(T[1] - p0[1], T[0] - p0[0]) - P.psi - Math.PI / 2;
    let s = guess ? guess.s : 6.0;
    for (let it = 0; it < 12; it++) {
      const e0 = err(phi, s); if (Math.hypot(...e0) < 0.002) break;
      const h1 = 1e-3, h2 = 1e-3, ep = err(phi + h1, s), es = err(phi, s + h2);
      const J = [[(ep[0] - e0[0]) / h1, (es[0] - e0[0]) / h2], [(ep[1] - e0[1]) / h1, (es[1] - e0[1]) / h2]];
      const det = J[0][0] * J[1][1] - J[0][1] * J[1][0]; if (!isFinite(det) || Math.abs(det) < 1e-12) break;
      const dphi = (J[1][1] * e0[0] - J[0][1] * e0[1]) / det, ds = (-J[1][0] * e0[0] + J[0][0] * e0[1]) / det;
      phi -= clamp(dphi, -0.5, 0.5); s -= clamp(ds, -1.5, 1.5);
    }
    const e1 = err(phi, s);
    phi = Math.atan2(Math.sin(phi), Math.cos(phi));
    return { phi, s, e, miss: Math.hypot(...e1) };
  }
}

// ==================================================================== the shots, in Ben's order
const SHOTS = {};
const holdTurret = (Vd) => { Vd.place({ x: 0, y: 0, psi: 0 }, 0); };

/** robot path: keyframes [t, x, y, psi(deg)] -> pose + velocity (C1 Hermite; a repeated key = a stop) */
function path(K) {
  const N = K.length;
  const tang = (i, j) => {
    if (i === 0 || i === N - 1) return 0;
    const a = K[i - 1], b = K[i], c = K[i + 1];
    if (a[j] === b[j] || b[j] === c[j]) return 0;
    if ((b[j] - a[j]) * (c[j] - b[j]) < 0) return 0;
    return (c[j] - a[j]) / (c[0] - a[0]);
  };
  return (t) => {
    if (t <= K[0][0]) return { x: K[0][1], y: K[0][2], psi: rad(K[0][3]), vx: 0, vy: 0, w: 0 };
    if (t >= K[N - 1][0]) return { x: K[N - 1][1], y: K[N - 1][2], psi: rad(K[N - 1][3]), vx: 0, vy: 0, w: 0 };
    let i = 0; while (t > K[i + 1][0]) i++;
    const h = K[i + 1][0] - K[i][0], u = (t - K[i][0]) / h;
    const h00 = 2 * u ** 3 - 3 * u ** 2 + 1, h10 = u ** 3 - 2 * u ** 2 + u, h01 = -2 * u ** 3 + 3 * u ** 2, h11 = u ** 3 - u ** 2;
    const d00 = (6 * u ** 2 - 6 * u) / h, d10 = 3 * u ** 2 - 4 * u + 1, d01 = (-6 * u ** 2 + 6 * u) / h, d11 = 3 * u ** 2 - 2 * u;
    const o = {}, dv = {};
    [['x', 1], ['y', 2], ['psi', 3]].forEach(([k, j]) => {
      const a = K[i][j], b = K[i + 1][j], ma = tang(i, j), mb = tang(i + 1, j);
      o[k] = h00 * a + h10 * h * ma + h01 * b + h11 * h * mb;
      dv[k] = d00 * a + d10 * ma + d01 * b + d11 * mb;
    });
    return { x: o.x, y: o.y, psi: rad(o.psi), vx: dv.x, vy: dv.y, w: rad(dv.psi) };
  };
}

function turretStats(Vd, extra = []) {
  const B = Vd.app.shooter;
  return Vd.statsHtml('turret, live', [['flywheel', `${f(B.wheelRpm())} / ${f(B.targetRpm())} rpm`], ['hood servo', `${f(B.servoDeg(), 1)} / ${f(deg(B.servos.S.angle.tgt), 1)} deg`],
    ['motor', `${f(B.current, 1)} A, ${f(B.v_batt, 2)} V`], ...extra]);
}
function lastShotRows(Vd, r) {
  if (!r) return [];
  if (r.jam) return [['last ball', 'JAM', 'bad']];
  const cls = (x, g, w) => (Math.abs(x) <= g ? 'good' : Math.abs(x) <= w ? 'warn' : 'bad');
  return [['last ball', `<span class="${r.type === 'nectar' ? 'nec' : 'pol'}">${r.type.toUpperCase()}</span>`],
    ['exit speed', `${f(r.speed, 2)} m/s` + (r.target ? ` <span class="${cls(100 * r.speed_err, 1, 3)}">${sg(100 * r.speed_err, 1)}%</span>` : '')],
    ['exit angle', `${f(r.elevation, 1)} deg` + (r.target ? ` <span class="${cls(r.elev_err, 0.5, 1.5)}">${sg(r.elev_err, 1)}</span>` : '')]];
}

// 0. title ------------------------------------------------------------------------------------------------
SHOTS.title = (Vd) => ({
  async setup() { const app = Vd.app; app.s.mode = 'target'; app.s.ball = 'pollen'; app.s.speed = 6.0; app.s.elev = 72.5; Vd.preroll(1.5); },
  frame(t) {
    Vd.step(1 / FPS); holdTurret(Vd);
    const a = rad(lerp(118, 150, t / 4.5));
    const R = 0.95, c = Math.cos(a), s_ = Math.sin(a);
    Vd.cam([R * c, -R * s_, 0.6], [-0.2 * s_, -0.2 * c, 0.36], 34); Vd.hideFar = 0.6;
    Vd.el.card.style.cssText = 'align-items:flex-start;padding-left:120px;text-align:left;background:linear-gradient(90deg, rgba(10,12,16,.92) 0%, rgba(10,12,16,.6) 38%, rgba(10,12,16,0) 60%)';
    Vd.hudSet({ card: '<h1>TURRET v5</h1><h2>one flywheel, one servo, both balls</h2><div class="note" style="font-size:22px;margin-top:22px">FTC BIOBUZZ 2026-27 &middot; Lightsaders 12928<br>simulated in the team testbench (MuJoCo)</div><div class="url" style="margin-top:26px;font-size:26px;font-weight:600;color:#ffb347">try it yourself: ' + SITE + '</div>',
      fade: 1 - ss(t / 0.8) + ss((t - 3.9) / 0.6) });
    return t >= 4.5;
  },
});

// 1. cutaway, slow motion: P N P N entering up the gear, the hood changing -------------------------------------------
SHOTS.cutaway = (Vd) => {
  let slow = 8, tEnd = null, simT0 = 0;            // 8x between balls, 32x while a ball is in the turret (round 1: 4x / 16x)
  return {
    async setup() {
      const app = Vd.app; app.s.mode = 'target'; app.s.speed = 6.0; app.s.elev = 72.5; app.s.ball = 'pollen'; app.s.burst = 4;
      Vd.preroll(1.6); Vd.setClip(true, -1, 0); Vd.hideFunnel(true); Vd.hideTrails = false; Vd.hideFar = 0.7; simT0 = app.sim.time;
      Vd.light([0, 0, 0.35], 0.6);
      Vd.fn.startMixed();
    },
    frame(t) {
      const app = Vd.app, B = app.shooter, tr = app.tracker;
      let want = 8;
      if (tr && !tr.done) want = 32; else if (app.shots.length && app.sim.time - (app.shots[app.shots.length - 1].t_exit || 0) < 0.06) want = 32;
      slow = lerp(slow, want, 0.2);
      Vd.step(1 / FPS / slow); holdTurret(Vd);
      Vd.camPath([[0, [0.68, -0.22, 0.46], [0, -0.05, 0.36], 30], [14, [0.66, -0.04, 0.42], [0, -0.04, 0.365], 30], [60, [0.62, 0.05, 0.45], [0, -0.03, 0.37], 30]], t, 0.005);
      const MX = app.mixed, i = MX ? Math.min(MX.i, 4) : 4, cur = tr ? tr.bt : null;
      const seq = ['POLLEN', 'NECTAR', 'POLLEN', 'NECTAR'].map((b, k) => `<em style="font-style:normal" class="${b === 'NECTAR' ? 'nec' : 'pol'}" style="opacity:${k < i - (tr ? 1 : 0) ? 0.45 : k === i - 1 && tr ? 1 : 0.8}">${b}</em>`).join(' &nbsp;');
      const sv = B.servoDeg(), zone = sv < 100 ? 'POLLEN zone' : 'NECTAR zone', moving = Math.abs(deg(B.servos.S.angle.w || 0)) > 20;
      Vd.hudSet({ tag: `cutaway &middot; mid-plane <i>${f(slow, 0)}x slow motion</i>`, cap: 'Fed up through the turret gear, launched by one flywheel',
        sub: `${seq}<br>${moving ? 'hood swinging to the ' + (deg(B.servos.S.angle.tgt) > 100 ? 'NECTAR' : 'POLLEN') + ' zone' : cur ? cur.toUpperCase() + ' in the hood' : zone}`,
        stats: turretStats(Vd, ['-', ...lastShotRows(Vd, app.shots[app.shots.length - 1])]), fade: 1 - ss(t / 0.5) });
      if (!app.mixed && tEnd === null) tEnd = t;
      return tEnd !== null && t - tEnd > 1.2;
    },
  };
};

// 2. the mechanisms: one servo, the latch, the pins, the angle inside a zone ----------------------------------------------
SHOTS.mechanism = (Vd) => {
  const cen = (names) => {                       // centroid of the drawn geoms of some bodies (page frame)
    const app = Vd.app, ids = new Set(names.filter((n) => app.sim.names.body.map.has(n)).map((n) => app.sim.bodyId(n)));
    const P = app.sim.geom_xpos, acc = [0, 0, 0]; let n = 0;
    for (const m of app.view.geoms) if (ids.has(m.userData.body) && !m.userData.collision) { const g = m.userData.geom; acc[0] += P[3 * g]; acc[1] += P[3 * g + 1]; acc[2] += P[3 * g + 2]; n++; }
    return n ? acc.map((x) => x / n) : [0, 0, 0.38];
  };
  let L, Pn, H;
  const plan = [   // [t0, servo target (deg) or null, caption, sub]
    [0.0, 15.5, 'One servo moves every hood part', 'goBILDA 25-3 servo, its pinion on the hood sector gear'],
    [1.0, 197.5, 'One servo moves every hood part', 'POLLEN zone to NECTAR zone: the POLLEN hood swings up over the wheel'],
    [5.2, 15.5, 'The latch and the lower half', 'back to POLLEN: the lower half lands on its stop, the latch re-engages'],
    [10.6, 4.0, 'Inside a zone, the same servo sets the exit angle', 'POLLEN hood -11.5 deg'],
    [12.4, 27.0, 'Inside a zone, the same servo sets the exit angle', 'POLLEN hood +11.5 deg'],
    [14.2, 15.5, 'Inside a zone, the same servo sets the exit angle', 'back to the middle'],
  ];
  return {
    async setup() {
      const app = Vd.app; app.s.mode = 'target'; app.s.ball = 'pollen'; Vd.preroll(1.0);
      L = cen(['v5latch']); Pn = cen(['v5pin']); H = cen(['plow', 'arm', 'hood']); Vd.hideFunnel(true); Vd.hideFar = 0.6;
      Vd.light([0.05, 0, 0.38], 0.5);
    },
    frame(t) {
      const app = Vd.app, B = app.shooter;
      let k = 0; while (k < plan.length - 1 && t >= plan[k + 1][0]) k++;
      app.holdServo = plan[k][1];
      Vd.step(1 / FPS / 2.5); holdTurret(Vd);
      // the hood parts sit between the side plates: a section just inside the plate shows them (servo side, then the latch side)
      if (t < 5.2) {
        Vd.setClip(true, -1, 0.058);
        Vd.camPath([[0, [0.42, -0.2, 0.47], [0.04, -0.03, 0.37], 30], [5.2, [0.4, -0.08, 0.5], [0.04, -0.01, 0.38], 32]], t, 0.005);
      } else if (t < 10.5) {
        Vd.setClip(true, 1, 0.068);
        Vd.camPath([[5.2, [-0.34, -0.16, 0.47], [-0.06, -0.01, 0.395], 30], [10.5, [-0.3, -0.06, 0.5], [-0.06, 0.0, 0.4], 28]], t, 0.005);
      } else {
        Vd.setClip(true, -1, 0.058);
        Vd.camPath([[10.5, [0.62, -0.05, 0.47], [0, 0.0, 0.4], 30], [16.5, [0.6, 0.08, 0.5], [0, 0.01, 0.4], 30]], t, 0.005);
      }
      Vd.hudSet({ tag: 'the mechanism <i>2.5x slow motion</i>', cap: plan[k][2], sub: plan[k][3],
        stats: Vd.statsHtml('hood servo', [['command', `${f(deg(B.servos.S.angle.tgt), 1)} deg`], ['angle', `${f(B.servoDeg(), 1)} deg`],
          ['zone', B.servoDeg() < 100 ? '<span class="pol">POLLEN</span>' : '<span class="nec">NECTAR</span>'],
          ['torque', `${sg(B.servos.S.angle.tau, 2)} N m`]]), fade: 1 - ss(t / 0.4) });
      return t >= 16.5;
    },
  };
};

// 3. bursts in real time: mixed, POLLEN only, NECTAR only --------------------------------------------------------------
SHOTS.bursts = (Vd) => {
  let phase = 0, tPhase = 0; const res = [], logged = new Set();
  const start = (k) => {
    const app = Vd.app; app.s.burst = 4;
    if (k === 0) Vd.fn.startMixed();
    else { app.s.ball = k === 1 ? 'pollen' : 'nectar'; app._cmdKey = null; app.queue = 4; }
  };
  const label = ['MIXED  P N P N', 'POLLEN x4', 'NECTAR x4'];
  let n0 = 0;
  return {
    async setup() { const app = Vd.app; app.s.mode = 'target'; app.s.speed = 6.0; app.s.elev = 72.5; app.s.ball = 'pollen'; Vd.preroll(1.6); Vd.light([0, 0.3, 0.6], 1.2); n0 = app.shots.length; start(0); },
    frame(t) {
      const app = Vd.app;
      Vd.step(1 / FPS); holdTurret(Vd);
      Vd.camPath([[0, [1.05, -0.8, 0.72], [0, 0.18, 0.6], 40], [12, [1.2, -0.55, 0.78], [0, 0.25, 0.66], 40]], t, 0.01);
      const busy = app.mixed || app.queue > 0 || app.tracker;
      if (!busy && t - tPhase > 0.3) {
        const S = app.shots.slice(n0).filter((r) => !r.jam), ex = S.map((r) => r.t_exit);
        if (S.length) res[phase] = { n: app.shots.length - n0, jams: app.shots.slice(n0).filter((r) => r.jam).length, span: ex[ex.length - 1] - ex[0],
          v: S.map((r) => 100 * (r.speed_err ?? 0)), e: S.map((r) => r.elev_err ?? 0) };
        if (res[phase] && !logged.has(phase)) { Vd.log.bursts.push({ kind: label[phase], ...res[phase] }); logged.add(phase); }
        if (t - tPhase > 1.3 && phase < 2) { phase++; tPhase = t; n0 = app.shots.length; start(phase); }
        else if (phase === 2 && t - tPhase > 1.6) return true;
      }
      const rows = res.map((r, k) => (r ? [label[k], `${f(r.span, 2)} s first-last` + (r.jams ? `, ${r.jams} jam` : ''), ''] : null)).filter(Boolean);
      Vd.hudSet({ tag: 'real time <i>the whole turret</i>', cap: label[phase], sub: 'TARGET 6.0 m/s at 72.5 deg for every ball; each ball fed as soon as the shooter is ready',
        stats: turretStats(Vd, ['-', ...lastShotRows(Vd, app.shots[app.shots.length - 1]), '-', ...rows]), fade: 1 - ss(t / 0.4) });
      return false;
    },
  };
};

// 4. the robot on the field: shooting into the HIVE, still, moving, turning, from the corner -------------------------------------
SHOTS.hive = (Vd) => {
  // keyframes [t, x, y, psi]: the robot's own pose (its intake = page -y; psi = its heading in the field)
  const K = [[0, 0.32, 1.45, 0], [3.0, 0.32, 1.45, 0],                       // still, centred
    [5.4, -0.95, 1.4, 0],                                                       // driving sideways (left), peak ~0.8 m/s
    [6.4, -0.95, 1.4, 0], [8.8, -0.95, 1.4, 240],                                // turning in place, peak ~150 deg/s
    [9.6, -0.95, 1.4, 240], [12.2, 1.3, 1.5, 240],                              // driving across, peak ~1.3 m/s
    [13.2, 1.42, 1.52, 240], [16.5, 1.42, 1.52, 240],                            // the corner, still
    [19.5, 0.3, 1.25, 120], [22.5, -0.5, 1.4, 20]];                             // driving + turning
  const P = path(K);
  const segs = [[0, 'Still, in front of the HIVE'], [3.0, 'Driving sideways, shooting on the move'], [6.2, 'Turning in place while shooting'],
    [9.4, 'Driving across the field, fast'], [13.0, 'From the corner'], [16.6, 'Driving and turning at once']];
  let phi = 0, pl = null, fired = null, nIn = 0, nOut = 0, last = null, tLastFire = -9, kball = 0;
  const seq = ['pollen', 'nectar'];
  return {
    async setup() {
      const app = Vd.app; app.s.mode = 'target'; app.s.speed = 6.0; app.s.elev = 70; app.s.ball = 'pollen';
      // the exit point and spin per ball (turret frame) from one shot each at the bench, so the plan knows where the ball leaves
      Vd.rel = {}; Vd.spin = {}; Vd.lead = {};
      for (const bt of ['pollen', 'nectar']) {
        app.s.ball = bt; app._cmdKey = null; Vd.preroll(1.0); const n0 = app.shots.length; app.queue = 1;
        let g = 0; while (app.shots.length === n0 && g++ < 600) Vd.step(1 / FPS);
        const r = app.shots[app.shots.length - 1]; Vd.rel[bt] = r.release; Vd.spin[bt] = r.angvel; Vd.lead[bt] = r.t_exit - r.t;
      }
      Vd.log.shots = Vd.log.shots.filter((r) => r.shot !== 'hive');      // the two bench shots above are not part of the video
      Vd.resetSim(); app.s.ball = 'pollen'; Vd.preroll(1.2);
      Vd.setScene({ field: true, robot: true, robotOpacity: 0, floor: false });
      for (const m of Vd.flower0) m.visible = true;
      Vd.hideTrails = true; Vd.hideFar = 0.55; Vd.t0 = app.sim.time;
      Vd.onResult = (r) => {
        if (!fired) return;
        const F = fired; fired = null; Vd.hidden.add(app.sim.bodyId(r.ball));
        if (r.jam) { Vd.log.hive.push({ jam: true, type: r.type }); return; }
        const Pe = P(r.t_exit - Vd.t0), X = Vd.exitWorld(r.release, r.vel, r.angvel, Pe, F.phi);
        const S = Vd.ballSpec(r.type), hit = Vd.crossMouth(X.p, X.v, X.w, S);
        const inside = hit && Math.abs(hit.a) < CELL.ha - S.r && Math.abs(hit.b) < CELL.hb - S.r;
        if (inside) nIn++; else nOut++;
        const w = Vd.wballs.find((x) => !x.on) || Vd.wballs[0];
        Object.assign(w, { on: true, p: X.p, v: X.v, w: X.w, S, t: r.t_exit, n: 0, stopped: false, hitIn: inside, life: 0 });
        w.s.scale.setScalar(S.r); w.s.material.color.set(r.type === 'nectar' ? 0x7cc4ff : 0xffd84a); w.line.material.color.set(r.type === 'nectar' ? 0x7cc4ff : 0xffd84a);
        const vr = Math.hypot(Pe.vx, Pe.vy);
        last = { type: r.type, speed: r.speed, elevation: r.elevation, speed_err: r.speed_err, elev_err: r.elev_err, miss: hit ? Math.hypot(hit.a, hit.b) : null,
          inside, vr, wr: deg(Pe.w), plan: F };
        Vd.log.hive.push({ type: r.type, speed_err: r.speed_err, elev_err: r.elev_err, in: inside, a: hit?.a, b: hit?.b, vrobot: vr, wrobot: deg(Pe.w), seg: F.seg });
      };
    },
    frame(t) {
      const app = Vd.app, B = app.shooter, sim = app.sim, tt = sim.time - Vd.t0;
      // plan for the next ball: the robot's state at its predicted exit (now + the feed-to-exit time)
      const bt = seq[kball % 2];
      const busy = app.tracker || fired;
      if (!busy && t > 1.4 && t < 22.6) {
        const Pr = P(tt + (Vd.lead[bt] ?? 0.12));
        pl = Vd.planOK(bt, Pr, pl && pl.bt === bt ? pl : null); pl.bt = bt;
        if (app.s.ball !== bt || Math.abs(app.s.speed - pl.s) > 1e-4) { app.s.ball = bt; app.s.speed = pl.s; app.s.elev = pl.e; app._cmdKey = null; }
        if (app.queue === 0 && t - tLastFire > 0.25) app.queue = 1;
      }
      // the exact feed moment: re-plan with the robot state then, then the page's firing hook feeds it
      Vd.preStepFn = () => {
        if (app.queue > 0 && !app.tracker && !fired && B.settled()) {
          const now = sim.time - Vd.t0, Pr = P(now + (Vd.lead[bt] ?? 0.12));
          const q = Vd.planOK(bt, Pr, pl); q.bt = bt; pl = q;
          app.s.speed = q.s; app.s.elev = q.e; app._cmdKey = null; Vd.fn.apply();
          let sg_ = 0; while (sg_ < segs.length - 1 && t >= segs[sg_ + 1][0]) sg_++;
          fired = { phi: q.phi, s: q.s, e: q.e, seg: segs[sg_][1], bt }; phi = q.phi; tLastFire = t; kball++;
        }
      };
      Vd.step(1 / FPS);
      // the turret yaw: holds the fired aim until the ball is out, else turns toward the plan (max 540 deg/s)
      const goal = fired ? fired.phi : pl ? pl.phi : phi;
      let d = Math.atan2(Math.sin(goal - phi), Math.cos(goal - phi)); d = clamp(d, -rad(540) / FPS, rad(540) / FPS); phi += d;
      if (fired) phi = fired.phi;
      const Pn = P(sim.time - Vd.t0); Vd.place(Pn, phi);
      // world balls
      for (const w of Vd.wballs) {
        if (!w.on) continue;
        if (!w.stopped) {
          const T = sim.time - w.t;
          if (T > 0) {
            const C = CELL, dd = (p) => (p[0] - C.c[0]) * C.n[0] + (p[1] - C.c[1]) * C.n[1] + (p[2] - C.c[2]) * C.n[2];
            const R = Vd.fly(w.p, w.v, w.w, w.S, T, (p, pn) => (pn[2] < w.S.r) || (w.hitIn && dd(pn) < -0.2), 0.001);
            w.p = R.p; w.v = R.v; w.t = sim.time; if (R.hit) { w.stopped = true; w.v = [0, 0, 0]; }
          }
          if (w.n < 600) { w.pos.set(w.p, 3 * w.n); w.n++; w.line.geometry.attributes.position.needsUpdate = true; w.line.geometry.setDrawRange(0, w.n); }
        }
        w.life += 1 / FPS;
        w.s.position.set(...w.p); w.s.visible = true; w.line.visible = true; w.line.material.opacity = 0.85 * clamp(1 - (w.life - 1.6) / 1.0);
        if (w.life > 2.8) { w.on = false; w.s.visible = false; w.line.visible = false; }
      }
      for (const b of Vd.hidden) if (app.tracker && app.tracker.ball.body === b) Vd.hidden.delete(b);
      // camera: a wide shot that follows the robot and keeps the HIVE in view
      const mid = [lerp(Pn.x, CELL.c[0], 0.33), lerp(Pn.y, CELL.c[1], 0.33), 0.62];
      const camA = lerp(-15, 25, ss(t / 23));
      const back = [mid[0] + 2.7 * Math.sin(rad(camA)), mid[1] + 2.7 * Math.cos(rad(camA)), 2.05];
      if (t < 2.5) { const u = ss(t / 2.5); Vd.cam(lerp3([Pn.x + 0.9, Pn.y + 0.75, 0.75], back, u), lerp3([Pn.x, Pn.y, 0.3], mid, u), lerp(34, 44, u), 0.02); }
      else Vd.cam(back, mid, 44, 0.02);
      Vd.light([Pn.x, Pn.y, 0.3], 1.0);
      Vd.setRobotOpacity(ss((t - 0.2) / 1.2));
      let sg_ = 0; while (sg_ < segs.length - 1 && t >= segs[sg_ + 1][0]) sg_++;
      const vr = Math.hypot(Pn.vx, Pn.vy);
      const rows = [['flywheel', `${f(B.wheelRpm())} / ${f(B.targetRpm())} rpm`], ['hood servo', `${f(B.servoDeg(), 1)} / ${f(deg(B.servos.S.angle.tgt), 1)} deg`],
        ['robot', `${f(vr, 2)} m/s, ${f(Math.abs(deg(Pn.w)))} deg/s`], ['turret yaw', `${f(deg(phi))} deg`], '-'];
      if (last) rows.push(['last ball', `<span class="${last.type === 'nectar' ? 'nec' : 'pol'}">${last.type.toUpperCase()}</span>`],
        ['exit asked', `${f(last.plan.s, 2)} m/s at ${f(last.plan.e, 1)}`], ['exit got', `${f(last.speed, 2)} m/s at ${f(last.elevation, 1)}`],
        ['in the CELL', last.inside ? `<span class="good">IN</span> (${f(1000 * last.miss)} mm off centre)` : '<span class="bad">MISS</span>']);
      rows.push('-', ['score', `${nIn} in / ${nIn + nOut} shots`]);
      Vd.hudSet({ tag: `shooting into the HIVE <i>real time</i>`, cap: t < 1.4 ? 'The rest of the robot' : segs[sg_][1],
        sub: t < 1.4 ? 'the team robot model, drawn; the turret runs the testbench physics' : 'the turret aims and sets its speed for the robot\'s own motion',
        stats: Vd.statsHtml('robot + turret, live', rows), fade: 1 - ss(t / 0.4) });
      return t > 24.4;
    },
  };
};

// 5. FLOWER: drive up, deploy the funnel, a 4-ball mixed lob -------------------------------------------------------------
SHOTS.flower = (Vd) => {
  const F = () => Vd.app.manifest.flower;
  const P0 = { x: FLOWER0[0], y: FLOWER0[1] + 0.271, psi: Math.PI };            // flush: the FLOWER axis 271 mm behind the turret axis
  const K = [[0, FLOWER0[0] - 0.25, -0.55, 160], [3.6, P0.x, P0.y, 180], [4.0, P0.x, P0.y, 180]];
  const Pp = path(K);
  const order = ['nectar', 'pollen', 'nectar', 'pollen'];
  let state = 'drive', tState = 0, iLob = 0, nIn = { pollen: 0, nectar: 0 }, tEnd = null;
  const placeFlower = (P) => {               // the FLOWER (a mocap of the testbench scene) where the field's flower0 is, in the turret frame
    const app = Vd.app, sim = app.sim, mid = sim.m.body_mocapid[sim.bodyId(F().body)];
    const dx = FLOWER0[0] - P.x, dy = FLOWER0[1] - P.y, c = Math.cos(-P.psi), s = Math.sin(-P.psi);
    sim.mocap_pos.set([c * dx - s * dy, s * dx + c * dy, 0], 3 * mid);
    const a = -P.psi; sim.mocap_quat.set([Math.cos(a / 2), 0, 0, Math.sin(a / 2)], 4 * mid);
  };
  return {
    async setup() {
      const app = Vd.app, L = Vd.fn.LOB; app.s.mode = 'direct'; app.s.ball = 'nectar'; app.s.rpm = L.rpm; app.s.arm = L.servo.nectar - app.shooter.chain.theta0.nectar;
      Vd.preroll(1.2);
      Vd.setScene({ field: true, robot: true, floor: false }); for (const m of Vd.flower0) m.visible = false;
      Vd.hideTrails = false; Vd.hideFar = 0.9;
      app.s.flower = true; app.s.deploy = false; Vd.fn.flowerApply();
      app.shooter.keepZone = { x: 0, y: F().axis_p_mm / 1000, r: 0.13, top: 0.75, bottom: 0.065 };
      placeFlower(Pp(0)); Vd.t0 = app.sim.time;
    },
    frame(t) {
      const app = Vd.app, B = app.shooter, sim = app.sim;
      const P = Pp(sim.time - Vd.t0); placeFlower(P);
      if (state === 'drive' && t > 4.2) { state = 'deploy'; tState = t; app.s.deploy = true; Vd.fn.flowerApply(); placeFlower(P); }
      if (state === 'deploy' && t - tState > 3.2) { state = 'lob'; tState = t; }
      // each lob = the page's LOB button (main.js flowerLob: its preset, DIRECT, the page's jitter + ball variation, fired when READY)
      if (state === 'lob' && !app.tracker && app.queue === 0 && iLob < order.length && t - tState > 0.4) {
        Vd.fn.flowerLob(order[iLob]); placeFlower(P); iLob++; tState = t;
      }
      if (state === 'lob' && iLob >= order.length && !app.tracker && app.queue === 0 && tEnd === null) tEnd = t;
      const slow = state === 'deploy' ? 2 : 1;
      Vd.step(1 / FPS / slow);
      Vd.place(P, 0); Vd.app.shooter.keepZone && null;
      // in the FLOWER
      const Fm = F(); let nP = 0, nN = 0;
      for (const b of B.balls) {
        const x = sim.xpos[3 * b.body], y = sim.xpos[3 * b.body + 1] - Fm.axis_p_mm / 1000, z = sim.xpos[3 * b.body + 2];
        if (Math.hypot(x, y) < Fm.tube_r && z < Fm.top && z > 0) { if (b.type === 'nectar') nN++; else nP++; }
      }
      // camera: follow the drive-up from the side, then close on the funnel, then the lobs
      const W = (p) => Vd.toWorld(p, P, 0);
      const fp = W([0, 0.2, 0.5]);
      if (state === 'drive') Vd.cam([P.x + 1.6, P.y + 0.55, 0.95], [P.x + 0.1, P.y - 0.1, 0.35], 40, 0.02);
      else if (state === 'deploy') { const u = ss((t - tState) / 1.0); Vd.cam(lerp3([P.x + 1.6, P.y + 0.55, 0.95], W([0.8, -0.2, 0.75]), u), lerp3([P.x + 0.1, P.y - 0.1, 0.35], W([0, 0.18, 0.42]), u), 40, 0.02); }
      else { const u = ss((t - 8.0) / 2.0); Vd.cam(lerp3(W([0.8, -0.2, 0.75]), W([0.85, -0.05, 0.95]), u), lerp3(W([0, 0.18, 0.42]), W([0, 0.25, 0.42]), u), 40, 0.02); }
      Vd.light([P.x, P.y, 0.3], 0.9);
      const S = B.servos.S.swing, fq = sim.qpos[sim.qadr(app.manifest.funnel.slide_joint)];
      const cap = state === 'drive' ? 'Backing up to a FLOWER' : state === 'deploy' ? 'One servo swings the funnel out; a push-rod extends its slides' : 'A mixed lob: NECTAR seats first, POLLEN on top';
      const sub = state === 'drive' ? 'flywheel and hood already at the lob setting' : state === 'deploy' ? 'stop-and-creep at both ends' :
        `lob ${Math.min(iLob, 4)} of 4: ${order.slice(0, Math.max(iLob, 1)).map((b) => `<span class="${b === 'nectar' ? 'nec' : 'pol'}">${b === 'nectar' ? 'N' : 'P'}</span>`).join(' ')}`
        + ` &nbsp;&middot;&nbsp; a low lob onto the back of the funnel (the testbench's LOB preset, ${Vd.fn.LOB.rpm} rpm)`;
      Vd.hudSet({ tag: `FLOWER <i>${slow > 1 ? '2x slow motion' : 'real time'}</i>`, cap, sub,
        stats: Vd.statsHtml('lob setting, live', [['flywheel', `${f(B.wheelRpm())} / ${f(B.targetRpm())} rpm`], ['hood servo', `${f(B.servoDeg(), 1)} / ${f(deg(B.servos.S.angle.tgt), 1)} deg`],
          '-', ['funnel swing', `${f(deg(S.cmd), 1)} deg`], ['slides', `${f(fq * 1000)} mm`], ['swing servo', `${sg(S.tau, 2)} N m`], '-',
          ['in the FLOWER', `<span class="pol">${nP} POLLEN</span>, <span class="nec">${nN} NECTAR</span>`]]), fade: 1 - ss(t / 0.4) });
      if (tEnd !== null && t - tEnd > 2.2) { Vd.log.lobs.push({ in_pollen: nP, in_nectar: nN, lobs: order.length }); return true; }
      return t > 30;
    },
  };
};

// 6. exploded view, back together, slow orbit ----------------------------------------------------------------------------
SHOTS.exploded = (Vd) => {
  let parts = [];
  return {
    async setup() {
      const app = Vd.app, V = app.view;
      Vd.preroll(0.3);
      Vd.setScene({ field: false, robot: false, turret: true, floor: true });
      if (!Vd.asm) {
        const base = 'http://127.0.0.1:8831/asm/';
        const [a, x, meta] = await Promise.all([Vd.loader.loadAsync(base + 'asm.glb'), Vd.loader.loadAsync(base + 'asm_x.glb'), fetch(base + 'asm.json').then((r) => r.json())]);
        const g = Vd.asm = new THREE.Group(); g.scale.setScalar(0.001); g.position.set(Vd.A[0], Vd.A[1], Vd.A[2]);
        const cx = new Map(); x.scene.updateMatrixWorld(true);
        x.scene.traverse((o) => { if (o.isMesh) cx.set(o.name, new THREE.Box3().setFromObject(o).getCenter(new THREE.Vector3())); });
        a.scene.updateMatrixWorld(true);
        const list = [];
        a.scene.traverse((o) => { if (o.isMesh) list.push(o); });
        for (const o of list) {
          const m = meta[o.name]; if (!m || o.name === 'robot') { o.visible = false; continue; }
          const c0 = new THREE.Box3().setFromObject(o).getCenter(new THREE.Vector3()), c1 = cx.get(o.name) || c0;
          o.material = new THREE.MeshStandardMaterial({ color: m.col, roughness: m.group === 'bought' ? 0.35 : 0.6, metalness: m.group === 'bought' ? 0.6 : 0.02, side: THREE.DoubleSide });
          o.castShadow = true; o.receiveShadow = true;
          parts.push({ o, base: o.position.clone(), off: c1.clone().sub(c0), name: o.name });
        }
        g.add(a.scene); V.scene.add(g);
        Vd.asmParts = parts;
      }
      parts = Vd.asmParts; Vd.asm.visible = false; Vd.light([0, 0, 0.3], 0.9);
    },
    frame(t) {
      Vd.step(1 / FPS); holdTurret(Vd);
      const X = Vd.asm, show = t > 1.0;
      X.visible = show; Vd.carrier.visible = !show;
      const n = parts.length;
      parts.forEach((p, i) => {
        const st = (i / n) * 1.2;
        const out = ss((t - 1.6 - st) / 1.8), back = ss((t - 7.4 - (1.2 - st)) / 1.8);
        const u = out * (1 - back);
        p.o.position.copy(p.base).addScaledVector(p.off, u);
      });
      const a = rad(lerp(125, 125 + 150, ss(t / 16)));
      const r = lerp(1.15, 0.95, ss((t - 9) / 6));
      Vd.cam([r * Math.cos(a), r * Math.sin(a), lerp(0.85, 0.6, ss((t - 9) / 6))], [0, 0, 0.3], 34, 0.01);
      const cap = t < 1.0 ? 'Back to the turret' : t < 7.2 ? 'Every part, exploded' : t < 10 ? 'and back together' : 'Turret v5';
      Vd.hudSet({ tag: 'the build <i>build pack parts, as printed, cut and bought</i>', cap, sub: t < 7.2 && t > 1 ? `${n} items: prints, acetal plates, goBILDA parts, fasteners` : '',
        stats: '', fade: 1 - ss(t / 0.4) });
      return t >= 16;
    },
  };
};

// 7. the numbers ----------------------------------------------------------------------------------------------------------
SHOTS.end = (Vd) => ({
  async setup() { Vd.setScene({ field: false, robot: false, turret: true, floor: true }); Vd.preroll(0.5); },
  frame(t) {
    Vd.step(1 / FPS); holdTurret(Vd);
    const a = rad(200 + 10 * t); Vd.cam([0.9 * Math.cos(a), 0.9 * Math.sin(a), 0.55], [0, 0, 0.36], 34);
    const L = Vd.log, S = L.shots.filter((r) => !r.jam && r.speed_err != null && r.shot !== 'flower');
    const rms = (a) => (a.length ? Math.sqrt(a.reduce((x, y) => x + y * y, 0) / a.length) : NaN);
    const H = L.hive.filter((r) => !r.jam), hin = H.filter((r) => r.in).length, mov = H.filter((r) => r.vrobot > 0.2 || Math.abs(r.wrobot) > 20);
    const jams = L.shots.filter((r) => r.jam).length;
    const mx = L.bursts.find((b) => b.kind.startsWith('MIXED'));
    const lob = L.lobs[L.lobs.length - 1];
    const card = `<h1 style="font-size:84px">Turret v5, in numbers</h1><h2>every number from the simulated shots in this video</h2><div class="grid">
      <div><b>${hin} / ${H.length}</b><span>HIVE shots in the CELL<br>${mov.filter((r) => r.in).length} / ${mov.length} of them on the move or turning</span></div>
      <div><b>${f(rms(S.map((r) => 100 * r.speed_err)), 1)} %</b><span>exit speed error, rms<br>${S.length} shots, both balls</span></div>
      <div><b>${f(rms(S.map((r) => r.elev_err)), 2)} deg</b><span>exit angle error, rms<br>same shots</span></div>
      <div><b>${mx ? f(mx.span, 2) + ' s' : '-'}</b><span>mixed burst P N P N<br>first exit to last exit</span></div>
      <div><b>${lob ? `${lob.in_pollen + lob.in_nectar} / ${lob.lobs}` : '-'}</b><span>4-ball mixed lob into the FLOWER<br>${Vd.fn.LOB.rpm} rpm, hood servo ${Vd.fn.LOB.servo.pollen} / ${Vd.fn.LOB.servo.nectar} deg</span></div>
      <div><b>${jams}</b><span>jams in this video<br>(${L.shots.length} balls fed)</span></div></div>
      <div class="team">Lightsaders 12928</div>
      <div class="url" style="margin-top:22px;font-size:38px;font-weight:650;color:#ffb347;letter-spacing:0.3px">${SITE}</div>
      <div class="note" style="font-size:20px">try the turret yourself in the testbench &middot; simulation only: MuJoCo, the team robot drawn from its CAD</div>`;
    Vd.hudSet({ card, fade: 0 }); Vd.el.card.style.background = 'rgba(8,10,14,0.86)';
    Vd.app.view.scene.background.set(0x0b0d11);
    return t >= 10;
  },
});
