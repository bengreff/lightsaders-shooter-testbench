// The testbench app: the shooter live (MuJoCo WASM), drawn with three.js, the panel of shooter/testbench.py.
// Everything is reachable from the console as window.app.

import { loadMujoco } from './cdn.js';
import { Sim } from './sim.js';
import { Shooter, BALL_SPREAD } from './shooter.js';
import { View } from './view.js';
import { fetchVariant } from './assets.js';
import { CalMap } from './calib.js';
import { Strip } from './charts.js';
import { markdown } from './markdown.js';
import { FebioPlayer } from './febio_play.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const $ = (id) => document.getElementById(id);
const fmt = (x, d) => (x == null || !isFinite(x) ? '-' : (+x).toFixed(d));
const sgn = (x, d) => (x == null || !isFinite(x) ? '-' : (x >= 0 ? '+' : '') + (+x).toFixed(d));

const BURST_TITLE = 'Fire the burst size of balls, each as soon as the shooter is ready again';
const ROBOT_BURST_TITLE = 'ROBOT CODE (BiobuzzTeleopV4, gamepad2 Y held): 4 balls fed by the transfer at power 1 with NO speed check; '
  + 'the transfer is not modelled, so each ball enters at the measured Meet 1 ball-to-ball intervals (drawn per burst), whatever the wheel is doing';

const VIEWS = [  // name, azimuth, elevation, distance (MuJoCo free camera, as testbench.py), look-at (null: the shooter)
  ['ISO', 135, -20, 0.95, null], ['SIDE', 180, -2, 0.9, null], ['FRONT', 60, -12, 1.0, null], ['TOP', 180, -88, 0.9, null],
  ['FLIGHT', 160, -8, 3.2, [0, 0.9, 1.0]], ['FLOWER', 180, -8, 1.7, [0, 0.15, 0.42]]];

const app = window.app = {
  mj: null, sim: null, shooter: null, view: null, manifest: null, variant: null, variants: [], base: null,
  map: null, maps: {},               // the calibration in use, and browser recalibrations per variant id
  s: { ball: 'pollen', mode: 'target', speed: 6.0, elev: 72.5, rpm: 2600, arm: 0, sq_pollen: 2.4, sq_nectar: 1.0,
       feeder_u: 1.0, lift_n: 1.0, flower: false, deploy: false, burst: 6, slow: 1, auto: false, paused: false, view: 0, jitter: true, vary: true, collision: false, loop: null },
  queue: 0, queueActive: false, lastFeed: null, tracker: null, recov: null, shots: [], cmd: [0, 2600, true],
  achieved: 0, fps: 60,
  prof: { phys: 0, draw: 0, frames: 0, steps: 0 },   // ms per frame accumulators (app.prof; reset by hand)
};

// ------------------------------------------------------------------ the variants index
// assets/variants/index.json: a list of {id, label, group, folder} (folder relative to the index's folder); the older
// {default, variants: [{id, name, path}]} form (path relative to assets/) is read too.
const INDEX = 'assets/variants/index.json';
function readIndex(idx) {
  const base = new URL(INDEX, document.baseURI);
  const list = Array.isArray(idx) ? idx : idx.variants;
  return list.map((v) => ({ id: v.id, label: v.label || v.name || v.id, group: v.group || '', describe: v.describe || '',
    url: v.folder ? new URL(v.folder.replace(/\/?$/, '/'), base).href : new URL('assets/' + v.path, document.baseURI).href }));
}

// ------------------------------------------------------------------ boot
async function boot() {
  buildSliders();
  wireUi();
  app.view = new View($('view'));
  VIEWS.forEach(([nm], i) => { const b = document.createElement('button'); b.textContent = nm; b.title = nm === 'FLIGHT' ? 'Camera: zoomed out to follow the ball in flight (key V)' : `Camera: ${nm.toLowerCase()} view of the shooter (key V)`; b.onclick = () => setView(i); $('views').appendChild(b); });
  { const b = document.createElement('button'); b.id = 'cadbtn'; b.textContent = 'CAD'; b.title = 'CAD style: even light, no shadows, part outlines (key L)';
    b.onclick = () => setCad(!app.s.cad); $('views').appendChild(b); }
  app.strip = new Strip($('charts'), [
    { label: 'wheel rpm (target grey)', unit: 'rpm', color: '#f48434', fmt: (v) => fmt(v, 0), ref: true, span: 40 },
    { label: 'motor current', unit: 'A', color: '#78beff', fmt: (v) => fmt(v, 2), span: 0.5 },
    { label: 'battery', unit: 'V', color: '#56d48a', fmt: (v) => fmt(v, 2), span: 0.05 }]);
  $('loadmsg').textContent = 'Loading MuJoCo (WebAssembly, ~10 MB)...';
  const [mj, idx] = await Promise.all([loadMujoco(), fetch(INDEX, { cache: 'no-cache' }).then((r) => r.json())]);
  app.mj = mj; app.sim = new Sim(mj); app.variants = readIndex(idx);
  const groups = [...new Set(app.variants.map((v) => v.group))];
  $('variant').innerHTML = groups.map((g) => {
    const opts = app.variants.filter((v) => v.group === g).map((v) => `<option value="${v.id}" title="${v.describe}">${g ? g + ': ' : ''}${v.label}</option>`).join('');
    return g ? `<optgroup label="${g}">${opts}</optgroup>` : opts;
  }).join('');
  const q = new URLSearchParams(location.search), want = q.get('variant') || app.variants[0].id;   // read before loadVariant rewrites the URL
  $('variant').value = want;
  await loadVariant(want);
  {                                                    // ?ball=nectar&arm=-15.5 (direct mode), ?servo=100 (turret v5: hold the one servo there), ?view=1&zoom=2
    if (q.get('ball') && app.ballTypes.includes(q.get('ball'))) app.s.ball = q.get('ball');
    if (q.get('arm') !== null) { app.s.mode = 'direct'; app.s.arm = +q.get('arm'); }
    if (q.get('ball') || q.get('arm') !== null) { app._cmdKey = null; apply(); }
    if (q.get('servo') !== null && app.shooter.chain) { app.holdServo = +q.get('servo'); app.shooter.servos.set('angle', app.holdServo * Math.PI / 180); }
    if (q.get('snap') !== null && app.shooter.chain) {   // v5: put the servo (and its followers) at the target now, no slew (stills)
      const S = app.shooter.servos.S.angle; S.cmd = S.sp = S.tgt; S.w = 0; S.Iprev = null; app.sim.qpos[S.qadr] = S.cmd; app.shooter.chain.place(app.sim); app.sim.forward();
    }
    if (q.get('mixed') !== null) { app.s.burst = Math.max(2, +q.get('mixed') || 4); startMixed(); }   // ?mixed=4: a MIXED burst on load
    if (q.get('flower') !== null && app.manifest.flower) {   // ?flower (deployed) / ?flower=stowed: FLOWER mode on load
      app.s.flower = true; app.s.deploy = q.get('flower') !== 'stowed'; setView(VIEWS.findIndex((v) => v[0] === 'FLOWER')); flowerApply(); }
    if (q.get('zoom') !== null) app.zoom = +q.get('zoom');
    if (q.get('view') !== null) setView(+q.get('view'));
    if (q.get('az') !== null || q.get('look') !== null) {  // ?az=&el=&look=x,y,z (m, page frame): aim the camera at a detail (stills)
      const [, az0, el0, d0] = VIEWS[app.s.view], V = app.manifest?.view, h = app.manifest ? app.manifest.design.height_m : 0.3;
      app.view.setView({ az: +(q.get('az') ?? az0), el: +(q.get('el') ?? el0), dist: d0 * (V?.dist_scale ?? 1) / (app.zoom || 1),
        lookat: q.get('look') ? q.get('look').split(',').map(Number) : (V?.lookat || [0, -0.03, h - 0.04]) });
    }
    syncUi();
  }
  if (q.get('video') !== null) {                       // ?video: the demo-video mode (js/video.js): the page stops its own loop, the
    app.videoMode = true;                              // video script steps the physics frame by frame and draws (offline render)
    const { Video } = await import('./video.js');
    app.video = new Video(app, { apply, setView, setCad, flowerApply, flowerLive, flowerLob, startMixed, fireOne, syncUi, VIEWS, LOB });
    await app.video.init();
  }
  fetch('assets/about.md', { cache: 'no-cache' }).then((r) => r.ok ? r.text() : '').then((t) => { $('aboutBody').innerHTML = markdown(t); });
  requestAnimationFrame(frame);
}

/** Load (or switch to) a variant: a new model in the same Sim, new controllers, the drawing rebuilt; UI state kept. */
async function loadVariant(id) {
  const v = app.variants.find((x) => x.id === id) || app.variants[0];
  $('loading').classList.remove('hide');
  $('loadmsg').textContent = `Loading ${v.label}...`;
  const data = await fetchVariant(v.url, (i, n) => { $('loadmsg').textContent = `Loading ${v.label}: meshes ${i}/${n}`; });
  const t0 = performance.now();
  if (app.shooter) app.shooter.detach();
  if (app.fireHook) app.sim.removeHook(app.fireHook);
  if (app.sampleHook) app.sim.removeHook(app.sampleHook);
  app.sim.loadScene(data.xml, data.files);
  app.manifest = data.manifest; app.variant = v; app.base = data.base;
  const LP = data.manifest.controller.loops;           // the flywheel loops this turret offers (team POLLEN turret: robot code / ours)
  if (!LP || !LP[app.s.loop]) app.s.loop = LP ? data.manifest.controller.loop_default : null;
  const B = app.shooter = new Shooter(app.sim, data.manifest, { jitter: app.s.jitter, seed: (Math.random() * 2 ** 31) | 0, loop: app.s.loop,
    ballSpread: app.s.vary ? Object.keys(data.manifest.controller.ball_spread || BALL_SPREAD) : null });
  $('k-loop').hidden = !LP;
  if (LP) $('loop').innerHTML = Object.entries(LP).map(([k, L]) => `<option value="${k}" title="${L.why || ''}">${L.label || k}</option>`).join('');
  if (LP) $('loop').value = app.s.loop;
  const PL = data.manifest.controller.passive_hood?.law;   // the passive turret's spring options (js/shooter.js PassiveSpring)
  $('k-spring').hidden = !PL; $('springinfo').hidden = !PL;
  if (PL) {
    if (!PL.options[app.s.spring]) app.s.spring = PL.default;
    $('spring').innerHTML = Object.entries(PL.options).map(([k, L]) => `<option value="${k}" title="${springText(L)}">${L.label || k}${L.calibrated ? ' (cal)' : ''}</option>`).join('');
    $('spring').value = app.s.spring; B.setSpring(app.s.spring); springInfo();
  } else app.s.spring = null;
  $('burstN').parentElement.title = data.manifest.controller.robot_burst ? ROBOT_BURST_TITLE : BURST_TITLE;
  B.onShot = onShot;
  app.fireHook = app.sim.addHook({ preStep: fireStep }, true);
  app.sampleHook = app.sim.addHook({ postStep: sampleStep });
  app.view.build(app.sim, B.balls);
  app.view.setShowCollision(app.s.collision);
  if (app.s.cad === undefined) app.s.cad = !!data.manifest.view?.cad;      // a variant may open in the CAD style
  setCad(app.s.cad);
  app.calFile = data.calibration;
  app.map = app.maps[mapKey()] || (data.calibration && springCalibrated() ? new CalMap(data.calibration) : null);
  if (LP && LP[app.s.loop].calibration && LP[app.s.loop].calibration !== data.manifest.calibration) await loadLoopCal();
  if (!app.map && app.s.mode === 'target') app.s.mode = 'direct';
  const D = data.manifest.design, lim = D.angle_travel_deg;
  app.ballTypes = D.balls || ['pollen', 'nectar'];       // the balls this turret shoots (the team POLLEN turret: POLLEN only)
  if (!app.ballTypes.includes(app.s.ball)) app.s.ball = app.ballTypes[0];
  document.querySelectorAll('[data-ball]').forEach((b) => { b.disabled = !app.ballTypes.includes(b.dataset.ball); });
  const sa = document.querySelector('.slider[data-key="arm"] input'); sa.min = -lim; sa.max = lim;
  const fixedAngle = !(lim > 1e-9);                       // a fixed-angle design: speed is the only target (no hood actuator)
  for (const k of ['arm', 'elev']) document.querySelector(`.slider[data-key="${k}"]`).style.display = fixedAngle ? 'none' : '';
  if (fixedAngle) app.s.arm = 0;
  if (!app._sqInit) { app.s.sq_pollen = D.squeeze_pollen_mm; app.s.sq_nectar = D.squeeze_nectar_mm; app.s.feeder_u = data.manifest.controller.feeder?.u ?? 1; app._sqInit = true; }
  document.querySelector('.slider[data-key="feeder_u"]').style.display = data.manifest.controller.feeder ? '' : 'none';
  document.querySelector('.slider[data-key="lift_n"]').style.display = data.manifest.controller.v10?.press_body ? '' : 'none';
  app.tracker = null; app.queue = 0; app.recov = null; app.rburst = null; app.strip.clear();
  app._cmdKey = null; apply();
  flowerApply();
  setView(app.s.view);
  $('vtitle').textContent = (v.group ? v.group + ': ' : '') + v.label;
  $('vdesc').textContent = v.describe || '';
  $('design').textContent = `${data.manifest.design_file}${Object.keys(data.manifest.overrides || {}).length ? ' + overrides' : ''}`;
  $('status').textContent = `${v.id}: compiled in ${(performance.now() - t0).toFixed(0)} ms, ${data.manifest.counts.ngeom} geoms, ` +
    `timestep ${data.manifest.timestep * 1e3} ms, MuJoCo ${data.manifest.mujoco_version}`;
  history.replaceState(null, '', `?variant=${encodeURIComponent(v.id)}`);
  calInfo(); syncUi(); renderShot(); renderLog(); renderStats();
  await setupPlayback(data);
  $('loading').classList.add('hide');
}

/** A playback variant (manifest.playback): FEBio recordings drawn over a hidden MuJoCo scene (js/febio_play.js); the physics is not stepped. */
async function setupPlayback(data) {
  if (app.player) { app.player.dispose(); app.player = null; }
  $('febio').hidden = !data.manifest.playback;
  if (!data.manifest.playback) return;
  const P = app.player = new FebioPlayer(app.view, data.manifest, data.base);
  const idx = await P.init();
  $('fb-shot').innerHTML = idx.shots.map((s) => `<option value="${s.id}" title="${s.title || ''}">${s.label}</option>`).join('');
  const show = async (id) => { const meta = await P.load(id); febioNumbers(meta); };
  $('fb-shot').onchange = () => show($('fb-shot').value);
  $('fb-play').onclick = () => P.play(); $('fb-pause').onclick = () => P.pause();
  $('fb-slow').onchange = () => { P.slow = +$('fb-slow').value; }; P.slow = +$('fb-slow').value;
  $('fb-scrub').oninput = () => { if (!P.rec) return; P.pause(); const ts = P.rec.meta.times; P.setTime(ts[0] + (+$('fb-scrub').value / 1000) * (P.rec.T - ts[0])); };
  if (idx.view) app.view.setView(idx.view);
  await show(idx.shots[0].id);
}

function febioNumbers(meta) {
  const N = meta.numbers, rows = [];
  const f = (x, d) => (x == null || !isFinite(x) ? '-' : (+x).toFixed(d));
  for (const b of N.balls) {
    rows.push(['ball', `${b.type} (seed ${b.seed})`], ['exit speed', `${f(b.speed_mps, 2)} m/s`], ['elevation', `${f(b.elev_deg, 1)} deg`],
      ['sideways', `${f(b.side_deg, 2)} deg`], ['spin', `${f(b.spin_mag, 0)} rad/s (about x ${f(b.backspin_x, 0)})`], ['exit time', `${f(1000 * b.t_exit, 1)} ms`],
      ['entry', meta.g && meta.g.SY != null ? `restarted just before the flywheel (free flight, ${f(Math.hypot(meta.g.SVY, meta.g.SVZ) / 1000, 2)} m/s), not from the bore`
        : `r ${f(b.entry.r_mm, 1)} mm, ${f(b.entry.speed / 1000, 2)} m/s, tilt ${f(b.entry.tilt_deg, 1)} deg`]);
  }
  rows.push(['wheel', `${f(N.rpm0, 0)} -> min ${f(N.rpm_min, 0)} rpm (-${f(N.drop_pct, 1)} %)${N.fly_held ? ', derived: the run held the speed' : ''}`], ['wheel energy', `${f(N.wheel_energy_drop_J, 3)} J taken`],
    ['foam', `${N.foam}, ${f(N.H, 0)} mm, peak compression ${f(100 * N.foam_comp_peak, 0)} %`],
    ['skin', `${N.skin_mm ? N.skin_mm + ' mm UHMW' : 'none: the foam face itself at friction 0.2 (a friction-only film)'}, peak stretch ${f(100 * N.skin_strain_along_peak, 1)} % along / ${f(100 * N.skin_strain_across_peak, 1)} % across`]);
  $('fb-num').innerHTML = `<table class="small mono">${rows.map(([k, v]) => `<tr><td class="dim">${k}</td><td>${v}</td></tr>`).join('')}</table>`;
}

/** browser recalibrations are kept per variant AND flywheel loop (each loop holds the wheel at its own speed). */
function mapKey() { return (app.s.loop ? `${app.variant.id}|${app.s.loop}` : app.variant.id) + (app.s.spring ? `|${app.s.spring}` : ''); }

/** the passive turret: the files' TARGET calibrations hold for the springs marked calibrated (law.options[name].calibrated) */
function springCalibrated() {
  const PL = app.manifest?.controller.passive_hood?.law;
  return !PL || !app.s.spring || !!PL.options[app.s.spring]?.calibrated;
}
function springText(L) {
  const f = (v, d = 1) => (v === undefined ? '-' : (+v).toFixed(d));
  const law = L.type === 'two_stage' ? `${f(L.f0_n, 0)} N at the seat falling to ${f(L.f1_n, 0)} N at ${f(L.x1_mm)} mm, then +${f(L.k2_n_per_mm, 2)} N/mm`
    : L.type === 'constant' ? `${f(L.f0_n, 0)} N at every travel (k 0)` : `${f(L.f0_n, 0)} N preload + ${f(L.k_n_per_mm, 2)} N/mm`;
  return `${law}; damping ${f(L.damping_ns_per_m, 0)} N s/m, stop ${f(L.stop_mm)} mm, sprung mass ${f(L.mass_kg, 2)} kg` + (L.note ? `. ${L.note}` : '');
}
function springInfo() {
  const PL = app.manifest?.controller.passive_hood?.law; if (!PL) return;
  $('springinfo').textContent = springText(PL.options[app.s.spring]) + (springCalibrated() ? '' : '. TARGET: not calibrated for this spring (DIRECT, or Recalibrate)');
}
/** The spring control (passive turret): switch the law in place; TARGET only with that spring's calibration. */
async function setSpring(name) {
  app.s.spring = name; app.shooter.setSpring(name); app._cmdKey = null;
  if (app.maps[mapKey()]) app.map = app.maps[mapKey()];
  else if (!springCalibrated()) app.map = null;
  else if (app.s.loop) { app.map = null; await loadLoopCal(); }
  else app.map = app.calFile ? new CalMap(app.calFile) : null;
  if (!app.map && app.s.mode === 'target') app.s.mode = 'direct';
  apply(); calInfo(); syncUi(); springInfo();
}

/** The calibration of the selected loop (controller.loops[loop].calibration, next to the manifest); none: DIRECT only. */
async function loadLoopCal() {
  const L = app.manifest.controller.loops[app.s.loop], key = mapKey();
  if (app.maps[key]) { app.map = app.maps[key]; return; }
  if (!springCalibrated()) { app.map = null; if (app.s.mode === 'target') app.s.mode = 'direct'; return; }
  const cal = L.calibration ? await fetch(new URL(L.calibration, app.base), { cache: 'no-cache' }).then((r) => (r.ok ? r.json() : null)).catch(() => null) : null;
  app.map = cal ? new CalMap(cal) : null;
  if (!app.map && app.s.mode === 'target') app.s.mode = 'direct';
}

/** The flywheel loop control (team POLLEN turret): switch the running loop in place and take that loop's calibration. */
async function setLoop(name) {
  if (!app.shooter.setLoop(name)) return;
  app.s.loop = name; app._cmdKey = null;
  await loadLoopCal(); apply(); calInfo(); syncUi();
}

// ------------------------------------------------------------------ the command (testbench.py command/apply)
/** The map solves at the selected squeeze (calib.js CalMap levels); a squeeze slider outside the calibrated range is
 *  clamped to it, and both squeeze sliders are sized to it. */
function syncSqueeze() {
  const M = app.map, s = app.s;
  if (!M || !M.setSqueeze) return;
  for (const bt of ['pollen', 'nectar']) {
    if (!M.f[bt]) continue;                             // a ball this turret does not shoot
    const R = M.sqRange(bt), inp = document.querySelector(`.slider[data-key="sq_${bt}"] input`);
    if (R) {
      if (inp) { inp.min = R[0]; inp.max = R[1]; }
      const c = Math.min(R[1], Math.max(R[0], s[`sq_${bt}`]));
      if (c !== s[`sq_${bt}`]) s[`sq_${bt}`] = c;
    }
    M.setSqueeze(bt, R ? s[`sq_${bt}`] : null);
  }
}

function command() {
  const s = app.s;
  syncSqueeze();
  if (s.mode === 'target' && app.map) {
    const key = `${s.ball}|${s.speed}|${s.elev}|${s[`sq_${s.ball}`]}|${app.map === app._cmdMap}`;
    if (key !== app._cmdKey) {
      app._cmdKey = key; app._cmdMap = app.map;
      if (!(app.map.T > 1e-9)) {                          // fixed angle (calibrate.py Map.solve): the rpm giving the speed
        let best = [0, 1600, false], err = Infinity;
        for (let i = 0; i <= 400; i++) { const q = 1600 + 2800 * i / 400, v = app.map.predict(s.ball, 0, q)[0];
          if (Math.abs(v - s.speed) < err) { err = Math.abs(v - s.speed); best = [0, q, Math.abs(v / s.speed - 1) < 0.005]; } }
        app._cmd = best; s.elev = Math.round(app.map.predict(s.ball, 0, best[1])[1] * 10) / 10;
      } else app._cmd = app.map.solve(s.ball, s.speed, s.elev);
    }
    return app._cmd;
  }
  return [s.arm, s.rpm, true];
}

function predicted(bt, arm, rpm) {
  if (!app.map) return null;
  const [v, e] = app.map.predict(bt, arm, rpm);
  return { speed: v, elevation: e };
}

function apply() {
  const s = app.s, B = app.shooter;
  app.cmd = command();
  const [arm, rpm] = app.cmd;
  B.setBall(s.ball, s[`sq_${s.ball}`]);
  B.setAngle(arm); B.setRpm(rpm);
  B.feeder_u = s.feeder_u;
  if (B.lift) B.lift.press_n = s.lift_n;
  B.jitter = s.jitter;
  B.setBallSpread(s.vary ? Object.keys(B.M.controller.ball_spread || BALL_SPREAD) : null);
  if (app.holdServo !== undefined && B.chain) B.servos.set('angle', app.holdServo * Math.PI / 180);   // ?servo= (v5 transit views)
}

// ------------------------------------------------------------------ per step: firing (testbench.py advance) and sampling
/** FIRE / SPACE: always arms exactly ONE shot (fired as soon as the shooter is ready, also while a slow-motion shot is
 *  still in the air); pressing again before it fires does not stack more. */
function fireOne() { if (app.player) { app.player.play(); return; } if (app.queue === 0) app.queue = 1; }

function fireStep(sim) {
  const B = app.shooter;
  if (app.recov && B.settled()) {                       // recovery: from the last shot's exit until ready again
    app.recov.shot.recovery_s = sim.time - app.recov.t; app.recov = null; app.logDirty = true;
  }
  const RB = app.rburst;
  if (RB) {                                             // ROBOT-CODE burst: Y held never checks the wheel; balls enter at the measured intervals
    if (app.s.paused) return;
    if (RB.t0 === null) { if (!B.settled()) return; RB.t0 = sim.time; }   // the driver presses Y with the wheel up to speed
    if (RB.i >= RB.sched.length) { if (RB.trackers.every((t) => t.done)) robotBurstDone(); return; }
    if (sim.time - RB.t0 < RB.sched[RB.i] - 1e-9) return;
    const bt = app.s.ball, [arm, rpm] = app.cmd, now = sim.time;
    const tgt = app.s.mode === 'target' && app.map ? { speed: app.s.speed, elevation: app.s.elev } : predicted(bt, arm, rpm);
    const tr = app.tracker = B.shoot(bt, tgt || undefined);
    tr.meta.interval = RB.i ? now - RB.feeds[RB.i - 1] : null; tr.meta.variant = app.variant.id; tr.meta.mode = app.s.mode; tr.meta.rburst = RB.i;
    RB.feeds.push(now); RB.i++; RB.trackers.push(tr); app.lastFeed = now;
    app.view.startTrail(tr.ball.body, now);
    return;
  }
  const MX = app.mixed;
  if (MX) {                                             // MIXED burst: POLLEN, NECTAR, ... each as soon as the hood can take it
    if (app.tracker || app.s.paused) return;            // the previous ball is still in the hood: nothing moves yet
    if (MX.i >= MX.seq.length) { mixedDone(); return; }
    const nb = MX.seq[MX.i];
    if (app.s.ball !== nb) { app.s.ball = nb; app._cmdKey = null; apply(); syncUi(); }   // the hood starts its swing now
    if (!B.readyToFeed(nb)) return;
  } else if (app.tracker || app.s.paused || !(app.queue > 0 || app.s.auto) || !B.settled()) return;
  const s = app.s, bt = s.ball, [arm, rpm] = app.cmd;
  const tgt = s.mode === 'target' && app.map ? { speed: s.speed, elevation: s.elev } : predicted(bt, arm, rpm);
  const now = sim.time;
  const tr = app.tracker = B.shoot(bt, tgt || undefined);
  tr.meta.interval = app.lastFeed !== null && app.queueActive ? now - app.lastFeed : null;
  tr.meta.variant = app.variant.id; tr.meta.mode = s.mode;
  app.lastFeed = now; app.queueActive = true;
  if (MX) { tr.meta.mixed = MX.i; MX.feeds.push(now); MX.i++; MX.trackers.push(tr); }
  else if (app.queue > 0) app.queue--;
  app.view.startTrail(tr.ball.body, now);
}

/** BURST on a turret with controller.robot_burst (the team POLLEN turret): the robot's own code, 4 balls, no speed check. */
function startRobotBurst() {
  const R = app.manifest.controller.robot_burst, IV = R.intervals_s, sched = [0];
  for (let k = 1; k < R.n; k++) sched.push(sched[k - 1] + IV[Math.floor(Math.random() * IV.length)]);
  app.queue = 0; app.s.auto = false; app.mixed = null;
  app.rburst = { sched, t0: null, i: 0, feeds: [], trackers: [] };
  $('mixedRes').textContent = `robot-code burst x${R.n}: balls enter at ${sched.map((t) => fmt(t, 2)).join(' / ')} s (measured intervals) running...`;
  syncUi();
}
function robotBurstDone() {
  const RB = app.rburst; app.rburst = null;
  const R = RB.trackers.map((t) => t.result), ok = R.filter((r) => r && !r.jam).map((r) => r.t_exit), jams = R.filter((r) => !r || r.jam).length;
  const errs = R.filter((r) => r && !r.jam && r.target).map((r) => `${sgn(100 * r.speed_err, 1)}%/${sgn(r.elev_err, 1)}`);
  $('mixedRes').textContent = `robot-code burst x${RB.sched.length} (Y held, no speed check): entered at ${RB.sched.map((t) => fmt(t, 2)).join(' / ')} s; first exit to last `
    + `${ok.length > 1 ? fmt(ok[ok.length - 1] - ok[0], 2) : '-'} s${jams ? `, ${jams} JAMMED` : ''}${errs.length ? `; speed/angle error ${errs.join(' ')}` : ''}  (simulated time)`;
}

/** MIXED: alternate POLLEN and NECTAR (burst-size balls), the hood switching between them at its servo's real speed. */
function startMixed() {
  const s = app.s, n = Math.max(2, s.burst);
  app.queue = 0; s.auto = false; s.slow = 1;            // real time
  app.mixed = { seq: Array.from({ length: n }, (_, i) => app.ballTypes[i % app.ballTypes.length]), i: 0, feeds: [], trackers: [] };   // one-ball turret: a same-ball burst
  $('mixedRes').textContent = `mixed burst: ${app.mixed.seq.map((b) => b[0].toUpperCase()).join(' ')} running...`;
  syncUi();
}
function mixedDone() {
  const MX = app.mixed; app.mixed = null;
  const R = MX.trackers.map((t) => t.result), ex = R.map((r) => (r && !r.jam ? r.t_exit : null));
  const ok = ex.filter((x) => x !== null), jams = R.filter((r) => !r || r.jam).length;
  const errs = R.filter((r) => r && !r.jam && r.target).map((r) => `${sgn(100 * r.speed_err, 1)}%/${sgn(r.elev_err, 1)}`);
  $('mixedRes').textContent = `mixed burst ${MX.seq.map((b) => b[0].toUpperCase()).join(' ')}: first exit to last ${ok.length > 1 ? fmt(ok[ok.length - 1] - ok[0], 2) : '-'} s`
    + ` (first feed to last exit ${ok.length ? fmt(ok[ok.length - 1] - MX.feeds[0], 2) : '-'} s), gaps ${ok.slice(1).map((x, i) => fmt(x - ok[i], 2)).join(' / ')} s`
    + `${jams ? `, ${jams} JAMMED` : ''}${errs.length ? `; speed/angle error ${errs.join(' ')}` : ''}  (simulated time)`;
}

let sampleN = 0;
function sampleStep(sim) {
  if (++sampleN % 25) return;                           // every 5 ms of simulated time
  const B = app.shooter;
  app.strip.push([B.wheelRpm(), B.current, B.v_batt], [B.targetRpm()]);
}

function hideHint() { const h = $('hint'); if (h && !h.classList.contains('gone')) { h.classList.add('gone'); try { localStorage.setItem('shooterHintSeen', '1'); } catch (e) { /* private mode */ } } }

function onShot(r) {
  hideHint();
  r.n = app.shots.length + 1;
  app.shots.push(r); app.tracker = null;
  if (!r.jam) app.recov = { shot: r, t: r.t_exit };
  if (app.queue === 0 && !app.s.auto) app.queueActive = false;
  app.shotDirty = true; app.logDirty = true;
}

// ------------------------------------------------------------------ the loop
let last = performance.now(), budget = 0, statT = last, statSim = 0, frames = 0, uiT = 0, chartT = 0, drawT = 0, behind = false;
const CHUNK = 25;              // steps between trail samples and parking checks (5 ms simulated)
const FRAME_MS = 14;           // physics budget per animation frame; beyond it the sim runs slower than asked
const DRAW_MS_BEHIND = 33;     // Ben 2026-10-29 (0.6x, laggy): while the physics is behind, draw at most ~30 fps so it gets the time

function frame(now) {
  if (app.videoMode) { requestAnimationFrame(frame); return; }   // ?video: js/video.js steps and draws
  const sim = app.sim, B = app.shooter, ts = sim.timestep;
  const dt = Math.min((now - last) / 1000, 0.05); last = now; frames++;
  apply();
  if (app.player) {                                   // a playback variant: advance the recording, no physics
    app.player.update(dt);
    if (app.player.rec && now - uiT > 50) { const P = app.player, ts = P.rec.meta.times;
      $('fb-scrub').value = String(Math.round(1000 * (P.t - ts[0]) / Math.max(1e-9, P.rec.T - ts[0])));
      $('fb-time').textContent = `t ${(1000 * P.t).toFixed(2)} ms of ${(1000 * P.rec.T).toFixed(1)} ms   frame ${P.frame + 1}/${P.rec.n}   wheel ${P.rec.meta.fly_rpm[P.frame]?.toFixed(0)} rpm`; }
  }
  if (!app.s.paused && !app.player) {
    B.poseMocaps();
    budget += dt / app.s.slow;
    const want = Math.floor(budget / ts);
    const t0 = performance.now(); let done = 0;
    // the clock is checked after EVERY step (MEASURED 2026-10-08: a ball pressed into many convex pieces at once makes
    // single steps 10-80x slower; checked only per 25-step chunk, one such chunk froze the frame): the sim runs slower
    // for that moment instead of stalling the picture; trails are still sampled every CHUNK steps
    while (done < want) {
      sim.step(1); done += 1;
      if (done % CHUNK === 0) app.view.sampleTrails(sim);
      if (performance.now() - t0 > FRAME_MS) break;
    }
    if (done % CHUNK) app.view.sampleTrails(sim);
    B.parkAllFlown();
    app.prof.phys += performance.now() - t0; app.prof.steps += done;
    behind = done < want;
    budget = behind ? 0 : budget - done * ts;
    statSim += done * ts;
  }
  if (now - statT > 500) {
    app.achieved = statSim / ((now - statT) / 1000); app.fps = frames / ((now - statT) / 1000);
    statT = now; statSim = 0; frames = 0;
  }
  if (!behind || app.s.paused || now - drawT >= DRAW_MS_BEHIND) {
    drawT = now; const tr0 = performance.now();
    app.view.sync(sim);
    app.view.render();
    app.prof.draw += performance.now() - tr0; app.prof.frames++;
  }
  if (now - uiT > 100) { uiT = now; liveUi(); }
  if (now - chartT > 66) { chartT = now; app.strip.draw(); }
  if (app.shotDirty) { app.shotDirty = false; renderShot(); renderStats(); }
  if (app.logDirty) { app.logDirty = false; renderLog(); }
  requestAnimationFrame(frame);
}

// ------------------------------------------------------------------ panel
function buildSliders() {
  for (const el of document.querySelectorAll('.slider')) {
    const label = el.textContent.trim();
    el.innerHTML = `<span>${label}</span><span class="val"></span><input type="range" min="${el.dataset.min}" max="${el.dataset.max}" step="${el.dataset.step}">`;
    const inp = el.querySelector('input'), key = el.dataset.key;
    inp.addEventListener('input', () => { app.s[key] = +inp.value; syncUi(); });
  }
}

/** What the calibrated shooter can actually do for the current ball (Ben 2026-10-06: no "OUT OF RANGE" - size the
 *  sliders). Speed and angle limit each other, so each slider's range is what the map reaches AT THE OTHER'S VALUE:
 *  for every hood angle the wheel speed that gives the wanted exit speed (bisection: speed rises with rpm) -> the exit
 *  angles reachable at that speed; and for every wheel speed the hood angle that gives the wanted exit angle -> the
 *  speeds reachable at that angle. A small margin keeps the ends solvable (solve's tolerance: 0.5 %, 0.25 deg). */
function targetLimits() {
  const s = app.s, M = app.map;
  if (!M) return null;
  syncSqueeze();
  const key = `${s.ball}|${s.speed}|${s.elev}|${s[`sq_${s.ball}`]}|${app.variant?.id}`;
  if (app._limKey === key && app._limMap === M) return app._lim;
  const T = M.T, R0 = 1600, R1 = 4400, bt = s.ball;
  if (!(T > 1e-9)) {                                       // fixed angle: speed is the only target
    let vlo = Infinity, vhi = -Infinity;
    for (let j = 0; j <= 80; j++) { const v = M.predict(bt, 0, R0 + (R1 - R0) * j / 80)[0]; vlo = Math.min(vlo, v); vhi = Math.max(vhi, v); }
    const lim = { all: { speed: [vlo, vhi], elev: [45, 90] }, speed: [Math.ceil(vlo * 1.003 * 20) / 20, Math.floor(vhi * 0.997 * 20) / 20] };
    app._limKey = key; app._limMap = M; app._lim = lim; return lim;
  }
  const bis = (f, lo, hi) => { let flo = f(lo), fhi = f(hi); if (flo * fhi > 0) return null;
    for (let k = 0; k < 40; k++) { const mid = 0.5 * (lo + hi), fm = f(mid); if (flo * fm <= 0) { hi = mid; fhi = fm; } else { lo = mid; flo = fm; } }
    return 0.5 * (lo + hi); };
  let elo = Infinity, ehi = -Infinity, vlo = Infinity, vhi = -Infinity;
  for (let i = 0; i <= 80; i++) {                         // exit angles reachable at the wanted speed
    const a = -T + 2 * T * i / 80, r = bis((q) => M.predict(bt, a, q)[0] - s.speed, R0, R1);
    if (r !== null) { const e = M.predict(bt, a, r)[1]; elo = Math.min(elo, e); ehi = Math.max(ehi, e); }
  }
  for (let j = 0; j <= 80; j++) {                         // exit speeds reachable at the wanted angle
    const q = R0 + (R1 - R0) * j / 80, a = bis((x) => M.predict(bt, x, q)[1] - s.elev, -T, T);
    if (a !== null) { const v = M.predict(bt, a, q)[0]; vlo = Math.min(vlo, v); vhi = Math.max(vhi, v); }
  }
  // the whole map's reach (a fallback when nothing is reachable at the other slider's value)
  let Vlo = Infinity, Vhi = -Infinity, Elo = Infinity, Ehi = -Infinity;
  for (let i = 0; i <= 30; i++) for (let j = 0; j <= 30; j++) {
    const [v, e] = M.predict(bt, -T + 2 * T * i / 30, R0 + (R1 - R0) * j / 30);
    Vlo = Math.min(Vlo, v); Vhi = Math.max(Vhi, v); Elo = Math.min(Elo, e); Ehi = Math.max(Ehi, e);
  }
  const lim = { all: { speed: [Vlo, Vhi], elev: [Math.max(45, Elo), Math.min(90, Ehi)] } };
  if (isFinite(elo)) lim.elev = [Math.ceil((Math.max(45, elo) + 0.15) * 2) / 2, Math.floor((Math.min(90, ehi) - 0.15) * 2) / 2];
  if (isFinite(vlo)) lim.speed = [Math.ceil((vlo * 1.003) * 20) / 20, Math.floor((vhi * 0.997) * 20) / 20];
  app._limKey = key; app._limMap = M; app._lim = lim;
  return lim;
}

function applyLimits() {
  const s = app.s;
  for (let pass = 0; pass < 40; pass++) {                  // clamping one can move the other's range: settle
    const L = targetLimits();
    if (!L) return;
    let moved = false;
    for (const k of ['speed', 'elev']) {
      if (!L[k] && k === 'elev' && !(app.map.T > 1e-9)) continue;     // fixed angle: no angle target
      if (!L[k] || L[k][0] > L[k][1]) {                   // nothing reachable at the other's value: walk toward the middle
        const mid = 0.5 * (L.all[k][0] + L.all[k][1]), step = k === 'speed' ? 0.25 : 2.0;
        const c = Math.abs(mid - s[k]) <= step ? mid : s[k] + Math.sign(mid - s[k]) * step;
        s[k] = Math.round(c * (k === 'speed' ? 20 : 2)) / (k === 'speed' ? 20 : 2); app._cmdKey = null; moved = true; continue;
      }
      const inp = document.querySelector(`.slider[data-key="${k}"] input`);
      if (document.activeElement !== inp || pass > 0) { inp.min = L[k][0]; inp.max = L[k][1]; }
      const c = Math.min(L[k][1], Math.max(L[k][0], s[k]));
      if (c !== s[k]) { s[k] = c; app._cmdKey = null; moved = true; }
    }
    if (!moved) break;
  }
  // the map's reach can have small holes (a bumpy fit): if this pair does not solve, step the angle (then the speed) to
  // the nearest pair that does, so the command never reads OUT OF RANGE
  const M = app.map; if (!M) return;
  if (M.solve(s.ball, s.speed, s.elev)[2]) return;
  for (let d = 0.5; d <= 12; d += 0.5) for (const sg of [1, -1]) {
    const e = s.elev + sg * d;
    if (M.solve(s.ball, s.speed, e)[2]) { s.elev = e; app._cmdKey = null; return; }
  }
  for (let d = 0.05; d <= 1.5; d += 0.05) for (const sg of [1, -1]) {
    const v = Math.round((s.speed + sg * d) * 20) / 20;
    if (M.solve(s.ball, v, s.elev)[2]) { s.speed = v; app._cmdKey = null; return; }
  }
}

function syncUi() {
  const s = app.s;
  applyLimits();
  for (const el of document.querySelectorAll('.slider')) {
    const key = el.dataset.key, inp = el.querySelector('input'), d = +el.dataset.fmt;
    if (document.activeElement !== inp) inp.value = s[key];
    el.querySelector('.val').textContent = `${el.dataset.sign ? sgn(s[key], d) : fmt(s[key], d)} ${el.dataset.unit}`;
  }
  document.querySelectorAll('[data-ball]').forEach((b) => b.classList.toggle('on', b.dataset.ball === s.ball));
  document.querySelectorAll('[data-mode]').forEach((b) => { b.classList.toggle('on', b.dataset.mode === s.mode); if (b.dataset.mode === 'target') b.disabled = !app.map; });
  $('sliders-target').hidden = s.mode !== 'target'; $('sliders-direct').hidden = s.mode !== 'direct';
  $('burstN').textContent = `x${app.manifest?.controller.robot_burst ? app.manifest.controller.robot_burst.n : s.burst}`; $('mixedN').textContent = `x${Math.max(2, s.burst)}`;
  $('auto').classList.toggle('on', s.auto);
  $('pause').textContent = s.paused ? 'Run (P)' : 'Pause (P)';
  document.querySelectorAll('#views button').forEach((b, i) => b.classList.toggle('on', b.id === 'cadbtn' ? !!s.cad : i === s.view));
}

function liveUi() {
  const B = app.shooter, s = app.s;
  if (!B) return;
  flowerLive();
  const [arm, rpm, ok] = app.cmd;
  const sol = $('solved');
  if (s.mode === 'target' && app.map) sol.textContent = `solved: wheel ${fmt(rpm, 0)} rpm, hood ${sgn(arm, 2)} deg${ok ? '' : '   OUT OF RANGE'}`;
  else { const p = predicted(s.ball, arm, rpm); sol.textContent = p ? `predicted: ${fmt(p.speed, 2)} m/s at ${fmt(p.elevation, 1)} deg` : 'no calibration: no prediction'; }
  sol.classList.toggle('bad', !ok);
  $('l-rpm').textContent = `${fmt(B.wheelRpm(), 0).padStart(5)} / ${fmt(B.targetRpm(), 0)} rpm`;
  $('l-hood').textContent = `${sgn(B.armDeg(), 2).padStart(6)} / ${sgn(B.armTargetDeg(), 2)} deg` + (B.chain ? `  (servo ${B.servoDeg().toFixed(1)})` : '');
  $('l-gap').textContent = `${sgn(B.gapMm(), 2).padStart(6)} / ${sgn(B.gapTargetMm(), 2)} mm` + (B.spring ? `  (spring ${fmt(B.spring.F, 0)} N)` : '');
  const hm = B.mech;                                  // the hood on its real mechanism: its servo
  $('k-hsv').style.display = hm ? '' : 'none';
  $('l-gap').previousElementSibling.textContent = hm ? 'hood travel' : B.passive ? 'hood (sprung)' : 'gap cam';
  if (hm) $('l-hsv').textContent = `${sgn(hm.tau, 2)} N m (${fmt(100 * Math.abs(hm.tau) / hm.H.servo.stall, 0)} % stall), gears ${fmt(hm.meshTorque, 2)}, link ${sgn(hm.f_link, 0)} N`;
  $('k-sq').style.display = B.sqServo ? '' : 'none';
  if (B.sqServo) { const Q = B.sqServo; $('l-sq').textContent = `${fmt(Math.abs(app.sim.qvel[Q.v]) * 60 / (2 * Math.PI), 0).padStart(4)} rpm, servo ${fmt(Math.abs(Q.current), 2)} A, ${Q.u > 0 ? 'FEEDING' : 'HOLDING'}`; }
  $('l-motor').textContent = B.motor ? `${fmt(B.current, 2)} A, battery ${fmt(B.v_batt, 2)} V${B.M.controller.v10 ? `, lift ${fmt(B.lift.current, 2)} A` : ''}` : '-';
  const st = s.paused ? 'PAUSED' : app.tracker ? 'FIRING' : B.settled() ? 'READY' : 'SETTLING';
  const badge = $('l-state'); badge.textContent = st; badge.className = 'badge ' + st.toLowerCase();
  $('l-queue').textContent = app.rburst ? `robot burst ${app.rburst.i} / ${app.rburst.sched.length}` : app.mixed ? `mixed ${app.mixed.i} / ${app.mixed.seq.length}` : `queue ${app.queue}${s.auto ? ' +auto' : ''}`;
  $('perf').textContent = `${fmt(app.fps, 0)} fps  ${fmt(app.achieved, 2)}x real time${s.slow > 1 ? ` (slow motion ${s.slow}x)` : ''}`;
  $('footer').textContent = `t ${fmt(app.sim.time, 2)} s   sim ${fmt(app.achieved, 2)}x real time (asked ${fmt(1 / s.slow, 2)}x)   ${app.shooter.balls.length} balls, ${app.manifest.counts.ngeom} geoms`;
}

const TIPS = {
  droop: 'How much the flywheel slowed during the shot', recovery: 'Time from the ball leaving until the shooter was ready again',
  'squeeze tread': 'How far the ball was pressed into the flywheel tread', 'squeeze hood': 'How far the ball was pressed into the hood',
  'force tread': 'Largest push between ball and flywheel', 'force hood': 'Largest push between ball and hood',
  contact: 'How long the ball touched the shooter', slip: 'How much slower the ball left than the tread surface (0 = no slip)',
  spin: 'Ball spin as it left (backspin positive)', energy: 'Kinetic energy of the ball as it left',
  azimuth: 'Sideways angle of the shot (0 = straight)', 'motor peak': 'Highest flywheel motor current during the shot',
  'battery min': 'Lowest battery voltage during the shot', 'feeder peak': 'Highest feeder motor current during the shot',
  'wheel / hood': 'Wheel rpm and hood angle the shot was fired with', 'peak force': 'Largest total contact force on the ball',
  ball: 'This ball\'s drawn deviation from nominal: diameter and mass (stiffness and bounce vary too)',
};
const errClass = (x, good, warn) => (x == null ? '' : Math.abs(x) <= good ? 'good' : Math.abs(x) <= warn ? 'warn' : 'bad');

function renderShot() {
  const r = app.shots[app.shots.length - 1];
  const g = $('s-grid');
  if (!r) { $('s-speed').textContent = '-'; $('s-elev').textContent = '-'; $('s-verr').textContent = 'no shots yet: press FIRE'; $('s-eerr').textContent = ''; g.innerHTML = ''; return; }
  if (r.jam) {
    $('s-speed').textContent = 'JAM'; $('s-elev').textContent = r.dud ? 'dud' : '-';
    $('s-verr').textContent = r.taken ? 'taken by the wheel, never left' : 'the flywheel never took it'; $('s-eerr').textContent = '';
    g.innerHTML = ''; return;
  }
  $('s-speed').textContent = fmt(r.speed, 2); $('s-elev').textContent = fmt(r.elevation, 1);
  const ve = r.speed_err != null ? 100 * r.speed_err : null, ee = r.elev_err;
  $('s-verr').innerHTML = r.target ? `err <span class="${errClass(ve, 1, 3)}">${sgn(ve, 2)} %</span> vs ${fmt(r.target.speed, 2)}` : '<span class="dim">no target</span>';
  $('s-eerr').innerHTML = r.target ? `err <span class="${errClass(ee, 0.5, 1.5)}">${sgn(ee, 2)} deg</span> vs ${fmt(r.target.elevation, 1)}` : '';
  const items = [
    ['droop', `${fmt(100 * r.droop, 1)} %`], ['recovery', r.recovery_s != null ? `${fmt(r.recovery_s, 2)} s` : '...'],
    ['squeeze tread', `${fmt(r.squeeze_tread_mm, 2)} mm`], ['squeeze hood', `${fmt(r.squeeze_hood_mm, 2)} mm`],
    ['force tread', `${fmt(r.force_tread_n, 0)} N`], ['force hood', `${fmt(r.force_hood_n, 0)} N`],
    ['contact', `${fmt(r.contact_ms, 1)} ms`], ['slip', `${fmt(100 * r.slip, 1)} %`],
    ['spin', `${sgn(r.spin, 0)} rad/s`], ['energy', `${fmt(r.energy_j, 3)} J`],
    ['azimuth', `${sgn(r.azimuth, 2)} deg`], ['motor peak', `${fmt(r.motor_current_peak_a, 2)} A`],
    ['battery min', `${fmt(r.battery_min_v, 2)} V`], ['feeder peak', `${fmt(r.feeder_current_peak_a, 2)} A`],
    ['wheel / hood', `${fmt(r.rpm_target, 0)} rpm ${sgn(r.arm_deg, 2)}`], ['peak force', `${fmt(r.peak_force_n, 0)} N`]];
  if (r.ball_draw) items.push(['ball', `d ${sgn(100 * r.ball_draw.diameter, 2)} % m ${sgn(100 * r.ball_draw.mass, 1)} %`]);
  g.innerHTML = items.map(([k, v]) => `<div title="${TIPS[k] || ''}"><span>${k}</span><b>${v}</b></div>`).join('');
}

function renderLog() {
  const rows = app.shots.slice(-60).reverse().map((r) => {
    const t = r.target || {};
    const ve = r.speed_err != null ? 100 * r.speed_err : null;
    return `<tr><td>${r.n}</td><td class="${r.type}">${r.type.slice(0, 3).toUpperCase()}</td><td>${fmt(t.speed, 2)}</td>` +
      `<td>${r.jam ? 'JAM' : fmt(r.speed, 2)}</td><td class="${errClass(ve, 1, 3)}">${r.jam || ve == null ? '' : sgn(ve, 2) + '%'}</td>` +
      `<td>${fmt(t.elevation, 1)}</td><td>${r.jam ? '' : fmt(r.elevation, 1)}</td><td class="${errClass(r.elev_err, 0.5, 1.5)}">${r.jam || r.elev_err == null ? '' : sgn(r.elev_err, 2)}</td>` +
      `<td>${r.interval ? fmt(r.interval, 2) : '-'}</td><td>${r.recovery_s != null ? fmt(r.recovery_s, 2) : '-'}</td></tr>`;
  });
  $('log').querySelector('tbody').innerHTML = rows.join('');
  if (app.shots.length) renderShot();
}

function renderStats() {
  const out = [];
  for (const bt of ['pollen', 'nectar']) {
    const S = app.shots.filter((r) => r.type === bt && r.variant === app.variant.id);
    if (!S.length) continue;
    const ok = S.filter((r) => !r.jam && r.speed_err != null);
    const ev = ok.map((r) => 100 * r.speed_err), ee = ok.map((r) => r.elev_err);
    const rms = (a) => (a.length ? Math.sqrt(a.reduce((x, y) => x + y * y, 0) / a.length) : NaN);
    const mx = (a) => (a.length ? Math.max(...a.map(Math.abs)) : NaN);
    const iv = S.filter((r) => r.interval).map((r) => r.interval);
    const rate = iv.length ? 1 / (iv.reduce((a, b) => a + b, 0) / iv.length) : null;
    out.push(`<div class="${bt}">${bt.toUpperCase().padEnd(6)} ${ok.length}/${S.length} launched  speed rms ${fmt(rms(ev), 2)}% max ${fmt(mx(ev), 2)}%  ` +
      `angle rms ${fmt(rms(ee), 2)} max ${fmt(mx(ee), 2)} deg${rate ? `  ${fmt(rate, 2)} shots/s` : ''}</div>`);
  }
  $('stats').innerHTML = out.join('') || '<span class="dim">no shots on this variant yet</span>';
}

function calInfo() {
  const c = app.map?.cal;
  const v = mapKey();
  if (!app.map && !springCalibrated()) $('calinfo').textContent = 'No calibration for this spring: DIRECT mode only. Recalibrate to measure one here (about 1-3 min), or pick a spring marked (cal).';
  else if (!app.map) $('calinfo').textContent = 'No calibration for this variant: DIRECT mode only. Recalibrate to measure one here (about 1-3 min).';
  else if (app.maps[v]) $('calinfo').textContent = `Measured in this browser (${c.pollen.n + (c.nectar?.n ?? 0)} shots, ${fmt(c.wall_s, 0)} s): natural bicubic interpolation through the grid means. Squeezes ${fmt(c.settings?.squeeze?.pollen, 1)} / ${fmt(c.settings?.squeeze?.nectar, 1)} mm, feeder ${fmt(c.settings?.feeder_u, 2)}.`;
  else if (!c.pollen.spline_v) $('calinfo').textContent = `Measured calibration (${c.source}): grid means, ${c.pollen.n ?? '?'} + ${c.nectar?.n ?? '-'} shots, interpolated. Valid for the design's squeeze settings.`;
  else $('calinfo').textContent = `From the Python calibration (${c.source}): the same smoothing splines as shooter/calibrate.py, ${c.pollen.n ?? '?'} + ${c.nectar?.n ?? '-'} shots. Valid for the design's squeeze settings.`;
  $('calDownload').hidden = !app.maps[v];
}

// ------------------------------------------------------------------ recalibration (Web Worker)
function recalibrate() {
  if (app.worker) return;
  const s = app.s;
  const w = app.worker = new Worker(new URL('./recal_worker.js', import.meta.url), { type: 'module' });
  $('calprog').hidden = false; $('recalStop').hidden = false; $('recal').disabled = true;
  const bar = $('calprog').firstElementChild; bar.style.width = '0%';
  $('calinfo').textContent = 'Starting a second MuJoCo for the measurement...';
  const vid = mapKey();
  w.onmessage = (ev) => {
    const d = ev.data;
    if (d.progress) {
      const [i, n, t] = d.progress; bar.style.width = `${(100 * i / n).toFixed(1)}%`;
      $('calinfo').textContent = `Measuring the grid: shot ${i} / ${n}, ${fmt(t, 0)} s, about ${fmt(t / i * (n - i), 0)} s left`;
    } else if (d.done) {
      app.maps[vid] = new CalMap(d.done, 'interp');
      if (mapKey() === vid) { app.map = app.maps[vid]; app._cmdKey = null; }
      endRecal(); calInfo(); syncUi();
    } else if (d.error || d.stopped) {
      endRecal(); calInfo();
      if (d.error) { $('calinfo').textContent = 'Recalibration failed: ' + d.error.split('\n')[0]; console.error(d.error); }
    }
  };
  w.postMessage({ base: app.base, settings: { squeeze: { pollen: s.sq_pollen, nectar: s.sq_nectar }, feeder_u: s.feeder_u, per: 2, seed: 100, loop: s.loop ?? undefined, spring: s.spring ?? undefined } });
}
function endRecal() {
  if (app.worker) app.worker.terminate();
  app.worker = null; $('calprog').hidden = true; $('recalStop').hidden = true; $('recal').disabled = false;
}

// ------------------------------------------------------------------ wiring
function setCad(on) {
  app.s.cad = !!on; app.view.setCad(app.s.cad);
  const b = $('cadbtn'); if (b) b.classList.toggle('on', app.s.cad);
}

function setView(i) {
  app.s.view = ((i % VIEWS.length) + VIEWS.length) % VIEWS.length;
  const [, az, el, dist, look] = VIEWS[app.s.view];
  const h = app.manifest ? app.manifest.design.height_m : 0.3, V = app.manifest?.view;   // a variant may aim the presets (the v2 feed: between cell and wheel)
  app.view.setView({ az, el, dist: (look ? dist : dist * (V?.dist_scale ?? 1)) / (app.zoom || 1), lookat: look || V?.lookat || [0, -0.03, h - 0.04] });
  syncUi();
}

function wireUi() {
  const s = app.s;
  try { if (localStorage.getItem('shooterHintSeen')) $('hint').classList.add('gone'); } catch (e) { /* private mode */ }
  window.addEventListener('pointerdown', hideHint, { once: true });
  document.querySelectorAll('[data-ball]').forEach((b) => { b.onclick = () => { s.ball = b.dataset.ball; app._cmdKey = null; syncUi(); }; });
  document.querySelectorAll('[data-mode]').forEach((b) => { b.onclick = () => { s.mode = b.dataset.mode; syncUi(); }; });
  $('fire').onclick = fireOne;
  $('burst').onclick = () => { if (app.manifest?.controller.robot_burst) startRobotBurst(); else app.queue += s.burst; };
  $('mixed').onclick = startMixed;
  $('fl-on').onclick = () => { app.s.flower = !app.s.flower; if (app.s.flower) setView(VIEWS.findIndex((v) => v[0] === 'FLOWER')); flowerApply(); };
  $('fl-deploy').onclick = () => { app.s.deploy = true; flowerApply(); };
  $('fl-stow').onclick = () => { app.s.deploy = false; flowerApply(); };
  $('fl-lobP').onclick = () => flowerLob('pollen');
  $('fl-lobN').onclick = () => flowerLob('nectar');
  for (const [k, bt] of [['fl-lobP', 'pollen'], ['fl-lobN', 'nectar']])
    $(k).title = `Lob a ${bt.toUpperCase()} into the FLOWER: ${LOB.rpm} rpm, hood servo ${LOB.servo[bt]} deg (DIRECT), a low arc onto the back of the funnel`;
  $('auto').onclick = () => { s.auto = !s.auto; syncUi(); };
  $('stop').onclick = () => { app.queue = 0; s.auto = false; app.mixed = null; app.rburst = null; syncUi(); };
  $('pause').onclick = () => { s.paused = !s.paused; syncUi(); };
  $('resetStats').onclick = () => { app.shots = []; app.shotDirty = app.logDirty = true; };
  $('resetSim').onclick = () => { app.shooter.reset(); flowerApply(); app.view.clearTrails(); app.tracker = null; app.queue = 0; app.mixed = null; app.rburst = null; app.recov = null; app.strip.clear(); app.lastFeed = null; };
  $('jitter').onchange = () => { s.jitter = $('jitter').checked; };
  $('vary').onchange = () => { s.vary = $('vary').checked; apply(); };
  $('collision').onchange = () => { s.collision = $('collision').checked; app.view.setShowCollision(s.collision); };
  $('variant').onchange = () => loadVariant($('variant').value).catch(fail);
  $('loop').onchange = () => setLoop($('loop').value).catch(fail);
  $('spring').onchange = () => setSpring($('spring').value).catch(fail);
  $('recal').onclick = recalibrate;
  $('recalStop').onclick = () => { endRecal(); calInfo(); };
  $('calDownload').onclick = () => {
    const c = app.maps[mapKey()]?.cal; if (!c) return;
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([JSON.stringify(c)], { type: 'application/json' }));
    a.download = `calibration_${app.variant.id}_browser.json`; a.click();
  };
  $('aboutBtn').onclick = () => { $('about').hidden = false; };
  $('aboutClose').onclick = () => { $('about').hidden = true; };
  $('about').onclick = (e) => { if (e.target.id === 'about') $('about').hidden = true; };
  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'SELECT' || (e.target.tagName === 'INPUT' && e.target.type !== 'range' && e.target.type !== 'checkbox')) return;
    const k = e.key.toLowerCase();
    if (k === ' ') { e.preventDefault(); fireOne(); }
    else if (k === 'b') { if (app.manifest?.controller.robot_burst) startRobotBurst(); else app.queue += s.burst; }
    else if (k === 'x') startMixed();
    else if (k === 'a') s.auto = !s.auto;
    else if (k === 'r') { app.shots = []; app.shotDirty = app.logDirty = true; }
    else if (k === '1') s.ball = 'pollen';
    else if (k === '2' && app.ballTypes.includes('nectar')) s.ball = 'nectar';
    else if (k === 'm' && app.map) s.mode = s.mode === 'target' ? 'direct' : 'target';
    else if (k === 'v') setView(s.view + 1);
    else if (k === 'l') setCad(!s.cad);
    else if (k === 'p') s.paused = !s.paused;
    else if (k === 'escape') $('about').hidden = true;
    else if (e.key.startsWith('Arrow')) {
      if (e.target.type === 'range') return;
      e.preventDefault();
      const up = e.key === 'ArrowUp' ? 1 : e.key === 'ArrowDown' ? -1 : 0, rt = e.key === 'ArrowRight' ? 1 : e.key === 'ArrowLeft' ? -1 : 0;
      const T = app.manifest.design.angle_travel_deg;
      if (s.mode === 'target') { s.speed = Math.round(Math.min(9.5, Math.max(3.5, s.speed + 0.05 * up)) * 100) / 100; s.elev = Math.min(88, Math.max(50, s.elev + 0.5 * rt)); applyLimits(); }
      else { s.rpm = Math.min(4400, Math.max(1600, s.rpm + 25 * up)); s.arm = Math.min(T, Math.max(-T, s.arm + 0.25 * rt)); }
    } else return;
    syncUi();
  });
}

// ------------------------------------------------------------------ the FLOWER funnel (manifest.funnel / flower / robot: tools/v5_funnel.py)
/** Place the FLOWER (a mocap: parked away unless FLOWER is on), show the team robot (its glb, loaded once), command the swing servo. */
function flowerApply() {
  const M = app.manifest, F = M?.flower, B = app.shooter, sim = app.sim;
  $('flowerSec').hidden = !F;
  document.querySelectorAll('#views button').forEach((b) => { if (b.textContent === 'FLOWER') b.style.display = F ? '' : 'none'; });   // no funnel: no FLOWER view
  if (app.robotObj) app.robotObj.visible = !!(F && app.s.flower);
  if (!F) return;
  const mid = sim.m.body_mocapid[sim.bodyId(F.body)], on = app.s.flower;
  sim.mocap_pos.set(on ? [0, F.axis_p_mm / 1000, 0] : F.park, 3 * mid); sim.mocap_quat.set(F.quat, 4 * mid);
  B.keepZone = on ? { x: 0, y: F.axis_p_mm / 1000, r: 0.13, top: 0.75, bottom: 0.065 } : null;   // in / on the FLOWER: kept; at its bottom: parked (despawned)
  if (on && !app.robotObj && M.robot?.file && !app._robotLoading) {
    app._robotLoading = true;
    new GLTFLoader().load(new URL(M.robot.file, app.base).href, (g) => {
      const o = app.robotObj = g.scene; o.scale.setScalar(M.robot.scale); o.rotation.z = M.robot.rot_z_deg * Math.PI / 180;
      o.position.set(...M.robot.pos); o.traverse((x) => { if (x.isMesh) { x.castShadow = false; x.receiveShadow = true; } });
      app.view.scene.add(o); o.visible = !!app.s.flower;
    }, undefined, (e) => console.warn('robot.glb', e));
  }
  const S = B.servos.S.swing; if (S) { S.creep = { zone: 15 * Math.PI / 180, v: 40 * Math.PI / 180, tol: 0.5 * Math.PI / 180 }; B.servos.set('swing', app.s.deploy ? 0 : S.init); }
  ['fl-on', 'fl-deploy', 'fl-stow'].forEach((k, i) => $(k).classList.toggle('on', i === 0 ? on : i === 1 ? app.s.deploy : !app.s.deploy));
}
// THE lob preset (the LOB buttons, and the demo video's FLOWER shot through flowerLob). Re-picked 2026-11-25 (Ben: the lobs must hit the
// back of the funnel, not need a tiny shot error) with tools/flower_lob_trials.mjs, 30 lobs per ball per setting, jitter + ball variation,
// paired seeds: 1000 rpm, POLLEN 17 / NECTAR 200 = a low arc whose apex (645 / 651 mm) is at the funnel's back plate (first touch 30/30,
// 48-51 mm past the FLOWER's axis, 633-644 high); IN 30/30 each ball with the hood 2 deg low, on, 2 deg high; 0 jams. The 11-24 preset
// 1100 / 25 / 206 dropped straight in, never touching the funnel: 30/30 on, but POLLEN 18 / 7 of 30 and NECTAR 17 / 0 of 30 at -2 / +2 deg.
const LOB = { rpm: 1000, servo: { pollen: 17, nectar: 200 } };
function flowerLob(bt) {
  const B = app.shooter; if (!B?.chain) return;
  app.s.ball = bt; app.s.mode = 'direct'; app.s.rpm = LOB.rpm;
  app.s.arm = LOB.servo[bt] - B.chain.theta0[bt];
  if (!app.s.flower) { app.s.flower = true; app.s.deploy = true; setView(VIEWS.findIndex((v) => v[0] === 'FLOWER')); }
  apply(); flowerApply(); syncUi(); fireOne();
}
function flowerLive() {
  const M = app.manifest, F = M?.flower, B = app.shooter, sim = app.sim;
  if (!F || !B?.servos.S.swing) return;
  const S = B.servos.S.swing, fq = sim.qpos[sim.qadr(M.funnel.slide_joint)];
  // landed on the FLOWER before the 0 deg stop: back the command off 0.2 deg at a time until the hold torque is under 25 % of stall
  // (the robot code commands the calibrated landing angle; this finds it), so the servo rests the funnel on the FLOWER, not pushes it
  if (app.s.deploy && Math.abs(S.w) < 0.02 && Math.abs(S.tau) > 0.25 * S.tq.stall && S.cmd < 0.2 && S.tgt < S.cmd + 0.01) S.tgt = S.cmd + 0.2 * Math.PI / 180;
  let nP = 0, nN = 0;
  if (app.s.flower) for (const b of B.balls) {
    const x = sim.xpos[3 * b.body], y = sim.xpos[3 * b.body + 1] - F.axis_p_mm / 1000, z = sim.xpos[3 * b.body + 2];
    if (Math.hypot(x, y) < F.tube_r && z < F.top && z > 0) { if (b.type === 'nectar') nN++; else nP++; }
  }
  $('fl-live').textContent = `swing ${fmt(S.cmd * 180 / Math.PI, 1)} deg, slides ${fmt(fq * 1000, 0)} mm, servo ${sgn(S.tau, 2)} N m` +
    (app.s.flower ? `   |   in the FLOWER: ${nP} POLLEN, ${nN} NECTAR` : '');
}

function fail(e) { $('loadmsg').textContent = 'ERROR: ' + (e?.message || e); $('loading').classList.remove('hide'); console.error(e); }
boot().catch(fail);
