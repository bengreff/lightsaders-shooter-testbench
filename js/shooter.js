// The shooter on the bench, port of sim/mechanism/shooter/bench.py (ShooterBench + ShotTracker) on top of Sim.
//
// Per physics step, in bench.py's order: the hub's velocity loop (on the motor's encoder), the motor's electrical model
// (battery sag, back-EMF), the feeder's motor, the servo slew (angle servo with the vendor's deadband), the air law,
// then mj_step; after the step the shot trackers. A shot (entry stage): a parked ball is placed AT REST between the
// side rollers (on the arm, rotated with it), the rollers opened to that ball's size, the feeder run at duty feeder_u;
// the feeder brakes when the FLYWHEEL touches the ball. The exit is the ball's state at its LAST contact with the
// shooter. JAM: not taken by the tread within take_s, still touching after 1.0 s, or leaving under 2 m/s.
// Older exports (no feeder) inject at the hood's mouth or on the feed column, moving.
// The Lightsaders v2 feed (manifest.controller.v10, shooter/v10.py V10Bench): the ball is seated in the carousel cell's
// bowl, the servo crank swings the lift arm's stop from retracted to engaged (V10Lift), the lift motor's electrical model
// drives the rubber lift wheel, which rolls the ball up the spine into the throat wheel and the flywheel.

import { Hub, Motor } from './hub.js';
import { Feeder } from './feeder.js';
import { Air } from './air.js';
import * as DS from './design.js';
import { NumpyRNG } from './nprandom.js';

const deg = (r) => r * 180 / Math.PI, rad = (d) => d * Math.PI / 180;
/** Quaternions (w, x, y, z), MuJoCo's order: product a b, and v rotated by q. */
const qmul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const qrot = (q, v) => { const p = qmul(qmul(q, [0, v[0], v[1], v[2]]), [q[0], -q[1], -q[2], -q[3]]); return [p[1], p[2], p[3]]; };

/** bench.py BALL_SPREAD (older exports carry none in manifest.controller.ball_spread): per property (sigma, bound) as
 *  fractions of the nominal value; a truncated normal per shot. */
export const BALL_SPREAD = { diameter: [0.0053, 0.02], mass: [0.015, 0.045], stiffness: [0.10, 0.25], cor: [0.02, 0.05] };

/** bench.py trunc_normal: redraw until |x| <= bound. */
export function truncNormal(r, sigma, bound) {
  for (;;) { const x = r.normal(0.0, sigma); if (Math.abs(x) <= bound) return x; }
}

/** Seeded uniform PRNG (mulberry32): the JS jitter is reproducible, but NOT numpy's stream. */
export function rng(seed) {
  let a = seed >>> 0;
  const next = () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  return { uniform: (lo, hi) => lo + (hi - lo) * next() };
}

/** numpy's Generator.uniform(lo, hi) on default_rng(seed): lo + (hi - lo) * random(). */
export function numpyUniform(seed) {
  const r = new NumpyRNG(seed);
  return { uniform: (lo, hi) => lo + (hi - lo) * r.random() };
}

/** Servo slew at the vendor's no-load speed toward the target; a servo with a deadband ignores a target change smaller
 *  than it (bench.py servos(): the angle servo, 0.6 deg at the servo = deadband/ratio at the hood). */
export class Servos {
  constructor(spec) { this.spec = spec; }
  onLoad(sim) {
    this.S = {};
    for (const [k, s] of Object.entries(this.spec)) {
      this.S[k] = { aid: sim.actuatorId(s.actuator), qadr: sim.qadr(s.joint), vadr: sim.vadr(s.joint), speed: s.speed,
        deadband: s.deadband || 0, rigid: !!s.rigid, tgt: s.init ?? 0, cmd: s.init ?? 0, held: undefined, model: s.model || null, w: 0, tau: 0, Iprev: null,
        tq: s.torque_model || null, init: s.init ?? 0 };
    }
  }
  set(k, target) { this.S[k].tgt = target; }
  /** The servo model's load at hood angle th (rad): [gravity torque the servo must supply (N m, + against +th), inertia (kg m2)],
   *  each body picked up by its lost motion (slope dphi/dth of its knots). */
  static load(M, th) {
    let tg = 0, I = M.J * M.ratio * M.ratio;
    const x = th * 180 / Math.PI;
    for (const b of M.bodies) {
      const K = b.knots_deg; let i = 1; while (i < K.length - 1 && x > K[i][0]) i++;
      const sl = (K[i][1] - K[i - 1][1]) / (K[i][0] - K[i - 1][0]);
      if (!(Math.abs(sl) > 1e-9) || x < K[0][0]) continue;          // on its stop: its weight goes into the stop
      const phi = K[i - 1][1] + (Math.min(x, K[i][0]) - K[i - 1][0]) * sl;
      tg += b.mass * 9.81 * b.r * Math.cos((b.psi_deg - phi) * Math.PI / 180) * sl; I += b.I * sl * sl;
    }
    return [tg, I];
  }
  /** Hood angle (rad) to command so the loaded servo comes to rest about th: the weight's steady sag at that angle is added
   *  (as the robot's calibration table absorbs it); the dead zone stays: the servo stops anywhere within db of the command. */
  static commandFor(M, th) {
    const [tg] = Servos.load(M, th);
    return th + tg / M.ratio / M.stall * M.e_sat / M.ratio;
  }
  /** Settle band (rad, hood) of a modelled servo: its dead zone plus 0.1 deg. */
  static settleTol(M) { return M.db / M.ratio + 0.1 * Math.PI / 180; }
  /** One step of the modelled servo: DC motor behind its P+D loop (dead zone db), through the gear, the parts' weight and inertia. */
  static stepModel(M, st, dt) {
    const r = M.ratio;
    let e = (st.goal - st.th) * r; e = Math.sign(e) * Math.max(Math.abs(e) - M.db, 0);
    const ws = st.w * r, V = Math.max(-1, Math.min(1, (e - M.Td * ws) / M.e_sat));
    const tau = M.stall * (V - ws / M.w0);
    const [tg, I] = Servos.load(M, st.th);
    if (st.Iprev !== null && I > st.Iprev * 1.0001) st.w *= st.Iprev / I;   // a part picked up: plastic impact, momentum kept
    st.Iprev = I;
    st.w += (tau * r - tg) / I * dt; st.th += st.w * dt; st.tau = tau;
  }
  /** The robot's setpoint for a modelled servo, one step. The servo has no position feedback and lags a moving setpoint, so a
   *  slow zone is stop-and-creep: on the way DOWN through a zone [lo, hi] (where the POLLEN lower half lands on its stops and the
   *  latch re-engages) the setpoint goes to hi, then creeps through at v_slow, then on to the target (the robot times the same
   *  sequence from its calibrated move; here the hood's angle triggers it). No profile, or no zone crossed: the setpoint = the target. */
  static stepSetpoint(M, st, tgt, dt) {
    const P = M.profile;
    if (P && P.on && P.gates) { Servos.stepGates(P.gates, M, st, tgt, dt); return; }
    if (!P || !P.on) { st.sp = tgt; return; }
    const tol = 1.5 * Math.PI / 180;
    for (const [lo, hi] of P.zones_down || []) {
      if (!(tgt < lo && st.th > lo + tol)) continue;                 // this move does not land the hood through this zone
      if (st.th > hi + tol) { st.sp = hi; return; }                  // full speed to the zone's top
      st.sp = Math.max(Math.min(st.sp, hi) - P.v_slow * dt, lo - 2 * tol); return;   // creep down through it
    }
    st.sp = tgt;
  }
  /** 2026-12-07 (turret v5 durable, struct/switch_opt.py): the setpoint as a trapezoid through SPEED GATES, the robot's switching
   *  profile optimised to settle as fast as possible within the parts' load limits: arrive at the lower half's pickup (lf, going up)
   *  at v1 and at the NECTAR tooth's pickup (nf) at v2, decelerating at a_app; inside the NECTAR zone |acceleration| <= a3 so the tooth
   *  rides the pin on gravity; arrive at the NECTAR landing (nf, going down) at v4 and the lower half's landing (lf) at v5; elsewhere
   *  the servo's full speed (a_free). G: {v1, v2, a_app, a3, v4, v5, lf, nf, a_free} (rad, rad/s, rad/s2, hood angle). */
  static stepGates(G, M, st, tgt, dt) {
    let sp = st.sp ?? st.th, v = st.spv ?? 0;
    const dir = Math.sign(tgt - sp);
    if (dir === 0 || Math.abs(tgt - sp) < 1e-9) { st.sp = tgt; st.spv = 0; st.spdir = 0; return; }
    if (st.spdir !== dir) v = 0;                                   // a new move (or a reversal) starts from rest
    const LF = G.lf, NF = G.nf, z = 0.5 * Math.PI / 180, vmax = M.w0 / M.ratio, aFree = G.a_free ?? 400;
    const inNZ = sp > NF - z;
    let va = Math.sqrt(2 * (tgt > NF - z ? G.a3 : G.a_app) * Math.abs(tgt - sp));
    if (dir > 0) {
      if (sp < LF && tgt > LF) va = Math.min(va, Math.sqrt(G.v1 * G.v1 + 2 * G.a_app * (LF - sp)));
      if (sp < NF && tgt > NF) va = Math.min(va, Math.sqrt(G.v2 * G.v2 + 2 * G.a_app * (NF - sp)));
    } else {
      if (sp > NF && tgt < NF) va = Math.min(va, Math.sqrt(G.v4 * G.v4 + 2 * G.a3 * (sp - NF)));
      if (sp > LF && tgt < LF) va = Math.min(va, Math.sqrt(G.v5 * G.v5 + 2 * G.a_app * (sp - LF)));
    }
    va = Math.min(va, vmax);
    const acc = inNZ ? G.a3 : aFree, dec = inNZ ? G.a3 : Math.max(G.a_app, aFree);
    v = Math.max(0, Math.min(v + acc * dt, Math.max(v - dec * dt, va)));
    sp += dir * v * dt;
    if ((tgt - sp) * dir <= 0) { sp = tgt; v = 0; }
    st.sp = sp; st.spv = v; st.spdir = dir;
  }
  /** Seconds until servo k comes to rest within tol (rad) of its target, by running its model ahead (no model: slew time). */
  eta(k, tol, max_s = 1.5) {
    const s = this.S[k];
    if (!s.model) return Math.abs(s.tgt - s.cmd) / s.speed;
    tol = tol ?? Servos.settleTol(s.model);
    const st = { sp: s.sp ?? s.cmd, spv: s.spv, spdir: s.spdir, goal: 0, th: s.cmd, w: s.w, Iprev: s.Iprev, tau: 0 }, dt = 5e-4;
    let t = 0;
    while (t < max_s && !(Math.abs(st.th - s.tgt) < tol && Math.abs(st.w) < 5 * Math.PI / 180)) {
      Servos.stepSetpoint(s.model, st, s.tgt, dt); st.goal = Servos.commandFor(s.model, st.sp); Servos.stepModel(s.model, st, dt); t += dt;
    }
    return t;
  }
  preStep(sim) {
    const dt = sim.timestep;
    for (const k in this.S) {
      const s = this.S[k];
      if (s.tq) {                                     // a torque servo (the FLOWER funnel's swing): DC motor behind its P+D loop, its torque
        const M = s.tq, th = sim.qpos[s.qadr], w = sim.qvel[s.vadr];   // goes into MuJoCo (gear = ratio): gravity, the rod, ball hits all load it
        let goal = s.tgt; const C = s.creep;           // slow approach at BOTH ends (onto the FLOWER, onto the stow posts): full speed to C.zone
        if (s.spTgt !== s.tgt) { s.sp = undefined; s.spTgt = s.tgt; }   // from the target, then the setpoint creeps at C.v (a full-speed stop
        if (C && Math.abs(th - s.tgt) > C.tol) {       // loads the slides to ~340 N in the sim; at 40 deg/s ~41 N)
          const dir = Math.sign(s.tgt - th), edge = s.tgt - dir * C.zone;
          if (s.sp === undefined) s.sp = Math.abs(th - s.tgt) > C.zone ? edge : th;
          if (dir * (th - edge) > -C.tol) s.sp = dir < 0 ? Math.max(s.tgt, s.sp - C.v * sim.timestep) : Math.min(s.tgt, s.sp + C.v * sim.timestep);
          goal = s.sp;
        }
        let e = (goal - th) * M.ratio; e = Math.sign(e) * Math.max(Math.abs(e) - M.db, 0);
        const ws = w * M.ratio, V = Math.max(-1, Math.min(1, (e - M.Td * ws) / M.e_sat));
        s.tau = M.stall * (V - ws / M.w0); s.cmd = th; s.w = w;
        sim.ctrlv[s.aid] = s.tau;
        continue;
      }
      if (s.model) {                                  // the modelled servo (v5 hood): its motion from torque, not a slew
        const st = { sp: s.sp ?? s.cmd, spv: s.spv, spdir: s.spdir, goal: 0, th: s.cmd, w: s.w, Iprev: s.Iprev, tau: s.tau };
        Servos.stepSetpoint(s.model, st, s.tgt, dt); st.goal = Servos.commandFor(s.model, st.sp);
        Servos.stepModel(s.model, st, dt);
        s.sp = st.sp; s.spv = st.spv; s.spdir = st.spdir; s.cmd = st.th; s.w = st.w; s.Iprev = st.Iprev; s.tau = st.tau;
        sim.ctrlv[s.aid] = s.cmd;
        if (s.rigid) { sim.qpos[s.qadr] = s.cmd; sim.qvel[s.vadr] = s.w; }
        continue;
      }
      let tgt = s.tgt;
      if (s.deadband > 0) {
        if (s.held === undefined || Math.abs(tgt - s.held) > s.deadband) s.held = tgt;
        tgt = s.held;
      }
      const e = tgt - s.cmd, mx = s.speed * dt;
      const v = Math.max(-mx, Math.min(mx, e));
      s.cmd += v;
      sim.ctrlv[s.aid] = s.cmd;
      if (s.rigid) { sim.qpos[s.qadr] = s.cmd; sim.qvel[s.vadr] = v / dt; }   // held statically at the command: the ball never moves it
    }
  }
}

/** Turret v5 (export_topspin.py V5): ONE servo turns the POLLEN top half (joint `arm`) about the flywheel axle; the POLLEN
 *  lower half and the NECTAR central tooth follow it through lost motion (piecewise-linear maps of the servo angle, deg ->
 *  deg), held rigid like the servo. Runs after Servos.preStep (the hook order). */
export class V5Chain {
  constructor(spec) { this.spec = spec; this.theta0 = spec.theta0_deg; }
  onLoad(sim) {
    this.qa = sim.qadr(this.spec.servo_joint);
    this.F = this.spec.followers.map((f) => ({ q: sim.qadr(f.joint), v: sim.vadr(f.joint), k: f.knots_deg.map(([a, b]) => [rad(a), rad(b)]) }));
  }
  static map(K, x) {
    if (x <= K[0][0]) return K[0][1];
    for (let i = 1; i < K.length; i++) if (x <= K[i][0]) return K[i - 1][1] + (x - K[i - 1][0]) / (K[i][0] - K[i - 1][0]) * (K[i][1] - K[i - 1][1]);
    return K[K.length - 1][1];
  }
  place(sim) { const th = sim.qpos[this.qa]; for (const f of this.F) { sim.qpos[f.q] = f.last = V5Chain.map(f.k, th); sim.qvel[f.v] = 0; } }
  /** each follower at its map value, moving at the map's own rate (its change since the last step). Before 2026-11-25 the rate was taken
   *  from the follower's integrated position, so whatever the last step of a move left (the lower half landing on its stop at ~350 deg/s)
   *  came back every step with the sign flipped: after every hood swing the POLLEN lower half chattered at +-4.4 rad/s (+-0.025 deg) and
   *  the NECTAR central tooth at +-1.1 rad/s for good, and a POLLEN fed onto that chattering entry jammed 12 of 30 times at 1000 rpm. */
  preStep(sim) {
    const th = sim.qpos[this.qa], dt = sim.timestep;
    for (const f of this.F) { const q = V5Chain.map(f.k, th); sim.qvel[f.v] = (q - (f.last ?? q)) / dt; sim.qpos[f.q] = f.last = q; }
  }
}

/** The passive turret's abstract spring (2026-11-18, controller.passive_hood.law): the force pushing the sprung hood back onto its
 *  POLLEN seat along its slide, as a law of the hood's travel x (m, + = away from the seat), applied every step on the slide's dof
 *  (MuJoCo's own joint spring / damping / friction are zeroed when a law is present; the seat and the outer stop stay the joint's
 *  limits). Options (law.options[name], the page's spring selector):
 *    linear     F = f0 + k x                                    (preload f0_n at the seat, rate k_n_per_mm)
 *    constant   F = f0                                          (a near-constant-force spring: k ~ 0)
 *    two_stage  F = f0 -> f1 linearly over the first x1, then f1 + k2 (x - x1)   (f1 < f0: a FALLING rate, a detent-like hold that lets go)
 *  plus, for every option: damping_ns_per_m (viscous, on the slide), friction_n (dry, MuJoCo frictionloss), stop_mm (the outer hard
 *  stop, <= the scene's slide range), mass_kg (the sprung moving mass). */
export class PassiveSpring {
  static force(L, x) {
    const mm = 1000 * Math.max(0, x);
    if (L.type === 'two_stage') {
      const x1 = Math.max(1e-6, L.x1_mm);
      return mm < x1 ? L.f0_n + (L.f1_n - L.f0_n) * mm / x1 : L.f1_n + (L.k2_n_per_mm ?? 0) * (mm - x1);
    }
    return L.f0_n + (L.type === 'constant' ? 0 : (L.k_n_per_mm ?? 0) * mm);
  }
  constructor(spec, init) {
    this.spec = spec; this.F = 0;
    if (init && typeof init === 'object') { this.name = init.name ?? 'custom'; this.L = { ...init }; }
    else { this.name = init && spec.law.options[init] ? init : spec.law.default; this.L = { ...spec.law.options[this.name] }; }
  }
  onLoad(sim) {
    const m = sim.m, j = sim.jointId(this.spec.joint);
    this.j = j; this.q = sim.qadr(this.spec.joint); this.v = sim.vadr(this.spec.joint);
    this.body = m.jnt_bodyid[j];
    this.range0 = m.jnt_range[2 * j + 1];          // the scene's slide range (the drawn NECTAR stop)
    this.mass_tips = this.spec.mass_extra_kg ?? 0.01;   // bodies riding on the slide (v4: the tips, 0.01 kg)
    m.jnt_stiffness[j] = 0; m.qpos_spring[this.q] = 0; m.dof_damping[this.v] = 0;
    this.apply(sim);
  }
  /** pick an option by name (or pass a law object) and write its mass / stop / friction into the model */
  set(sim, nameOrLaw) {
    if (typeof nameOrLaw === 'string') { this.name = nameOrLaw; this.L = { ...this.spec.law.options[nameOrLaw] }; }
    else { this.name = nameOrLaw.name ?? 'custom'; this.L = { ...nameOrLaw }; }
    this.apply(sim);
  }
  apply(sim) {
    const m = sim.m, L = this.L;
    if (L.mass_kg !== undefined) m.body_mass[this.body] = Math.max(1e-3, L.mass_kg - this.mass_tips);
    m.jnt_range[2 * this.j + 1] = L.stop_mm !== undefined ? Math.min(this.range0, L.stop_mm / 1000) : this.range0;
    m.dof_frictionloss[this.v] = L.friction_n ?? 0;
  }
  preStep(sim) {
    const x = sim.qpos[this.q], v = sim.qvel[this.v];
    this.F = PassiveSpring.force(this.L, x);
    sim.qfrc[this.v] = -this.F - (this.L.damping_ns_per_m ?? 0) * v;
  }
}

/** The robot's lift servo (bench.py lift_step): continuous rotation on the 6 V rail through its belt speed-up onto the
 *  lift wheel; the same straight torque-speed line as the motor, BRAKE when off. */
export class LiftServo {
  constructor(spec) { this.L = spec; this.u = 0; this.current = 0; }
  onLoad(sim) { this.v = sim.vadr(this.L.joint); this.aid = sim.actuatorId(this.L.actuator); }
  preStep(sim) {
    const L = this.L, om = sim.qvel[this.v] / L.up, band = 1e-6;
    const i = (this.u * L.V - L.Ke * om) / L.R; this.current = i;
    const tq = L.Kt * i - L.T_fric * (om > band ? 1 : om < -band ? -1 : 0);
    sim.ctrlv[this.aid] = tq / L.up;
  }
}

/** The v2 lift (shooter/v10.py V10Bench lift_step + set_arm_stop): the servo crank carries the arm's closing stop from
 *  retracted (q_ret) to engaged (0) as a cosine between its dead centres in t_engage; the flexure presses the arm onto
 *  that stop (the joint's spring, preloaded by `pre`). The lift motor (Yellow Jacket, 1:1 to the wheel) on the battery
 *  the flywheel motor sags: i = (u V - Ke w) / R, torque Kt i - T_fric sign(w) on the rotor joint. */
export class V10Lift {
  constructor(spec, shooter) { this.V = spec; this.B = shooter; this.u = 0; this.current = 0; this.engage_t0 = null; this.arm_stop = 0; this.press_n = 0; }
  onLoad(sim) {
    const V = this.V;
    this.jid = sim.jointId(V.arm_joint); this.j_larm = sim.qadr(V.arm_joint); this.v_larm = sim.vadr(V.arm_joint);
    this.j_lw = sim.qadr(V.wheel_joint); this.v_lw = sim.vadr(V.wheel_joint);
    this.j_rot = sim.qadr(V.motor.joint); this.v_rot = sim.vadr(V.motor.joint); this.aid = sim.actuatorId(V.motor.actuator);
    this.range0 = sim.m.jnt_range[2 * this.jid]; this.spring0 = sim.m.qpos_spring[this.j_larm];    // as compiled (engaged)
    // catch lift (9b): the motor's torque grounded (no reaction on the arm), a constant extra press down at the wheel, the
    // catch bracket drawn in / out
    this.gid = V.motor.ground_actuator ? sim.actuatorId(V.motor.ground_actuator) : -1;
    this.b_wheel = V.press_body ? sim.bodyId(V.press_body) : -1;
    this.j_catch = V.catch_joint ? sim.qadr(V.catch_joint) : -1; this.v_catch = V.catch_joint ? sim.vadr(V.catch_joint) : -1;
    this.u = 0; this.current = 0; this.engage_t0 = null; this.arm_stop = 0; this.caught = true;
  }
  /** set_arm_stop: the crank's link puts the arm's closing stop at q (rad); the flexure presses the arm onto it. */
  setArmStop(sim, q) {
    const m = sim.m; m.jnt_range[2 * this.jid] = q; m.qpos_spring[this.j_larm] = q - this.V.lift2.pre; this.arm_stop = q;
  }
  /** Back to the compiled stop (engaged), e.g. after a reset. */
  restore(sim) {
    const m = sim.m; m.jnt_range[2 * this.jid] = this.range0; m.qpos_spring[this.j_larm] = this.spring0;
    this.u = 0; this.current = 0; this.engage_t0 = null; this.arm_stop = 0; this.caught = true;
  }
  preStep(sim) {
    const V = this.V, L2 = V.lift2;
    if (L2 && L2.mode === 'catch' && !this.caught && sim.qpos[this.j_larm] > L2.q_ret + L2.rearm) {   // pushed above the catch: it engages
      this.setArmStop(sim, L2.q_ret); this.caught = true;
    }
    if (L2 && L2.mode === 'servo' && this.engage_t0 !== null) {       // the crank between its dead centres
      const f = Math.min(1.0, (sim.d.time - this.engage_t0) / L2.t_engage);
      this.setArmStop(sim, L2.q_ret * 0.5 * (1.0 + Math.cos(Math.PI * f)));
      if (f >= 1.0) this.engage_t0 = null;
    }
    const M = V.motor, om = sim.qvel[this.v_rot], band = 1e-6;          // = bench.py FRICTION_BAND
    const i = (this.u * this.B.v_batt - M.Ke * om) / M.R; this.current = i;
    const tq = M.Kt * i - M.T_fric * (om > band ? 1.0 : om < -band ? -1.0 : 0.0);
    sim.ctrlv[this.aid] = tq;
    if (this.gid >= 0) sim.ctrlv[this.gid] = tq;                      // grounded motor: the arm feels none of it
    if (this.b_wheel >= 0) sim.xfrc[6 * this.b_wheel + 2] = -this.press_n;
    if (this.j_catch >= 0) { sim.qpos[this.j_catch] = this.caught ? 0 : V.catch_travel; sim.qvel[this.v_catch] = 0; }
  }
}

/** The turret v3 hood on its real mechanism (manifest.controller.hood_mech, written by tools/export_v3_mech_scene.py): the model
 *  of tools/turret_v3_mech.py (Rig.run), step for step. The hood is a free planar body (2 slides, no rotation) guided only by its
 *  rollers' contacts in the hook slots; the crank and the servo pinion are hinges. Per step: the link as a massless spring along
 *  the knee - hood pin line (compression and tension, damped), the 52/34 mesh as a spring with the backlash dead band, both as
 *  applied forces; the link pins' and the teeth's friction as the crank's dry friction (MuJoCo friction rows, set from this step's
 *  loads); the 25-2 Torque servo as a DC motor behind its P+D position loop: torque = stall x (clip((e - Td w) / e_sat, -1, 1) -
 *  w / w0), dead zone db. OFF: no motor torque, only the gearbox's backdrive friction. */
export class HoodMech {
  constructor(spec) {
    this.H = spec; this.end = 'pollen'; this.cmd = spec.cmd.pollen; this.on = true;
    this.tau = 0; this.f_link = 0; this.F_mesh = 0;
  }
  onLoad(sim) {
    const J = this.H.joints;
    this.iy = sim.qadr(J.y); this.iz = sim.qadr(J.z); this.ic = sim.qadr(J.crank); this.ip = sim.qadr(J.pinion);
    this.vy = sim.vadr(J.y); this.vz = sim.vadr(J.z); this.vc = sim.vadr(J.crank); this.vp = sim.vadr(J.pinion);
    this.fl = sim.m.dof_frictionloss;
    this.b_link = this.H.link_body ? sim.m.body_mocapid[sim.bodyId(this.H.link_body)] : -1;
  }
  /** The hood seated at POLLEN, the mesh on the flank that pushes it there, the servo commanded to POLLEN (export: its preload). */
  init(sim) {
    const H = this.H, q = sim.qpos, v = sim.qvel;
    q[this.iy] = 0; q[this.iz] = 0; q[this.ic] = 0; q[this.ip] = H.flank.pollen * H.bl / 2 * 0.98 / H.R_P;
    v[this.vy] = 0; v[this.vz] = 0; v[this.vc] = 0; v[this.vp] = 0;
    this.end = 'pollen'; this.cmd = H.cmd.pollen; this.on = true; this.tau = 0; this.f_link = 0; this.F_mesh = 0;
  }
  setEnd(bt) { this.end = bt; this.cmd = this.H.cmd[bt]; }
  /** m along the straight POLLEN -> NECTAR line, from the variant's gap origin (the old slide's coordinate). */
  disp(sim) { const H = this.H, a = H.travel.axis; return H.travel.pollen + sim.qpos[this.iy] * a[0] + sim.qpos[this.iz] * a[1]; }
  /** m from the hood to an end's seat (2D). */
  dist(sim, bt) { const e = this.H.ends[bt]; return Math.hypot(sim.qpos[this.iy] - e[0], sim.qpos[this.iz] - e[1]); }
  speed(sim) { return Math.hypot(sim.qvel[this.vy], sim.qvel[this.vz]); }
  /** m the rollers would have to move back along the path to touch their round slot ends at `bt` (turret_v3_mech.seat_gap; <= 0 =
   *  seated, rolling round the end inside the clearance does not count). */
  lift(sim, bt = this.end) {
    const H = this.H, e = H.ends[bt], u = H.escape[bt], cl = H.clearance;
    const ry = sim.qpos[this.iy] - e[0], rz = sim.qpos[this.iz] - e[1], x = ry * u[0] + rz * u[1], y = -ry * u[1] + rz * u[0];
    return x + Math.sqrt(Math.max(0, cl * cl - y * y));
  }
  _pinLever(th) {                                    // np.interp on the export's table (clamped at the ends)
    const T = this.H.pin_tab_th, L = this.H.pin_tab_lever, n = T.length;
    if (th <= T[0]) return L[0];
    if (th >= T[n - 1]) return L[n - 1];
    let lo = 0, hi = n - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (T[mid] <= th) lo = mid; else hi = mid; }
    return L[lo] + (L[hi] - L[lo]) * (th - T[lo]) / (T[hi] - T[lo]);
  }
  preStep(sim) {
    const H = this.H, q = sim.qpos, qd = sim.qvel, Q = sim.qfrc;
    let fl = this.fl; if (fl.length === 0) fl = this.fl = sim.m.dof_frictionloss;   // a grown heap detaches the view
    const F = H.F, P0 = H.P0, Rc = H.Rc;
    // the link (massless spring between the knee and the hood pin)
    const th = q[this.ic], cs = Math.cos(H.k0 + th), sn = Math.sin(H.k0 + th), thd = qd[this.vc];
    const dy = P0[0] + q[this.iy] - (F[0] + Rc * cs), dz = P0[1] + q[this.iz] - (F[1] + Rc * sn), ll = Math.hypot(dy, dz);
    const uy = dy / ll, uz = dz / ll;
    const vr = (qd[this.vy] + Rc * sn * thd) * uy + (qd[this.vz] - Rc * cs * thd) * uz, x = ll - H.Lk;
    let f = 0;                                        // + = compression: pushes the hood away from the knee
    if (x < 0) f = Math.max(0, -H.k_link * x - H.c_link * vr);
    else if (x > H.play_link) f = Math.min(0, -H.k_link * (x - H.play_link) - H.c_link * vr);
    // the 52/34 mesh: pitch-line slip with a dead band of the backlash
    const xm = H.R_G * th + H.R_P * q[this.ip], vm = H.R_G * thd + H.R_P * qd[this.vp], hb = H.bl / 2;
    let F3 = 0;
    if (xm > hb) F3 = Math.max(0, H.k_mesh * (xm - hb) + H.c_mesh * vm);
    else if (xm < -hb) F3 = Math.min(0, H.k_mesh * (xm + hb) + H.c_mesh * vm);
    Q[this.vy] = f * uy; Q[this.vz] = f * uz;
    Q[this.vc] = -f * Rc * (cs * uz - sn * uy) - F3 * H.R_G; Q[this.vp] = -F3 * H.R_P;
    // dry frictions: the teeth's loss of the tooth load + the link pins (mu |f| x their lever on the crank)
    fl[this.vc] = H.tooth_loss * Math.abs(F3) * H.R_G + H.mu_pin * Math.abs(f) * this._pinLever(th) + 1e-6;
    fl[this.vp] = this.on ? 1e-6 : H.tau_backdrive + 1e-6;
    let tau = 0;
    if (this.on) {                                    // the servo: DC motor behind its P+D position loop
      const S = H.servo, w = qd[this.vp];
      let e = this.cmd - q[this.ip]; e = Math.sign(e) * Math.max(Math.abs(e) - S.db, 0);
      const V = Math.max(-1, Math.min(1, (e - S.Td * w) / S.e_sat));
      tau = S.stall * (V - w / S.w0);
    }
    Q[this.vp] += tau;
    this.tau = tau; this.f_link = f; this.F_mesh = F3;
  }
  /** N m at the servo through its gears (the tooth force at the pinion's pitch radius). */
  get meshTorque() { return Math.abs(this.F_mesh) * this.H.R_P; }
  /** Pose the drawn link (a mocap body) from the crank and the hood. Visual only. */
  pose(sim) {
    if (this.b_link < 0) return;
    const H = this.H, F = H.F, P0 = H.P0, A = H.axle, th = sim.qpos[this.ic];
    const K = [F[0] + H.Rc * Math.cos(H.k0 + th), F[1] + H.Rc * Math.sin(H.k0 + th)];
    const b0 = Math.atan2(P0[1] - (F[1] + H.Rc * Math.sin(H.k0)), P0[0] - (F[0] + H.Rc * Math.cos(H.k0)));
    const b = Math.atan2(P0[1] + sim.qpos[this.iz] - K[1], P0[0] + sim.qpos[this.iy] - K[0]), a = b - b0;
    sim.mocap_pos.set([A[0], A[1] + K[0], A[2] + K[1]], 3 * this.b_link);
    sim.mocap_quat.set([Math.cos(a / 2), Math.sin(a / 2), 0, 0], 4 * this.b_link);
  }
}

export class Shooter {
  /** manifest: a variant's manifest.json. opts: {seed, jitter (true: the Python bench's arrival jitter),
   *  ballSpread (null | BALL_SPREAD keys to vary per shot: bench.py set_ball_spread)}. */
  constructor(sim, manifest, opts = {}) {
    this.sim = sim; this.M = manifest;
    this.jitter = opts.jitter ?? false;
    // arrival jitter: mulberry32 (not numpy's stream), except on the v2 feed, whose cell_start draws are numpy's
    // default_rng(seed).uniform, draw for draw (V10Bench.rng), so a seeded jittered run matches the Python bench shot for shot
    this.rand = manifest.controller.v10 ? numpyUniform(opts.seed ?? 0) : rng(opts.seed ?? 0);
    // ball-to-ball variation: numpy's default_rng(seed + 7919) stream, draw for draw with bench.py's spread_rng
    this.spreadRng = new NumpyRNG((opts.seed ?? 0) + 7919);
    this.ballSpread = null; this.lastBallDraw = null; this._ballNominal = null;
    this.setBallSpread(opts.ballSpread);
    const C = manifest.controller;
    // controller.loops (2026-11-18): the flywheel loops this turret can run, {name: {label, wheel: {law, gains...}, gate_tol, calibration}};
    // opts.loop (else loop_default) picks one. The design is copied so a loop's gate_tol never leaks into the shared manifest.
    this.D = { ...manifest.design };
    this.loop = C.loops ? (opts.loop && C.loops[opts.loop] ? opts.loop : C.loop_default) : null;
    const wheels = this.loop ? C.wheels.map((w) => ({ ...w, ...C.loops[this.loop].wheel })) : C.wheels;
    if (this.loop && C.loops[this.loop].gate_tol !== undefined) this.D.gate_tol = C.loops[this.loop].gate_tol;
    // controller.push_entry (2026-11-18, the fair comparison): the team POLLEN turret's randomized pushed entry on another turret; opts.entry
    // ('push' | 'own'), else entry_default, else the turret's own feed
    this.entry = C.push_entry ? ((opts.entry ?? C.entry_default) === 'push' ? 'push' : 'own') : null;
    this.hub = new Hub(C.hub, wheels, !C.motor);
    this.motor = C.motor ? new Motor(C.motor, this.hub) : null;
    this.hub.motor = this.motor;                    // (law "pro" reads the battery voltage, as the robot reads the hub's)
    this.feeder = C.feeder ? new Feeder({ ...C.feeder, battery_v: C.motor?.battery_v ?? 12 }, this.motor) : null;
    this.servos = new Servos(C.servos);
    this.lift = C.lift ? new LiftServo(C.lift) : C.v10 ? new V10Lift(C.v10, this) : null;
    // turret v5, 2026-12-05: the squishy on its own continuous servo (export_topspin SQ_DRIVE 1), always on at its command u0
    this.sqServo = C.squish_servo ? new LiftServo(C.squish_servo) : null;
    // hold (default): the robot feeds on command: the servo brakes (u 0, the ball held in the nip) until a ball is fed, runs at u0 while any
    // shot is live, and brakes again when the last one has left; hold false: always on (as the old belt)
    if (this.sqServo) this.sqServo.u = C.squish_servo.hold === false ? (C.squish_servo.u0 ?? 1) : 0;
    this.mech = C.hood_mech ? new HoodMech(C.hood_mech) : null;   // the hood on its real mechanism (turret v3), else a servo-set slide
    this.passive = C.passive_hood || null;   // turret v4p: the slide is free, sprung onto the POLLEN seat; nothing commands it
    this.chain = C.v5_chain ? new V5Chain(C.v5_chain) : null;   // turret v5: one servo, the followers on lost motion
    this.spring = this.passive && this.passive.law ? new PassiveSpring(this.passive, opts.spring) : null;   // the passive turret's abstract spring (opts.spring: an option name or a law)
    this.push = (C.bore && C.bore.push) || C.push_entry ? new BorePush(this) : null;   // the randomized, pushed entry (team POLLEN turret; others: push_entry)
    this.leadS = {};                                  // feed -> flywheel time per ball type (ShotTracker.finish)
    this.air = new Air(manifest.air, manifest.balls);
    this.trackers = new Set();
    this.onShot = null;                  // callback(result) when a tracker finishes
    this.tracker = { postStep: () => this._track() };
    this.hooks = [this.hub, this.motor, this.feeder, this.lift, this.sqServo, this.servos, this.chain, this.spring, this.mech, this.air, this.push, this.tracker].filter(Boolean);
    for (const h of this.hooks) sim.addHook(h);
    this._init();
  }

  /** Take this shooter's hooks out of the sim (before loading another variant into the same Sim). */
  detach() {
    for (const h of this.hooks) this.sim.removeHook(h);
    if (this._scratch) { this._scratch.delete(); this._scratch = null; }
  }

  _init() {
    const sim = this.sim, M = this.M;
    this.balls = M.balls.map((b) => ({ ...b, body: sim.bodyId(b.name), geom: sim.geomId(b.name + '_geom'),
      qadr: sim.qadr(b.name + '_free'), vadr: sim.vadr(b.name + '_free') }));
    if (!this._ballNominal) this._captureNominal();
    const set = (k) => new Set((M.geom_sets[k] || []).map((g) => sim.geomId(g)));
    this.rig = set('rig'); this.wheelG = set('wheel');
    this.hoodG = new Set((M.geom_sets.hood || M.geom_sets.rig.filter((g) => g.startsWith('hood_s'))).map((g) => sim.geomId(g)));
    this.j_arm = sim.qadr('arm'); this.v_arm = sim.vadr('arm');
    // bench.py ShooterBench.__init__: angle 0, gap at the POLLEN dwell, the shell placed there
    const S = this.servos.S;
    S.angle.tgt = S.angle.cmd = 0; S.angle.held = undefined;
    if (this.mech) this.mech.init(sim);            // the hood seated at POLLEN, its servo commanded there
    else if (this.chain) {                         // v5: the servo at POLLEN's middle exit, the followers placed from it
      this._arm = 0;
      S.angle.tgt = S.angle.cmd = S.angle.sp = rad(this.chain.theta0.pollen); S.angle.w = 0; S.angle.Iprev = null; sim.qpos[this.j_arm] = S.angle.cmd; this.chain.place(sim);
    } else if (this.passive) {                       // v4p: the hood resting on its POLLEN seat
      this.j_gap = sim.qadr('gap'); this.v_gap = sim.vadr('gap');
      sim.qpos[this.j_gap] = this.passive.seat_m; sim.qvel[this.v_gap] = 0;
    } else if (S.gap) {                              // a hood on a gap slide (no slide: the team POLLEN turret's hood only turns)
      this.j_gap = sim.qadr('gap');
      S.gap.tgt = S.gap.cmd = DS.offset(this.D, 'pollen'); S.gap.held = undefined;
      sim.qpos[this.j_gap] = S.gap.cmd;
      sim.ctrlv[S.gap.aid] = S.gap.cmd;
    }
    sim.forward();
    this.ball_type = 'pollen';
    this.next_ball = 0;
    this.inject_speed = this.D.inject_speed;
    this.feeder_u = this.M.controller.feeder?.u ?? 0;
    const cell = this.M.controller.cell;
    if (cell) {                                     // bench.py __init__: the robot (cell + lift) under the turret's axis
      this.b_robot = sim.m.body_mocapid[sim.bodyId(cell.robot)];
      this.j_lslide = sim.qadr(cell.slide); this.v_lslide = sim.vadr(cell.slide);
      sim.mocap_pos.set([cell.origin[0], cell.origin[1], cell.origin[2] + this.D.height_m], 3 * this.b_robot);
      if (this.lift) this.lift.u = 0;
      sim.forward();
    }
    const V10 = this.M.controller.v10;
    if (V10) {                                      // V10Bench.__init__: the robot under the turret, the spine's friction
      this.b_robot = sim.m.body_mocapid[sim.bodyId(V10.robot)];
      sim.mocap_pos.set([V10.origin[0], V10.origin[1], V10.origin[2] + this.D.height_m], 3 * this.b_robot);
      if (V10.spine_mu !== null && V10.spine_mu !== undefined) {
        const m = sim.m, p1 = m.pair_geom1, p2 = m.pair_geom2;
        for (const gn of V10.spine_geoms) {
          const gid = sim.geomId(gn);
          for (let i = 0; i < m.npair; i++) if (p1[i] === gid || p2[i] === gid) { m.pair_friction[5 * i] = V10.spine_mu; m.pair_friction[5 * i + 1] = V10.spine_mu; }
          m.geom_friction[3 * gid] = V10.spine_mu;
        }
      }
      sim.forward();
    }
    this.trackers.clear();
    if (this.sqServo) this.sqServo.u = M.controller.squish_servo.hold === false ? (M.controller.squish_servo.u0 ?? 1) : 0;
  }

  /** Back to t = 0 (mj_resetData) with the controllers re-initialised; every ball back to its nominal properties. */
  reset() {
    this.sim.reset();
    if (this.lift && this.lift.restore) this.lift.restore(this.sim);
    this._restoreNominal(); if (this.M.controller.v10?.mass_fix) this._setConst();
    this._init();
  }

  /** v12b+ mass_fix (V10Bench.draw_ball): re-derive the model's constants after a ball draw (mj_setConst) so the mass and
   *  inertia draw take effect; on a scratch MjData, because mj_setConst resets the data it is given to qpos0. */
  _setConst() {
    const s = this.sim;
    if (!this._scratch) this._scratch = new s.mj.MjData(s.m);
    s.mj.mj_setConst(s.m, this._scratch);
    s.views();                                      // a new MjData can grow the heap: re-fetch the live views
  }

  // ------------------------------------------------------------------ ball-to-ball variation (bench.py)
  /** Each ball's nominal model values (bench.py __init__ _ball_nominal), read once from the freshly loaded model. */
  _captureNominal() {
    const m = this.sim.m; this._ballNominal = new Map();
    const p1 = m.pair_geom1, p2 = m.pair_geom2;
    for (const b of this.balls) {
      const g = b.geom, bd = m.geom_bodyid[g], pairs = [];
      for (let i = 0; i < m.npair; i++) if (p1[i] === g || p2[i] === g) pairs.push(i);
      this._ballNominal.set(g, { bd, r: m.geom_size[3 * g], rb: m.geom_rbound[g], mass: m.body_mass[bd],
        inertia: Array.from(m.body_inertia.subarray(3 * bd, 3 * bd + 3)), solref: [m.geom_solref[2 * g], m.geom_solref[2 * g + 1]],
        pairs, pair_solref: pairs.map((i) => [m.pair_solref[2 * i], m.pair_solref[2 * i + 1]]) });
    }
  }

  _restoreNominal() { if (this._ballNominal) for (const b of this.balls) this._setBall(b, { diameter: 0, mass: 0, stiffness: 0, cor: 0 }); }

  /** bench.py set_ball_spread: null (nominal balls) | an iterable of BALL_SPREAD keys to vary (a fresh ball per shot). */
  setBallSpread(props) { const l = props ? Array.from(props) : []; this.ballSpread = l.length ? l : null; }

  /** bench.py draw_ball: this ball nominal, then (if ballSpread) a fresh draw in BALL_SPREAD's order. -> the draw. */
  drawBall(ball) {
    const SP = this.M.controller.ball_spread || BALL_SPREAD, dr = {};
    for (const k of Object.keys(SP))
      dr[k] = this.ballSpread && this.ballSpread.includes(k) ? truncNormal(this.spreadRng, SP[k][0], SP[k][1]) : 0.0;
    this._setBall(ball, dr);
    this.lastBallDraw = { ...dr };
    if (this.M.controller.v10?.mass_fix) this._setConst();
    return this.lastBallDraw;
  }

  /** The model values for a ball at draw dr (fractions), in bench.py draw_ball's arithmetic. */
  _setBall(ball, dr) {
    const m = this.sim.m, g = ball.geom, N = this._ballNominal.get(g), bd = N.bd;
    const fd = 1 + dr.diameter, fm = 1 + dr.mass, fk = 1 + dr.stiffness;
    m.geom_size[3 * g] = N.r * fd; m.geom_rbound[g] = N.rb * fd;
    m.body_mass[bd] = N.mass * fm;
    for (let i = 0; i < 3; i++) m.body_inertia[3 * bd + i] = N.inertia[i] * fm * fd * fd;
    const k0 = -N.solref[0], c0 = -N.solref[1];
    // COR -> damping: measured 2026-10-06, damping ~ COR^-2.24 (bench.py)
    const fc = Math.pow(1 + dr.cor, -2.24), c1 = c0 * fc;
    m.geom_solref[2 * g] = -k0 * fk; m.geom_solref[2 * g + 1] = -c1;
    N.pairs.forEach((i, j) => { m.pair_solref[2 * i] = N.pair_solref[j][0] * fk; m.pair_solref[2 * i + 1] = N.pair_solref[j][1] * fc; });
  }

  // ------------------------------------------------------------------ commands (bench.py)
  setRpm(rpm) { this.hub.setRpm(rpm); }
  /** Switch the flywheel loop (controller.loops[name]) in place: the hub's law and gains, and the ready band it comes with. */
  setLoop(name) {
    const L = this.M.controller.loops && this.M.controller.loops[name];
    if (!L) return false;
    this.hub.setLaw(L.wheel); this.loop = name;
    this.D.gate_tol = L.gate_tol ?? this.M.design.gate_tol;
    return true;
  }
  /** Mixed bursts: may the next ball (type bt) be fed now? The wheel is ready and the hood (modelled servo) will be at rest
   *  before the ball reaches it (the feed's lead time, measured on the last ball of that type, less `margin` s); without a
   *  measured lead, or a modelled servo, only when everything has settled (as FIRE). */
  readyToFeed(bt, margin = 0.03) {
    const S = this.servos.S.angle, lead = this.leadS[bt] ?? this.M.controller.shot.lead_s?.[bt];
    if (!this.chain || !S.model || !(lead > margin)) return this.settled();
    if (!this.hub.ready(this.D.gate_tol)) return false;
    // 2026-12-07: eta() runs the servo model to rest (~1-3k model steps); asked on EVERY physics step during a mixed burst's
    // swing it made the page run 3-4x slower than real time. Re-run it at most every 2 ms of sim time for an unchanged target,
    // counting down in between (the decision moves by <= 2 ms against a >= 30 ms margin).
    const C = this._etaC, now = this.sim.time;
    if (!C || C.tgt !== S.tgt || now - C.t > 0.002 || now < C.t) this._etaC = { t: now, tgt: S.tgt, eta: this.servos.eta('angle') };
    const eta = Math.max(0, this._etaC.eta - (now - this._etaC.t));
    return eta <= lead - margin;
  }
  targetRpm() { return this.hub.targetRpm(); }
  setAngle(arm_deg) {
    const lim = this.D.angle_travel_deg, a = Math.max(-lim, Math.min(lim, arm_deg));
    if (this.chain) { this._arm = a; this.servos.set('angle', rad(this.chain.theta0[this.ball_type] + a)); return; }   // v5: inside the ball's zone
    this.servos.set('angle', rad(a));
  }
  setBall(bt, squeeze_mm) {
    this.ball_type = bt;
    if (this.chain) { this.setAngle(this._arm ?? 0); return; }   // v5: the one servo swings to the ball's zone (same slider setting)
    if (this.mech) this.mech.setEnd(bt);           // the hood servo commanded to that ball's end (its preload)
    else if (!this.passive && this.servos.S.gap) this.servos.set('gap', DS.offset(this.D, bt, squeeze_mm));   // v4p: the ball moves the hood itself
  }
  /** the passive turret: pick a spring option by name (manifest passive_hood.law.options) or pass a law object */
  setSpring(nameOrLaw) { if (this.spring) this.spring.set(this.sim, nameOrLaw); }
  armDeg() { return deg(this.sim.qpos[this.j_arm]) - (this.chain ? this.chain.theta0[this.ball_type] : 0); }   // v5: relative to the zone's middle
  armTargetDeg() { return deg(this.servos.S.angle.tgt) - (this.chain ? this.chain.theta0[this.ball_type] : 0); }
  /** v5: the one servo's angle (deg of hood rotation about the axle). */
  servoDeg() { return deg(this.sim.qpos[this.j_arm]); }
  /** m: the hood along its travel (the slide's coordinate; on the mechanism, the hood's real displacement along the straight
   *  POLLEN -> NECTAR line, which its hook path leaves in mid travel). */
  gapM() { return this.mech ? this.mech.disp(this.sim) : this.chain || this.j_gap === undefined ? 0 : this.sim.qpos[this.j_gap]; }
  gapMm() { return 1000 * this.gapM(); }
  gapTargetMm() { return this.chain ? 0 : this.mech ? 1000 * this.mech.H.travel[this.mech.end] : this.passive ? 1000 * this.passive.seat_m : this.servos.S.gap ? 1000 * this.servos.S.gap.tgt : 0; }
  wheelRpm() { return this.hub.wheelRpm(this.sim); }
  get current() { return this.motor ? this.motor.current : 0; }
  get v_batt() { return this.motor ? this.motor.v_batt : 0; }
  get feed_current() { return this.feeder ? this.feeder.current : 0; }
  get feed_u() { return this.feeder ? this.feeder.u : 0; }
  set feed_u(u) { if (this.feeder) this.feeder.u = u; }

  settled(tol) {
    tol = tol ?? this.D.gate_tol;
    const s = this.sim, S = this.servos.S;
    return this.hub.ready(tol)
      && Math.abs(s.qpos[this.j_arm] - S.angle.tgt) < (S.angle.model ? Servos.settleTol(S.angle.model) : rad(this.D.settle_arm_deg ?? 0.25))
      && Math.abs(s.qvel[this.v_arm]) < rad(5.0)
      && (this.mech ? this.mech.dist(s, this.mech.end) < (this.D.settle_gap_mm ?? 0.3) / 1000 && this.mech.speed(s) < this.mech.H.settle_mps
        : this.chain ? true
        : this.passive ? Math.abs(s.qpos[this.j_gap] - this.passive.seat_m) < (this.D.settle_gap_mm ?? 0.3) / 1000 && Math.abs(s.qvel[this.v_gap]) < this.passive.settle_mps
        : S.gap ? Math.abs(s.qpos[this.j_gap] - S.gap.tgt) < (this.D.settle_gap_mm ?? 0.3) / 1000 : true);
  }

  waitReady(limit_s = 3.0, tol) {
    const t0 = this.sim.time;
    while (!this.settled(tol)) { this.sim.step(10); if (this.sim.time - t0 > limit_s) return false; }
    return true;
  }

  spinUp(rpm, limit_s) {
    limit_s = limit_s ?? this.M.controller.spin_up_limit_s ?? 3.0;
    this.setRpm(rpm);
    const t0 = this.sim.time;
    while (this.sim.time - t0 < 0.3 || !this.settled()) { this.sim.step(20); if (this.sim.time - t0 > limit_s) break; }
    return this.sim.time - t0;
  }

  /** Turn the drawn-only pinion and cam (mocap bodies) to follow the arm angle and the gap (render.py pose_mocaps).
   *  Visual only. Call once per frame before stepping. */
  poseMocaps() {
    const s = this.sim, mc = this.M.mocaps || {}, m = s.m, h = this.D.height_m;
    if (this.mech) this.mech.pose(s);
    const arm = s.qpos[this.j_arm], gap = this.gapM();
    const quatX = (a) => [Math.cos(a / 2), Math.sin(a / 2), 0, 0];
    const K = this.M.mocap_kin || {};
    if (K.v2lift) {   // the v2 lift's servo crank and its link, from the crank's stop angle (tools/v2_visuals.py table)
      const T = K.v2lift, q = this.lift ? this.lift.arm_stop : 0, Q = T.q, n = Q.length;
      let k = 0; while (k < n - 2 && q > Q[k + 1]) k++;
      const f = Math.min(1, Math.max(0, (q - Q[k]) / (Q[k + 1] - Q[k])));
      const rb = m.body_mocapid[s.bodyId(T.robot)], rp = s.mocap_pos.subarray(3 * rb, 3 * rb + 3), rq = Array.from(s.mocap_quat.subarray(4 * rb, 4 * rb + 4));
      for (const [name, tab] of [['v2_crank', T.crank], ['v2_link', T.link]]) {
        if (!tab || !s.names.body.map.has(name)) continue;
        const a = tab[k].map((x, i) => x + f * (tab[k + 1][i] - x));
        const t = qrot(rq, [a[1], a[2], a[3]]), b = m.body_mocapid[s.bodyId(name)];
        s.mocap_pos.set([rp[0] + t[0], rp[1] + t[1], rp[2] + t[2]], 3 * b);
        s.mocap_quat.set(qmul(rq, [Math.cos(a[0] / 2), Math.sin(a[0] / 2), 0, 0]), 4 * b);
      }
      return;
    }
    if (K.v9) {   // render.py v9_mocaps: pinion on the sliding hood, the slide's crank-slider (exact kinematics)
      const quatZ = (a) => [Math.cos(a / 2), 0, 0, Math.sin(a / 2)];
      const set = (name, pos, q) => { const b = m.body_mocapid[s.bodyId(name)]; s.mocap_pos.set(pos, 3 * b); s.mocap_quat.set(q, 4 * b); };
      if (mc.pinion) { const o = mc.pinion.origin; set('pinion', [o[0], o[1] - gap, o[2] + h], quatX(K.pinion_ratio * arm)); }
      if (mc.crank && mc.link) {
        const o = mc.crank.origin, r = K.crank_r, L = K.link_L, dy = (K.pin_y - gap) - o[1];
        const th = Math.acos(Math.min(1, Math.max(-1, (r * r + dy * dy - L * L) / (2 * r * dy))));
        set('crank', [o[0], o[1], o[2] + h], quatZ(th));
        const pc = [o[0] - r * Math.sin(th), o[1] + r * Math.cos(th), o[2] + h];
        set('link', pc, quatZ(Math.atan2(-r * Math.sin(th), dy - r * Math.cos(th))));
      }
      return;
    }
    if (mc.pinion) {
      const b = m.body_mocapid[s.bodyId('pinion')];
      s.mocap_quat.set(quatX(-this.D.angle_ratio * arm), 4 * b);
    }
    if (mc.cam) {
      const b = m.body_mocapid[s.bodyId('cam')], o = mc.cam.origin;
      const dP = DS.offset(this.D, 'pollen'), dN = DS.offset(this.D, 'nectar');
      const frac = Math.min(1, Math.max(0, (dN - gap) / (dN - dP)));
      const c = Math.cos(arm), sn = Math.sin(arm);
      s.mocap_pos.set([o[0], c * o[1] - sn * o[2], sn * o[1] + c * o[2] + h], 3 * b);
      s.mocap_quat.set(quatX(arm - rad(90) * frac), 4 * b);
    }
  }

  // ------------------------------------------------------------------ balls
  freeBall(bt) {
    const cand = this.balls.filter((b) => b.type === bt);
    const b = cand[this.next_ball % cand.length]; this.next_ball += 1;
    return b;
  }

  place(ball, pos, vel, angvel = [0, 0, 0]) {
    const q = this.sim.qpos, v = this.sim.qvel;
    q.set(pos, ball.qadr); q.set([1, 0, 0, 0], ball.qadr + 3);
    v.set(vel, ball.vadr); v.set(angvel, ball.vadr + 3);
  }

  _liveBalls() { return new Set([...this.trackers].map((t) => t.ball)); }

  park(ball, k) { const p = this.M.controller.park; this.place(ball, [p.x + p.dx * k, 0, p.z], [0, 0, 0]); }

  /** Park balls whose flight is over (on the floor, or far to the side) so a burst reuses them. */
  parkAllFlown() {   // bench.py park_all_flown: also a ball coming back DOWN onto the shooter (a near-vertical shot)
    const X = this.sim.xpos, V = this.sim.qvel, h = this.D.height_m, live = this._liveBalls();
    this.balls.forEach((b, k) => {
      if (live.has(b)) return;                      // a ball still being shot is never parked (it can dip into the hood)
      const o = 3 * b.body;
      const kz = this.keepZone;                     // FLOWER mode: a ball in or on the FLOWER stays; one that reached its bottom (fell
      if (kz && Math.hypot(X[o] - kz.x, X[o + 1] - kz.y) < kz.r && X[o + 2] < kz.top && X[o + 2] > kz.bottom) return;   // through) despawns
      if (X[o] < 2.0 && (X[o + 2] < 0.06 || Math.abs(X[o + 1]) > 2.5 || (Math.abs(X[o + 1]) < 0.6 && X[o + 2] < h + 0.3 && V[b.vadr + 2] < -0.5))) this.park(b, k);
    });
  }

  /** Deepest penetration (m) of the ball into the shooter at its current pose (runs mj_forward, as bench.py). */
  overlap(ball) {
    const s = this.sim; s.forward();
    let deep = 0;
    s.forEachContact((i, g1, g2, dist) => {
      if ((g1 === ball.geom || g2 === ball.geom) && (this.rig.has(g1) || this.rig.has(g2))) deep = Math.max(deep, -dist);
    });
    return deep;
  }

  _jitter() {
    const J = this.M.controller.inject_jitter;
    return this.jitter ? J.pos.map((x) => this.rand.uniform(-1, 1) * x) : [0, 0, 0];
  }

  inject(ball) {
    this.drawBall(ball);
    const C = this.M.controller;
    if (C.feeder) return this.stage(ball);
    if (C.v10) return this.v10CellStart(ball);
    if (this.entry === 'push') return this.pushStart(ball);
    if (C.inject === 'squish') return this.squishStart(ball);
    if (C.inject === 'bore') return this.boreStart(ball);
    if (C.cell) return this.cellStart(ball);
    const h = this.D.height_m;
    const { pos, vdir } = C.inject === 'feed_column' ? DS.feedStart(this.D, ball.type)
      : DS.mouth(this.D, ball.type, this.armDeg(), this.gapM());
    const j = this._jitter();
    if (this.jitter && this.D.flags && this.D.flags.bore_feed && this.D.flags.bore_play) {   // anywhere in the free disc
      const rr = Math.sqrt(this.rand.uniform(0, 1)) * DS.borePlay(this.D, ball.type), th = this.rand.uniform(0, 2 * Math.PI);
      j[0] = rr * Math.cos(th); j[1] = rr * Math.sin(th);
    }
    if (this.D.flags && this.D.flags.feed_front) {          // v9 (bench.py inject): on the bore's front wall, never inside it
      j[1] = -Math.abs(j[1]);
      let cx = j[0], cy = pos[0] + j[1] + this.D.feed_offset_mm / 1000;
      const lim = this.D.bore_d_mm / 2000 - DS.ballD(this.D, ball.type) / 2 - 0.0005, n = Math.hypot(cx, cy);
      if (n > lim) { cx *= lim / n; cy *= lim / n; j[0] = cx; j[1] = cy - this.D.feed_offset_mm / 1000 - pos[0]; }
    }
    const f = this.jitter ? this.rand.uniform(1 - C.inject_jitter.speed, 1 + C.inject_jitter.speed) : 1;
    const sp = this.inject_speed * f;
    this.place(ball, [0 + j[0], pos[0] + j[1], pos[1] + h + j[2]], [0, vdir[0] * sp, vdir[1] * sp]);
    return this.overlap(ball);
  }

  /** v9 boost (bench.py cell_start): the ball in the robot's carousel cell, pressed on its far wall by the sprung lift
   *  wheel; the robot at a random angle under the turret; small indexing roll; lift servo at 90-100 %. */
  cellStart(ball) {
    const C = this.M.controller.cell, s = this.sim, h = this.D.height_m, jit = this.jitter;
    const r = s.m.geom_size[3 * ball.geom];          // the drawn ball's radius (bench.py cell_start reads the model)
    this.balls.forEach((bb, k) => {                 // a ball left in the cell (a stalled shot) is cleared (bench.py cell_start)
      if (bb === ball) return;
      const X = s.xpos, q = 3 * bb.body;
      if (Math.hypot(X[q] - C.origin[0], X[q + 1] - C.origin[1], X[q + 2] - C.origin[2] - h) < 0.30) this.park(bb, k);
    });
    const U = (lo, hi) => this.rand.uniform(lo, hi);
    const phi = jit ? U(0, 2 * Math.PI) : 0;
    const off = jit ? U(0, 0.001) : 0;
    let xb = -(C.r - r) + off, yb = jit ? U(-0.002, 0.002) : 0;
    const lim = C.r - r - 0.0005, n = Math.hypot(xb, yb);
    if (n > lim) { xb *= lim / n; yb *= lim / n; }
    const zb = C.floor + r + 0.0005, c = Math.cos(phi), sn = Math.sin(phi), o = C.origin;
    s.mocap_quat.set([Math.cos(phi / 2), 0, 0, Math.sin(phi / 2)], 4 * this.b_robot);
    s.qpos[this.j_lslide] = Math.max(0, xb + r - C.rim); s.qvel[this.v_lslide] = 0;
    const vel = jit ? [U(-0.03, 0.03), U(-0.03, 0.03), 0] : [0, 0, 0];
    const w = jit ? [U(-3, 3), U(-3, 3), U(-3, 3)] : [0, 0, 0];
    this.place(ball, [o[0] + c * xb - sn * yb, o[1] + sn * xb + c * yb, zb + h], vel, w);
    if (this.lift) this.lift.u = jit ? U(0.9, 1.0) : 1.0;
    return this.overlap(ball);
  }

  /** The v2 feed (shooter/v10.py V10Bench.cell_start, the same draws in the same order): the robot at a random angle
   *  under the turret, the ball seated in the cell's bowl (a quarter of the 1 mm / +-2 mm offsets, the bowl centres it),
   *  a small indexing roll, the arm retracted and its crank starting to engage, the lift motor at 90-100 % duty. Without
   *  jitter: robot angle 0, the ball centred, still, full duty. */
  v10CellStart(ball) {
    const V = this.M.controller.v10, s = this.sim, h = this.D.height_m, jit = this.jitter, L = this.lift;
    const r = s.m.geom_size[3 * ball.geom];          // the drawn ball's radius
    const o0 = [V.origin[0], V.origin[1], V.origin[2] + h];
    this.balls.forEach((bb, k) => {                 // a ball left in the robot (a stalled shot) is parked
      if (bb === ball) return;
      const X = s.xpos, q = 3 * bb.body;
      if (Math.hypot(X[q] - o0[0], X[q + 1] - o0[1], X[q + 2] - o0[2]) < 0.30 && X[q + 2] < h + 0.1) this.park(bb, k);
    });
    const U = (lo, hi) => (jit ? this.rand.uniform(lo, hi) : (lo !== -hi ? 0.5 * (lo + hi) : 0.0));
    let phi = jit ? this.rand.uniform(0.0, 2 * Math.PI) : 0.0;
    if (this.phiFixed !== undefined && this.phiFixed !== null) phi = this.phiFixed;
    const off = jit ? U(0.0, 0.001) : 0.0;
    let yb = V.y_spine + r + off;                  // off the spine (robot y, from the turret axis)
    let xb = U(-0.002, 0.002);                     // across
    let zb = V.floor + r + 0.0005;
    const c = Math.cos(phi), sn = Math.sin(phi);
    s.mocap_quat.set([Math.cos(phi / 2), 0.0, 0.0, Math.sin(phi / 2)], 4 * this.b_robot);
    if (V.bowl) {                                   // seated in the cell's bowl (it centres the ball)
      const bw = V.bowl;
      yb = (bw.y - V.yT_mm) / 1000.0 + 0.25 * (off - 0.0005);
      xb *= 0.25;
      zb = (bw.bottom_z - V.zfly_mm) / 1000.0 + r + 0.0003;
    }
    const L2 = V.lift2; let ca = 1.0;
    if (L2) {                                       // the arm retracted; its crank engages it now
      ca = -L2.sign;
      if (L2.mode === 'servo') { L.setArmStop(s, L2.q_ret); L.engage_t0 = s.time; }
      if (L2.mode === 'catch') { L.setArmStop(s, L2.q_low); L.caught = false; }   // the catch retracts: the arm falls onto the ball
      s.qpos[L.j_larm] = L2.q_ret; s.qvel[L.v_larm] = 0.0;
    }
    s.qvel[L.v_lw] = 0.0; s.qvel[L.v_rot] = 0.0;
    const T = V.tie || [1.0, ca];                                     // the belts' tie (rotor = T0 wheel + T1 arm)
    s.qpos[L.j_rot] = T[0] * s.qpos[L.j_lw] + T[1] * s.qpos[L.j_larm];
    const o = V.origin;
    const pos = [o[0] + c * xb - sn * yb, o[1] + sn * xb + c * yb, zb + h];
    const vel = [U(-0.03, 0.03), U(-0.03, 0.03), 0.0], w = [U(-3, 3), U(-3, 3), U(-3, 3)];
    this.place(ball, pos, vel, w);
    L.u = jit ? U(0.9, 1.0) : 1.0;
    return this.overlap(ball);
  }

  /** The topspin turret's feed (export_topspin.py): the ball squeezed between the squishy wheel and the bore's front wall,
   *  rolling up the wall at half the squished rim's surface speed. Each rim segment the ball overlaps starts compressed to
   *  touch it (so nothing springs). Jitter: height, across, off the wall, speed, a little spin. */
  squishStart(ball) {
    const Q = this.M.controller.squish, s = this.sim, jit = this.jitter, J = Q.jitter;
    const U = (lo, hi) => (jit ? this.rand.uniform(lo, hi) : 0.5 * (lo + hi));
    const r = s.m.geom_size[3 * ball.geom], E = Q.entry[ball.type];
    const live = this._liveBalls();
    this.balls.forEach((bb, k) => {                 // a ball still in the turret (a stalled shot) is parked
      if (bb === ball || live.has(bb)) return;
      const X = s.xpos, q = 3 * bb.body;
      if (Math.hypot(X[q] - Q.axle[0], X[q + 1] - Q.axle[1], X[q + 2] - Q.axle[2]) < 0.35) this.park(bb, k);
    });
    const dxm = E.dx ?? J.dx;                       // E.dx: the ball's own free play across the bore (export_topspin START_DX -1)
    const c = [E.pos[0] + (jit ? U(-dxm, dxm) : 0), E.pos[1] + (E.radius - r), 0];
    if (E.ring) c[1] = Math.min(c[1], E.ring[0] + Math.sqrt(Math.max(0, (E.ring[1] - r) ** 2 - c[0] ** 2)) - 0.0002);   // off-centre: seated on the curved wall
    c[1] -= jit ? U(0, J.gap) : 0; c[2] = E.pos[2] + (jit ? U(-J.dz, J.dz) : 0);
    const hub = s.qpos[s.qadr(Q.hub_joint)];
    let comp = 0;
    Q.seg_joints.forEach((jn, i) => {               // the ray from the axle along segment i: where it first meets the ball
      const a = Q.seg_deg[i] * Math.PI / 180 + hub, d = [Math.cos(a), Math.sin(a)];
      const w = [c[1] - Q.axle[1], c[2] - Q.axle[2]], along = d[0] * w[0] + d[1] * w[1];
      const perp2 = w[0] * w[0] + w[1] * w[1] - along * along;
      let x = 0;
      if (along > 0 && perp2 < r * r) { const tn = along - Math.sqrt(r * r - perp2); const Rk = Q.seg_R ? Q.seg_R[i] : Q.R; if (tn < Rk) x = Math.min(Rk - tn, Q.stop); }   // seg_R: the ridged wheel
      s.qpos[s.qadr(jn)] = -x; s.qvel[s.vadr(jn)] = 0; comp = Math.max(comp, x);
    });
    const om = s.qvel[s.vadr(Q.fly_joint)] / Q.ratio;
    const v = 0.5 * om * (Q.R - comp) * (Q.start_speed ?? 1) * (jit ? U(1 - J.speed, 1 + J.speed) : 1);   // start_speed 0: the ball starts at rest, squeezed
    const w = [-v / r + (jit ? U(-J.spin, J.spin) : 0), jit ? U(-J.spin, J.spin) : 0, jit ? U(-J.spin, J.spin) : 0];
    this.place(ball, c, [0, 0, v], w);
    return this.overlap(ball);
  }

  /** The team POLLEN turret's feed (export_team_pollen.py): the ball in the bore on the swivel axis, pushed up by the transfer's
   *  pad (a force-limited velocity actuator, up to its stop), ball and pad both already moving at the set speed. Jitter: across
   *  (anywhere its centre passes the bore's top), along, height, speed, a little spin. */
  boreStart(ball) {
    const Q = this.M.controller.bore, s = this.sim, jit = this.jitter, J = Q.jitter;
    const U = (lo, hi) => (jit ? this.rand.uniform(lo, hi) : 0.5 * (lo + hi));
    const r = s.m.geom_size[3 * ball.geom];
    const live = this._liveBalls();
    this.balls.forEach((bb, k) => {                 // a ball still in the turret (a stalled shot) is parked
      if (bb === ball || live.has(bb)) return;
      const X = s.xpos, q = 3 * bb.body;
      if (Math.hypot(X[q] - Q.axis[0], X[q + 1] - Q.axis[1], X[q + 2] - Q.axis[2]) < 0.35) this.park(bb, k);
    });
    if (Q.push) {                                   // FEED_ENTRY 1: a random point of the bore's cross-section (uniform over the disc the ball's
      const qa = s.qadr(Q.joint), va = s.vadr(Q.joint);   // centre can reach, up to touching the wall), a random speed and a small random tilt
      s.qpos[qa] = -0.15; s.qvel[va] = 0; s.ctrlv[s.actuatorId(Q.actuator)] = 0;   // the old pad parked out of the way
      return this._pushed(ball, Q.push, [0, Q.axis[1]], J.spin);
    }
    const v = Q.speed * (jit ? U(1 - J.speed, 1 + J.speed) : 1);
    let c = [U(-J.dx, J.dx), Q.axis[1] + U(-J.dy, J.dy), Q.z0 + U(-J.dz, J.dz)];
    if (J.off > 0) {                                // feed-entry condition: off-centre by `off` in a random direction (brushes the bore's side)
      const th = jit ? this.rand.uniform(0, 2 * Math.PI) : 0;
      c = [J.off * Math.sin(th), Q.axis[1] + J.off * Math.cos(th), c[2]];
    }
    const w = [U(-J.spin, J.spin), U(-J.spin, J.spin), U(-J.spin, J.spin)];
    this.place(ball, c, [0, 0, v], w);
    const qa = s.qadr(Q.joint), va = s.vadr(Q.joint);
    s.qpos[qa] = Math.min(0, c[2] - r - Q.pad_rest_z); s.qvel[va] = v;   // the pad's top under the ball
    s.ctrlv[s.actuatorId(Q.actuator)] = v;
    return this.overlap(ball);
  }

  /** The randomized pushed entry (Ben 2026-11-18), shared by the team POLLEN turret (boreStart) and any turret given controller.push_entry
   *  (the fair comparison): centre uniform over the disc of radius P.r_max (m) about the bore axis (ax, ay) at height P.z0, a random azimuth;
   *  speed U(v_lo, v_hi); tilt U(0, tilt_max) from vertical in a random azimuth; spin U(-spin, spin) per axis; then pushed (BorePush) until
   *  it first touches the turret's own mechanism. The same 8 draws in the same order on every turret, so a seed gives the same entries. */
  _pushed(ball, P, axy, spin) {
    const jit = this.jitter, U = (lo, hi) => (jit ? this.rand.uniform(lo, hi) : 0.5 * (lo + hi));
    // P.r_max_ball[type] (the passive benchmark, 2026-11-18): a ball's own disc where the bore leaves it less play (NECTAR in a v4 / v5 ring);
    // the same draws, scaled, so a seed still gives the same entries on every turret
    const rmax = (P.r_max_ball && P.r_max_ball[ball.type] !== undefined) ? P.r_max_ball[ball.type] : P.r_max;
    const rr = rmax * Math.sqrt(jit ? this.rand.uniform(0, 1) : 0), th = jit ? this.rand.uniform(0, 2 * Math.PI) : 0;
    const sp = U(P.v_lo, P.v_hi), tl = jit ? this.rand.uniform(0, P.tilt_max) : 0, ta = jit ? this.rand.uniform(0, 2 * Math.PI) : 0;
    const w = [U(-spin, spin), U(-spin, spin), U(-spin, spin)];
    const c = [axy[0] + rr * Math.sin(th), axy[1] + rr * Math.cos(th), P.z0];
    const v = [sp * Math.sin(tl) * Math.sin(ta), sp * Math.sin(tl) * Math.cos(ta), sp * Math.cos(tl)];
    this.place(ball, c, v, w); this.push.start(ball, v, P);
    this.lastEntry = { r_mm: 1000 * rr, az_deg: th * 180 / Math.PI, speed: sp, tilt_deg: tl * 180 / Math.PI, tilt_az_deg: ta * 180 / Math.PI };
    return this.overlap(ball);
  }

  /** controller.push_entry on a turret with its own feed (v5: the squishy wheel): the team turret's entry at this turret's bore. */
  pushStart(ball) {
    const P = this.M.controller.push_entry, s = this.sim, live = this._liveBalls();
    this.balls.forEach((bb, k) => {                 // a ball still in the turret (a stalled shot) is parked
      if (bb === ball || live.has(bb)) return;
      const X = s.xpos, q = 3 * bb.body;
      if (Math.hypot(X[q] - P.axis[0], X[q + 1] - P.axis[1], X[q + 2] - P.z0 - 0.06) < 0.35) this.park(bb, k);
    });
    return this._pushed(ball, P, P.axis, P.spin ?? 3.0);
  }

  /** The entry stage (bench.py stage()): the ball at rest between the rollers, which open to its size; feeder on. */
  stage(ball) {
    const F = this.M.controller.feeder, st = F.stage[ball.type], h = this.D.height_m, s = this.sim;
    let S = st.S;
    if (F.on_arm) {
      const a = s.qpos[this.j_arm], c = Math.cos(a), sn = Math.sin(a);
      S = [c * S[0] - sn * S[1], sn * S[0] + c * S[1]];
    }
    for (const J of this.feeder.R) { s.qpos[J.qs] = st.q; s.qvel[J.vs] = 0; }
    const j = this._jitter();
    this.place(ball, [0 + j[0], S[0] + j[1], S[1] + h + j[2]], [0, 0, 0]);
    this.feed_u = this.feeder_u;
    return this.overlap(ball);
  }

  /** (touching the shooter, total normal force N, touching the flywheel) for one ball, from this step's contacts. */
  touching(ball) {
    let any = false, wh = false, tot = 0;
    const s = this.sim, rig = this.rig, wg = this.wheelG, g = ball.geom;
    s.forEachContact((i, g1, g2, dist, excl, efc) => {
      if ((g1 === g || g2 === g) && (rig.has(g1) || rig.has(g2))) {
        any = true;
        wh = wh || wg.has(g1) || wg.has(g2);
        tot += Math.abs(s.contactNormal(i, efc));
      }
    });
    return [any, tot, wh];
  }

  /** Start a shot now (non-blocking): the tracker is advanced after every step; onShot(result) when done. */
  shoot(bt, target) {
    const tr = new ShotTracker(this, bt ?? this.ball_type, target);
    this.trackers.add(tr);
    return tr;
  }

  _track() {
    if (!this.trackers.size) return;
    for (const tr of this.trackers) {
      tr.update();
      if (tr.done) { this.trackers.delete(tr); if (this.onShot) this.onShot(tr.result); }
    }
    if (this.sqServo && !this.trackers.size && this.M.controller.squish_servo.hold !== false) this.sqServo.u = 0;   // the last shot left: hold
  }

  /** Blocking shot (bench.py fire): inject now and step until its exit. */
  fire(bt, target) {
    const tr = this.shoot(bt, target);
    while (!tr.done) this.sim.step();
    return tr.result;
  }
}

/** The team POLLEN turret's entry (export_team_pollen.py FEED_ENTRY 1, Ben 2026-11-18): the ball released in the bore at its drawn
 *  velocity and PUSHED until it first touches the flywheel: a force on it = its weight + m (v_cmd - v) / tau, capped at max_n, so it keeps
 *  the drawn velocity also where it brushes the bore wall. A hook after the air law (which sets the balls' forces each step; this adds). */
export class BorePush {
  // one push per ball, several at once (a robot-code burst can have the next ball in the bore before the last has left);
  // the push ends at the ball's first contact with P.until_prefix geoms (v5: its squishy wheel), else the flywheel's tread
  constructor(B) { this.B = B; this.L = []; this.untilG = new Map(); }
  get ball() { return this.L.length ? this.L[this.L.length - 1].ball : null; }
  _until(P) {
    const key = (P.until_prefix || []).join(',');
    if (!key) return this.B.wheelG;
    if (!this.untilG.has(key)) {
      const s = this.B.sim, g = new Set();
      s.names.geom.list.forEach((n, i) => { if (n && P.until_prefix.some((p) => n.startsWith(p))) g.add(i); });
      this.untilG.set(key, g);
    }
    return this.untilG.get(key);
  }
  start(ball, v, P) {
    P = P || this.B.M.controller.bore.push;
    this.L = this.L.filter((e) => e.ball !== ball);
    this.L.push({ ball, v, P, G: this._until(P), t0: this.B.sim.time, prev: null });
  }
  preStep(sim) {
    if (!this.L.length) return;
    const B = this.B, X = sim.xfrc, keep = [];
    for (const e of this.L) {
      const b = e.ball, P = e.P, o = 6 * b.body;
      if (e.prev && !(B.air && B.air.enabled)) for (let k = 0; k < 3; k++) X[o + k] -= e.prev[k];   // no air law: undo last step's push
      e.prev = null;
      let hit = false;
      sim.forEachContact((i, g1, g2) => { if ((g1 === b.geom && e.G.has(g2)) || (g2 === b.geom && e.G.has(g1))) hit = true; });
      // P.until_z_ball (2026-12-05 test): the feeder keeps pushing until the ball's centre is up at its seated height in the squishy's nip
      const uz = P.until_z_ball ? P.until_z_ball[b.type] : undefined;
      if (uz !== undefined ? (sim.xpos[3 * b.body + 2] >= uz || sim.time - e.t0 > P.max_s) : (hit || sim.time - e.t0 > P.max_s)) continue;   // the turret's own mechanism has it: the push ends
      const m = sim.m.body_mass[b.body], q = sim.qvel, a = b.vadr;
      let F = [m * (e.v[0] - q[a]) / P.tau, m * (e.v[1] - q[a + 1]) / P.tau, m * (e.v[2] - q[a + 2]) / P.tau + m * 9.81];
      const n = Math.hypot(F[0], F[1], F[2]);
      if (n > P.max_n) F = F.map((f) => f * P.max_n / n);
      for (let k = 0; k < 3; k++) X[o + k] += F[k];
      e.prev = F; keep.push(e);
    }
    this.L = keep;
  }
}

export class ShotTracker {
  constructor(B, bt, target) {
    this.B = B; this.bt = bt; this.target = target;
    this.ball = B.freeBall(bt);
    this.deep = B.inject(this.ball);
    if (B.sqServo) B.sqServo.u = B.M.controller.squish_servo.u0 ?? 1;   // the squishy's servo feeds this ball (turret v5, 2026-12-05)
    if (B.hub.fed) B.hub.fed(B.sim.time);              // the robot knows when it feeds: its flywheel loop goes to its fast gains
    this.draw = B.ballSpread ? B.lastBallDraw : null;     // this ball's variation draw (fractions), if varied
    const s = B.sim;
    this.t0 = s.time; this.last = null; this.first = null; this.taken = false; this.peak = 0;
    this.rpm0 = B.wheelRpm(); this.rpm_min = this.rpm0;
    this.target_rpm = B.targetRpm(); this.arm0 = B.armDeg(); this.gap0 = B.gapMm();
    this.done = false; this.result = null;
    this.depth = { tread: 0, hood: 0 }; this.force = { tread: 0, hood: 0 };
    this.i_peak = 0; this.v_min = B.v_batt; this.feed_i_peak = 0;
    this.meta = {};                      // caller's notes, copied into the result
    if (B.lastEntry) { this.meta.entry = B.lastEntry; B.lastEntry = null; }   // the randomized entry (team POLLEN turret)
  }

  /** squeeze (deepest overlap) and summed normal force into the TREAD and the HOOD shell this step (bench.py _contacts). */
  _contacts() {
    const B = this.B, s = B.sim, g = this.ball.geom, wg = B.wheelG, hg = B.hoodG;
    let ft = 0, fh = 0;
    const D = this.depth;
    s.forEachContact((i, g1, g2, dist, excl, efc) => {
      if (g1 !== g && g2 !== g) return;
      const o = g1 === g ? g2 : g1;
      const kind = wg.has(o) ? 'tread' : hg.has(o) ? 'hood' : null;
      if (!kind) return;
      const f = Math.abs(s.contactNormal(i, efc));
      D[kind] = Math.max(D[kind], -dist);
      if (kind === 'tread') ft += f; else fh += f;
    });
    this.force.tread = Math.max(this.force.tread, ft); this.force.hood = Math.max(this.force.hood, fh);
  }

  update() {
    const B = this.B, s = B.sim, ball = this.ball, S = B.M.controller.shot;
    const t = s.time;
    const [on, fN, wh] = B.touching(ball);
    if (wh && !this.taken) this.t_taken = t;              // the flywheel has the ball: the feed's lead time (mixed bursts)
    this.taken = this.taken || wh;
    if (on) this._contacts();
    this.i_peak = Math.max(this.i_peak, Math.abs(B.current)); this.v_min = Math.min(this.v_min, B.v_batt);
    this.feed_i_peak = Math.max(this.feed_i_peak, Math.abs(B.feed_current));
    if (B.feeder && B.feed_u && wh) B.feed_u = 0;          // the flywheel has it: the feeder brakes
    this.rpm_min = Math.min(this.rpm_min, B.wheelRpm());
    if (on) {
      if (this.first === null) this.first = t;
      this.peak = Math.max(this.peak, fN);
      const o = 3 * ball.body, v = ball.vadr, R = s.xmat.subarray(9 * ball.body, 9 * ball.body + 9), q = s.qvel;
      const wl = [q[v + 3], q[v + 4], q[v + 5]];
      this.last = [t, [s.xpos[o], s.xpos[o + 1], s.xpos[o + 2]], [q[v], q[v + 1], q[v + 2]],
        [R[0] * wl[0] + R[1] * wl[1] + R[2] * wl[2], R[3] * wl[0] + R[4] * wl[1] + R[5] * wl[2], R[6] * wl[0] + R[7] * wl[1] + R[8] * wl[2]]];
    }
    if ((!this.taken && t - this.t0 > S.take_s) || t - this.t0 >= S.max_s ||
        (this.last !== null && this.taken && !on && t - this.last[0] > S.gap_s)) this.finish();
  }

  finish() {
    const B = this.B, last = this.last, S = B.M.controller.shot;
    B.feed_u = 0; if (B.lift) B.lift.u = 0;
    const jam = (!this.taken) || last === null || B.sim.time - this.t0 >= S.max_s;
    if (!jam && this.t_taken !== undefined) B.leadS[this.bt] = this.t_taken - this.t0;   // feed to flywheel, this ball type
    const out = { type: this.bt, t: this.t0, jam, taken: this.taken, arm_deg: this.arm0, gap_mm: this.gap0,
      rpm_target: this.target_rpm, rpm_at_feed: this.rpm0, inject_overlap_mm: 1000 * this.deep, ball: this.ball.name, ...this.meta };
    { const o = 3 * this.ball.body, X = B.sim.xpos; out.ball_end = [X[o], X[o + 1], X[o + 2]]; }   // where the ball is when the shot ends (a jam: where it stopped)
    if (this.draw) out.ball_draw = this.draw;
    if (!jam) {
      const [t, p, v, w] = last;
      const sp = Math.hypot(v[0], v[1], v[2]);
      if (sp < S.min_speed) { out.jam = true; out.dud = true; }
      const mass = (B.M.ball_mass || {})[this.bt] ?? 0;
      const rw = B.M.controller.wheels[0].radius;
      Object.assign(out, { speed: sp, elevation: deg(Math.atan2(v[2], v[1])), azimuth: deg(Math.atan2(v[0], v[1])),
        spin: w[0], contact_ms: 1000 * (t - this.first), peak_force_n: this.peak,
        droop: 1 - this.rpm_min / Math.max(this.rpm0, 1e-9), release: p, vel: v, angvel: w, t_exit: t,
        squeeze_tread_mm: 1000 * this.depth.tread, squeeze_hood_mm: 1000 * this.depth.hood,
        force_tread_n: this.force.tread, force_hood_n: this.force.hood,
        motor_current_peak_a: this.i_peak, battery_min_v: this.v_min, feeder_current_peak_a: this.feed_i_peak,
        energy_j: 0.5 * mass * sp * sp,
        slip: 1 - sp / Math.max(1e-6, 0.5 * B.wheelRpm() * 2 * Math.PI / 60 * rw) });
      if (this.target) {
        out.target = { ...this.target };
        out.speed_err = sp / this.target.speed - 1;
        out.elev_err = out.elevation - this.target.elevation;
      }
    }
    this.done = true; this.result = out;
  }
}
