// FEBio recordings player (variant manifest.playback, 2026-11-19): full-deformation FEBio shots of the foam-lined hood, played back
// as recorded (no physics on the page). A recording (BIOBUZZ/sim/foam_febio/rec.py) = per part (ball(s), skin, tread, squishy) its
// surface triangles once (uint32) and per frame int16 vertex positions quantized in the part's box (mm, world frame); the skin also
// carries a uint8 foam compression per vertex per frame (colour). The static parts (ring, backing) come from the index.
import * as THREE from 'three';

const COMP_COLORS = [[0.62, 0.83, 0.78], [0.98, 0.85, 0.35], [0.95, 0.45, 0.2], [0.75, 0.1, 0.1]];   // 0 -> full compression

function compColor(f, out, k) {
  const x = Math.min(1, Math.max(0, f)) * (COMP_COLORS.length - 1), i = Math.min(COMP_COLORS.length - 2, Math.floor(x)), t = x - i;
  for (let c = 0; c < 3; c++) out[3 * k + c] = COMP_COLORS[i][c] * (1 - t) + COMP_COLORS[i + 1][c] * t;
}

export class FebioPlayer {
  constructor(view, manifest, base) {
    this.view = view; this.M = manifest.playback; this.base = base;
    this.group = new THREE.Group(); this.group.scale.setScalar(0.001);            // recordings are in mm
    this.t = 0; this.playing = false; this.slow = 20; this.rec = null; this.cache = new Map();
  }

  async init() {
    this.idxUrl = new URL(this.M.index, this.base);
    this.index = await fetch(this.idxUrl, { cache: 'no-cache' }).then((r) => r.json());
    this.view.root.visible = false;
    this.view.scene.add(this.group);
    this._static();
    return this.index;
  }

  dispose() {
    this.view.scene.remove(this.group);
    this.group.traverse((o) => { o.geometry?.dispose(); o.material?.dispose?.(); });
    this.view.root.visible = true;
  }

  _static() {
    for (const S of this.index.static || []) {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(S.verts, 3));
      g.setIndex(S.tris); g.computeVertexNormals();
      const m = new THREE.MeshStandardMaterial({ color: S.color, transparent: S.opacity < 1, opacity: S.opacity, side: THREE.DoubleSide, roughness: 0.8, depthWrite: S.opacity >= 1 });
      const mesh = new THREE.Mesh(g, m); mesh.name = S.name; this.group.add(mesh);
    }
  }

  async load(id) {
    const R = this.index.shots.find((s) => s.id === id); if (!R) return;
    if (!this.cache.has(id)) {
      const meta = await fetch(new URL(R.json, this.idxUrl), { cache: 'no-cache' }).then((r) => r.json());
      const buf = await fetch(new URL(R.bin, this.idxUrl)).then((r) => r.arrayBuffer());
      this.cache.set(id, { meta, buf });
    }
    const { meta, buf } = this.cache.get(id);
    for (const o of this.group.children.filter((o) => o.userData.dyn)) { this.group.remove(o); o.geometry.dispose(); o.material.dispose(); }
    this.parts = meta.parts.map((p) => {
      const g = new THREE.BufferGeometry();
      const pos = new Float32Array(3 * p.nv); g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
      g.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, p.face_off, 3 * p.nt), 1));
      const skin = p.name === meta.comp_part;
      if (skin) g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(3 * p.nv), 3));
      const m = new THREE.MeshStandardMaterial({ color: skin ? 0xffffff : p.color, vertexColors: skin, side: THREE.DoubleSide, roughness: 0.7, metalness: 0.05,
        transparent: p.name === 'squishy', opacity: p.name === 'squishy' ? 0.85 : 1 });
      const mesh = new THREE.Mesh(g, m); mesh.userData.dyn = true; mesh.name = p.name; this.group.add(mesh);
      return { p, g, pos, skin, lo: p.lo, hi: p.hi };
    });
    this.rec = { meta, buf, n: meta.times.length, T: meta.times[meta.times.length - 1], i16: new Int16Array(buf, meta.pos_off, (meta.comp_off - meta.pos_off) / 2), u8: new Uint8Array(buf, meta.comp_off) };
    this.id = id; this.t = meta.times[0]; this.frame = -1; this.setTime(this.t);
    return meta;
  }

  setTime(t) {
    const R = this.rec; if (!R) return;
    const ts = R.meta.times; let i = 0;
    while (i < R.n - 1 && ts[i + 1] <= t) i++;
    this.t = t; if (i === this.frame) return; this.frame = i;
    let o = i * (R.meta.frame_bytes / 2);
    for (const P of this.parts) {
      const { pos, lo, hi } = P, nv = P.p.nv;
      for (let k = 0; k < nv; k++) for (let c = 0; c < 3; c++) pos[3 * k + c] = lo[c] + (R.i16[o + 3 * k + c] + 32768) / 65535 * (hi[c] - lo[c]);
      o += 3 * nv;
      P.g.attributes.position.needsUpdate = true; P.g.computeVertexNormals();
      if (P.skin) {
        const col = P.g.attributes.color.array, base = i * nv;
        for (let k = 0; k < nv; k++) compColor(R.u8[base + k] / 255, col, k);
        P.g.attributes.color.needsUpdate = true;
      }
    }
  }

  /** advance by dt real seconds (slow = real seconds per simulated second) */
  update(dt) {
    if (!this.rec || !this.playing) return;
    let t = this.t + dt / this.slow;
    if (t >= this.rec.T) { t = this.rec.T; this.playing = false; }
    this.setTime(t);
  }

  play() { if (!this.rec) return; if (this.t >= this.rec.T) this.setTime(this.rec.meta.times[0]); this.playing = true; }
  pause() { this.playing = false; }
}
