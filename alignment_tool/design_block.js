// ===================================================================
// DESIGN A BLOCK THAT IS EASY TO ALIGN
// ===================================================================
//   node alignment_tool/design_block.js [output folder] [dot spacing in px, default 7]
//
// Writes EasyAlignBlock.dxf (for the etching shop: same axes, metres and
// outline as volemetric_display_gen.py) and EasyAlignBlock_config.json
// (keep it: block.html needs both).  Uses the optics in alignment_core.js.
//
// What makes it easy, compared with a one-dot-per-5x5-pixels fill:
//   Cloud        one dot per beam, 7 px apart, with depths arranged so that
//                dots stay apart when the projector is a few mm out.
//   Frame rows   16 straight rows (front and back) with clear space around
//                them, 50 px inside the picture so none is ever cut off.
//   Crosses      5 pairs of rows inside the cloud, so the middle is measured
//                the same way as the rim.
//   Guide lines  8 lines, each along one beam from front to back.  A single
//                spot lights a whole line only from the planned position.
//   F and corners  orientation, and a bounding box centred on the block.
// ===================================================================
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./alignment_core.js'));
  else root.DesignBlock = factory(root.AlignmentCore);
})(typeof self !== 'undefined' ? self : this, function (A) {
  'use strict';
  const DEFAULTS = {
    half_mm: [60, 40, 15], safe_margin: 0.9,
    hfov_deg: 38, ior: 1.6, // K9 is 1.517, but the last block measured like 1.62 to 1.67; 1.6 keeps every row in the picture for both
    front_mm: 125, up_mm: 60, tilt_deg: 23, // where the light starts, from the face and its middle
    lens_inset_mm: 20,                 // the light starts about this far behind the lens opening
    spacing_px: 7, cloud: [88, 84, 1192, 636], cloud_depth_mm: 13,
    frame: [54, 50, 1226, 670], frame_z_mm: 12, cross_z_mm: 9, cross_px: 100, row_step_px: 5, clear_px: 12,
    tolerance_mm: 3, sweeps: 40,       // depths are arranged for the projector being this far out
    seed: 7,
  };

  function rigOf(o) {
    const t = o.tilt_deg * Math.PI / 180, c = Math.cos(t), s = Math.sin(t);
    return {
      res: [1280, 720], hfov_deg: o.hfov_deg, cx: 640, cy: 360, ior: o.ior,
      projector: { position: [0, o.up_mm, o.half_mm[2] + o.front_mm], rotation: [[1, 0, 0], [0, c, s], [0, -s, c]] },
      glass: { half_mm: o.half_mm, safe_margin: o.safe_margin, front_axis: 2, front_sign: 1 },
    };
  }

  function design(options) {
    const o = Object.assign({}, DEFAULTS, options), rig = rigOf(o), m = A.makeModel(rig, {});
    let seed = o.seed; const rnd = () => (seed = seed * 48271 % 2147483647) / 2147483647;
    const safe = o.half_mm.map((h) => h * o.safe_margin);
    const ray = (u, v) => {
      const r = A.pixelToRay(m, u, v);
      return (z) => { const t = r && (z - r.entry[2]) / r.dir[2]; return r && r.entry.map((e, i) => e + r.dir[i] * t); };
    };
    const points = [], put = (p) => {
      if (!p || p.some((x, i) => Math.abs(x) > safe[i] + 1e-6)) throw Error('part of the design falls outside the safe zone: move the light or shrink the frame');
      points.push(p);
    };
    const group = (f) => { const first = points.length; f(); return { first, count: points.length - first }; };

    // ---------- rows: side says which way "outwards" points ----------
    const rows = [], clear = [], [L, D, R, U] = o.frame;
    const row = (side, back, where, z, u, v, len, inner) => {
      const flat = side === 'top' || side === 'bottom', n = Math.round(len / o.row_step_px);
      rows.push(Object.assign({ side, back, where, inner: !!inner }, group(() => { for (let i = 0; i <= n; i++) { const d = (i - n / 2) * o.row_step_px; put(ray(flat ? u + d : u, flat ? v : v + d)(back ? -z : z)); } })));
      const a = len / 2 + o.clear_px, b = o.clear_px; clear.push(flat ? [u - a, v - b, u + a, v + b] : [u - b, v - a, u + b, v + a]);
    };
    const mu = (L + R) / 2, mv = (D + U) / 2, at = (a, b, f) => a + (b - a) * f;
    // one front row in the middle of each side first, then the back rows, then the rest
    for (const [back, p] of [[false, 0], [true, 1], [true, 0], [false, 1]]) for (const side of ['left', 'right', 'top', 'bottom']) {
      const flat = side === 'top' || side === 'bottom', upper = (p === 1) !== (side === 'right' || side === 'bottom');
      // front rows sit nearer the middle of the side, back rows nearer the corners
      const f = upper ? (back ? 0.85 : 0.65) : (back ? 0.15 : 0.35);
      row(side, back, flat ? (upper ? 'right part' : 'left part') : (upper ? 'upper part' : 'lower part'), o.frame_z_mm,
        flat ? at(L, R, f) : side === 'left' ? L : R, flat ? (side === 'top' ? U : D) : at(D, U, f), 100);
    }
    const [x0, y0, x1, y1] = o.cloud, spots = [['middle', 0.5, 0.5], ['left', 0.17, 0.5], ['right', 0.83, 0.5], ['bottom', 0.5, 0.16], ['top', 0.5, 0.84]];
    for (const [name, a, b] of spots) {
      row('top', false, name, o.cross_z_mm, at(x0, x1, a), at(y0, y1, b), o.cross_px, true);
      row('right', true, name, o.cross_z_mm, at(x0, x1, a), at(y0, y1, b), o.cross_px, true);
    }

    // ---------- guide lines, each along one beam ----------
    const guides = [[L, D], [mu, D], [R, D], [L, mv], [R, mv], [L, U], [mu, U], [R, U]].map(([u, v]) => group(() => {
      const f = ray(u, v); for (let k = 0; k < 14; k++) put(f(12.5 - 25 * k / 13));
    }));

    // ---------- F near the front, top left as seen from the projector ----------
    const gx = x0 + 4, gy = y1 - 32;
    const glyph = group(() => { for (let r = 0; r < 7; r++) for (let c = 0; c < 5; c++) if (c === 0 || r === 0 || (r === 3 && c < 4)) put(ray(gx + c * 4.5, gy + (6 - r) * 4.5)(12.5)); });
    clear.push([gx - 12, gy - 12, gx + 30, gy + 60]);

    // ---------- cloud: a honeycomb of beams, one dot each ----------
    const sp = o.spacing_px, K = 64, zAt = (k) => o.cloud_depth_mm * (1 - 2 * (k + 0.5) / K), site = [];
    for (let j = 0; y0 + j * sp * 0.866 <= y1; j++) for (let u = x0 + (j % 2) * sp / 2; u <= x1; u += sp) {
      const v = y0 + j * sp * 0.866;
      if (!clear.some((c) => u > c[0] && u < c[2] && v > c[1] && v < c[3])) site.push([u, v]);
    }
    const depth = arrange(site, o, m, ray, zAt, K, rnd);
    const cloud = group(() => site.forEach((q, i) => put(ray(q[0], q[1])(zAt(depth[i] + rnd() - 0.5)))));
    const corners = group(() => { for (const a of [-1, 1]) for (const b of [-1, 1]) for (const c of [-1, 1]) put([a * safe[0], b * safe[1], c * safe[2]]); });
    return { points, config: { generator: 'design_block.js', design: { rig, rows, guides, glyph, cloud, corners, lens_inset_mm: o.lens_inset_mm, spacing_px: sp, points: points.length } } };
  }

  // Depths: every 8 x 8 group of beams uses the whole depth evenly, then swaps
  // depths inside the group so that no two dots come within 5.5 px (less for finer blocks) of each other
  // when the projector sits tolerance_mm off in any direction.
  function arrange(site, o, m, ray, zAt, K, rnd) {
    const N = site.length, sp = o.spacing_px, a = o.tolerance_mm, tile = new Map(), z = new Int16Array(N), mates = [];
    site.forEach((q, i) => { const k = Math.floor((q[0] - o.cloud[0]) / (8 * sp)) * 1000 + Math.floor((q[1] - o.cloud[1]) / (8 * sp)); if (!tile.has(k)) tile.set(k, []); tile.get(k).push(i); });
    for (const t of tile.values()) {
      const q = t.map((_, i) => Math.min(K - 1, Math.floor((i + rnd()) / t.length * K)));
      for (let i = q.length - 1; i > 0; i--) { const j = Math.floor(rnd() * (i + 1)); [q[i], q[j]] = [q[j], q[i]]; }
      t.forEach((i, k) => { z[i] = q[k]; mates[i] = t; });
    }
    const G = 9, poses = [[a, 0, 0], [-a, 0, 0], [0, a, 0], [0, -a, 0], [0, 0, 1.5 * a], [0, 0, -1.5 * a]].map((d) => Object.assign({}, m, { C: m.C.map((c, i) => c + d[i]) }));
    const table = poses.map((p) => { const t = new Float32Array(N * G * 2); site.forEach((q, i) => { const f = ray(q[0], q[1]); for (let g = 0; g < G; g++) { const w = A.pointToPixel(p, f(zAt(g * (K - 1) / (G - 1)))); t[(i * G + g) * 2] = w[0]; t[(i * G + g) * 2 + 1] = w[1]; } }); return t; });
    const where = (t, i, k, out) => { const x = k * (G - 1) / (K - 1), g = Math.min(G - 2, x | 0), f = x - g, b = (i * G + g) * 2; out[0] = t[b] * (1 - f) + t[b + 2] * f; out[1] = t[b + 1] * (1 - f) + t[b + 3] * f; };
    const grid = new Map(), key = (q, i, j) => ((q[0] >> 4) + i) * 1000 + (q[1] >> 4) + j, reach = Math.min(26, 2.6 * sp + 6);
    site.forEach((q, i) => { const k = key(q, 0, 0); if (!grid.has(k)) grid.set(k, []); grid.get(k).push(i); });
    const near = site.map((q, i) => { const r = []; for (let c = -2; c <= 2; c++) for (let d = -2; d <= 2; d++) for (const j of grid.get(key(q, c, d)) || []) if (j !== i && Math.hypot(site[j][0] - q[0], site[j][1] - q[1]) < reach) r.push(j); return r; });
    const lim = o.apart_px || Math.min(5.5, 0.85 * sp), P = [0, 0], Q = [0, 0];
    const cost = (i, k, skip) => { let c = 0; for (const t of table) { where(t, i, k, P); for (const j of near[i]) { if (j === skip) continue; where(t, j, z[j], Q); const x = P[0] - Q[0], y = P[1] - Q[1], d = x * x + y * y; if (d < lim * lim) c += (lim - Math.sqrt(d)) ** 2; } } return c; };
    for (let s = 0; s < o.sweeps; s++) for (let i = 0; i < N; i++) {
      const c = cost(i, z[i]); if (c < 0.3) continue;
      const t = mates[i], j = t[Math.floor(rnd() * t.length)]; if (j === i) continue;
      const before = c + cost(j, z[j], i), zi = z[i], zj = z[j]; z[i] = zj; z[j] = zi;
      if (cost(i, zj) + cost(j, zi, i) > before) { z[i] = zi; z[j] = zj; }
    }
    return z;
  }

  // Block axes (x along the face, y up, z towards the projector, mm) to the
  // scene axes of the Blender scripts (x, depth away from the projector, up, m).
  const toScene = (p) => [p[0] / 1000, -p[2] / 1000, p[1] / 1000];
  const toDxf = (points) => '0\nSECTION\n2\nENTITIES\n' + points.map((p) => { const q = toScene(p); return `0\nPOINT\n8\n0\n10\n${q[0].toFixed(6)}\n20\n${q[1].toFixed(6)}\n30\n${q[2].toFixed(6)}\n`; }).join('') + '0\nENDSEC\n0\nEOF\n';
  return { DEFAULTS, design, toDxf, toScene };
});

if (typeof require !== 'undefined' && typeof module !== 'undefined' && require.main === module) {
  const fs = require('fs'), path = require('path'), out = process.argv[2] || '.', d = module.exports.design(process.argv[3] ? { spacing_px: +process.argv[3] } : {});
  fs.writeFileSync(path.join(out, 'EasyAlignBlock.dxf'), module.exports.toDxf(d.points));
  fs.writeFileSync(path.join(out, 'EasyAlignBlock_config.json'), JSON.stringify(d.config, null, 1));
  console.log(`${d.points.length} points: ${d.config.design.cloud.count} in the cloud, ${d.config.design.rows.length} rows, ${d.config.design.guides.length} guide lines`);
}
