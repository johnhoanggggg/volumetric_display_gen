// ===================================================================
// ALIGN TO AN ALREADY ETCHED BLOCK (no dedicated fiducials)
// ===================================================================
// Works from the files volemetric_display_gen.py wrote when the block
// was made: the DXF and its *_config.txt.  The alignment border in that
// cloud is made of straight rows of points that alternate between a
// front and a back layer.  Finding the projector line that lights a
// whole row gives one 1-D reading; a dozen readings around the frame
// fix the projector pose (alignment_core.js does the solving).
//
// Block axes used here: x and y along the face the light enters, z out
// of that face towards the projector, origin at the block centre, mm.
// ===================================================================
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./alignment_core.js'));
  else root.BlockCore = factory(root.AlignmentCore);
})(typeof self !== 'undefined' ? self : this, function (A) {
  'use strict';
  const V = A._vec, W = 1280, H = 720;
  const col = (m, i) => [m[0][i], m[1][i], m[2][i]];

  function parseDxf(text) {
    const L = text.split(/\r?\n/), pts = [];
    let p = null;
    for (let i = 0; i + 1 < L.length; i += 2) {
      const c = L[i].trim(), v = L[i + 1].trim();
      if (c === '0') { if (p) pts.push(p); p = v === 'POINT' ? [0, 0, 0] : null; }
      else if (p && (c === '10' || c === '20' || c === '30')) p[+c / 10 - 1] = +v;
    }
    if (p) pts.push(p);
    return pts;
  }

  // Config -> { rig, toBlock(worldPoint) }.  Throws with a readable reason.
  function parseConfig(cfg) {
    if (cfg && cfg.design) return { rig: cfg.design.rig, design: cfg.design, toBlock: (p) => [p[0] * 1000, p[2] * 1000, -p[1] * 1000] };   // design_block.js
    const pr = cfg && cfg.projector, gl = cfg && cfg.glass;
    if (!pr || !pr.camera_matrix_world || !gl || !gl.local_bbox_min) {
      throw Error('this is not a config written by volemetric_display_gen.py');
    }
    const c = pr.camera_matrix_world, g = gl.matrix_world, lo = gl.local_bbox_min, hi = gl.local_bbox_max;
    const size = [0, 1, 2].map((i) => (hi[i] - lo[i]) * V.norm(col(g, i))), big = Math.max(...size);
    const unit = big < 1 ? 1000 : big < 30 ? 10 : 1;           // scene in m, cm or mm
    const ax = [0, 1, 2].map((i) => V.normalize(col(g, i)));
    const mid = [0, 1, 2].map((i) => (lo[i] + hi[i]) / 2);
    const cen = V.add(V.matVec(g.slice(0, 3).map((r) => r.slice(0, 3)), mid), col(g, 3));
    const half = size.map((v) => v * unit / 2);
    const C = V.mul(V.matVec(ax, V.sub(col(c, 3), cen)), unit);
    const cam = [0, 1, 2].map((i) => V.matVec(ax, V.normalize(col(c, i))));
    // The face hit by the projector axis becomes +z; the projector's up becomes +y.
    const d = V.mul(cam[2], -1), hit = A.intersectAabb(C, d, half.map((h) => -h), half);
    if (!hit) throw Error('the projector in this config does not point at the block');
    const E = V.add(C, V.mul(d, hit[0]));
    let fa = 0;
    for (let i = 1; i < 3; i++) if (Math.abs(E[i]) / half[i] > Math.abs(E[fa]) / half[fa]) fa = i;
    let ua = -1;
    for (let i = 0; i < 3; i++) if (i !== fa && (ua < 0 || Math.abs(cam[1][i]) > Math.abs(cam[1][ua]))) ua = i;
    const e = (i, s) => [0, 1, 2].map((k) => (k === i ? s : 0));
    const Z = e(fa, Math.sign(E[fa])), Y = e(ua, Math.sign(cam[1][ua]) || 1);
    const X = [Y[1] * Z[2] - Y[2] * Z[1], Y[2] * Z[0] - Y[0] * Z[2], Y[0] * Z[1] - Y[1] * Z[0]];
    const M = [X, Y, Z], cols = cam.map((v) => V.matVec(M, v));
    const camHfov = pr.camera_hfov_deg, hfov = pr.projector_hfov_deg, D = Math.PI / 360;
    return {
      rig: {
        res: [W, H], hfov_deg: hfov, cx: W / 2, cy: H / 2, ior: (cfg.optics && cfg.optics.ior_inside) || 1.5,
        projector: { position: V.matVec(M, C), rotation: [0, 1, 2].map((i) => cols.map((v) => v[i])) },
        glass: { half_mm: M.map((a) => Math.abs(V.dot(a, half))), safe_margin: gl.inner_cube_scale || 0.9, front_axis: 2, front_sign: 1 },
      },
      // The generator that etched these blocks sent ray (i, j) through this pixel.
      rayPixel: (i, j) => {
        const h = 2.5 * Math.tan(camHfov * D) / Math.tan(hfov * D);
        return [i / 255 * W + h, j / 143 * H + h];
      },
      toBlock: (p) => V.matVec(M, V.mul(V.matVec(ax, V.sub(p, cen)), unit)),
    };
  }

  // Straight border rows, found from geometry alone: points exactly on the
  // two border depths that share the outermost design column or row.
  function findRows(rig, pts) {
    const m = A.makeModel(rig, {}), h = rig.glass.half_mm, s = rig.glass.safe_margin, tol = 0.004;
    const depth = new Map();
    for (const p of pts) { const k = Math.round(Math.abs(p[2]) * 500); depth.set(k, (depth.get(k) || 0) + 1); }
    const zb = [...depth].filter(([k]) => k / 500 > h[2] * 0.2).sort((a, b) => b[1] - a[1])[0][0] / 500;
    const cand = [];
    for (const p of pts) {
      if (Math.abs(Math.abs(p[2]) - zb) > tol) continue;
      if (Math.abs(Math.abs(p[0]) - h[0] * s) < tol || Math.abs(Math.abs(p[1]) - h[1] * s) < tol) continue; // block-edge points
      const uv = A.pointToPixel(m, p);
      if (uv) cand.push({ p, uv, back: p[2] < 0 });
    }
    const rows = [];
    for (const [side, k] of [['left', 0], ['right', 0], ['bottom', 1], ['top', 1]]) {
      const n = new Map();
      for (const c of cand) { const q = Math.round(c.uv[k] * 4); n.set(q, (n.get(q) || 0) + 1); }
      const lines = [...n].filter(([, c]) => c >= 40).map(([q]) => q / 4).sort((a, b) => a - b);
      if (!lines.length) continue;
      const at = side === 'left' || side === 'bottom' ? lines[0] : lines[lines.length - 1];
      const on = cand.filter((c) => Math.abs(c.uv[k] - at) < 0.4).sort((a, b) => a.uv[1 - k] - b.uv[1 - k]);
      let run = [];
      const flush = () => { if (run.length >= 12) rows.push({ side, back: run[0].back, points: run.map((c) => c.p), at: run[run.length >> 1].uv[1 - k] }); run = []; };
      for (const c of on) {
        const l = run[run.length - 1];
        if (l && Math.abs(c.uv[1 - k] - l.uv[1 - k]) < 0.4) continue;
        if (l && (c.back !== l.back || c.uv[1 - k] - l.uv[1 - k] > 9)) flush();
        run.push(c);
      }
      flush();
    }
    return rows;
  }

  // A block from design_block.js lists its own rows, already in measuring order.
  const designRows = (design, pts) => design.rows.map((r) => Object.assign({}, r, { points: pts.slice(r.first, r.first + r.count), at: 0 }));

  // How far the light has to move (block axes, mm) for every guide line to sit
  // on one beam.  Each line is judged only by how its own dots spread apart, so
  // lens angle, picture shape and glass index hardly matter.
  function bestMove(model, lines) {
    const at = (d) => { const m = Object.assign({}, model, { C: V.add(model.C, d), warp: null }), out = []; for (const l of lines) { const uv = l.map((p) => A.pointToPixel(m, p)); if (uv.some((q) => !q)) continue; for (const k of [0, 1]) { const a = uv.reduce((t, q) => t + q[k], 0) / uv.length; for (const q of uv) out.push(q[k] - a); } } return out; };
    let d = [0, 0, 0];
    for (let n = 0; n < 6; n++) {
      const r = at(d), J = [0, 1, 2].map((i) => { const e = d.slice(); e[i] += 0.01; return at(e).map((v, k) => (v - r[k]) / 0.01); });
      const M = J.map((a, i) => J.map((b) => a.reduce((t, v, k) => t + v * b[k], 0)).concat(-a.reduce((t, v, k) => t + v * r[k], 0)));
      for (let i = 0; i < 3; i++) M[i][i] += 1e-6;
      for (let i = 0; i < 3; i++) for (let k = 0; k < 3; k++) if (k !== i) { const f = M[k][i] / M[i][i]; for (let j = i; j < 4; j++) M[k][j] -= f * M[i][j]; }
      d = d.map((v, i) => v + M[i][3] / M[i][i]);
    }
    return { move: d, spread: Math.max(...at([0, 0, 0]).map(Math.abs)) * 2 };
  }

  // Readings to take, in an order that pins the pose down early:
  // the middle of each side first, then towards the corners, both layers.
  function chooseTargets(rows) {
    const out = [], sides = ['left', 'right', 'top', 'bottom'];
    const pick = (side, back, f) => {
      const L = side === 'left' || side === 'right' ? H : W;
      const c = rows.filter((r) => r.side === side && r.back === back && r.points.length >= 15 && !out.includes(r))
        .sort((a, b) => Math.abs(a.at / L - f) - Math.abs(b.at / L - f))[0];
      if (c) out.push(c);
    };
    sides.forEach((s) => pick(s, false, 0.5));
    sides.forEach((s) => pick(s, true, 0.25));
    sides.forEach((s) => pick(s, true, 0.75));
    sides.forEach((s) => pick(s, false, 0.15));
    return out;
  }

  // Where a row should show up for this model: centre, unit normal
  // (pointing away from the cloud) and the predicted pixel of each point.
  function predictRow(m, row) {
    const n0 = row.points.length, mid = row.points.slice(n0 >> 2, n0 - (n0 >> 2));
    const uv = mid.map((p) => A.pointToPixel(m, p));
    if (uv.some((q) => !q)) return null;
    const a = uv[0], b = uv[uv.length - 1], len = Math.hypot(b[0] - a[0], b[1] - a[1]);
    let dir = [-(b[1] - a[1]) / len, (b[0] - a[0]) / len];
    const want = { left: [-1, 0], right: [1, 0], bottom: [0, -1], top: [0, 1] }[row.side];
    if (dir[0] * want[0] + dir[1] * want[1] < 0) dir = [-dir[0], -dir[1]];
    return { a, b, dir, point: mid[mid.length >> 1], uv: uv[uv.length >> 1] };
  }
  const reading = (pred, offset) => ({
    point: pred.point, dir: pred.dir,
    uv: [pred.uv[0] + pred.dir[0] * offset, pred.uv[1] + pred.dir[1] * offset],
  });

  // Light a chosen set of etched points through a pose.  Spots shrink where
  // they would also light a point that is not wanted.  mask rows run bottom-up.
  function drawPoints(m, pts, wanted, radius, mask) {
    mask.fill(0);
    const owner = new Uint8Array(W * H), uv = pts.map((p) => A.pointToPixel(m, p));
    uv.forEach((q, i) => {
      if (wanted.has(i) || !q) return;
      const x = Math.floor(q[0]), y = Math.floor(q[1]);
      for (let b = y - 1; b <= y + 1; b++) for (let a = x - 1; a <= x + 1; a++) if (a >= 0 && a < W && b >= 0 && b < H) owner[b * W + a] = 1;
    });
    let missed = 0;
    for (const i of wanted) {
      const q = uv[i];
      const x = q ? Math.floor(q[0]) : -1, y = q ? Math.floor(q[1]) : -1;
      if (x < 0 || x >= W || y < 0 || y >= H) { missed++; continue; }
      for (let b = y - radius; b <= y + radius; b++) for (let a = x - radius; a <= x + radius; a++) {
        if (a < 0 || a >= W || b < 0 || b >= H) continue;
        if (!owner[b * W + a] || (Math.abs(a - x) < 1 && Math.abs(b - y) < 1)) mask[b * W + a] = 1;
      }
    }
    return missed;
  }

  // Smooth picture distortion (cubic in u and v) that a pinhole cannot give,
  // fitted to what is left of the readings.  Scanning laser projectors have it.
  const powers = [[0, 0], [1, 0], [0, 1], [2, 0], [1, 1], [0, 2], [3, 0], [2, 1], [1, 2], [0, 3]];
  function warpFrom(c) {
    return (q) => {
      const x = q[0] / W * 2 - 1, y = q[1] / H * 2 - 1; let u = q[0], v = q[1];
      powers.forEach(([a, b], k) => { const t = Math.pow(x, a) * Math.pow(y, b); u += c[k] * t; v += c[k + 10] * t; });
      return [u, v];
    };
  }
  function fitWarp(model, observations) {
    const base = Object.assign({}, model, { warp: null }), n = 20, M = Array.from({ length: n }, (_, i) => { const r = new Array(n + 1).fill(0); r[i] = 1 / 16; return r; });
    const add = (row, r) => { for (let i = 0; i < n; i++) { for (let j = 0; j < n; j++) M[i][j] += row[i] * row[j]; M[i][n] += row[i] * r; } };
    for (const o of observations) {
      const q = A.pointToPixel(base, o.point); if (!q) continue;
      const x = q[0] / W * 2 - 1, y = q[1] / H * 2 - 1, t = powers.map(([a, b]) => Math.pow(x, a) * Math.pow(y, b)), d = [o.uv[0] - q[0], o.uv[1] - q[1]];
      for (const e of o.dir ? [o.dir] : [[1, 0], [0, 1]]) add(t.map((k) => k * e[0]).concat(t.map((k) => k * e[1])), d[0] * e[0] + d[1] * e[1]);
    }
    for (let i = 0; i < n; i++) for (let k = 0; k < n; k++) if (k !== i) { const f = M[k][i] / M[i][i]; for (let j = i; j <= n; j++) M[k][j] -= f * M[i][j]; }
    return warpFrom(M.map((r, i) => r[n] / r[i]));
  }

  // Places for tuning the middle of the picture.
  const places = [[0.5, 0.5], [0.2, 0.5], [0.8, 0.5], [0.5, 0.2], [0.5, 0.8]];
  // Pixels in the gaps BETWEEN dots, around place k (or all over the picture when
  // k is undefined).  Lit together they hit nothing if the alignment is right, so
  // that part of the block goes dark; a few px off, they hit dots and it glows.
  // The best gaps are empty in the middle and closely surrounded by dots, so that a
  // small error in any direction shows.  They are spread evenly over the area.
  function gaps(uv, k) {
    const g = new Map(), all = k === undefined, x0 = all ? 0 : places[k][0] * W - 200, y0 = all ? 0 : places[k][1] * H - 120, w = all ? W : 400, h = all ? H : 240, step = all ? 2 : 1, cell = all ? 80 : 40, per = all ? 5 : 2;
    for (const q of uv) { if (!q) continue; const t = (q[0] >> 4) * 4096 + (q[1] >> 4); if (!g.has(t)) g.set(t, []); g.get(t).push(q); }
    const best = new Map(), ring = [0, 1, 2, 3, 4, 5, 6, 7].map((i) => [5 * Math.cos(i * Math.PI / 4), 5 * Math.sin(i * Math.PI / 4)]);
    for (let y = Math.max(8, Math.floor(y0)); y < Math.min(H - 8, y0 + h); y += step) for (let x = Math.max(8, Math.floor(x0)); x < Math.min(W - 8, x0 + w); x += step) {
      const near = []; let clear = true;
      for (let a = -1; a <= 1 && clear; a++) for (let b = -1; b <= 1 && clear; b++) for (const q of g.get(((x >> 4) + a) * 4096 + (y >> 4) + b) || []) { const u = q[0] - x - 0.5, v = q[1] - y - 0.5, d = u * u + v * v; if (d < 17) { clear = false; break; } if (d < 130) near.push([u, v, d]); }
      if (!clear || near.length < 5) continue;
      let c = 0, lo = 1e9, sum = 0; for (const q of near) c += Math.exp(-q[2] / 8);
      for (const r of ring) { let e = 0; for (const q of near) e += Math.exp(-((q[0] - r[0]) ** 2 + (q[1] - r[1]) ** 2) / 8); sum += e / 8; lo = Math.min(lo, e); }
      const t = Math.floor((x - x0) / cell) * 100 + Math.floor((y - y0) / cell); if (!best.has(t)) best.set(t, []); best.get(t).push([sum + lo - 4 * c, x, y]);
    }
    const out = [];
    for (const list of best.values()) {
      list.sort((a, b) => b[0] - a[0]); let n = 0;
      for (const [, x, y] of list) { if (n >= per) break; if (out.every((o) => Math.abs(o[0] - x) > 9 || Math.abs(o[1] - y) > 9)) { out.push([x, y]); n++; } }
    }
    return out;
  }
  // indices with the most room around them on the projector picture
  function clearest(uv, list, keep) {
    const g = new Map(), key = (q, a, b) => ((q[0] >> 3) + a) + ',' + ((q[1] >> 3) + b);
    uv.forEach((q, i) => { if (!q) return; const k = key(q, 0, 0); if (!g.has(k)) g.set(k, []); g.get(k).push(i); });
    return list.filter((i) => uv[i]).map((i) => { let d = 99; for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (const j of g.get(key(uv[i], a, b)) || []) if (j !== i) d = Math.min(d, Math.hypot(uv[j][0] - uv[i][0], uv[j][1] - uv[i][1])); return [d, i]; }).sort((a, b) => b[0] - a[0]).slice(0, keep).map((q) => q[1]);
  }

  // Old ProjectorImage.png -> the etched points it was meant to light.  Its
  // 5x5 cell in column i, row j from the TOP was written for ray (i, j).
  function decodeOldImage(conf, pts, cells) {
    const m = A.makeModel(conf.rig, {}), grid = new Map();
    pts.forEach((p, i) => {
      const q = A.pointToPixel(m, p);
      if (!q) return;
      const o = conf.rayPixel(0, 0), a = (q[0] - o[0]) / W * 255, b = (q[1] - o[1]) / H * 143, ia = Math.round(a), ib = Math.round(b);
      if (Math.abs(a - ia) < 0.03 && Math.abs(b - ib) < 0.03) grid.set(ib * 256 + ia, i);
    });
    const out = new Set();
    for (const [i, j] of cells) { const k = grid.get(j * 256 + i); if (k !== undefined) out.add(k); }
    return out;
  }

  // Pose with the projector moved straight back along its own axis, so the
  // whole border falls inside the picture.
  function backedOff(rig, mm) {
    return Object.assign({}, rig, { projector: { position: A.makeModel(rig, { tz: mm }).C, rotation: rig.projector.rotation } });
  }

  return { W, H, parseDxf, parseConfig, findRows, designRows, bestMove, chooseTargets, predictRow, reading, drawPoints, warpFrom, fitWarp, gaps, clearest, places, decodeOldImage, backedOff };
});
