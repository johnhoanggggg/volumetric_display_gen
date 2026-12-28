// Self-check for block_core.js:  node alignment_tool/test_block_core.js
// Builds a synthetic config and etched cloud, finds the border rows in it and
// recovers a hidden projector pose from simulated line readings.
const A = require('./alignment_core.js'), B = require('./block_core.js');
let failures = 0, seed = 5;
const check = (ok, msg) => { console.log((ok ? 'PASS ' : 'FAIL ') + msg); if (!ok) failures++; };
const rnd = () => { seed = seed * 48271 % 2147483647; return seed / 2147483647; };

// 100 x 70 x 30 mm block; projector at y = -140 mm, 50 mm up, 20 degrees down.
const c = Math.cos(20 * Math.PI / 180), s = Math.sin(20 * Math.PI / 180);
const cfg = {
  projector: { projector_hfov_deg: 34, camera_hfov_deg: 46, camera_matrix_world: [[1, 0, 0, 0], [0, s, -c, -0.14], [0, c, s, 0.05], [0, 0, 0, 1]] },
  glass: { matrix_world: [[0.05, 0, 0, 0], [0, 0.015, 0, 0], [0, 0, 0.035, 0], [0, 0, 0, 1]], local_bbox_min: [-1, -1, -1], local_bbox_max: [1, 1, 1], inner_cube_scale: 0.9 },
  optics: { ior_inside: 1.5 },
};
const conf = B.parseConfig(cfg), m0 = A.makeModel(conf.rig, {});
check(conf.rig.glass.half_mm.every((v, i) => Math.abs(v - [50, 35, 15][i]) < 1e-6), 'block size and axes read from the config');
check(Math.abs(conf.rig.projector.position[2] - 140) < 1e-6 && Math.abs(conf.rig.projector.position[1] - 50) < 1e-6, 'projector position in block axes');

const pts = [], keys = [];
const at = (i, j, z) => { const r = A.pixelToRay(m0, ...conf.rayPixel(i, j)); if (!r) return; pts.push(A._vec.add(r.entry, A._vec.mul(r.dir, (z - r.entry[2]) / r.dir[2]))); keys.push([i, j]); };
const layer = (n) => (Math.floor(n / 20) % 2 ? 13.5 : -13.5);
for (let i = 0; i < 256; i++) { at(i, 0, layer(i)); at(i, 143, layer(i)); }
for (let j = 0; j < 144; j++) { at(0, j, layer(j)); at(255, j, layer(j)); }
const border = pts.length;
for (let i = 2; i < 254; i++) for (let j = 2; j < 142; j++) at(i, j, (rnd() * 2 - 1) * 13.4);

const rows = B.findRows(conf.rig, pts), order = B.chooseTargets(rows);
check(['left', 'right', 'top', 'bottom'].every((k) => rows.filter((r) => r.side === k).length >= 6), `${rows.length} border rows found on all four sides`);
check(order.length === 16, '16 targets chosen');

const rig = B.backedOff(conf.rig, 15), truth = { tx: 1.4, ty: -0.9, tz: 2, rx: 0.4, ry: -0.5, rz: 0.6 }, mt = A.makeModel(rig, truth), obs = [];
let fit = { model: A.makeModel(rig, {}) };
for (const row of order.concat(rows.filter((r) => r.points.length >= 15 && !order.includes(r)).slice(0, 8))) {
  const p = B.predictRow(fit.model, row), t = A.pointToPixel(mt, p.point);
  obs.push(B.reading(p, Math.round((t[0] - p.uv[0]) * p.dir[0] + (t[1] - p.uv[1]) * p.dir[1])));
  fit = A.solve(rig, obs, { sigmaPx: 0.7 });
}
let worst = 0;
for (let i = border; i < pts.length; i += 97) { const a = A.pointToPixel(mt, pts[i]), b = A.pointToPixel(fit.model, pts[i]); worst = Math.max(worst, Math.hypot(a[0] - b[0], a[1] - b[1])); }
check(worst < 1.8, `worst error over the cloud ${worst.toFixed(2)} px after ${obs.length} readings (RMS ${fit.rms.toFixed(2)})`);

const want = new Set(); for (let i = border; i < pts.length; i++) if (pts[i][2] > 13) want.add(i);
const mask = new Uint8Array(B.W * B.H); B.drawPoints(fit.model, pts, want, 2, mask);
let ok = 0, bad = 0;
pts.forEach((p, i) => { const q = A.pointToPixel(mt, p), x = Math.floor(q[0]), y = Math.floor(q[1]); if (x >= 0 && y >= 0 && x < B.W && y < B.H && mask[y * B.W + x]) want.has(i) ? ok++ : bad++; });
check(ok / want.size > 0.8 && bad / want.size < 0.1, `front layer: ${ok} of ${want.size} wanted points lit, ${bad} strays`);

const cells = [...want].map((i) => keys[i]), dec = B.decodeOldImage(conf, pts, cells);
check(dec.size === want.size && [...dec].every((i) => want.has(i)), 'old image cells map back to the right points');

// ---------- a block from design_block.js ----------
const D = require('./design_block.js'), nb = D.design({ sweeps: 25 }), nc = B.parseConfig(nb.config), np = B.parseDxf(D.toDxf(nb.points)).map(nc.toBlock);
check(np.length === nb.points.length && np.every((p, i) => p.every((v, k) => Math.abs(v - nb.points[i][k]) < 0.001)), `designed block: ${np.length} points survive the DXF round trip`);
const nrows = B.designRows(nc.design, np), lines = nc.design.guides.map((g) => np.slice(g.first, g.first + g.count)), cloud = np.slice(nc.design.cloud.first, nc.design.cloud.first + nc.design.cloud.count);
const n0 = A.makeModel(nc.rig, {});
check(nrows.every((r) => { const p = B.predictRow(n0, r), q = r.points.map((x) => A.pointToPixel(n0, x)); return q.every((x) => Math.abs((x[0] - p.uv[0]) * p.dir[0] + (x[1] - p.uv[1]) * p.dir[1]) < 0.1 && x[0] > 45 && x[0] < 1235 && x[1] > 45 && x[1] < 675); }), `${nrows.length} rows are straight and at least 45 px inside the picture`);
const still = B.bestMove(n0, lines), away = B.bestMove(A.makeModel({ ...nc.rig, projector: { ...nc.rig.projector, position: A._vec.add(nc.rig.projector.position, [4, -3, 6]) } }, { rx: 1, dhfov: 1 }), lines).move;
check(still.spread < 0.1 && Math.hypot(away[0] + 4, away[1] - 3, away[2] + 6) < 0.3, 'guide lines give the way back to the planned position');
const crowded = (m) => { const uv = cloud.map((p) => A.pointToPixel(m, p)), g = new Map(), key = (q, a, b) => ((q[0] >> 3) + a) * 1000 + (q[1] >> 3) + b; uv.forEach((q, i) => { const k = key(q, 0, 0); if (!g.has(k)) g.set(k, []); g.get(k).push(i); }); return uv.filter((q, i) => { for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (const j of g.get(key(q, a, b)) || []) if (j !== i && Math.hypot(uv[j][0] - q[0], uv[j][1] - q[1]) < 3.5) return true; return false; }).length / uv.length; };
const wc = Math.max(...[[3, 0, 0], [0, 3, 0], [0, 0, 5], [-2, 2, 3]].map((d) => crowded({ ...n0, C: A._vec.add(n0.C, d) })));
check(wc < 0.01, `with the projector 3 to 5 mm off, ${(100 * wc).toFixed(1)} % of dots come close to another`);
process.exit(failures ? 1 : 0);
