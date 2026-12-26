// The walls of a map as round ducts. Returns runs of [x, y, radius] in metres from the lower left corner
// of the map, one point every STEP. Only for display: the LiDAR and the physics keep using the map cells,
// and the side of a duct that faces the track is where the wall cells begin.
window.traceDucts = function ({ w, h, k }, R) { // k: 0 wall, 1 unknown, 2 free, first row on top
  const DUCT = 0.165, WIDE = 0.65, STEP = 0.04; // radius; a wall thinner than WIDE between two lanes is one duct
  const solid = (x, y) => x >= 0 && y >= 0 && x < w && y < h && !k[y * w + x], N = w + 1;
  // 1. Follow the cell edges around every wall, with the wall on the right hand (image coordinates, y down).
  const DX = [1, 0, -1, 0], DY = [0, 1, 0, -1], seen = new Uint8Array(N * (h + 1)), loops = [];
  const edge = (x, y, d) => d === 0 ? solid(x, y) && !solid(x, y - 1) : d === 1 ? solid(x - 1, y) && !solid(x, y) : d === 2 ? solid(x - 1, y - 1) && !solid(x - 1, y) : solid(x, y - 1) && !solid(x - 1, y - 1);
  const near = Math.max(2, Math.ceil(0.15 / R)); // map images often have an unknown rim between wall and floor
  const open = (x, y, d) => { // is there floor on the left of this edge?
    let cx = d === 0 || d === 3 ? x : x - 1, cy = d < 2 ? y : y - 1; if (d === 1) cx = x; if (d === 0) cy = y - 1; if (d === 2) cy = y; if (d === 3) cx = x - 1;
    const nx = DY[d], ny = -DX[d];
    for (let i = 0; i <= near; i++) { const a = cx + nx * i, b = cy + ny * i; if (a < 0 || b < 0 || a >= w || b >= h) return false; const c = k[b * w + a]; if (c === 2) return true; if (!c) return false; } return false;
  };
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    if (k[y * w + x] || (y && !k[(y - 1) * w + x]) || seen[y * N + x] & 1) continue;
    const pts = []; let a = x, b = y, d = 0;
    while (!(seen[b * N + a] & 1 << d)) {
      seen[b * N + a] |= 1 << d; pts.push([(a + DX[d] / 2) * R, (h - b - DY[d] / 2) * R, open(a, b, d)]);
      a += DX[d]; b += DY[d]; d = [d + 3, d, d + 1, d + 2].map(q => q & 3).find(q => edge(a, b, q));
    }
    if (pts.some(p => p[2])) loops.push(pts);
  }
  // 2. Smooth the cell steps away and put a point every STEP.
  const walls = [], G = 0.6, bins = new Map(), key = (i, j) => i * 65536 + j;
  for (const loop of loops) {
    let p = loop; const n = p.length, m = Math.max(1, Math.min(n >> 3, Math.round(0.06 / R)));
    for (let pass = 0; pass < 3; pass++) { // a box filter three times is close to a Gaussian
      const q = []; let sx = 0, sy = 0; for (let i = -m; i <= m; i++) { const c = p[(i + n * m) % n]; sx += c[0]; sy += c[1]; }
      for (let i = 0; i < n; i++) { q.push([sx / (2 * m + 1), sy / (2 * m + 1), p[i][2]]); const a = p[(i - m + n * m) % n], b = p[(i + m + 1) % n]; sx += b[0] - a[0]; sy += b[1] - a[1]; } p = q;
    }
    let len = 0; for (let i = 0; i < n; i++) len += Math.hypot(p[(i + 1) % n][0] - p[i][0], p[(i + 1) % n][1] - p[i][1]);
    const count = Math.max(4, Math.round(len / STEP)), out = []; let i = 0, at = 0;
    for (let j = 0; j < count; j++) {
      const t = j * len / count; let a, b, d; for (;;) { a = p[i % n]; b = p[(i + 1) % n]; d = Math.hypot(b[0] - a[0], b[1] - a[1]); if (at + d >= t || i >= n - 1) break; at += d; i++; }
      const f = d ? Math.min(1, (t - at) / d) : 0; out.push({ x: a[0] + (b[0] - a[0]) * f, y: a[1] + (b[1] - a[1]) * f, open: a[2] });
    }
    out.forEach((o, j) => { const a = out[(j + count - 1) % count], b = out[(j + 1) % count], d = Math.hypot(b.x - a.x, b.y - a.y) || 1; o.nx = (b.y - a.y) / d; o.ny = -(b.x - a.x) / d; }); // into the wall
    const from = Math.max(0, out.findIndex(o => o.open)); // a ragged edge hides the floor here and there: close gaps of up to 0.8 m
    for (let j = 1, gap = 0; j <= count; j++) { const o = out[(from + j) % count]; if (!o.open) { gap++; continue; } if (gap && gap * STEP <= 0.8) for (let q = 1; q <= gap; q++) out[(from + j - q + count) % count].open = true; gap = 0; }
    walls.push(out); for (const o of out) if (o.open) { const c = key(Math.floor(o.x / G), Math.floor(o.y / G)); bins.has(c) ? bins.get(c).push(o) : bins.set(c, [o]); }
  }
  const around = (x, y, fn) => { const a = Math.floor(x / G), b = Math.floor(y / G); for (let i = -1; i <= 1; i++) for (let j = -1; j <= 1; j++) (bins.get(key(a + i, b + j)) || []).forEach(fn); };
  // 3. Lay the ducts inside the wall, touching its edge.
  const runs = [], laid = new Map(), cell = (x, y) => key(Math.floor(x / 0.08), Math.floor(y / 0.08)); let id = 0;
  for (const wall of walls) {
    const n = wall.length; let beside = false; // a speck of noise next to a wall is no duct of its own
    if (n * STEP < 0.6) { around(wall[0].x, wall[0].y, q => { if (!wall.includes(q) && Math.hypot(q.x - wall[0].x, q.y - wall[0].y) < 0.4) beside = true; }); if (beside) continue; }
    for (const o of wall) {
      o.r = DUCT; o.thin = false; if (!o.open) continue; let best = WIDE / 2;
      around(o.x, o.y, q => { const x = q.x - o.x, y = q.y - o.y, c = x * o.nx + y * o.ny, d = x * x + y * y; if (c > 0 && c * c > 0.72 * d && q.nx * o.nx + q.ny * o.ny < -0.5) best = Math.min(best, d / (2 * c)); });
      if (best < WIDE / 2) { o.r = best; o.thin = true; }
    }
    const span = Math.min(n >> 2, Math.round(0.24 / STEP)), rs = wall.map((_, i) => { let s = 0; for (let j = -span; j <= span; j++) s += wall[(i + j + n) % n].r; return s / (2 * span + 1); });
    let run = null; const end = () => { if (run && run.length > 1) runs.push(run); run = null; };
    const first = Math.max(0, wall.findIndex(o => !o.open)); let closed = wall.every(o => o.open);
    for (let j = 0; j < n; j++) {
      const i = (first + j) % n, o = wall[i], r = rs[i], x = o.x + o.nx * r, y = o.y + o.ny * r; if (!o.open) { end(); continue; }
      let gap = r; around(x, y, q => { gap = Math.min(gap, Math.hypot(q.x - x, q.y - y)); }); if (gap < 0.85 * r) continue; // the inside of a sharp corner
      if (o.thin) { // both sides of a thin wall lead to the same duct: lay it once
        let twice = false; for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (const q of laid.get(cell(x + a * 0.08, y + b * 0.08)) || []) if (Math.abs(q[2] - id - j) > 25 && Math.hypot(q[0] - x, q[1] - y) < 0.09) twice = true;
        if (twice) { if (run) run.push([x, y, Math.max(r, 0.08)]); end(); closed = false; continue; }
        const c = cell(x, y); laid.has(c) ? laid.get(c).push([x, y, id + j]) : laid.set(c, [[x, y, id + j]]);
      }
      const last = run && run[run.length - 1], d = last ? Math.hypot(x - last[0], y - last[1]) : STEP; if (d > 0.8) { end(); closed = false; } else if (d < STEP * 0.7) continue;
      (run = run || []).push([x, y, Math.max(r, 0.08)]);
    }
    if (closed && run && run.length > 2 && Math.hypot(run[0][0] - run[run.length - 1][0], run[0][1] - run[run.length - 1][1]) < 0.8) run.push(run[0]);
    if (!runs.length || run) { if (run && run.length === 1) run.push([run[0][0] + 0.02, run[0][1], run[0][2]]); end(); }
    id += n + 100;
  }
  // 4. Bridge the skipped points and take the kinks out of the centre lines.
  return runs.map(run => {
    const p = [run[0]]; for (let i = 1; i < run.length; i++) { const a = run[i - 1], b = run[i], m = Math.max(1, Math.round(Math.hypot(b[0] - a[0], b[1] - a[1]) / STEP)); for (let j = 1; j <= m; j++) p.push(a.map((v, q) => v + (b[q] - v) * j / m)); }
    const n = p.length, loop = n > 8 && run[0] === run[run.length - 1], m = 4; let q = p;
    for (let pass = 0; pass < 2; pass++) { const c = q; q = c.map((v, i) => { const e = loop ? m : Math.min(m, i, n - 1 - i), s = [0, 0, 0]; for (let j = -e; j <= e; j++) { const o = c[loop ? (i + j + n - 1) % (n - 1) : i + j]; s[0] += o[0]; s[1] += o[1]; s[2] += o[2]; } return s.map(u => u / (2 * e + 1)); }); }
    return q;
  });
};
