// 3D view. Draws the same primitives as the 2D view in gui.js (see scene() there) with three.js.
window.View3D = class {
  constructor(canvas) {
    const T = window.THREE; this.T = T; this.cv = canvas;
    this.r = new T.WebGLRenderer({ canvas, antialias: true });
    this.s = new T.Scene(); this.c = new T.PerspectiveCamera(45, 1, 0.05, 2000); this.c.up.set(0, 0, 1);
    this.s.add(new T.HemisphereLight(0xffffff, 0x8a8f98, 2.2));
    const sun = new T.DirectionalLight(0xffffff, 1.6); sun.position.set(-3, -5, 9); this.s.add(sun);
    this.cam = { x: 0, y: 0, d: 7, az: -Math.PI / 2, el: 0.6 };
    this.unit = new T.BoxGeometry(1, 1, 1); this.round = new T.CylinderGeometry(0.5, 0.5, 1, 24); this.round.rotateX(Math.PI / 2);
    this.lines = this.batch(new T.MeshBasicMaterial({ vertexColors: true, transparent: true, side: T.DoubleSide, depthWrite: false }), T.Mesh);
    this.dots = this.batch(new T.PointsMaterial({ vertexColors: true, transparent: true, size: 3, sizeAttenuation: false }), T.Points);
    this.boxes = []; this.cars = new Map(); this.texts = [];
  }
  batch(mat, Kind) { const g = new this.T.BufferGeometry(), o = new Kind(g, mat); o.frustumCulled = false; this.s.add(o); return o; }
  fill(o, pos, col) {
    const g = o.geometry, A = this.T.BufferAttribute, n = pos.length / 3;
    if (!g.attributes.position || g.attributes.position.count < n) { const cap = Math.max(1024, n * 2); g.dispose(); g.setAttribute('position', new A(new Float32Array(cap * 3), 3)); g.setAttribute('color', new A(new Float32Array(cap * 4), 4)); }
    g.attributes.position.array.set(pos); g.attributes.color.array.set(col); g.attributes.position.needsUpdate = g.attributes.color.needsUpdate = true; g.setDrawRange(0, n);
  }
  rgba(css) { const m = css[0] === '#' ? [1, 3, 5].map(i => parseInt(css.slice(i, i + 2), 16)) : css.match(/[\d.]+/g).map(Number), c = new this.T.Color().setRGB(m[0] / 255, m[1] / 255, m[2] / 255, this.T.SRGBColorSpace); return [c.r, c.g, c.b, m[3] === undefined ? 1 : m[3]]; }

  // The walls are ribbed ducts lying on the floor, see ducts.js.
  setMap(grid, info, colors, ground) {
    const T = this.T; if (this.map) { this.s.remove(this.map); this.map.traverse(o => { if (o.material) { o.material.map?.dispose(); o.material.dispose(); } o.geometry?.dispose(); }); this.map = null; }
    if (!grid) return;
    const { w, h } = grid.levels[0], R = info.resolution, m = this.map = new T.Group(), tex = new T.CanvasTexture(ground); tex.colorSpace = T.SRGBColorSpace; tex.anisotropy = 8;
    const floor = new T.Mesh(new T.PlaneGeometry(w * R, h * R), new T.MeshBasicMaterial({ map: tex })); floor.position.set(w * R / 2, h * R / 2, -0.01); m.add(floor);
    const color = new T.Color().setRGB(...this.rgba(colors.duct).slice(0, 3)), mat = new T.MeshPhongMaterial({ color, vertexColors: true, specular: 0x2c2e31, shininess: 18, side: T.DoubleSide });
    const S = 16, pos = [], idx = [], shade = [];
    for (const run of grid.ducts.runs) {
      const n = run.length, base = pos.length / 3;
      for (let i = -1; i <= n; i++) { // one more ring of size zero at each end closes the duct
        const q = Math.max(0, Math.min(n - 1, i)), p = run[q], a = run[Math.max(0, q - 1)], b = run[Math.min(n - 1, q + 1)], d = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
        const nx = -(b[1] - a[1]) / d, ny = (b[0] - a[0]) / d, r = i === q ? p[2] * (q % 2 ? 0.93 : 1) : 0;
        for (let j = 0; j < S; j++) { const t = 2 * Math.PI * j / S, c = r * Math.cos(t); pos.push(p[0] + nx * c, p[1] + ny * c, p[2] + r * Math.sin(t)); const g = q % 2 ? 0.45 : 1.15; shade.push(g, g, g); }
      }
      for (let i = 0; i <= n; i++) for (let j = 0; j < S; j++) { const a = base + i * S + j, b = base + i * S + (j + 1) % S; idx.push(a, a + S, b, b, a + S, b + S); }
    }
    const geo = new T.BufferGeometry(); geo.setAttribute('position', new T.Float32BufferAttribute(pos, 3)); geo.setAttribute('color', new T.Float32BufferAttribute(shade, 3)); geo.setIndex(idx); geo.computeVertexNormals();
    const ducts = new T.Mesh(geo, mat); ducts.frustumCulled = false; m.add(ducts);
    m.position.set(info.origin[0], info.origin[1], 0); m.rotation.z = info.origin[2]; this.s.add(m);
  }
  carMesh(v, color, ink) {
    const T = this.T, g = new T.Group(), L = v.length, B = v.width, wb = v.wheelbase, c = v.center_offset, col = new T.Color().setRGB(...this.rgba(color).slice(0, 3)), dark = new T.Color().setRGB(0.02, 0.02, 0.025);
    const box = (x, y, z, a, b, h, k) => { const m = new T.Mesh(this.unit, new T.MeshLambertMaterial({ color: k, transparent: true })); m.scale.set(a, b, h); m.position.set(c + x, y, z); g.add(m); return m; };
    box(0, 0, 0.06, L * 0.86, B * 0.5, 0.05, dark); box(-0.02, 0, 0.105, L * 0.62, B * 0.56, 0.05, col); box(L * 0.36, 0, 0.075, L * 0.2, B * 0.42, 0.04, col);
    box(L / 2 - 0.02, 0, 0.05, 0.04, B * 0.92, 0.03, col); box(-L / 2 + 0.025, 0, 0.17, 0.05, B * 0.85, 0.015, col); box(-L / 2 + 0.03, 0, 0.13, 0.015, B * 0.3, 0.07, dark);
    const cyl = (x, y, z, r, h, k, lie) => { const m = new T.Mesh(this.round, new T.MeshLambertMaterial({ color: k, transparent: true })); m.scale.set(2 * r, 2 * r, h); if (lie) m.rotation.x = Math.PI / 2; const p = new T.Group(); p.position.set(c + x, y, z); p.add(m); g.add(p); return p; };
    for (const s of [1, -1]) cyl(-wb / 2, s * (B / 2 - 0.03), 0.052, 0.052, 0.05, dark, true);
    g.front = [1, -1].map(s => cyl(wb / 2, s * (B / 2 - 0.03), 0.052, 0.052, 0.05, dark, true));
    if (v.lidar) { const p = cyl(v.lidar[0] - c, v.lidar[1], 0.155, 0.04, 0.06, dark); p.userData.lidar = true; } return g;
  }
  draw(list, v, w, h, dpr, bg, dotSize) {
    const T = this.T, k = this.cam, pos = [], col = [], dp = [], dc = [], px = 2 * Math.tan(Math.PI / 8) * k.d / h; let lift = 0.012, nb = 0; const live = new Set();
    this.r.setPixelRatio(dpr); this.r.setSize(w, h, false); this.c.aspect = w / h; this.c.updateProjectionMatrix(); this.place();
    this.s.background = new T.Color().setRGB(...this.rgba(bg).slice(0, 3)); if (this.map) this.map.visible = false;
    this.texts.forEach(t => { this.s.remove(t); t.material.map.dispose(); t.material.dispose(); }); this.texts = [];
    for (const p of list) {
      if (p.t === 'map') { if (this.map) this.map.visible = true; continue; }
      if (p.t === 'line') {
        const q = p.close ? [...p.pts, p.pts[0]] : p.pts, W = Math.max(0.008, p.m || p.w * px) / 2, c = this.rgba(p.color); c[3] *= p.a ?? 1; lift += 0.0015; const z = lift;
        for (let i = 0; i + 1 < q.length; i++) {
          const [x0, y0] = q[i], [x1, y1] = q[i + 1], d = Math.hypot(x1 - x0, y1 - y0); if (!d) continue; const ex = (x1 - x0) / d * W * 0.6, ey = (y1 - y0) / d * W * 0.6, nx = -(y1 - y0) / d * W, ny = (x1 - x0) / d * W;
          const a = [x0 - ex + nx, y0 - ey + ny, z], b = [x0 - ex - nx, y0 - ey - ny, z], e = [x1 + ex - nx, y1 + ey - ny, z], f = [x1 + ex + nx, y1 + ey + ny, z];
          pos.push(...a, ...b, ...e, ...a, ...e, ...f); for (let j = 0; j < 6; j++) col.push(...c);
        }
      } else if (p.t === 'area') {
        const c = this.rgba(p.color); c[3] *= p.a ?? 1; for (let i = 1; i + 1 < p.pts.length; i++) { for (const q of [p.pts[0], p.pts[i], p.pts[i + 1]]) { pos.push(q[0], q[1], 0.006); col.push(...c); } }
      } else if (p.t === 'dots') {
        p.pts.forEach((q, i) => { dp.push(q[0], q[1], p.z ?? 0.05); dc.push(...this.rgba(p.colors && p.colors[i] || p.color)); });
      } else if (p.t === 'box') {
        const kind = p.round ? this.round : this.unit; let m = this.boxes[nb]; if (!m) { m = new T.Mesh(kind, new T.MeshLambertMaterial({ transparent: true })); this.s.add(m); this.boxes.push(m); }
        nb++; const c = this.rgba(p.color); m.visible = true; m.geometry = kind; m.material.color.setRGB(c[0], c[1], c[2]); m.material.opacity = p.a3 ?? c[3]; m.material.depthWrite = m.material.opacity >= 1;
        const H = Math.max(0.02, p.size[2] || 0.02); m.scale.set(p.size[0], p.size[1], H); m.position.set(p.pose[0], p.pose[1], H / 2); m.rotation.z = p.pose[2];
      } else if (p.t === 'car') {
        const id = p.id + p.color + JSON.stringify(v); live.add(id); let m = this.cars.get(id); if (!m) { m = this.carMesh(v, p.color); this.s.add(m); this.cars.set(id, m); }
        m.position.set(p.pose[0], p.pose[1], 0); m.rotation.z = p.pose[2]; const z = Math.max(1, 26 * px / v.length); m.scale.setScalar(z);
        m.front.forEach(f => { f.rotation.z = p.steer || 0; }); m.traverse(o => { if (o.material) { o.material.opacity = p.ghost ? 0.5 : 1; } });
      } else if (p.t === 'text') {
        const c = document.createElement('canvas'), g = c.getContext('2d'); c.width = 256; c.height = 48; g.font = '500 30px "IBM Plex Sans KR",sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.lineWidth = 8; g.strokeStyle = bg; g.strokeText(p.text, 128, 24); g.fillStyle = p.color; g.fillText(p.text, 128, 24);
        const s = new T.Sprite(new T.SpriteMaterial({ map: new T.CanvasTexture(c), depthTest: false })); s.scale.set(128 * px, 24 * px, 1); s.position.set(p.pose[0], p.pose[1], 0.4); this.s.add(s); this.texts.push(s);
      }
    }
    for (let i = nb; i < this.boxes.length; i++) this.boxes[i].visible = false;
    for (const [id, m] of this.cars) if (!live.has(id)) { this.s.remove(m); m.traverse(o => o.material && o.material.dispose()); this.cars.delete(id); }
    this.fill(this.lines, pos, col); this.dots.material.size = dotSize * dpr; this.fill(this.dots, dp, dc); this.r.render(this.s, this.c);
  }
  place() { const k = this.cam, c = Math.cos(k.el); this.c.position.set(k.x + k.d * c * Math.cos(k.az), k.y + k.d * c * Math.sin(k.az), k.d * Math.sin(k.el)); this.c.lookAt(k.x, k.y, 0.05); this.c.updateMatrixWorld(); }
  toWorld(px, py, w, h) {
    const T = this.T; this.place(); const r = new T.Raycaster(); r.setFromCamera(new T.Vector2(px / w * 2 - 1, 1 - py / h * 2), this.c);
    const o = r.ray.origin, d = r.ray.direction, t = d.z < -1e-3 ? -o.z / d.z : 0; return t > 0 && t < 1500 ? [o.x + d.x * t, o.y + d.y * t] : null;
  }
  orbit(dx, dy) { this.cam.az -= dx * 0.006; this.cam.el = Math.max(0.08, Math.min(1.55, this.cam.el + dy * 0.005)); }
  zoom(k) { this.cam.d = Math.max(0.8, Math.min(400, this.cam.d / k)); }
};
