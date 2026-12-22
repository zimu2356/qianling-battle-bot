// qianling armor controller: BFS flow-fields to objectives, focus fire, lead shots, halt-to-fire.
const FP = 65536, FULL = 4096;
let rules, map, side, fields = [], spawn = null, mem = new Map(), lastTick = 0;

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= map.width || ty >= map.height) return false;
  return (rules.terrainSpeed[map.terrain[ty * map.width + tx]] ?? 0) > 0;
}
// Dijkstra flow field (integer costs x10, Dial bucket queue) from a tile
let passArr = null, costArr = null;
function buildArrays() {
  const W = map.width, H = map.height, N = W * H;
  passArr = new Uint8Array(N); costArr = new Int32Array(N);
  for (let i = 0; i < N; i++) {
    const sp = (rules.terrainSpeed[map.terrain[i]] ?? 0) / FP;
    passArr[i] = sp > 0 ? 1 : 0;
    costArr[i] = sp > 0 ? Math.round(10 / Math.max(sp, 0.2)) : 0;
  }
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const i = y * W + x;
    if (!passArr[i]) continue;
    if (x === 0 || !passArr[i - 1] || x === W - 1 || !passArr[i + 1] || y === 0 || !passArr[i - W] || y === H - 1 || !passArr[i + W]) costArr[i] += 12;
  }
}
function flowField(gx, gy) {
  const W = map.width, H = map.height, N = W * H;
  const d = new Float32Array(N).fill(1e9);
  let goal = -1;
  outer: for (let r = 0; r < 12; r++)
    for (let y = gy - r; y <= gy + r; y++) for (let x = gx - r; x <= gx + r; x++)
      if (x >= 0 && y >= 0 && x < W && y < H && passArr[y * W + x]) { goal = y * W + x; break outer; }
  if (goal < 0) return d;
  const di = new Int32Array(N).fill(1e9);
  di[goal] = 0;
  const B = 256, buckets = [];
  for (let i = 0; i < B; i++) buckets.push([]);
  buckets[0].push(goal);
  let cur = 0, remaining = 1;
  while (remaining > 0) {
    const b = buckets[cur % B];
    if (!b.length) { cur++; continue; }
    const i = b.pop(); remaining--;
    if (di[i] !== cur) continue;
    const x = i % W, y = (i / W) | 0;
    if (x > 0 && passArr[i - 1]) { const nc = cur + costArr[i - 1]; if (nc < di[i - 1]) { di[i - 1] = nc; buckets[nc % B].push(i - 1); remaining++; } }
    if (x < W - 1 && passArr[i + 1]) { const nc = cur + costArr[i + 1]; if (nc < di[i + 1]) { di[i + 1] = nc; buckets[nc % B].push(i + 1); remaining++; } }
    if (y > 0 && passArr[i - W]) { const nc = cur + costArr[i - W]; if (nc < di[i - W]) { di[i - W] = nc; buckets[nc % B].push(i - W); remaining++; } }
    if (y < H - 1 && passArr[i + W]) { const nc = cur + costArr[i + W]; if (nc < di[i + W]) { di[i + W] = nc; buckets[nc % B].push(i + W); remaining++; } }
  }
  for (let i = 0; i < N; i++) d[i] = di[i] / 10;
  return d;
}
// waypoint: look ahead down the flow field
function waypoint(field, x, y) {
  const W = map.width;
  let tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  let best = field[ty * W + tx];
  let bx = tx, by = ty;
  for (let step = 0; step < 1; step++) {
    let moved = false;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = bx + dx, ny = by + dy;
      if (!passableTile(nx, ny)) continue;
      if (dx && dy && (!passableTile(bx + dx, by) || !passableTile(bx, by + dy))) continue; // no corner cutting
      const v = field[ny * W + nx];
      if (v < best - 0.01) { best = v; bx = nx; by = ny; moved = true; }
    }
    if (!moved) break;
  }
  return [(bx + 0.5) * FP, (by + 0.5) * FP, best];
}
function drive(order, u, spec, gx, gy, throttleScale = 1) {
  const want = angleTo(u.x, u.y, gx, gy);
  const d = angDiff(u.heading, want);
  order.steer = Math.max(-FP, Math.min(FP, Math.round((d / spec.turnRate) * FP)));
  const ad = Math.abs(d);
  order.throttle = Math.round(FP * throttleScale * (ad > 900 ? 0.15 : ad > 450 ? 0.55 : 1));
  if (u.blocked) { order.throttle = -Math.round(FP * 0.7); order.steer = FP; }
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt","mbt","apc"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    rules = h.rules; map = h.map; side = h.side; mem = new Map();
    spawn = h.map.spawns[side]; buildArrays();
    fields = (h.objectives || []).map(o => flowField(Math.floor(o.x / FP), Math.floor(o.y / FP)));
    if (!fields.length) fields = [flowField(map.width >> 1, map.height >> 1)];
  },
  tick(o) {
    lastTick = o.tick;
    const alive = o.units.filter(u => u.alive);
    // contact memory with velocity estimate
    for (const c of o.contacts) {
      const prev = mem.get(c.id);
      const vx = prev && o.tick > prev.tick ? (c.x - prev.x) / (o.tick - prev.tick) : 0;
      const vy = prev && o.tick > prev.tick ? (c.y - prev.y) / (o.tick - prev.tick) : 0;
      mem.set(c.id, { ...c, vx, vy, tick: o.tick });
    }
    const seen = o.contacts;
    // focus target: lowest hpFrac among contacts near squad, weighted by distance to centroid
    let cx = 0, cy = 0;
    for (const u of alive) { cx += u.x; cy += u.y; }
    if (alive.length) { cx /= alive.length; cy /= alive.length; }
    let focus = null, fs = Infinity;
    for (const c of seen) {
      const s = dist(cx, cy, c.x, c.y) / FP + (c.hpFrac / FP) * 18 - (c.kind === "drone" ? 6 : 0);
      if (s < fs) { fs = s; focus = c; }
    }
    // objective assignment: heaviest reachable not held; centre only after it opens (tick>=500 in s3)
    const objs = o.objectives || [];
    const centreOpen = o.tick >= 500;
    function pickField(u, idx) {
      let best = -1, bs = -Infinity;
      for (let i = 0; i < objs.length; i++) {
        const ob = objs[i];
        if (ob.owner === side && ob.state === "held") continue;
        const isCentre = Math.abs(ob.x / FP - map.width / 2) < 8 && Math.abs(ob.y / FP - map.height / 2) < 8;
        if (isCentre && !centreOpen && objs.length > 1) continue;
        const fd = fields[i] ? fields[i][Math.floor(u.y / FP) * map.width + Math.floor(u.x / FP)] : 999;
        const s = ob.weight * 30 - fd + (idx === i ? 4 : 0);
        if (s > bs) { bs = s; best = i; }
      }
      return best;
    }
    const orders = [];
    alive.forEach((u, idx) => {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const gun = spec.gun;
      // nearest contact for this unit (prefer focus if in range)
      let target = null, td = Infinity;
      for (const c of seen) { const d = dist(u.x, u.y, c.x, c.y); if (d < td) { td = d; target = c; } }
      if (focus && gun.mode === "direct") {
        const fd = dist(u.x, u.y, focus.x, focus.y);
        if (fd <= gun.maxRange * 1.05) { target = focus; td = fd; }
      }
      const inRange = target && gun.mode === "direct" && td <= gun.maxRange * 0.98;
      const wantRange = u.kind === "mbt" ? gun.maxRange * 0.82 : gun.maxRange * 0.8;

      if (o.canMove) {
        if (u.kind === "drone") {
          // hover over focus/objective at standoff, keep spotting
          const gx = focus ? focus.x : (objs[0] ? objs[0].x : cx);
          const gy = focus ? focus.y : (objs[0] ? objs[0].y : cy);
          const d = dist(u.x, u.y, gx, gy);
          if (d > 10 * FP) drive(order, u, spec, gx, gy);
          else { // orbit slowly
            const a = angleTo(u.x, u.y, gx, gy) + 1024;
            drive(order, u, spec, u.x + Math.cos(a / FULL * 2 * Math.PI) * 6 * FP, u.y + Math.sin(a / FULL * 2 * Math.PI) * 6 * FP, 0.6);
          }
        } else if (target && td < wantRange * 0.55 && u.kind === "scout") {
          // kite away
          drive(order, u, spec, u.x * 2 - target.x, u.y * 2 - target.y);
        } else if (inRange && u.reload <= 14) {
          // halt to fire accurately (dispersion 0 when steady); slight reverse if too close
          order.throttle = td < gun.maxRange * 0.35 ? -Math.round(FP * 0.4) : 0;
          const want = angleTo(u.x, u.y, target.x, target.y);
          const d = angDiff(u.heading, want);
          order.steer = Math.max(-FP, Math.min(FP, Math.round((d / spec.turnRate) * FP * 0.5)));
        } else {
          const fi = pickField(u, idx);
          if (fi >= 0 && fields[fi]) {
            const [wx, wy, fd] = waypoint(fields[fi], u.x, u.y);
            if (fd > 1.2) drive(order, u, spec, wx, wy);
            else order.throttle = 0; // sit on point
          }
        }
        // separation: don't stack on friendlies
        for (const v of alive) {
          if (v.id === u.id || v.kind === "drone" || u.kind === "drone") continue;
          const d = dist(u.x, u.y, v.x, v.y);
          if (d < 2.2 * FP && order.throttle > 0) order.throttle = Math.round(order.throttle * 0.4);
        }
      }
      // weapons
      if (target && gun.mode === "direct") {
        const m = mem.get(target.id);
        let ax = target.x, ay = target.y;
        if (m && gun.shellSpeed) {
          const tFly = td / gun.shellSpeed;
          ax += m.vx * tFly; ay += m.vy * tFly;
        }
        order.aimAt = [Math.round(ax), Math.round(ay)];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, ax, ay))) <= gun.aimTolerance;
        // friendly-fire lane check
        let laneClear = true;
        for (const v of alive) {
          if (v.id === u.id || v.kind === "drone") continue;
          const vx = target.x - u.x, vy = target.y - u.y, L2 = vx * vx + vy * vy;
          if (!L2) continue;
          let t = ((v.x - u.x) * vx + (v.y - u.y) * vy) / L2;
          if (t > 0.05 && t < 0.95) {
            const px = u.x + t * vx, py = u.y + t * vy;
            if (dist(v.x, v.y, px, py) < 1.6 * FP) { laneClear = false; break; }
          }
        }
        const ammoOk = u.ammo === undefined || u.ammo === -1 || u.ammo > 0;
        if (u.reload === 0 && aimed && td <= gun.maxRange && laneClear && ammoOk) order.fire = true;
      }
      orders.push(order);
    });
    return { units: orders };
  },
};
