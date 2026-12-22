// Kestrel Armor — Deterministic Season 3 ("Combined Arms") tactical controller for battle.training
// Architecture:
//   - Weighted 4-connected Dijkstra flow fields with wall/corner clearance (zero building/corner stucks)
//   - Exact ballistic LOS + friendly-fire raycast (respects buildings, ruins, terrain height, 4-forest limit)
//   - Predictive lead targeting + squad-wide focus fire + rear/side armor exploitation
//   - Front-armor angling & reverse kiting for MBTs, objective-spreading & anti-air hunting for Scouts/APCs
//   - Incoming artillery evasion & anti-deadlock unstuck maneuvers

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;
const ANG_TO_RAD = TWO_PI / FULL;
const RAD_TO_ANG = FULL / TWO_PI;

let rules, map, side, W, H;
let passable;      // Uint8Array(W*H)
let tileCost;      // Int32Array(W*H) scaled x100
let objFields = []; // Array of Int32Array(W*H) distance fields per objective
let spawnPos = null;
let enemySpawnGuess = null;
let unitMem = new Map(); // id -> { stuckTicks, unstuckTicks, unstuckSteer, lastX, lastY, lastCheckTick }
let contactMem = new Map(); // id -> { id, kind, x, y, heading, speed, hpFrac, tick }

function dist(ax, ay, bx, by) {
  return Math.hypot(bx - ax, by - ay);
}

function angleTo(ax, ay, bx, by) {
  return Math.round(Math.atan2(by - ay, bx - ax) * RAD_TO_ANG) & (FULL - 1);
}

function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  return d > 2048 ? d - FULL : d;
}

function clamp(v, lo, hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

function inBounds(tx, ty) {
  return tx >= 0 && ty >= 0 && tx < W && ty < H;
}

function isPassableTile(tx, ty) {
  return inBounds(tx, ty) && passable[ty * W + tx] === 1;
}

function isPassablePos(x, y) {
  return isPassableTile(Math.floor(x / FP), Math.floor(y / FP));
}

// Check if moving from tile (x0,y0) to adjacent tile (x1,y1) is legal (no diagonal corner clipping)
function canStepTile(x0, y0, x1, y1) {
  if (!isPassableTile(x1, y1)) return false;
  const dx = x1 - x0, dy = y1 - y0;
  if (dx !== 0 && dy !== 0) {
    return isPassableTile(x0 + dx, y0) && isPassableTile(x0, y0 + dy);
  }
  return true;
}

// Binary min-heap for fast Dijkstra in hello()
class MinHeap {
  constructor() { this.k = []; this.v = []; }
  push(key, val) {
    const k = this.k, v = this.v;
    let i = k.length;
    k.push(key); v.push(val);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (k[p] <= key) break;
      k[i] = k[p]; v[i] = v[p];
      i = p;
    }
    k[i] = key; v[i] = val;
  }
  pop() {
    const k = this.k, v = this.v;
    const topK = k[0], topV = v[0];
    const lk = k.pop(), lv = v.pop();
    const n = k.length;
    if (n > 0) {
      let i = 0;
      while (true) {
        let l = (i << 1) + 1, r = l + 1, s = i;
        if (l < n && k[l] < lk) s = l;
        if (r < n && k[r] < (s === i ? lk : k[l])) s = r;
        if (s === i) break;
        k[i] = k[s]; v[i] = v[s];
        i = s;
      }
      k[i] = lk; v[i] = lv;
    }
    return [topK, topV];
  }
  get size() { return this.k.length; }
}

function buildFlowField(goalX, goalY) {
  const INF = 1000000000;
  const field = new Int32Array(W * H);
  field.fill(INF);
  const gtx = clamp(Math.floor(goalX / FP), 0, W - 1);
  const gty = clamp(Math.floor(goalY / FP), 0, H - 1);

  const heap = new MinHeap();
  const seedRadius = isPassableTile(gtx, gty) ? 0 : 2;
  for (let dy = -seedRadius; dy <= seedRadius; dy++) {
    for (let dx = -seedRadius; dx <= seedRadius; dx++) {
      const tx = gtx + dx, ty = gty + dy;
      if (isPassableTile(tx, ty)) {
        const idx = ty * W + tx;
        const d0 = Math.round(Math.hypot(dx, dy) * 100);
        if (d0 < field[idx]) {
          field[idx] = d0;
          heap.push(d0, idx);
        }
      }
    }
  }

  const dirs = [
    [1, 0, 100], [-1, 0, 100], [0, 1, 100], [0, -1, 100],
    [1, 1, 141], [1, -1, 141], [-1, 1, 141], [-1, -1, 141],
  ];

  while (heap.size > 0) {
    const [curD, idx] = heap.pop();
    if (curD > field[idx]) continue;
    const x = idx % W;
    const y = (idx - x) / W;

    for (let i = 0; i < 8; i++) {
      const dx = dirs[i][0], dy = dirs[i][1], mult = dirs[i][2];
      const nx = x + dx, ny = y + dy;
      if (!canStepTile(x, y, nx, ny)) continue;
      const nIdx = ny * W + nx;
      const nd = curD + ((mult * tileCost[nIdx]) >> 7);
      if (nd < field[nIdx]) {
        field[nIdx] = nd;
        heap.push(nd, nIdx);
      }
    }
  }
  return field;
}

// Check if straight line of movement between (ax,ay) and (bx,by) is clear of impassable tiles & tight corners
function clearMoveLine(ax, ay, bx, by) {
  const d = dist(ax, ay, bx, by);
  const steps = Math.max(2, Math.ceil(d / (FP * 0.35)));
  const dx = (bx - ax) / steps, dy = (by - ay) / steps;
  let prevTx = Math.floor(ax / FP), prevTy = Math.floor(ay / FP);
  for (let i = 1; i <= steps; i++) {
    const px = ax + dx * i, py = ay + dy * i;
    const tx = Math.floor(px / FP), ty = Math.floor(py / FP);
    if (!isPassableTile(tx, ty)) return false;
    if (tx !== prevTx && ty !== prevTy) {
      if (!isPassableTile(tx, prevTy) || !isPassableTile(prevTx, ty)) return false;
    }
    prevTx = tx; prevTy = ty;
  }
  return true;
}

// Exact ballistic LOS + friendly-fire check for direct fire
function checkShot(shooter, targetX, targetY, units, spec, hasDirectSight) {
  const sx = shooter.x, sy = shooter.y;
  const totalDist = dist(sx, sy, targetX, targetY);
  if (totalDist < 1) return { clear: false, friendlyBlocked: false };

  // 1. Friendly-fire check (Season 3: direct shells hit friendly ground hulls!)
  const vx = targetX - sx, vy = targetY - sy;
  const len2 = vx * vx + vy * vy;
  for (const f of units) {
    if (!f.alive || f.id === shooter.id || f.kind === "drone") continue;
    const fx = f.x - sx, fy = f.y - sy;
    const t = (fx * vx + fy * vy) / len2;
    if (t <= 0.02 || t >= 0.98) continue;
    const px = sx + vx * t, py = sy + vy * t;
    const fRad = (rules.units[f.kind]?.radius ?? (FP * 0.5)) + FP * 0.42;
    if (dist(f.x, f.y, px, py) < fRad) {
      return { clear: false, friendlyBlocked: true };
    }
  }

  // 2. Terrain, building, ruin, corner, and 4-forest ballistic check
  const stx = clamp(Math.floor(sx / FP), 0, W - 1);
  const sty = clamp(Math.floor(sy / FP), 0, H - 1);
  const ttx = clamp(Math.floor(targetX / FP), 0, W - 1);
  const tty = clamp(Math.floor(targetY / FP), 0, H - 1);

  const eyeH = spec.eyeHeight ?? 10;
  const z0 = (map.heights ? map.heights[sty * W + stx] : 0) + eyeH;
  const z1 = (map.heights ? map.heights[tty * W + ttx] : 0) + 5;

  const steps = Math.max(2, Math.ceil(totalDist / (FP * 0.35)));
  const dx = vx / steps, dy = vy / steps;
  let forestTiles = 0;
  let lastTile = -1;
  let prevTx = stx, prevTy = sty;
  const maxForest = rules.forestStopsShellsAfter ?? 4;

  for (let i = 1; i < steps; i++) {
    const px = sx + dx * i, py = sy + dy * i;
    const tx = Math.floor(px / FP), ty = Math.floor(py / FP);
    if (!inBounds(tx, ty)) return { clear: false, friendlyBlocked: false };
    const idx = ty * W + tx;
    const tClass = map.terrain[idx];
    const shellZ = z0 + (z1 - z0) * (i / steps);

    // Ruin (6) and Building (8) block direct shells
    if (tClass === 6 || tClass === 8) return { clear: false, friendlyBlocked: false };

    // Diagonal corner between two walls/high tiles
    if (tx !== prevTx && ty !== prevTy) {
      const c1 = map.terrain[prevTy * W + tx];
      const c2 = map.terrain[ty * W + prevTx];
      if ((c1 === 8 || c1 === 6) && (c2 === 8 || c2 === 6)) {
        return { clear: false, friendlyBlocked: false };
      }
    }

    // Height blocking (skip conservative height reject if engine already confirmed direct LOS via seenBy)
    if (!hasDirectSight && map.heights && map.heights[idx] > shellZ + 4) {
      return { clear: false, friendlyBlocked: false };
    }

    // Forest accumulation
    if (tClass === 1 && idx !== lastTile) {
      forestTiles++;
      if (forestTiles >= maxForest) return { clear: false, friendlyBlocked: false };
    }
    lastTile = idx;
    prevTx = tx; prevTy = ty;
  }

  return { clear: true, friendlyBlocked: false };
}

// Compute desired heading using flow field (if objIdx >= 0) or direct goal, with local safety
function computeMoveHeading(u, goalX, goalY, field, units) {
  let targetX = goalX, targetY = goalY;

  if (field && !clearMoveLine(u.x, u.y, goalX, goalY)) {
    const tx = clamp(Math.floor(u.x / FP), 0, W - 1);
    const ty = clamp(Math.floor(u.y / FP), 0, H - 1);
    // Look 1-2 tiles ahead along steepest descent in the flow field
    let bestVal = field[ty * W + tx];
    let bestNx = tx, bestNy = ty;
    const dirs = [
      [1, 0], [-1, 0], [0, 1], [0, -1],
      [1, 1], [1, -1], [-1, 1], [-1, -1],
    ];
    for (const [dx, dy] of dirs) {
      const nx = tx + dx, ny = ty + dy;
      if (!canStepTile(tx, ty, nx, ny)) continue;
      const v = field[ny * W + nx];
      if (v < bestVal) {
        bestVal = v; bestNx = nx; bestNy = ny;
      }
    }
    // Try stepping 1 more tile from bestN for smoother steering
    let best2Val = bestVal, best2x = bestNx, best2y = bestNy;
    for (const [dx, dy] of dirs) {
      const nx = bestNx + dx, ny = bestNy + dy;
      if (!canStepTile(bestNx, bestNy, nx, ny)) continue;
      const v = field[ny * W + nx];
      if (v < best2Val) {
        const cx = nx * FP + FP * 0.5, cy = ny * FP + FP * 0.5;
        if (clearMoveLine(u.x, u.y, cx, cy)) {
          best2Val = v; best2x = nx; best2y = ny;
        }
      }
    }
    targetX = best2x * FP + FP * 0.5;
    targetY = best2y * FP + FP * 0.5;
  }

  let want = angleTo(u.x, u.y, targetX, targetY);

  // Gentle friendly separation to prevent collisions / spawn deadlock
  let repX = 0, repY = 0;
  for (const f of units) {
    if (!f.alive || f.id === u.id || f.kind === "drone") continue;
    const d = dist(u.x, u.y, f.x, f.y);
    const minSep = FP * 2.1;
    if (d > 1 && d < minSep) {
      const str = (minSep - d) / minSep;
      repX += ((u.x - f.x) / d) * str;
      repY += ((u.y - f.y) / d) * str;
    }
  }
  if (Math.hypot(repX, repY) > 0.15) {
    const wx = Math.cos(want * ANG_TO_RAD) + repX * 0.7;
    const wy = Math.sin(want * ANG_TO_RAD) + repY * 0.7;
    want = Math.round(Math.atan2(wy, wx) * RAD_TO_ANG) & (FULL - 1);
  }

  // Verify the chosen heading doesn't immediately hit a wall or tight corner
  const offsets = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1400, -1400];
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = a * ANG_TO_RAD;
    const p1x = u.x + Math.cos(rad) * FP * 0.9;
    const p1y = u.y + Math.sin(rad) * FP * 0.9;
    const p2x = u.x + Math.cos(rad) * FP * 1.6;
    const p2y = u.y + Math.sin(rad) * FP * 1.6;
    if (clearMoveLine(u.x, u.y, p1x, p1y) && isPassablePos(p2x, p2y)) {
      return a;
    }
  }
  return want;
}

// Compute predictive lead point for a moving contact
function leadTarget(u, c, spec) {
  const d = dist(u.x, u.y, c.x, c.y);
  const shellSpeed = spec.gun?.shellSpeed ?? (FP * 2.5);
  const t = (d / shellSpeed) * 0.85;
  const rad = c.heading * ANG_TO_RAD;
  let lx = Math.round(c.x + Math.cos(rad) * c.speed * t);
  let ly = Math.round(c.y + Math.sin(rad) * c.speed * t);
  lx = clamp(lx, FP, (W - 1) * FP);
  ly = clamp(ly, FP, (H - 1) * FP);
  if (c.kind !== "drone" && !isPassablePos(lx, ly)) {
    lx = c.x; ly = c.y;
  }
  return [lx, ly];
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "mbt"];
    const cost = pick.reduce((s, k) => s + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules;
    map = h.map;
    side = h.side;
    W = map.width;
    H = map.height;
    unitMem.clear();
    contactMem.clear();

    passable = new Uint8Array(W * H);
    tileCost = new Int32Array(W * H);

    for (let i = 0; i < W * H; i++) {
      const spd = rules.terrainSpeed[map.terrain[i]] ?? 0;
      if (spd > 0) {
        passable[i] = 1;
        tileCost[i] = Math.max(64, Math.round(128 / spd));
      } else {
        passable[i] = 0;
        tileCost[i] = 1000000;
      }
    }

    // Add wall/corner clearance penalty so units stay centered in streets & corridors
    for (let y = 0; y < H; y++) {
      for (let x = 0; x < W; x++) {
        const idx = y * W + x;
        if (!passable[idx]) continue;
        let orthoWalls = 0, diagWalls = 0;
        if (!isPassableTile(x + 1, y)) orthoWalls++;
        if (!isPassableTile(x - 1, y)) orthoWalls++;
        if (!isPassableTile(x, y + 1)) orthoWalls++;
        if (!isPassableTile(x, y - 1)) orthoWalls++;
        if (!isPassableTile(x + 1, y + 1)) diagWalls++;
        if (!isPassableTile(x - 1, y + 1)) diagWalls++;
        if (!isPassableTile(x + 1, y - 1)) diagWalls++;
        if (!isPassableTile(x - 1, y - 1)) diagWalls++;
        tileCost[idx] += orthoWalls * 58 + diagWalls * 24;
      }
    }

    // Precompute flow fields for all objectives
    objFields = (h.objectives || []).map(o => buildFlowField(o.x, o.y));

    if (h.units && h.units.length > 0) {
      let sx = 0, sy = 0;
      for (const u of h.units) { sx += u.x; sy += u.y; }
      spawnPos = [sx / h.units.length, sy / h.units.length];
      enemySpawnGuess = [W * FP - spawnPos[0], H * FP - spawnPos[1]];
    }
  },

  tick(o) {
    const units = o.units;
    const contacts = o.contacts || [];
    const objs = o.objectives || [];
    const incoming = o.incoming || [];

    // Update contact memory
    for (const c of contacts) {
      contactMem.set(c.id, { ...c, tick: o.tick });
    }
    for (const [id, mem] of contactMem) {
      if (o.tick - mem.tick > 180) contactMem.delete(id);
    }

    const myScore = o.score[side];
    const enScore = o.score[1 - side];
    const scoreLead = myScore - enScore;

    // Score objectives & assign roles
    const objScores = objs.map((obj, idx) => {
      const heldByUs = obj.owner === side && obj.state === "held";
      const contested = obj.state === "contested";
      const heldByEnemy = obj.owner === (1 - side);
      let urgency = 1.0;
      if (contested) urgency = 2.6;
      else if (heldByEnemy) urgency = 2.4;
      else if (!heldByUs) urgency = 2.1;
      else urgency = scoreLead > 200 ? 0.9 : 0.45;
      return { obj, idx, baseScore: obj.weight * urgency };
    });

    // Assign objectives to units: scouts spread to capture unowned high-value points,
    // MBTs concentrate on the highest-value contested/unowned objective.
    const assignedObj = new Map();
    const scouts = units.filter(u => u.alive && (u.kind === "scout" || u.kind === "apc"));
    const mbts = units.filter(u => u.alive && u.kind === "mbt");
    const claimedByScout = new Set();

    for (const sc of scouts) {
      const tx = clamp(Math.floor(sc.x / FP), 0, W - 1);
      const ty = clamp(Math.floor(sc.y / FP), 0, H - 1);
      let bestIdx = -1, bestVal = -1;
      for (const os of objScores) {
        const rawD = objFields[os.idx]?.[ty * W + tx]; const d = (rawD !== undefined && rawD < 1e8) ? rawD / 100 : (dist(sc.x, sc.y, os.obj.x, os.obj.y) / FP);
        const dupPenalty = claimedByScout.has(os.idx) ? 0.45 : 1.0;
        const val = (os.baseScore * dupPenalty) / (4 + d * 0.35);
        if (val > bestVal) { bestVal = val; bestIdx = os.idx; }
      }
      if (bestIdx >= 0) {
        assignedObj.set(sc.id, bestIdx);
        claimedByScout.add(bestIdx);
      }
    }

    // MBTs focus together on the highest-value contested/unowned objective
    let mbtObjIdx = -1;
    if (mbts.length > 0 && objScores.length > 0) {
      let mx = 0, my = 0;
      for (const m of mbts) { mx += m.x; my += m.y; }
      mx /= mbts.length; my /= mbts.length;
      const mtx = clamp(Math.floor(mx / FP), 0, W - 1);
      const mty = clamp(Math.floor(my / FP), 0, H - 1);
      let bestVal = -1;
      for (const os of objScores) {
        const rawD = objFields[os.idx]?.[mty * W + mtx]; const d = (rawD !== undefined && rawD < 1e8) ? rawD / 100 : (dist(mx, my, os.obj.x, os.obj.y) / FP);
        const val = os.baseScore / (6 + d * 0.25);
        if (val > bestVal) { bestVal = val; mbtObjIdx = os.idx; }
      }
      for (const m of mbts) assignedObj.set(m.id, mbtObjIdx);
    }

    // Track focus-fire target across squad this tick
    const focusCounts = new Map();
    const orders = [];

    // Process MBTs first so their focus targets guide scouts, or vice versa
    const orderedUnits = [...mbts, ...scouts, ...units.filter(u => u.alive && u.kind !== "mbt" && u.kind !== "scout" && u.kind !== "apc")];

    for (const u of orderedUnits) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };

      // Unit memory & stuck detection
      let mem = unitMem.get(u.id);
      if (!mem) {
        mem = { stuckTicks: 0, unstuckTicks: 0, unstuckSteer: FP, lastX: u.x, lastY: u.y, lastCheckTick: o.tick };
        unitMem.set(u.id, mem);
      }
      if (u.blocked) mem.stuckTicks++;
      else mem.stuckTicks = Math.max(0, mem.stuckTicks - 1);

      if (o.tick - mem.lastCheckTick >= 25) {
        const moved = dist(u.x, u.y, mem.lastX, mem.lastY);
        mem.lastX = u.x; mem.lastY = u.y; mem.lastCheckTick = o.tick;
        if (moved < FP * 0.25 && u.blocked) mem.stuckTicks += 6;
      }
      if (mem.stuckTicks >= 6 && mem.unstuckTicks === 0) {
        mem.unstuckTicks = 12;
        mem.stuckTicks = 0;
        mem.unstuckSteer = ((u.id + o.tick) & 1) ? FP : -FP;
      }

      // 1. Target selection with LOS + friendly fire + focus fire
      let bestTarget = null;
      let bestLead = null;
      let bestShotScore = -1;
      let bestVisibleEnemy = null;
      let bestVisibleDist = Infinity;

      const maxRange = spec.gun?.maxRange ?? 0;
      const canHitAir = !!(spec.gun?.antiAir);

      for (const c of contacts) {
        const d = dist(u.x, u.y, c.x, c.y);
        if (d < bestVisibleDist) { bestVisibleDist = d; bestVisibleEnemy = c; }
        if (spec.gun?.mode !== "direct") continue;
        if (c.kind === "drone" && !canHitAir) continue;
        if (d > maxRange * 1.15) continue;

        const lead = leadTarget(u, c, spec);
        const leadDist = dist(u.x, u.y, lead[0], lead[1]);
        if (leadDist > maxRange * 1.05) continue;

        const hasDirectSight = Array.isArray(c.seenBy) && c.seenBy.includes(u.id);
        const shot = checkShot(u, lead[0], lead[1], units, spec, hasDirectSight);
        if (!shot.clear) continue;

        const kindWeight =
          c.kind === "artillery" ? 1.55 :
          c.kind === "missile" ? 1.50 :
          c.kind === "drone" ? 1.45 :
          c.kind === "apc" ? 1.25 :
          c.kind === "mbt" ? 1.15 :
          c.kind === "engineer" ? 1.1 : 1.0;

        const hpFactor = 1.0 + (1.0 - (c.hpFrac / FP)) * 1.4;
        const focusFactor = 1.0 + (focusCounts.get(c.id) || 0) * 0.55;
        const rangeFactor = 1.0 / (0.6 + leadDist / maxRange);

        // Rear/side armor bonus
        const angFromEnemy = angleTo(c.x, c.y, u.x, u.y);
        const relAng = Math.abs(angDiff(c.heading, angFromEnemy));
        const flankBonus = relAng > 1365 ? 1.30 : (relAng > 682 ? 1.15 : 1.0);

        const score = kindWeight * hpFactor * focusFactor * rangeFactor * flankBonus;
        if (score > bestShotScore) {
          bestShotScore = score;
          bestTarget = c;
          bestLead = lead;
        }
      }

      if (bestTarget) {
        focusCounts.set(bestTarget.id, (focusCounts.get(bestTarget.id) || 0) + 1);
      }

      // 2. Aiming & Firing
      const aimContact = bestTarget || bestVisibleEnemy;
      if (aimContact && spec.gun?.mode === "direct") {
        const aimPt = bestLead || leadTarget(u, aimContact, spec);
        order.aimAt = aimPt;

        if (bestTarget && u.reload === 0 && u.ammo !== 0) {
          const leadDist = dist(u.x, u.y, aimPt[0], aimPt[1]);
          const aimAng = angleTo(u.x, u.y, aimPt[0], aimPt[1]);
          const tol = spec.gun.aimTolerance ?? 64;
          if (leadDist <= maxRange && Math.abs(angDiff(u.turret, aimAng)) <= tol) {
            order.fire = true;
          }
        }
      } else if (enemySpawnGuess && spec.gun?.mode === "direct") {
        // Pre-aim towards expected enemy approach
        order.aimAt = [Math.round(enemySpawnGuess[0]), Math.round(enemySpawnGuess[1])];
      }

      // 3. Movement
      if (o.canMove) {
        // Priority A: Dodge incoming artillery!
        let dodgeDir = null;
        for (const inc of incoming) {
          const idist = dist(u.x, u.y, inc.x, inc.y);
          if (idist < FP * 4.5 && inc.ticks < 90) {
            const away = angleTo(inc.x, inc.y, u.x, u.y);
            dodgeDir = computeMoveHeading(u, u.x + Math.cos(away * ANG_TO_RAD) * FP * 6, u.y + Math.sin(away * ANG_TO_RAD) * FP * 6, null, units);
            break;
          }
        }

        if (mem.unstuckTicks > 0) {
          mem.unstuckTicks--;
          order.throttle = -FP;
          order.steer = mem.unstuckSteer;
        } else if (dodgeDir !== null) {
          const d = angDiff(u.heading, dodgeDir);
          order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
          order.throttle = Math.abs(d) > 768 ? Math.round(FP * 0.3) : FP;
        } else {
          // Determine tactical movement goal
          const objIdx = assignedObj.get(u.id) ?? -1;
          const myObj = objIdx >= 0 ? objs[objIdx] : null;
          const distToObj = myObj ? dist(u.x, u.y, myObj.x, myObj.y) : Infinity;
          const onMyObj = myObj && distToObj < (myObj.radius - FP * 0.4);

          if (u.kind === "mbt") {
            // Brief spawn stagger (ticks 40-52) so front scouts clear the lane
            if (o.tick < 52 && scouts.length > 0) {
              order.throttle = Math.round(FP * 0.25);
              order.steer = 0;
            } else if (bestTarget && bestVisibleDist < maxRange * 0.88) {
              // Combat stance: keep front armor pointed at primary threat!
              const threatAng = angleTo(u.x, u.y, bestTarget.x, bestTarget.y);
              const dThreat = angDiff(u.heading, threatAng);
              order.steer = clamp(Math.round((dThreat / spec.turnRate) * FP), -FP, FP);

              if (bestVisibleDist < FP * 13 && !onMyObj) {
                // Too close — reverse while keeping 20 front armor facing enemy!
                const backRad = ((u.heading + 2048) & (FULL - 1)) * ANG_TO_RAD;
                if (isPassablePos(u.x + Math.cos(backRad) * FP * 1.4, u.y + Math.sin(backRad) * FP * 1.4)) {
                  order.throttle = -FP;
                } else {
                  order.throttle = 0;
                }
              } else if (myObj && !onMyObj && myObj.owner !== side) {
                // Slowly advance towards objective while firing if enemy is far enough
                const want = computeMoveHeading(u, myObj.x, myObj.y, objFields[objIdx], units);
                const dMove = angDiff(u.heading, want);
                if (Math.abs(dMove) < 600) {
                  order.steer = clamp(Math.round((dMove / spec.turnRate) * FP), -FP, FP);
                  order.throttle = Math.round(FP * 0.65);
                } else {
                  order.throttle = 0;
                }
              } else {
                // Hold ground & angle front armor
                order.throttle = 0;
              }
            } else if (myObj && !onMyObj) {
              const want = computeMoveHeading(u, myObj.x, myObj.y, objFields[objIdx], units);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
              order.throttle = Math.abs(d) > 680 ? Math.round(FP * 0.15) : FP;
            } else if (bestVisibleEnemy) {
              // On objective or no unheld obj: face enemy or advance to firing range
              const threatAng = angleTo(u.x, u.y, bestVisibleEnemy.x, bestVisibleEnemy.y);
              const d = angDiff(u.heading, threatAng);
              order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
              order.throttle = (bestVisibleDist > maxRange * 0.9 && !onMyObj) ? Math.round(FP * 0.7) : 0;
            } else {
              order.throttle = 0;
              order.steer = 0;
            }
          } else {
            // Scout / APC: prioritize capturing unowned objectives, hunting drones, and kiting MBTs
            const lowHp = u.hp < u.maxHp * 0.45;
            const enemyMbtClose = bestVisibleEnemy && bestVisibleEnemy.kind === "mbt" && bestVisibleDist < FP * 16;

            if (bestTarget && bestTarget.kind === "drone" && bestVisibleDist > maxRange * 0.75) {
              // Chase down enemy drone
              const want = computeMoveHeading(u, bestTarget.x, bestTarget.y, null, units);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
              order.throttle = Math.abs(d) > 680 ? Math.round(FP * 0.2) : FP;
            } else if (lowHp && enemyMbtClose && !onMyObj) {
              // Kite away to stay alive as a spotter
              const away = angleTo(bestVisibleEnemy.x, bestVisibleEnemy.y, u.x, u.y);
              const want = computeMoveHeading(u, u.x + Math.cos(away * ANG_TO_RAD) * FP * 8, u.y + Math.sin(away * ANG_TO_RAD) * FP * 8, null, units);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
              order.throttle = Math.abs(d) > 680 ? Math.round(FP * 0.25) : FP;
            } else if (myObj && !onMyObj) {
              const want = computeMoveHeading(u, myObj.x, myObj.y, objFields[objIdx], units);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
              order.throttle = Math.abs(d) > 680 ? Math.round(FP * 0.15) : FP;
            } else if (onMyObj) {
              // Hold inside the objective, keep nose towards threat (especially for fixed-gun scout)
              if (bestTarget) {
                const threatAng = angleTo(u.x, u.y, bestTarget.x, bestTarget.y);
                const d = angDiff(u.heading, threatAng);
                order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
              }
              order.throttle = 0;
            } else if (bestVisibleEnemy) {
              const want = computeMoveHeading(u, bestVisibleEnemy.x, bestVisibleEnemy.y, null, units);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
              order.throttle = bestVisibleDist < FP * 11 ? 0 : FP;
            }
          }
        }
      }

      orders.push(order);
    }

    return { units: orders };
  },
};
