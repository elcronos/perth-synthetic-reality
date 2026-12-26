// Moving traffic on the roads of drive.gz. From the mapz drive game (web/traffic.js), with
// two changes: the network comes from the cut roads of collision.py, and a car keeps to
// the lane that roads.js gives. No WebGL here, so Node can test it
// (tests/js/traffic.test.mjs).
//
// Each car is on one edge, in one direction (dir +1 runs from node a to node b), at distance s
// from where it entered the edge. Cars keep to the left, as in the UK, follow the car ahead
// in their lane, brake for the player, and at a node take a random road they may enter.
// A car held by the player for PATIENCE seconds moves out to the side and goes round.

import { laneOffset } from "./roads.js";

const LENGTH = 4.3, WIDTH = 1.9;  // metres; also the size of a parked car
const MIN_GAP = 2.0;                // metres between bumpers when stopped
const HEADWAY = 1.2;                // seconds of following distance
const ACCEL = 2.5, BRAKE = 6, EMERGENCY = 12; // m/s²
const LOOKAHEAD = 40;               // metres
const SIDE = 2.2;                   // a car yields to the player within this distance of its path
const PATIENCE = 3;                 // seconds held by the player before a car goes round
const CLEAR = 2.6;                  // metres to the side of the player when going round
const SWERVE = 2;                   // m/s sideways

// roads: the roads of drive.gz, each { a, b, oneway, speed, w, p: [[x, z, y], ...] }.
// An end with the node -1 is a cut, for example a tunnel mouth. It gets a node of its
// own: a car turns round there, or starts again elsewhere if the road is one-way.
export function buildNetwork(roads) {
  let nodes = roads.reduce((n, r) => Math.max(n, r.a + 1, r.b + 1), 0);
  const edges = roads.map(e => {
    const cum = [0];
    for (let i = 1; i < e.p.length; i++) {
      cum.push(cum[i - 1] + Math.hypot(e.p[i][0] - e.p[i - 1][0], e.p[i][1] - e.p[i - 1][1]));
    }
    const a = e.a < 0 ? nodes++ : e.a, b = e.b < 0 ? nodes++ : e.b;
    return { ...e, a, b, cum, length: cum[cum.length - 1] };
  });
  const out = Array.from({ length: nodes }, () => []);
  edges.forEach((e, i) => {
    if (e.length < 0.5) return;
    out[e.a].push({ edge: i, dir: 1 });
    if (!e.oneway) out[e.b].push({ edge: i, dir: -1 });
  });
  // New cars appear in proportion to length x speed², so main roads are the busiest.
  let total = 0;
  const weights = edges.map(e => (total += e.length < 0.5 ? 0 : e.length * e.speed * e.speed));
  return { edges, out, weights: weights.map(w => w / total) };
}

const pace = i => 0.85 + 0.2 * ((i * 0.6180339) % 1); // each driver keeps to their own speed

function enter(car, net, edge, dir, s) {
  car.edge = edge; car.dir = dir; car.s = s;
}

function respawn(car, net, rand) {
  const r = rand();
  let edge = net.weights.findIndex(w => w > r);
  if (edge < 0) edge = net.weights.length - 1;
  startOnEdge(car, net, edge, rand);
}

// A respawn is a fresh start, unlike a turn onto the next road.
function startOnEdge(car, net, edge, rand) {
  const e = net.edges[edge];
  enter(car, net, edge, e.oneway || rand() < 0.5 ? 1 : -1, rand() * e.length);
  car.shift = car.out = car.wait = 0;
  car.v = e.speed * car.pace;
}

// Check the actual lane position before moving the car. If no draw fits,
// leave it where it is and let the next update try again.
function tryRespawn(car, net, draw, fits) {
  const next = { pace: car.pace };
  for (let trial = 0; trial < 24; trial++) {
    draw(next);
    place(next, net);
    if (!fits(next)) continue;
    Object.assign(car, next);
    return;
  }
}

export function spawnTraffic(net, n, rand = Math.random) {
  const cars = [];
  for (let i = 0; i < n; i++) {
    const car = { pace: pace(i), x: 0, z: 0, heading: 0, v: 0 };
    respawn(car, net, rand);
    place(car, net);
    cars.push(car);
  }
  return cars;
}

// Position and heading from (edge, dir, s), offset into the left-hand lane.
function place(car, net) {
  const e = net.edges[car.edge];
  const along = car.dir === 1 ? car.s : e.length - car.s;
  const d = Math.min(Math.max(along, 0), e.length);
  let i = 1;
  while (i < e.cum.length - 1 && e.cum[i] < d) i++;
  const [x0, z0] = e.p[i - 1], [x1, z1] = e.p[i];
  const seg = e.cum[i] - e.cum[i - 1] || 1;
  const t = (d - e.cum[i - 1]) / seg;
  let tx = (x1 - x0) / seg * car.dir, tz = (z1 - z0) / seg * car.dir;
  const lane = laneOffset(e) + (car.shift ?? 0);
  // Left of travel, seen from above with north up (x east, z south), is (tz, -tx).
  car.x = x0 + (x1 - x0) * t + tz * lane;
  car.z = z0 + (z1 - z0) * t - tx * lane;
  car.heading = Math.atan2(tx, tz);
}

// The distance to the next car in the lane ahead.
function carGap(car, cars) {
  let gap = Infinity;
  for (const o of cars) {
    if (o === car || o.edge !== car.edge || o.dir !== car.dir) continue;
    const d = o.s - car.s;
    if (d > 0 && d < gap) gap = d;
  }
  return gap;
}

// Where the player is from the car: metres ahead, and metres to the left (negative: right).
function relative(car, player) {
  const fx = Math.sin(car.heading), fz = Math.cos(car.heading);
  const dx = player.x - car.x, dz = player.z - car.z;
  return { ahead: dx * fx + dz * fz, side: dx * fz - dz * fx };
}

// A held car gets a sideways target that puts it CLEAR metres from the player, on the right
// (the overtaking side) unless the player is already to its right. Once the player is
// behind it or out of range, the car goes back to its lane.
function goRound(car, p, held, dt) {
  car.wait = held && car.v < 2 ? (car.wait ?? 0) + dt : 0;
  if (car.wait > PATIENCE && !car.out) {
    car.out = (car.shift ?? 0) + (p.side < 0 ? 1 : -1) * (CLEAR - Math.abs(p.side));
  }
  if (car.out && (!p || p.ahead < -LENGTH || p.ahead > LOOKAHEAD)) car.out = 0;
  const shift = car.shift ?? 0, to = car.out ?? 0;
  if (shift !== to) car.shift = shift + Math.sign(to - shift) * Math.min(SWERVE * dt, Math.abs(to - shift));
}

// player: { x, z } or null.
export function stepTraffic(cars, net, dt, player, rand = Math.random) {
  for (const car of cars) {
    const e = net.edges[car.edge];
    const p = player ? relative(car, player) : null;
    let ahead = carGap(car, cars), held = false;
    if (p && p.ahead > 0 && p.ahead < LOOKAHEAD && Math.abs(p.side) < SIDE && p.ahead < ahead) {
      ahead = p.ahead;
      held = true;
    }
    const gap = ahead - LENGTH - MIN_GAP;
    const want = Math.min(e.speed * car.pace, Math.max(gap, 0) / HEADWAY);
    if (car.v < want) car.v = Math.min(want, car.v + ACCEL * dt);
    else car.v = Math.max(want, car.v - (gap < 3 ? EMERGENCY : BRAKE) * dt);
    goRound(car, p, held, dt);
    car.s += car.v * dt;
    let guard = 0;
    while (car.s >= net.edges[car.edge].length && guard++ < 8) {
      const here = net.edges[car.edge];
      const node = car.dir === 1 ? here.b : here.a;
      const left = car.s - here.length;
      const all = net.out[node];
      const onward = all.filter(o => o.edge !== car.edge);
      const options = onward.length ? onward : all;     // a dead end: turn round if allowed
      if (!options.length) {
        car.s = here.length;
        tryRespawn(car, net, next => respawn(next, net, rand),
          next => !player || Math.hypot(next.x - player.x, next.z - player.z) >= 150);
        break;
      }
      const pick = weighted(options, o => net.edges[o.edge].speed ** 2, rand);
      enter(car, net, pick.edge, pick.dir, left);
    }
    place(car, net);
  }
  return cars;
}

// A random item, in proportion to weight(item). Drivers keep to the bigger roads.
function weighted(items, weight, rand) {
  const w = items.map(weight), total = w.reduce((a, b) => a + b, 0);
  let r = rand() * total;
  for (let i = 0; i < items.length; i++) if ((r -= w[i]) < 0) return items[i];
  return items[items.length - 1];
}

// Cars more than `far` metres from (x, z) come back on a road within `near` metres of it,
// at least `min` metres away (out of sight), so the traffic stays where the camera is.
export function recycle(cars, net, x, z, far, near, min = 0, rand = Math.random) {
  const gone = cars.filter(c => Math.hypot(c.x - x, c.z - z) > far);
  if (!gone.length) return;
  const close = [];
  net.edges.forEach((e, i) => {
    if (e.length < 0.5) return;
    // A road can cross the allowed area even when neither endpoint is in it.
    const lane = laneOffset(e);
    for (let j = 1; j < e.p.length; j++) {
      const [ax, az] = e.p[j - 1], [bx, bz] = e.p[j];
      const d = Math.hypot((ax + bx) / 2 - x, (az + bz) / 2 - z);
      const radius = (e.cum[j] - e.cum[j - 1]) / 2 + lane;
      if (d + radius >= min && d - radius < near) {
        close.push(i);
        break;
      }
    }
  });
  if (!close.length) return;
  for (const car of gone) {
    tryRespawn(car, net, next => {
      const edge = weighted(close, i => net.edges[i].length * net.edges[i].speed ** 2, rand);
      startOnEdge(next, net, edge, rand);
    }, next => {
      const d = Math.hypot(next.x - x, next.z - z);
      return d >= min && d < near;
    });
  }
}

// True when (x, z) is inside the body of one of the cars.
export function trafficBlocked(cars, x, z) {
  for (const c of cars) {
    const dx = x - c.x, dz = z - c.z;
    if (dx * dx + dz * dz > 9) continue;
    const fx = Math.sin(c.heading), fz = Math.cos(c.heading);
    if (Math.abs(dx * fx + dz * fz) <= LENGTH / 2 && Math.abs(dx * fz - dz * fx) <= WIDTH / 2) return true;
  }
  return false;
}
