// Run with: node --test tests/js/*.test.mjs
// From the mapz drive game (tests/js/traffic.test.mjs). The network comes from the roads of
// drive.gz here, so there are tests for a cut end too.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildNetwork, recycle, spawnTraffic, stepTraffic, trafficBlocked } from '../../portable/traffic.js';

// A plus-shaped junction at node 0 (0, 0). The east arm is one-way out of the junction.
// The points hold a height too, as in drive.gz.
const ROADS = [
  { a: 0, b: 1, p: [[0, 0, 2], [100, 0, 2]], oneway: true, speed: 10, w: 7 },
  { a: 2, b: 0, p: [[-100, 0, 2], [0, 0, 2]], oneway: false, speed: 10, w: 7 },
  { a: 0, b: 3, p: [[0, 0, 2], [0, 100, 2]], oneway: false, speed: 10, w: 7 },
  { a: 4, b: 0, p: [[0, -100, 2], [0, 0, 2]], oneway: false, speed: 10, w: 7 },
];
const seq = values => { let i = 0; return () => values[i++ % values.length]; };

test('a car drives along its edge at the road speed, on the left of the road', () => {
  const net = buildNetwork(ROADS);
  const [car] = spawnTraffic(net, 1, seq([0.3, 0.1, 0.5]));     // edge 1 (west arm), forward
  assert.equal(car.edge, 1);
  const x0 = car.x;
  stepTraffic([car], net, 1, null);
  assert.ok(car.x > x0 + 5, `x ${x0} -> ${car.x}`);              // west arm runs east, towards 0
  // Driving east (+x), the left is north, which is -z in the scene.
  assert.ok(car.z < -1 && car.z > -3, `z ${car.z}`);
  assert.ok(Math.abs(car.heading - Math.PI / 2) < 1e-6);         // heading 0 faces +z
});

test('at a junction a car takes another road and never enters a one-way road backwards', () => {
  const net = buildNetwork(ROADS);
  for (let k = 0; k < 40; k++) {
    const [car] = spawnTraffic(net, 1, seq([0.99, 0.9, 0.95, (k % 10) / 10]));
    for (let i = 0; i < 400; i++) {
      stepTraffic([car], net, 0.05, null);
      if (ROADS[car.edge].oneway) assert.equal(car.dir, 1, 'one-way edge driven forwards');
    }
  }
});

test('a car slows behind another car in its lane', () => {
  const net = buildNetwork(ROADS);
  const [lead, follow] = spawnTraffic(net, 2, seq([0.3, 0.1, 0.5]));
  lead.s = 50; follow.s = 44; lead.v = 0; lead.target = 0;
  stepTraffic([lead, follow], net, 0.5, null);
  assert.ok(follow.v < 5, `follower speed ${follow.v}`);
});

test('a car brakes for the player in front of it', () => {
  const net = buildNetwork(ROADS);
  const [car] = spawnTraffic(net, 1, seq([0.3, 0.1, 0.5]));
  car.s = 40; car.v = 10;
  stepTraffic([car], net, 0.5, { x: car.x + 6, z: car.z });
  assert.ok(car.v < 8, `speed ${car.v}`);
});

test('cars far from the camera come back on a road near it', () => {
  const net = buildNetwork(ROADS);
  const cars = spawnTraffic(net, 1, seq([0, 0.99]));
  // The first position on the west arm is too far from the camera. The second fits.
  recycle(cars, net, -100, 0, 150, 60, 0, seq([0.3, 0.1, 0.95, 0.3, 0.1, 0.25]));
  assert.ok(Math.hypot(cars[0].x + 100, cars[0].z) < 60);
});

test('recycled traffic stays out of sight, even on a road through the player', () => {
  const net = buildNetwork([{ ...ROADS[0], w: 3.5, p: [[0, 0], [200, 0]] }]);
  const [car] = spawnTraffic(net, 1, () => 0.5);
  Object.assign(car, { x: 1000, wait: 4, out: 2.6, shift: 2.6 });
  recycle([car], net, 0, 0, 700, 450, 150, seq([0, 0.001, 0, 0.85]));
  assert.ok(car.x >= 150 && car.x < 450);
  assert.equal(car.z, 0);
  assert.deepEqual([car.wait, car.out, car.shift], [0, 0, 0]);
});

test('a lane outside the allowed radius leaves the original car untouched', () => {
  const net = buildNetwork([{ ...ROADS[0], p: [[0, -99], [5, -99]] }]);
  const [car] = spawnTraffic(net, 1, () => 0.5);
  car.x = 1000;
  const original = { ...car };
  // The centre line is in range, but the left lane lies at z = -100.75.
  recycle([car], net, 0, 0, 200, 100, 0, () => 0.5);
  assert.deepEqual(car, original);
});

test('at a junction a car prefers the bigger road', () => {
  const roads = structuredClone(ROADS);
  roads[2].speed = 30;                                 // the north-south road through node 0
  const net = buildNetwork(roads);
  let north = 0;
  for (let k = 0; k < 200; k++) {
    const [car] = spawnTraffic(net, 1);
    Object.assign(car, { edge: 1, dir: 1, s: 99, v: 8 });          // west arm, near node 0
    stepTraffic([car], net, 0.5, null);
    if (car.edge === 2) north++;
  }
  assert.ok(north > 120, `took the big road ${north} times out of 200`);
});

test('a car held behind the stopped player pulls out, passes it and goes back to its lane', () => {
  const net = buildNetwork(ROADS);
  const [car] = spawnTraffic(net, 1, seq([0.3, 0.1, 0.5]));      // west arm, driving east
  car.s = 30; car.v = 10;
  stepTraffic([car], net, 0, null);
  const laneZ = car.z;
  const player = { x: car.x + 25, z: laneZ };                       // parked in the car's lane
  let held = 0;
  for (let i = 0; i < 400 && car.x < player.x + 30; i++) {
    stepTraffic([car], net, 0.05, player);
    if (car.v < 2) held += 0.05;
    assert.ok(!trafficBlocked([car], player.x, player.z), 'never drives into the player');
  }
  assert.ok(held >= 2.5, `waited ${held.toFixed(1)} s first`);
  assert.equal(car.edge, 1, "still on the same road");
  assert.ok(Math.abs(car.z - laneZ) < 0.01, `back in its lane: z ${car.z}`);
});

test('trafficBlocked finds a point inside a car body only', () => {
  const car = { x: 10, z: 5, heading: Math.PI / 2 };                // facing +x
  assert.ok(trafficBlocked([car], 11.5, 5.3));
  assert.ok(!trafficBlocked([car], 10, 7));
});

// collision.py cuts a road at a tunnel or a building. The cut end has the node -1.
const CUT = [
  { a: 0, b: -1, p: [[0, 0, 2], [60, 0, 2]], oneway: false, speed: 10, w: 7 },
  { a: -1, b: 0, p: [[0, 200, 2], [0, 0, 2]], oneway: false, speed: 10, w: 7 },
];

test('two cut ends are not one junction', () => {
  const net = buildNetwork(CUT);
  assert.notEqual(net.edges[0].b, net.edges[1].a);
  assert.equal(net.out[net.edges[0].b].length, 1);                  // only the way back
});

test('at a cut end of a two-way road a car turns round', () => {
  const net = buildNetwork(CUT);
  const [car] = spawnTraffic(net, 1, seq([0.1, 0.1, 0.5]));
  Object.assign(car, { edge: 0, dir: 1, s: 58, v: 10 });
  stepTraffic([car], net, 0.5, null);
  assert.deepEqual([car.edge, car.dir], [0, -1]);
});

test('at a cut end of a one-way road a car starts again on another road', () => {
  const roads = [{ ...CUT[0], oneway: true }, { ...CUT[1], a: 5, b: 6, p: [[0, 200, 2], [0, 400, 2]] }];
  const net = buildNetwork(roads);
  const [car] = spawnTraffic(net, 1, seq([0.1, 0.1, 0.5]));
  Object.assign(car, { edge: 0, dir: 1, s: 58, v: 10 });
  Object.assign(car, { out: 2.6, shift: 2.6 });
  stepTraffic([car], net, 0.5, null, seq([0.99, 0.1, 0.5]));
  assert.equal(car.edge, 1);
  assert.equal(car.x, 1.75);       // back in the left lane, no residual overtaking offset
  assert.ok(Number.isFinite(car.x) && Number.isFinite(car.z));
});

test('a one-way dead end never respawns a car on top of the player', () => {
  const net = buildNetwork([{ ...CUT[0], oneway: true }, CUT[1]]);
  const [car] = spawnTraffic(net, 1, seq([0.1, 0.98]));
  // The first draw puts the car beside the player. The next one is 170 m away.
  const player = { x: -1.75, z: 20 };
  stepTraffic([car], net, 0.5, player, seq([0.99, 0.1, 0.9, 0.99, 0.1, 0.05]));
  assert.ok(Math.hypot(car.x - player.x, car.z - player.z) >= 150);
});
