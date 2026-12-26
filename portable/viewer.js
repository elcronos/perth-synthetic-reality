import { meshVS, meshFS, planeVS, planeFS } from "./shaders.js";
import { newCar, stepCar, speedOf, gridBlocked, streetViewURL } from "./drive.js";
import { drawMinimap, fromMinimap, northUp } from "./minimap.js";
import {
  ROAD_VERTEX,
  parseDrive,
  hiddenTriangles,
  heightAt,
  freeSpot,
  openHeading,
  chaseTarget,
  ease,
  viewAngles,
} from "./world.js";
import { carMesh, placeCar, visibleCars, CAR_INSTANCE, PAINTS, PLAYER_PAINT } from "./car.js";
import { nearestRoad } from "./roads.js";
import { buildNetwork, recycle, spawnTraffic, stepTraffic, trafficBlocked } from "./traffic.js";

const canvas = document.querySelector("canvas");
const message = document.querySelector("output");
const play = document.querySelector("#play");
const lighting = document.querySelector("#night");
const view = document.querySelector("#view");
const gl = canvas.getContext("webgl2", { alpha: false, antialias: true });
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

function program(vs, fs) {
  const p = gl.createProgram();
  for (const [stage, source] of [
    [gl.VERTEX_SHADER, vs],
    [gl.FRAGMENT_SHADER, fs],
  ]) {
    const s = gl.createShader(stage);
    gl.shaderSource(s, source);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS))
      throw new Error(gl.getShaderInfoLog(s));
    gl.attachShader(p, s);
  }
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS))
    throw new Error(gl.getProgramInfoLog(p));
  gl.useProgram(p);
  for (const [i, name] of [
    "sky",
    "ground",
    "shadow",
    "mirror",
    "localShadow",
  ].entries())
    gl.uniform1i(gl.getUniformLocation(p, name), i);
  return p;
}
function texture(unit, wrap = gl.CLAMP_TO_EDGE) {
  const tex = gl.createTexture();
  gl.activeTexture(gl.TEXTURE0 + unit);
  gl.bindTexture(gl.TEXTURE_2D, tex);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, wrap);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  return tex;
}
async function image(src, unit) {
  const img = new Image();
  img.src = src;
  await img.decode();
  texture(unit, unit === 0 ? gl.REPEAT : gl.CLAMP_TO_EDGE);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB, gl.RGB, gl.UNSIGNED_BYTE, img);
  gl.generateMipmap(gl.TEXTURE_2D);
  gl.texParameteri(
    gl.TEXTURE_2D,
    gl.TEXTURE_MIN_FILTER,
    gl.LINEAR_MIPMAP_LINEAR,
  );
}
async function gunzip(response) {
  // Static hosts can serve .gz raw or with Content-Encoding: gzip.
  let data = new Uint8Array(await response.arrayBuffer());
  if (data[0] === 31 && data[1] === 139) {
    const stream = new Blob([data])
      .stream()
      .pipeThrough(new DecompressionStream("gzip"));
    data = new Uint8Array(await new Response(stream).arrayBuffer());
  }
  return data;
}
// One vertex array for each mesh: the city, and the car of the drive mode.
function vertices(data) {
  const mesh = gl.createVertexArray();
  gl.bindVertexArray(mesh);
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
  gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
  gl.vertexAttribPointer(0, 4, gl.SHORT, false, 16, 0);
  gl.vertexAttribPointer(1, 2, gl.SHORT, false, 16, 8);
  gl.vertexAttribPointer(2, 4, gl.UNSIGNED_BYTE, true, 16, 12);
  for (let i = 0; i < 3; i++) gl.enableVertexAttribArray(i);
  return mesh;
}
async function scene() {
  const response = await fetch("city.gz");
  if (!response.ok)
    throw new Error("Missing city.gz. Restore the exported city file.");
  const data = await gunzip(response);
  if (!data.length || data.length % 48) throw new Error("Incomplete geometry.");
  return [vertices(data), data.length / 16, data];
}

// Static geometry casts two shadow maps at different scales. The colour
// target captures the city mirrored across the Swan whenever the view changes.
function target(unit, width, height) {
  const fbo = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
  const tex = texture(unit);
  let depth;
  if (unit !== 3) {
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.DEPTH_COMPONENT24, width, height);
    gl.texParameteri(
      gl.TEXTURE_2D,
      gl.TEXTURE_COMPARE_MODE,
      gl.COMPARE_REF_TO_TEXTURE,
    );
    gl.framebufferTexture2D(
      gl.FRAMEBUFFER,
      gl.DEPTH_ATTACHMENT,
      gl.TEXTURE_2D,
      tex,
      0,
    );
    gl.drawBuffers([gl.NONE]);
    gl.readBuffer(gl.NONE);
  } else {
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.RGBA8, width, height);
    gl.framebufferTexture2D(
      gl.FRAMEBUFFER,
      gl.COLOR_ATTACHMENT0,
      gl.TEXTURE_2D,
      tex,
      0,
    );
    depth = gl.createRenderbuffer();
    gl.bindRenderbuffer(gl.RENDERBUFFER, depth);
    gl.renderbufferStorage(
      gl.RENDERBUFFER,
      gl.DEPTH_COMPONENT24,
      width,
      height,
    );
    gl.framebufferRenderbuffer(
      gl.FRAMEBUFFER,
      gl.DEPTH_ATTACHMENT,
      gl.RENDERBUFFER,
      depth,
    );
  }
  if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE)
    throw new Error("This GPU could not allocate a render target.");
  return { fbo, width, height };
}

async function start() {
  if (!gl)
    throw new Error(
      "Please enable WebGL 2 and hardware acceleration in this browser.",
    );
  const city = program(meshVS, meshFS);
  const background = program(planeVS, planeFS);
  const caster = program(
    meshVS,
    "#version 300 es\nprecision highp float; void main(){}",
  );
  const [[cityMesh, count, cityBytes]] = await Promise.all([
    scene(),
    image("sky.jpg", 0),
    image("ground.jpg", 1),
  ]);
  // The city vertices stay in memory until the drive data marks the triangles to hide.
  let cityData = cityBytes;
  // One car mesh, and one instance for each car: placeCar() writes the instances.
  const carData = carMesh();
  const carVertices = vertices(carData);
  const carPlaces = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, carPlaces);
  for (const [index, size, offset] of [[3, 4, 0], [4, 2, 16], [5, 4, 24]]) {
    gl.vertexAttribPointer(index, size, gl.FLOAT, false, CAR_INSTANCE * 4, offset);
    gl.vertexAttribDivisor(index, 1);
    gl.enableVertexAttribArray(index);
  }
  gl.bindVertexArray(cityMesh);
  gl.enable(gl.DEPTH_TEST);
  gl.depthFunc(gl.LEQUAL);
  // A tighter second shadow map resolves the individual Civic Heart balconies.
  const shadows = [[target(2, 2048, 2048), 0], [target(4, 2048, 2048), 3]];
  let shadowElevation;
  const reflection = target(3, 1024, 768);

  // East, elevation, south, orbit radius, yaw and elevation angle.
  const presets = [
    [98, 64, -310, 905, 0.04, 0.087],
    [10, 52, -280, 1650, -0.15, 0.1],
    [-250, 75, -80, 1360, 1.9, 0.18],
    [30, 110, -455, 1130, -0.8, 0.41],
    // From the west-southwest the rounded end and Mends tower both read clearly.
    [-355, 78, 1456, 202, -1.38, 0.145],
  ];
  const civic = () => view.selectedIndex === 4;
  let [x, y, z, r, yaw, pitch] = presets[0];
  let paused = matchMedia("(prefers-reduced-motion: reduce)").matches;
  let elapsed = 0,
    previous = 0,
    dirty = true,
    pointer = null;
  function pause(value) {
    paused = value;
    play.textContent = paused ? "Play" : "Pause";
    dirty = true;
  }
  pause(paused);
  play.onclick = () => pause(!paused);
  view.onchange = () => {
    if (driving) toggleDrive();
    [x, y, z, r, yaw, pitch] = presets[view.selectedIndex];
    dirty = true;
  };

  // Drive mode: the car physics (drive.js) and the map (minimap.js) come from the mapz
  // drive game. collision.py writes the blocked cells and the road heights.
  const hint = document.querySelector("header span");
  const orbitHint = hint.innerHTML;
  const driveButton = document.querySelector("#drive");
  const minimap = { canvas: document.querySelector("#minimap"), size: 220 };
  const bigmap = { canvas: document.querySelector("#bigmap"), open: false };
  const DRIVE_KEYS = new Set(
    "ArrowUp ArrowDown ArrowLeft ArrowRight KeyW KeyA KeyS KeyD Space".split(" "),
  );
  const keys = new Set();
  let world = null,
    car = null,
    driving = false,
    chase = null,
    roadLayer = null,
    roadCount = 0,
    traffic = null,
    visibleFleet,
    fleet = new Float32Array(CAR_INSTANCE); // the instances: the player, the traffic, the parked cars
  const TRAFFIC = 160; // moving cars. They stay within 700 m of the player.
  const wall = (px, pz) => gridBlocked(world.grid, px, pz);
  const blocked = (px, pz) => wall(px, pz) || trafficBlocked(traffic.cars, px, pz);
  const ground = (px, pz) => heightAt(world.height, px, pz);
  // Cars from far away come back on a road near the player, at least `min` metres from it.
  const gather = (min) => recycle(traffic.cars, traffic.net, car.x, car.z, 700, 450, min);
  // A place for the car near a point: the left lane of the nearest road within `reach`
  // metres, along the road. With no road data, the nearest open ground.
  function roadSpot(px, pz, heading, reach) {
    const road = nearestRoad(world.roads, px, pz, Math.sin(heading), Math.cos(heading));
    if (road && road.d > reach) return null;
    const spot = freeSpot(blocked, road?.x ?? px, road?.z ?? pz);
    return spot && [...spot, road?.heading ?? openHeading(wall, ...spot, heading)];
  }
  function paint(map, view, north) {
    const ratio = devicePixelRatio;
    const pixels = Math.round(view.size * ratio);
    if (map.canvas.width !== pixels || map.canvas.height !== pixels || map.sizeCSS !== view.size) {
      map.canvas.width = map.canvas.height = pixels;
      map.canvas.style.width = map.canvas.style.height = `${view.size}px`;
      map.sizeCSS = view.size;
    }
    const context = map.canvas.getContext("2d");
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    drawMinimap(context, minimap.image, car, view, [], north);
  }
  function updateDrive(dt, snap = false) {
    const pressed = (...codes) => (codes.some((code) => keys.has(code)) ? 1 : 0);
    stepCar(
      car,
      {
        throttle: pressed("ArrowUp", "KeyW") - pressed("ArrowDown", "KeyS"),
        steer: pressed("ArrowLeft", "KeyA") - pressed("ArrowRight", "KeyD"),
        handbrake: keys.has("Space"),
      },
      dt,
      blocked,
    );
    // The traffic drives on the roads, brakes for the player and goes round it.
    traffic.clock += dt;
    if (traffic.clock > 1) {
      traffic.clock = 0;
      gather(150);
    }
    stepTraffic(traffic.cars, traffic.net, dt, car);
    // Each car follows the road: its height at the centre, its slope from the wheel positions.
    placeCar(fleet, 0, car, ground, PLAYER_PAINT);
    traffic.cars.forEach((other, i) =>
      placeCar(fleet, 1 + i, other, ground, PAINTS[i % PAINTS.length], i % 3 === 1),
    );
    // The chase camera eases after the car, so turns and stops feel heavy.
    const target = chaseTarget(car, fleet[1], wall);
    chase = snap
      ? target
      : {
          eye: ease(chase.eye, target.eye, 1 - Math.exp(-4 * dt)),
          look: ease(chase.look, target.look, 1 - Math.exp(-8 * dt)),
        };
    chase.eye[1] = Math.max(chase.eye[1], ground(chase.eye[0], chase.eye[2]) + 1.5);
    hint.textContent = `${Math.round(speedOf(car) * 3.6)} km/h  ·  Arrows or WASD to drive  ·  Space handbrake  ·  M map  ·  G Street View ↗  ·  Esc stop`;
    paint(minimap, minimap.view, false);
  }
  // The full map: north up, centred on the car. The car waits while the map is open.
  function paintBigMap() {
    const size = Math.round(Math.min(innerWidth, innerHeight) * 0.85);
    bigmap.view = { ...minimap.view, size, metresPerPixel: 4 };
    paint(bigmap, bigmap.view, true);
  }
  function toggleMap(open = !bigmap.open) {
    bigmap.open = open;
    keys.clear();
    bigmap.canvas.hidden = !open;
    minimap.canvas.hidden = !driving || open;
    if (!open) return;
    paintBigMap();
    hint.textContent = "Click a street to move the car  ·  G Street View ↗  ·  M or Esc to close";
  }
  bigmap.canvas.onclick = (e) => {
    const spot = roadSpot(
      ...fromMinimap(e.offsetX, e.offsetY, northUp(car), bigmap.view),
      car.heading,
      250,
    );
    if (!spot) {
      hint.textContent = "No open road there. Click nearer a street.";
      return;
    }
    car = newCar(...spot);
    gather(60);
    toggleMap(false);
    updateDrive(0, true);
  };
  function toggleDrive() {
    if (driveButton.disabled) return;
    if (bigmap.open) toggleMap(false);
    driving = !driving;
    keys.clear();
    driveButton.textContent = driving ? "Stop driving" : "Drive";
    play.disabled = driving;
    minimap.canvas.hidden = !driving;
    canvas.style.cursor = driving ? "default" : "";
    dirty = true;
    shadowElevation = undefined; // the stationary vehicles go from the shadow maps, or come back
    if (driving) {
      car ??= newCar(...(roadSpot(...world.start, 30) ?? world.start));
      gather(60);
      updateDrive(0, true);
    } else hint.innerHTML = orbitHint;
  }
  driveButton.onclick = () => {
    toggleDrive();
    driveButton.blur();
  };
  async function loadDrive() {
    const response = await fetch("drive.gz");
    if (!response.ok) throw new Error("Missing drive.gz. Run collision.py.");
    const data = parseDrive(await gunzip(response));
    const picture = new Image();
    picture.src = "minimap.jpg";
    await picture.decode();
    const { x_left, z_top, cols, rows, res } = data.grid;
    minimap.image = picture;
    minimap.view = {
      size: minimap.size,
      metresPerPixel: 2,
      rect: [x_left, z_top, x_left + cols * res, z_top + rows * res],
      res: (cols * res) / picture.naturalWidth,
    };
    // The road layer: kerbs, asphalt and lane lines. draw() shows it in drive mode.
    roadLayer = gl.createVertexArray();
    gl.bindVertexArray(roadLayer);
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
    gl.bufferData(gl.ARRAY_BUFFER, data.roadMesh, gl.STATIC_DRAW);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, ROAD_VERTEX, 0);
    gl.vertexAttribPointer(2, 4, gl.UNSIGNED_BYTE, true, ROAD_VERTEX, 12);
    gl.enableVertexAttribArray(0);
    gl.enableVertexAttribArray(2);
    gl.bindVertexArray(cityMesh);
    roadCount = data.roadMesh.byteLength / ROAD_VERTEX;
    // The stationary vehicles of the city are fragments. Mark them, so the drive mode
    // can hide them (shaders.js) and show whole cars in their place.
    const triangles = Math.min(data.hiddenCount, count / 3);
    hiddenTriangles(new Int16Array(cityData.buffer, cityData.byteOffset, count * 8), data.hidden, triangles);
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.getVertexAttrib(0, gl.VERTEX_ATTRIB_ARRAY_BUFFER_BINDING));
    gl.bufferSubData(gl.ARRAY_BUFFER, 0, cityData);
    world = data;
    // The moving traffic, then the parked cars. The parked cars do not move, so their
    // instances are written one time.
    const net = buildNetwork(data.roads);
    traffic = { net, cars: data.roads.length ? spawnTraffic(net, TRAFFIC) : [], clock: 0 };
    const moving = 1 + traffic.cars.length;
    fleet = new Float32Array((moving + data.parked.length) * CAR_INSTANCE);
    data.parked.forEach(([px, pz, heading], i) =>
      placeCar(fleet, moving + i, { x: px, z: pz, heading }, ground, PAINTS[(i * 7 + 3) % PAINTS.length], i % 3 === 2),
    );
    gl.bindBuffer(gl.ARRAY_BUFFER, carPlaces);
    visibleFleet = new Float32Array(fleet.length);
    gl.bufferData(gl.ARRAY_BUFFER, fleet.byteLength, gl.DYNAMIC_DRAW);
    driveButton.disabled = false;
  }
  loadDrive()
    .catch((error) => {
      driveButton.textContent = "Drive unavailable";
      driveButton.title = "Reload the page to retry loading the roads and map.";
      console.warn("Drive mode is off.", error);
    })
    .finally(() => (cityData = null));
  window.addEventListener("keydown", (event) => {
    if (event.defaultPrevented || event.isComposing || event.ctrlKey || event.metaKey ||
        event.altKey || event.target.closest("dialog,textarea,[contenteditable]")) return;
    if (event.target.matches("input,select") && event.code !== "Escape") return;
    if (event.code === "Space" && event.target.matches("button")) return;
    if (driving && !bigmap.open && DRIVE_KEYS.has(event.code)) {
      event.preventDefault();
      if (!event.repeat) keys.add(event.code);
      return;
    }
    // A held shortcut should never flip modes or close two layers at once.
    if (event.repeat) return;
    if (driving && event.code === "KeyG") {
      if (!event.isTrusted || event.shiftKey) return;
      keys.clear();
      window.open(streetViewURL(car), "_blank", "noopener,noreferrer");
      return;
    }
    const map = event.code === "KeyM" || (event.code === "Escape" && bigmap.open);
    if (driving && map) toggleMap();
    else if (bigmap.open) return;
    else if (event.code === "Escape" && driving) toggleDrive();
    else if (event.code === "KeyC") toggleDrive();
    else if (event.code === "Space") {
      event.preventDefault();
      pause(!paused);
    }
  });
  window.addEventListener("keyup", (event) => keys.delete(event.code));
  window.addEventListener("blur", () => keys.clear());
  window.__drive = { car: () => car, world: () => world, traffic: () => traffic, keys, toggleDrive }; // for checks from the console
  lighting.oninput = () => {
    dirty = true;
  };
  window.addEventListener("resize", () => {
    if (bigmap.open) paintBigMap();
    dirty = true;
  });
  canvas.onpointerdown = (e) => {
    document.activeElement.blur();
    if (driving) return;
    canvas.setPointerCapture(e.pointerId);
    pointer = e;
    pause(true);
  };
  canvas.onpointermove = (e) => {
    if (pointer?.pointerId !== e.pointerId) return;
    yaw -= (e.clientX - pointer.clientX) * 0.004;
    pitch = clamp(pitch + (e.clientY - pointer.clientY) * 0.003, 0.03, 1.18);
    pointer = e;
    dirty = true;
  };
  canvas.onlostpointercapture = () => {
    pointer = null;
  };
  canvas.onwheel = (e) => {
    e.preventDefault();
    if (driving) return;
    r = clamp(r * Math.exp(e.deltaY * 0.001), civic() ? 94 : 550, 2100);
    dirty = true;
  };
  function frame(now) {
    const dt = Math.min(0.075, (now - previous) * 0.001);
    previous = now;
    if (driving) {
      elapsed += dt;
      if (!bigmap.open) updateDrive(dt);
      dirty = true;
    } else if (!paused) {
      elapsed += dt;
      yaw += 0.037 * dt;
      dirty = true;
    }
    if (dirty) draw();
    dirty = false;
    requestAnimationFrame(frame);
  }
  function draw() {
    const scale = Math.min(
      devicePixelRatio,
      1920 / innerWidth,
      1440 / innerHeight,
    );
    const width = Math.round(innerWidth * scale),
      height = Math.round(innerHeight * scale);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    let s = Math.sin(yaw),
      c = Math.cos(yaw);
    // Lift the arc when looking through the northern cluster of towers.
    const minimum = civic()
      ? 0.03
      : ((315 - y) / r) * clamp((0.6 - c) * 1.8, 0, 1);
    const elevation = Math.max(pitch, minimum);
    let a = Math.sin(elevation);
    let b = Math.cos(elevation);
    let eye = [x + s * b * r, y + a * r, z + c * b * r];
    // In drive mode the chase camera replaces the orbit.
    if (driving) ({ s, c, a, b } = viewAngles((eye = chase.eye), chase.look));
    const fx = Math.min(2.1, (1.82 * height) / width),
      fy = (fx * width) / height;
    // Keep the panorama fixed while the sun descends from 8.8° to civil dusk.
    const night = Number(lighting.value);
    const altitude = ((8.8 - 14.8 * night) * Math.PI) / 180;
    const horizontal = Math.cos(altitude) / Math.hypot(.893, .425);
    const sun = [-.893 * horizontal, Math.sin(altitude), .425 * horizontal];
    // The scene is static. Only a change in daylight needs fresh shadow maps.
    if (altitude > 0 && shadowElevation !== altitude) {
      gl.useProgram(caster);
      gl.uniform3fv(gl.getUniformLocation(caster, "sun"), sun);
      gl.uniform1i(gl.getUniformLocation(caster, "hide"), driving ? 1 : 0);
      for (const [shadow, pass] of shadows) {
        gl.bindFramebuffer(gl.FRAMEBUFFER, shadow.fbo);
        gl.uniform1i(gl.getUniformLocation(caster, "pass"), pass);
        gl.viewport(0, 0, shadow.width, shadow.height);
        gl.clear(gl.DEPTH_BUFFER_BIT);
        gl.drawArrays(gl.TRIANGLES, 0, count);
      }
      shadowElevation = altitude;
    }
    for (const program of [city, background]) {
      gl.useProgram(program);
      const loc = (name) => gl.getUniformLocation(program, name);
      gl.uniform3fv(loc("eye"), eye);
      gl.uniform3f(loc("forward"), -s * b, -a, -c * b);
      gl.uniform3f(loc("right"), c * fx, 0, -s * fx);
      gl.uniform3f(loc("up"), -s * a * fy, b * fy, -c * a * fy);
      gl.uniform3fv(loc("sun"), sun);
      gl.uniform1f(loc("night"), night);
      gl.uniform1f(loc("time"), elapsed);
    }
    gl.useProgram(city);
    // The drive mode hides the stationary vehicles of the city and draws whole cars.
    gl.uniform1i(gl.getUniformLocation(city, "hide"), driving ? 1 : 0);
    gl.bindFramebuffer(gl.FRAMEBUFFER, reflection.fbo);
    gl.viewport(0, 0, reflection.width, reflection.height);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.uniform1i(gl.getUniformLocation(city, "pass"), 1);
    gl.drawArrays(gl.TRIANGLES, 0, count);

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, width, height);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.useProgram(background);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.useProgram(city);
    gl.uniform1i(gl.getUniformLocation(city, "pass"), 2);
    gl.drawArrays(gl.TRIANGLES, 0, count);
    if (driving) {
      // The road layer lies on the terrain. It does not write depth, so its layers
      // (kerb, asphalt, paint) cover each other in the order of the buffer.
      gl.bindVertexArray(roadLayer);
      gl.uniform1i(gl.getUniformLocation(city, "mobile"), 2);
      gl.depthMask(false);
      gl.enable(gl.POLYGON_OFFSET_FILL);
      gl.polygonOffset(-1, -1);
      gl.drawArrays(gl.TRIANGLES, 0, roadCount);
      gl.disable(gl.POLYGON_OFFSET_FILL);
      gl.depthMask(true);
      gl.bindVertexArray(carVertices);
      gl.uniform1i(gl.getUniformLocation(city, "mobile"), 1);
      const visible = visibleCars(fleet, visibleFleet, eye, s, c, a, b, fx);
      gl.bindBuffer(gl.ARRAY_BUFFER, carPlaces);
      gl.bufferSubData(gl.ARRAY_BUFFER, 0, visibleFleet, 0, visible * CAR_INSTANCE);
      gl.drawArraysInstanced(gl.TRIANGLES, 0, carData.length / 8, visible);
      gl.uniform1i(gl.getUniformLocation(city, "mobile"), 0);
      gl.bindVertexArray(cityMesh);
    }
  }
  frame(performance.now());
  if (gl.getError() !== gl.NO_ERROR)
    throw new Error("The WebGL scene failed to render.");
  message.hidden = true;
}
start().catch((error) => {
  console.error(error);
  document.querySelector("nav").hidden = true;
  document.querySelector("header span").hidden = true;
  message.textContent = error.message;
});
