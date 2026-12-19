import * as THREE from "three";
import { STLLoader } from "three/addons/loaders/STLLoader.js";

import { MODULES, POCKET_STEP_DEG } from "./analysis.js";
import { CONSTELLATIONS, CRITICAL, STATE_COLORS, View, label, line, setLabel } from "./view.js";

const RAD = Math.PI / 180;
const SKY_RADIUS = 400; // same unit as the STL (mm); the dome is drawn larger than life
const DOME_SCALE = 2.6;
const JAM_INNER_RADIUS = 175;
const GRID = "#3d3d3d";

/* From hardware/mechanical/antenna_dome.py. */
const TILT = 20 * RAD;
const POCKET_START_RADIUS = 15.5;
const POCKET_Z = 23.06;
const ANTENNA_SIZE = [20, 6, 6];

/* Azimuth from north, clockwise. World axes: x east, y up, z south. */
function direction(azDeg, elDeg, radius = 1) {
  const az = azDeg * RAD;
  const el = elDeg * RAD;
  return new THREE.Vector3(Math.cos(el) * Math.sin(az), Math.sin(el), -Math.cos(el) * Math.cos(az)).multiplyScalar(radius);
}

function circle(radius, y) {
  const points = [];
  for (let a = 0; a <= 360; a += 3) points.push(new THREE.Vector3(radius * Math.sin(a * RAD), y, -radius * Math.cos(a * RAD)));
  return points;
}

/* The sky seen from the array: one dot per satellite at its azimuth and elevation. */
export class Sky extends View {
  constructor(container, tooltip, onSelect) {
    super(container, tooltip, onSelect, { camera: [0, 560, 1150], target: [0, 100, 0], minDistance: 200, maxDistance: 2600 });
    this.controls.maxPolarAngle = Math.PI / 2 - 0.02;
    this.scene.add(new THREE.HemisphereLight("#ffffff", "#555555", 2.2));
    const sun = new THREE.DirectionalLight("#ffffff", 1.5);
    sun.position.set(300, 600, 400);
    this.scene.add(sun);

    this.buildGrid();
    this.buildDome();
    this.jam = new THREE.Group();
    this.scene.add(this.jam);
    this.links = new THREE.Group();
    this.scene.add(this.links);
  }

  buildGrid() {
    const ground = new THREE.Mesh(new THREE.CircleGeometry(SKY_RADIUS, 120), new THREE.MeshBasicMaterial({ color: "#1c1c1c" }));
    ground.rotation.x = -Math.PI / 2;
    ground.position.y = -0.5;
    this.scene.add(ground);

    this.scene.add(line(circle(SKY_RADIUS, 0), "#6b6b6b"));
    for (const el of [30, 60]) {
      this.scene.add(line(circle(SKY_RADIUS * Math.cos(el * RAD), SKY_RADIUS * Math.sin(el * RAD)), GRID));
      this.scene.add(line(circle(SKY_RADIUS * Math.cos(el * RAD), 0), GRID, 0.5));
      const text = label(`${el}°`, { height: 0.022 });
      text.position.copy(direction(0, el, SKY_RADIUS + 14));
      this.scene.add(text);
    }
    for (let az = 0; az < 360; az += 45) {
      const arc = [];
      for (let el = 0; el <= 90; el += 3) arc.push(direction(az, el, SKY_RADIUS));
      this.scene.add(line(arc, GRID, 0.6));
      this.scene.add(line([new THREE.Vector3(), direction(az, 0, SKY_RADIUS)], GRID, 0.5));
    }
    for (let az = 0; az < 360; az += 10) {
      const length = az % 30 ? 8 : 16;
      this.scene.add(line([direction(az, 0, SKY_RADIUS), direction(az, 0, SKY_RADIUS + length)], "#6b6b6b"));
    }
    for (let az = 0; az < 360; az += 30) {
      const cardinal = { 0: "N", 90: "E", 180: "S", 270: "W" }[az];
      const text = cardinal
        ? label(cardinal, { color: az === 0 ? "#efefef" : "#c4c4c4", height: 0.042, weight: 700 })
        : label(`${az}°`, { height: 0.022 });
      text.position.copy(direction(az, 0, SKY_RADIUS + (cardinal ? 48 : 40)));
      this.scene.add(text);
    }
  }

  /* dome: heading rotation in the world; frame: the STL axes (z up, pocket 0 on +x). */
  buildDome() {
    this.dome = new THREE.Group();
    this.scene.add(this.dome);
    const frame = new THREE.Group();
    frame.rotation.x = -Math.PI / 2;
    frame.scale.setScalar(DOME_SCALE);
    this.dome.add(frame);

    new STLLoader().load("/dome.stl", (geometry) => {
      geometry.computeVertexNormals();
      frame.add(new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color: "#5f6368", roughness: 0.85 })));
    });

    this.antennas = [];
    for (let pocket = 0; pocket < MODULES; pocket++) {
      const pivot = new THREE.Group();
      pivot.rotation.z = pocket * POCKET_STEP_DEG * RAD;
      const slope = new THREE.Group();
      slope.position.set(POCKET_START_RADIUS, 0, POCKET_Z);
      slope.rotation.y = TILT;
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(...ANTENNA_SIZE), new THREE.MeshStandardMaterial({ roughness: 0.6 }));
      mesh.position.set(ANTENNA_SIZE[0] / 2, 0, 0.5);
      const number = label("", { color: "#efefef", height: 12, weight: 700, world: true });
      number.position.set(ANTENNA_SIZE[0] / 2, 0, 11);
      const letter = label("ABCDEFGH"[pocket], { height: 9, world: true });
      letter.position.set(58, 0, 3);
      slope.add(mesh, number);
      pivot.add(slope, letter);
      frame.add(pivot);
      this.antennas.push({ mesh, number });
    }
  }

  setConfig(config) {
    this.config = config;
    this.dome.rotation.y = (90 - config.heading) * RAD;
    this.antennas.forEach((antenna) => setLabel(antenna.number, "", "#efefef", 700));
    config.pockets.forEach((pocket, module) => setLabel(this.antennas[pocket].number, String(module + 1), "#efefef", 700));
    this.dome.updateMatrixWorld(true);
  }

  update(snapshot, analysis) {
    this.updateSats(snapshot, (entry) => {
      entry.group.position.copy(direction(entry.sat.az, entry.sat.el, SKY_RADIUS));
      entry.stem.scale.y = entry.group.position.y;
    });

    analysis.modules.forEach((module, i) => {
      this.antennas[this.config.pockets[i]].mesh.material.color.set(STATE_COLORS[module.state]);
    });
    this.drawJam(analysis);
    this.drawLinks();
  }

  addSat(key) {
    const entry = super.addSat(key);
    entry.stem = line([new THREE.Vector3(), new THREE.Vector3(0, -1, 0)], "#6b6b6b", 0.45);
    entry.group.add(entry.stem);
    return entry;
  }

  select(key) {
    super.select(key);
    this.drawLinks();
  }

  /* One line from the selected satellite to each antenna that tracks it, brighter when stronger. */
  drawLinks() {
    this.links.clear();
    const entry = this.sats.get(this.selected);
    if (!entry) return;
    const color = new THREE.Color(CONSTELLATIONS[entry.sat.c].color);
    entry.sat.cn0.forEach((cn0, module) => {
      if (!cn0) return;
      const target = this.antennas[this.config.pockets[module]].mesh.getWorldPosition(new THREE.Vector3());
      const opacity = 0.2 + 0.8 * Math.min(1, Math.max(0, (cn0 - 25) / 25));
      this.links.add(line([entry.group.position, target], color, opacity));
    });
  }

  drawJam(analysis) {
    const bearing = analysis.detected && analysis.direction && analysis.direction.azimuth !== null ? analysis.direction : null;
    const key = !analysis.detected ? "" : bearing ? `${Math.round(bearing.azimuth)}:${Math.round(bearing.halfWidth)}` : "all";
    if (key === this.jamKey) return;
    this.jamKey = key;
    this.jam.traverse((object) => object.geometry?.dispose());
    this.jam.clear();
    if (!key) return;

    const material = new THREE.MeshBasicMaterial({ color: CRITICAL, transparent: true, opacity: 0.24, side: THREE.DoubleSide, depthWrite: false });
    if (key === "all") {
      const ring = new THREE.Mesh(new THREE.RingGeometry(SKY_RADIUS - 18, SKY_RADIUS, 120), material);
      ring.rotation.x = -Math.PI / 2;
      ring.position.y = 1;
      this.jam.add(ring);
      return;
    }
    const { azimuth, halfWidth } = bearing;
    const sector = new THREE.Mesh(
      new THREE.RingGeometry(JAM_INNER_RADIUS, SKY_RADIUS, 48, 1, (90 - azimuth - halfWidth) * RAD, 2 * halfWidth * RAD),
      material,
    );
    sector.rotation.x = -Math.PI / 2;
    sector.position.y = 1;
    const axis = line([direction(azimuth, 0, JAM_INNER_RADIUS), direction(azimuth, 0, SKY_RADIUS + 30)], CRITICAL);
    axis.position.y = 2;
    const text = label(`${Math.round(azimuth)}° ±${Math.round(halfWidth)}°`, { color: "#ff8a8a", height: 0.034, weight: 700 });
    text.position.copy(direction(azimuth, 0, SKY_RADIUS + 75)).setY(34);
    this.jam.add(sector, axis, text);
  }
}
