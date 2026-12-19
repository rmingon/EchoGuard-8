import * as THREE from "three";

import { CRITICAL, View, label, line } from "./view.js";

const RAD = Math.PI / 180;
const EARTH_RADIUS = 100;
const KM = EARTH_RADIUS / 6371;
const CAMERA_DISTANCE = 1500;
const LAND = "./node_modules/world-atlas/land-110m.json";

/* Nominal orbit radius from the centre of the Earth, km. */
const ORBIT_KM = { G: 26560, R: 25510, C: 27906, X: 26560 };
const GEOSYNCHRONOUS_KM = 42164;
const BEIDOU_GEOSYNCHRONOUS = new Set([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 13, 16, 38, 39, 40, 59, 60, 61, 62, 63]);

/* Scene axes: y through the north pole, x through latitude 0 longitude 0. */
function position(latDeg, lonDeg, radius) {
  const lat = latDeg * RAD;
  const lon = lonDeg * RAD;
  return new THREE.Vector3(Math.cos(lat) * Math.cos(lon), Math.sin(lat), -Math.cos(lat) * Math.sin(lon)).multiplyScalar(radius);
}

function segments(points, color, opacity) {
  const material = new THREE.LineBasicMaterial({ color, transparent: true, opacity });
  return new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(points), material);
}

/*
 * The Earth with the array on it. NMEA gives no range, so each satellite is put on its line of
 * sight (azimuth, elevation) where it crosses the nominal orbit radius of its constellation.
 */
export class Globe extends View {
  constructor(container, tooltip, onSelect) {
    super(container, tooltip, onSelect, { camera: [0, 400, CAMERA_DISTANCE], target: [0, 0, 0], minDistance: 160, maxDistance: 5000 });
    this.occludeLabels = true;
    this.note = container.querySelector(".view-note");
    this.origin = null;

    const surface = new THREE.MeshBasicMaterial({ color: "#232b35", polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
    this.scene.add(new THREE.Mesh(new THREE.SphereGeometry(EARTH_RADIUS, 96, 64), surface));

    const grid = [];
    const arc = (point) => {
      for (let a = 0; a < 360; a += 3) grid.push(point(a), point(a + 3));
    };
    for (let lat = -60; lat <= 60; lat += 30) arc((a) => position(lat, a, EARTH_RADIUS + 0.2));
    for (let lon = 0; lon < 180; lon += 30) arc((a) => position(a, lon, EARTH_RADIUS + 0.2));
    this.scene.add(segments(grid, "#3d3d3d", 0.7));

    fetch(LAND)
      .then((response) => response.json())
      .then((topology) => this.scene.add(segments(coastlines(topology), "#a8a8a8", 1)));

    this.marker = new THREE.Mesh(new THREE.SphereGeometry(2.4, 16, 12), new THREE.MeshBasicMaterial());
    this.marker.visible = false;
    this.name = label("EchoGuard-8", { color: "#efefef", height: 0.024, weight: 700, depthTest: true });
    this.name.visible = false;
    this.rays = segments([], "#8f8f8f", 0.35);
    this.selectedRay = line([], "#ffffff");
    this.bearing = line([], CRITICAL);
    this.scene.add(this.marker, this.name, this.rays, this.selectedRay, this.bearing);
  }

  update(snapshot, analysis) {
    const fix = snapshot.fusion.fix ? snapshot.fusion : snapshot.modules.find((module) => module && module.fix);
    if (fix) this.setOrigin(fix.lat, fix.lon);
    this.note.textContent = this.origin
      ? "Each satellite is placed on its line of sight, at the nominal orbit radius of its constellation."
      : "No position fix yet: the satellites cannot be placed.";
    this.marker.material.color.set(analysis.detected ? CRITICAL : "#efefef");

    const points = [];
    this.updateSats(snapshot, (entry) => {
      if (!this.origin) return false;
      entry.group.position.copy(this.satPosition(entry.sat));
      points.push(this.origin, entry.group.position);
    });
    this.rays.geometry.dispose();
    this.rays.geometry = new THREE.BufferGeometry().setFromPoints(points);
    this.drawSelected();
    this.drawBearing(analysis);
  }

  /* A short stroke from the array toward the interference: a direction, not a distance. */
  drawBearing(analysis) {
    const azimuth = analysis.detected && analysis.direction ? analysis.direction.azimuth : null;
    this.bearing.visible = Boolean(this.origin) && azimuth !== null;
    if (!this.bearing.visible) return;
    const start = this.origin.clone().multiplyScalar(1.01);
    const end = start.clone().addScaledVector(this.north, 25 * Math.cos(azimuth * RAD)).addScaledVector(this.east, 25 * Math.sin(azimuth * RAD));
    this.bearing.geometry.dispose();
    this.bearing.geometry = new THREE.BufferGeometry().setFromPoints([start, end]);
  }

  setOrigin(lat, lon) {
    const first = !this.origin;
    this.origin = position(lat, lon, EARTH_RADIUS);
    this.up = position(lat, lon, 1);
    this.north = new THREE.Vector3(-Math.sin(lat * RAD) * Math.cos(lon * RAD), Math.cos(lat * RAD), Math.sin(lat * RAD) * Math.sin(lon * RAD));
    this.east = new THREE.Vector3(-Math.sin(lon * RAD), 0, -Math.cos(lon * RAD));
    this.marker.position.copy(this.origin);
    this.name.position.copy(this.origin).multiplyScalar(1.25);
    this.marker.visible = this.name.visible = true;
    if (first) {
      /* From the side of the array, so the satellites fan out above the Earth. */
      const side = this.up.clone().applyAxisAngle(new THREE.Vector3(0, 1, 0), 55 * RAD);
      side.y = side.y * 0.4 + 0.1;
      this.camera.position.copy(side.normalize().multiplyScalar(CAMERA_DISTANCE));
    }
  }

  satPosition(sat) {
    const az = sat.az * RAD;
    const el = sat.el * RAD;
    const sight = new THREE.Vector3()
      .addScaledVector(this.east, Math.cos(el) * Math.sin(az))
      .addScaledVector(this.north, Math.cos(el) * Math.cos(az))
      .addScaledVector(this.up, Math.sin(el));
    const orbit = (sat.c === "C" && BEIDOU_GEOSYNCHRONOUS.has(sat.prn) ? GEOSYNCHRONOUS_KM : ORBIT_KM[sat.c]) * KM;
    const along = this.origin.dot(sight);
    const range = -along + Math.sqrt(along * along - EARTH_RADIUS ** 2 + orbit ** 2);
    return this.origin.clone().addScaledVector(sight, range);
  }

  select(key) {
    super.select(key);
    this.drawSelected();
  }

  drawSelected() {
    const entry = this.sats.get(this.selected);
    this.selectedRay.visible = Boolean(entry && entry.group.visible);
    if (!this.selectedRay.visible) return;
    this.selectedRay.geometry.dispose();
    this.selectedRay.geometry = new THREE.BufferGeometry().setFromPoints([this.origin, entry.group.position]);
  }
}

/* TopoJSON arcs are delta-encoded integer points: undo that and return pairs of line ends. */
function coastlines(topology) {
  const { scale, translate } = topology.transform;
  const points = [];
  for (const arc of topology.arcs) {
    let x = 0;
    let y = 0;
    let previous = null;
    for (const [dx, dy] of arc) {
      x += dx;
      y += dy;
      const point = position(y * scale[1] + translate[1], x * scale[0] + translate[0], EARTH_RADIUS + 0.3);
      if (previous) points.push(previous, point);
      previous = point;
    }
  }
  return points;
}
