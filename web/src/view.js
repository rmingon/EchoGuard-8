import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

export const CONSTELLATIONS = {
  G: { name: "GPS", color: "#338ced" },
  C: { name: "BeiDou", color: "#e76624" },
  R: { name: "GLONASS", color: "#00a888" },
  X: { name: "Other", color: "#9887ef" },
};
export const STATE_COLORS = { ok: "#d0d0d0", weak: "#fbb315", jammed: "#dc3c3d", lost: "#dc3c3d", silent: "#4a4a4a" };
export const CRITICAL = "#dc3c3d";
const UNTRACKED = "#6b6b6b";

/* height: fraction of the view height, or scene units when world is set. */
export function label(text, { color = "#9c9c9c", height = 0.03, weight = 500, world = false, depthTest = false } = {}) {
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ transparent: true, depthTest, sizeAttenuation: world }));
  sprite.userData.height = height;
  setLabel(sprite, text, color, weight);
  return sprite;
}

export function setLabel(sprite, text, color, weight = 500) {
  if (sprite.userData.text === text && sprite.userData.color === color) return;
  const canvas = document.createElement("canvas");
  const ctx = canvas.getContext("2d");
  const font = `${weight} 44px system-ui, sans-serif`;
  ctx.font = font;
  canvas.width = Math.ceil(ctx.measureText(text).width) + 16;
  canvas.height = 60;
  ctx.font = font;
  ctx.fillStyle = color;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, canvas.width / 2, canvas.height / 2);
  sprite.material.map?.dispose();
  sprite.material.map = new THREE.CanvasTexture(canvas);
  sprite.material.needsUpdate = true;
  const height = sprite.userData.height;
  sprite.scale.set((height * canvas.width) / canvas.height, height, 1);
  Object.assign(sprite.userData, { text, color });
}

export function line(points, color, opacity = 1) {
  const material = new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity });
  return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), material);
}

/* A 3D view with orbit controls and one clickable dot per satellite. Subclasses place the dots. */
export class View {
  constructor(container, tooltip, onSelect, { camera, target, minDistance, maxDistance }) {
    this.container = container;
    this.tooltip = tooltip;
    this.onSelect = onSelect;
    this.sats = new Map();
    this.selected = null;

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    container.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color("#141414");
    this.camera = new THREE.PerspectiveCamera(42, 1, 10, 20000);
    this.camera.position.set(...camera);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(...target);
    this.controls.enableDamping = true;
    this.controls.minDistance = minDistance;
    this.controls.maxDistance = maxDistance;

    this.raycaster = new THREE.Raycaster();
    this.bindPointer();
    new ResizeObserver(() => this.resize()).observe(container);
  }

  setActive(active) {
    this.resize();
    this.renderer.setAnimationLoop(
      active
        ? () => {
            this.controls.update();
            this.renderer.render(this.scene, this.camera);
          }
        : null,
    );
  }

  resize() {
    const { clientWidth: width, clientHeight: height } = this.container;
    if (!width || !height) return;
    this.renderer.setSize(width, height);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  /*
   * place(entry) positions entry.group for entry.sat; returning false hides the satellite.
   * Azimuth and elevation both at 0 mean the module does not know where the satellite is yet.
   */
  updateSats(snapshot, place) {
    const seen = new Set();
    for (const sat of snapshot.sats) {
      const key = sat.c + sat.prn;
      seen.add(key);
      const entry = this.sats.get(key) ?? this.addSat(key);
      const tracked = sat.cn0.filter((c) => c > 0);
      const level = tracked.length ? tracked.reduce((a, b) => a + b) / tracked.length : null;
      entry.sat = sat;
      entry.level = level;
      entry.mesh.scale.setScalar(level === null ? 5 : 7 + 9 * Math.min(1, Math.max(0, (level - 25) / 25)));
      entry.mesh.material.color.set(level === null ? UNTRACKED : CONSTELLATIONS[sat.c].color);
      entry.mesh.material.opacity = level === null ? 0.55 : 1;
      setLabel(entry.text, key, level === null ? UNTRACKED : "#efefef");
      entry.halo.visible = key === this.selected;
      entry.group.visible = (sat.az !== 0 || sat.el !== 0) && place(entry) !== false;
    }
    for (const [key, entry] of this.sats) {
      if (seen.has(key)) continue;
      this.scene.remove(entry.group);
      this.sats.delete(key);
    }
  }

  addSat(key) {
    const group = new THREE.Group();
    const mesh = new THREE.Mesh(new THREE.SphereGeometry(1, 20, 14), new THREE.MeshBasicMaterial({ transparent: true }));
    mesh.userData.key = key;
    const halo = new THREE.Mesh(new THREE.SphereGeometry(1.45, 20, 14), new THREE.MeshBasicMaterial({ color: "#ffffff", side: THREE.BackSide }));
    mesh.add(halo);
    const text = label(key, { color: "#efefef", height: 0.024, depthTest: this.occludeLabels });
    text.center.set(0.5, -0.6);
    group.add(mesh, text);
    this.scene.add(group);
    const entry = { group, mesh, halo, text };
    this.sats.set(key, entry);
    return entry;
  }

  select(key) {
    this.selected = key;
    for (const [satKey, entry] of this.sats) entry.halo.visible = satKey === key;
  }

  pick(event) {
    const rect = this.renderer.domElement.getBoundingClientRect();
    const pointer = new THREE.Vector2(((event.clientX - rect.left) / rect.width) * 2 - 1, -((event.clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(pointer, this.camera);
    const meshes = [...this.sats.values()].filter((entry) => entry.group.visible).map((entry) => entry.mesh);
    const hit = this.raycaster.intersectObjects(meshes, false)[0];
    return hit ? this.sats.get(hit.object.userData.key) : null;
  }

  bindPointer() {
    const canvas = this.renderer.domElement;
    let down = null;
    canvas.addEventListener("pointerdown", (event) => (down = [event.clientX, event.clientY]));
    canvas.addEventListener("pointerup", (event) => {
      if (!down || Math.hypot(event.clientX - down[0], event.clientY - down[1]) > 4) return;
      const entry = this.pick(event);
      this.onSelect(entry ? entry.sat.c + entry.sat.prn : null);
    });
    canvas.addEventListener("pointermove", (event) => {
      const entry = event.buttons ? null : this.pick(event);
      canvas.style.cursor = entry ? "pointer" : "grab";
      this.tooltip.hidden = !entry;
      if (!entry) return;
      const { sat, level } = entry;
      const rect = this.container.getBoundingClientRect();
      this.tooltip.textContent = `${CONSTELLATIONS[sat.c].name} ${sat.prn} · az ${sat.az}° · el ${sat.el}° · ${level === null ? "not tracked" : `${level.toFixed(1)} dB-Hz`}`;
      this.tooltip.style.left = `${event.clientX - rect.left + 14}px`;
      this.tooltip.style.top = `${event.clientY - rect.top + 14}px`;
    });
    canvas.addEventListener("pointerleave", () => (this.tooltip.hidden = true));
  }
}
