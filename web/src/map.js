import * as L from "leaflet";

import { MODULES } from "./analysis.js";
import { STATE_COLORS } from "./view.js";

const TRAIL = 600;
const START_ZOOM = 18;
const TILES = "https://tile.openstreetmap.org/{z}/{x}/{y}.png";
const CREDIT = '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a>';

/* Fused position with its trail, and the position of each module, on an OpenStreetMap background. */
export class PositionMap {
  constructor(element) {
    this.map = L.map(element, { zoomControl: false });
    this.map.attributionControl.setPrefix(false);
    L.tileLayer(TILES, { maxZoom: 22, maxNativeZoom: 19, attribution: CREDIT }).addTo(this.map);
    L.control.scale({ imperial: false }).addTo(this.map);

    this.points = [];
    this.trail = L.polyline([], { color: "#338ced", weight: 2 });
    this.modules = Array.from({ length: MODULES }, (_, i) =>
      L.circleMarker([0, 0], { radius: 3.5, weight: 1, color: "#191919", fillOpacity: 1 }).bindTooltip(`Module ${i + 1}`),
    );
    this.fused = L.circleMarker([0, 0], { radius: 6, weight: 2, color: "#191919", fillColor: "#ffffff", fillOpacity: 1 }).bindTooltip("Fused position");
  }

  clear() {
    this.points = [];
  }

  push(snapshot) {
    if (!snapshot.fusion.fix) return;
    this.points.push([snapshot.fusion.lat, snapshot.fusion.lon]);
    if (this.points.length > TRAIL) this.points.shift();
  }

  draw(snapshot, analysis) {
    const fused = snapshot.fusion.fix ? snapshot.fusion : null;
    const centre = fused ?? snapshot.modules.find((module) => module && module.fix);
    if (centre) {
      this.map.setView([centre.lat, centre.lon], this.started ? this.map.getZoom() : START_ZOOM, { animate: false });
      this.started = true;
    }
    this.map.getContainer().classList.toggle("waiting", !this.started);
    if (!this.started) return;

    snapshot.modules.forEach((module, i) => {
      const marker = this.modules[i];
      if (!module || !module.fix) return marker.remove();
      marker.setLatLng([module.lat, module.lon]).setStyle({ fillColor: STATE_COLORS[analysis.modules[i].state] }).addTo(this.map);
    });
    this.trail.setLatLngs(this.points).addTo(this.map);
    if (!fused) return this.fused.remove();
    this.fused.setLatLng([fused.lat, fused.lon]).addTo(this.map).bringToFront();
  }
}
