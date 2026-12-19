import { antennaAzimuth } from "./analysis.js";
import { CONSTELLATIONS, STATE_COLORS } from "./view.js";

const STATE_LABELS = { ok: "OK", weak: "Weak", jammed: "Jammed", lost: "No signal", silent: "Silent" };
const FUSION_LABELS = { OK: "OK", DEGRADED: "degraded", INTERFERENCE: "interference", NO_FIX: "no fix" };
const COMPASS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
const POCKETS = "ABCDEFGH";

const fixed = (value) => (Math.abs(value) < 0.05 ? 0 : value).toFixed(1);
const dB = (value) => (value === null || value === undefined ? "n/a" : `${fixed(value)} dB`);
const compass = (azimuth) => COMPASS[Math.round(azimuth / 45) % 8];

function headline(snapshot, analysis) {
  if (analysis.detected) return ["var(--critical)", "Interference detected"];
  if (analysis.modules.every((m) => m.tracked === 0)) return ["var(--warning)", "No satellite tracked"];
  if (analysis.modules.every((m) => m.reference === null)) return ["var(--muted)", "Learning the reference"];
  const status = snapshot.fusion.status;
  if (status === "INTERFERENCE") return ["var(--serious)", "Inconsistent positions"];
  if (status === "DEGRADED") return ["var(--warning)", "Fusion degraded"];
  if (status === "NO_FIX") return ["var(--warning)", "No position"];
  return ["var(--good)", "Nominal"];
}

function bearing(analysis) {
  if (!analysis.detected) return "none";
  const d = analysis.direction;
  if (!d) return "computing";
  if (d.azimuth === null) return "source not directional";
  return `${Math.round(d.azimuth)}° ±${Math.round(d.halfWidth)}° (${compass(d.azimuth)})`;
}

export function renderStatus(element, snapshot, analysis) {
  const f = snapshot.fusion;
  const [color, text] = headline(snapshot, analysis);
  const utc = new Date(f.utc_ms).toISOString().slice(11, 19);
  element.innerHTML = `
    <h2>Status</h2>
    <div class="headline"><span class="dot" style="background: ${color}"></span>${text}</div>
    <dl>
      <dt>Interference bearing</dt><dd>${bearing(analysis)}</dd>
      <dt>Mean C/N0 drop</dt><dd>${dB(analysis.meanDrop)}</dd>
      <dt>Spread between antennas</dt><dd>${dB(analysis.direction ? analysis.direction.contrast : null)}</dd>
      <dt>Firmware fusion</dt><dd>${FUSION_LABELS[f.status] ?? f.status} · ${f.used} used, ${f.rejected} rejected</dd>
      <dt>Position</dt><dd>${f.fix ? `${f.lat.toFixed(7)}, ${f.lon.toFixed(7)} · ${f.alt.toFixed(1)} m` : "n/a"}</dd>
      <dt>Mean HDOP, max residual</dt><dd>${f.fix ? `${f.hdop.toFixed(2)} · ${f.residual.toFixed(1)} m` : "n/a"}</dd>
      <dt>UTC time</dt><dd>${f.fix ? utc : "n/a"}</dd>
      <dt>MCU clock</dt><dd>${f.hse ? "HSE crystal" : "HSI (crystal failed)"}</dd>
    </dl>`;
}

export function renderModules(element, snapshot, analysis, config) {
  const rows = analysis.modules.map((m, i) => {
    const module = snapshot.modules[i];
    const alive = m.state !== "silent";
    return `<tr>
      <td>${i + 1} <small>${POCKETS[config.pockets[i]]} ${Math.round(antennaAzimuth(config, i))}°</small></td>
      <td><span class="dot" style="background: ${STATE_COLORS[m.state]}"></span>${STATE_LABELS[m.state]}</td>
      <td>${alive ? (module.fix ? "yes" : "no") : ""}</td>
      <td>${alive ? m.tracked : ""}</td>
      <td>${alive && module.fix ? module.hdop.toFixed(2) : ""}</td>
      <td>${m.top4 === null ? "" : m.top4.toFixed(1)}</td>
      <td>${m.drop === null ? "" : fixed(-m.drop)}</td>
    </tr>`;
  });
  element.innerHTML = `
    <tr><th>Module</th><th>State</th><th>Fix</th><th>Tracked</th><th>HDOP</th><th>Top 4</th><th>Offset</th></tr>
    ${rows.join("")}`;
}

export function renderSatellite(element, snapshot, selected) {
  const sat = snapshot.sats.find((s) => s.c + s.prn === selected);
  if (!sat) {
    element.innerHTML = `<h2>Satellite</h2><p class="muted">Click a satellite to see its signal on each antenna.</p>`;
    return;
  }
  const { name, color } = CONSTELLATIONS[sat.c];
  const bars = sat.cn0.map((cn0, i) => {
    const text = cn0 === null ? "n/a" : cn0 === 0 ? "not tracked" : `${cn0} dB-Hz`;
    return `<span>Module ${i + 1}</span>
      <span class="track" style="width: ${cn0 ? (cn0 / 55) * 100 : 0}%; background: ${color}"></span>
      <span class="value">${text}</span>`;
  });
  element.innerHTML = `
    <h2>Satellite ${name} ${sat.prn}</h2>
    <div>Azimuth ${sat.az}° · elevation ${sat.el}°</div>
    <div class="bars">${bars.join("")}</div>`;
}

export function renderCalibration(element, result, config) {
  if (!result.ready) {
    element.innerHTML = `<div class="muted">Samples: ${result.samples} of ${result.needed} needed per module.</div>`;
    return;
  }
  const verdict = result.contrast < 1 ? "This spread is too low: the bearing will not be reliable." : "This spread is enough for a coarse bearing.";
  const rows = result.modules.map((m, i) => `<dt>Module ${i + 1} antenna</dt><dd>${Math.round(m.azimuth)}° measured · ${Math.round(antennaAzimuth(config, i))}° set</dd>`);
  element.innerHTML = `
    <dl>
      <dt>Samples per module</dt><dd>${result.samples}</dd>
      <dt>Spread between antennas</dt><dd>${dB(result.contrast)}</dd>
      <dt>Heading of pocket A</dt><dd>${Math.round(result.heading)}° measured · ${Math.round(config.heading)}° set</dd>
      ${rows.join("")}
    </dl>
    <p class="note">${verdict}</p>`;
}

export function renderWiring(element, config, onChange) {
  element.innerHTML = config.pockets
    .map((pocket, module) => {
      const options = [...POCKETS].map((letter, p) => `<option value="${p}"${p === pocket ? " selected" : ""}>${letter}</option>`);
      return `<label>Module ${module + 1}<select data-module="${module}">${options.join("")}</select></label>`;
    })
    .join("");
  element.onchange = (event) => onChange(Number(event.target.dataset.module), Number(event.target.value));
}
