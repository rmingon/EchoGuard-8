import { DEFAULT_CONFIG, Monitor, SkyCalibration } from "./analysis.js";
import { renderCalibration, renderModules, renderSatellite, renderStatus, renderWiring } from "./panels.js";
import { Globe } from "./globe.js";
import { PositionMap } from "./map.js";
import { Sky } from "./sky.js";
import { Timeline } from "./timeline.js";

const CONFIG_KEY = "echoguard.config";
const CALIBRATION_KEY = "echoguard.calibration";
const CALIBRATION_EVERY = 5; // snapshots: consecutive seconds see the same sky
const SOURCES = { rtt: "Board, J-Link RTT", sim: "SIMULATION", replay: "Replay of a recording" };

const $ = (id) => document.getElementById(id);

function stored(key) {
  try {
    return JSON.parse(localStorage.getItem(key));
  } catch {
    return null;
  }
}

const config = { ...DEFAULT_CONFIG, ...stored(CONFIG_KEY) };
const monitor = new Monitor();
const timeline = new Timeline($("timeline"), $("timeline-tooltip"));
const sky = new Sky($("sky"), $("sat-tooltip"), select);
const globe = new Globe($("globe"), $("sat-tooltip"), select);
const map = new PositionMap($("map"));

let calibration = new SkyCalibration();
let calibratedUntil = 0;
let calibrationResult = null;
let source = null;
let run = null;
let seq = -1;
let latest = null;
let analysis = null;
let selected = null;
let arrival = 0;
let pending = false;

function select(key) {
  selected = key;
  sky.select(key);
  globe.select(key);
  if (latest) renderSatellite($("satellite"), latest, selected);
}

/* Only the real board keeps its calibration between sessions. */
function loadCalibration() {
  const saved = source === "rtt" ? stored(CALIBRATION_KEY) : null;
  calibration = new SkyCalibration(saved && saved.fits);
  calibratedUntil = saved ? saved.until : 0;
}

function saveCalibration() {
  if (source === "rtt") localStorage.setItem(CALIBRATION_KEY, JSON.stringify({ fits: calibration.save(), until: calibratedUntil }));
}

function handle(snapshot) {
  if (snapshot.run !== run) {
    run = snapshot.run;
    seq = -1;
    monitor.reset();
    timeline.clear();
    map.clear();
  }
  if (snapshot.seq <= seq) return;
  seq = snapshot.seq;
  if (snapshot.source !== source) {
    source = snapshot.source;
    loadCalibration();
  }

  analysis = monitor.update(snapshot, config);
  timeline.push(snapshot.t, analysis);
  map.push(snapshot);
  if (!analysis.detected && seq % CALIBRATION_EVERY === 0 && snapshot.t > calibratedUntil) {
    calibration.add(snapshot);
    calibratedUntil = snapshot.t;
    if (seq % (CALIBRATION_EVERY * 6) === 0) saveCalibration();
  }
  latest = snapshot;
  arrival = Date.now();
  if (!pending) {
    pending = true;
    requestAnimationFrame(render);
  }
}

function render() {
  pending = false;
  sky.update(latest, analysis);
  globe.update(latest, analysis);
  map.draw(latest, analysis);
  renderStatus($("status"), latest, analysis);
  renderModules($("modules"), latest, analysis, config);
  renderSatellite($("satellite"), latest, selected);
  calibrationResult = calibration.result(config);
  renderCalibration($("calibration"), calibrationResult, config);
  $("apply-heading").disabled = !calibrationResult.ready;
  $("apply-wiring").disabled = !calibrationResult.ready || !calibrationResult.pockets;
  timeline.threshold = config.threshold;
  timeline.draw();
  $("source").textContent = SOURCES[source] ?? source;
  $("source").classList.toggle("simulated", source === "sim");
}

function showView(name) {
  config.view = name;
  localStorage.setItem(CONFIG_KEY, JSON.stringify(config));
  for (const [key, view] of Object.entries({ sky, globe })) {
    $(key).hidden = key !== name;
    view.setActive(key === name);
  }
  for (const button of $("view-switch").children) button.setAttribute("aria-pressed", button.dataset.view === name);
}

function applyConfig() {
  localStorage.setItem(CONFIG_KEY, JSON.stringify(config));
  $("heading").value = config.heading;
  $("threshold").value = config.threshold;
  renderWiring($("wiring"), config, (module, pocket) => {
    const other = config.pockets.indexOf(pocket);
    config.pockets[other] = config.pockets[module];
    config.pockets[module] = pocket;
    applyConfig();
  });
  sky.setConfig(config);
  if (latest) render();
}

$("heading").onchange = (event) => {
  config.heading = ((Number(event.target.value) % 360) + 360) % 360;
  applyConfig();
};
$("threshold").onchange = (event) => {
  config.threshold = Math.min(15, Math.max(1, Number(event.target.value) || DEFAULT_CONFIG.threshold));
  applyConfig();
};
$("reset-reference").onclick = () => monitor.reset();
$("apply-heading").onclick = () => {
  config.heading = Math.round(calibrationResult.heading);
  applyConfig();
};
$("apply-wiring").onclick = () => {
  config.pockets = calibrationResult.pockets;
  applyConfig();
};
$("reset-calibration").onclick = () => {
  calibration = new SkyCalibration();
  saveCalibration();
  if (latest) render();
};

$("view-switch").onclick = (event) => event.target.dataset.view && showView(event.target.dataset.view);

applyConfig();
showView(config.view);

new EventSource("/events").onmessage = (event) => handle(JSON.parse(event.data));

setInterval(() => {
  const age = Math.round((Date.now() - arrival) / 1000);
  const stale = arrival !== 0 && age > 3;
  $("link").textContent = arrival === 0 ? "Waiting for the bridge" : stale ? `No data for ${age} s` : "Live";
  $("link").classList.toggle("stale", stale);
}, 1000);
