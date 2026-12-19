import assert from "node:assert/strict";
import { test } from "node:test";

import { DEFAULT_CONFIG, HarmonicFit, Monitor, SkyCalibration, angleDiff, antennaAzimuth } from "../src/analysis.js";

const RAD = Math.PI / 180;
const config = { ...DEFAULT_CONFIG, heading: 30 };

/* Gain in dB of an antenna pointing to antennaAz, tilted 20 degrees, toward (az, el). */
function gain(antennaAz, az, el) {
  const cos = Math.sin(el * RAD) * Math.cos(20 * RAD) + Math.cos(el * RAD) * Math.sin(20 * RAD) * Math.cos((az - antennaAz) * RAD);
  return 3 - 4 * (Math.acos(cos) / RAD / 90) ** 2;
}

function snapshot(jammer) {
  const sats = [];
  for (let k = 0; k < 12; k++) {
    const az = k * 30 + 7;
    const el = 15 + (k % 4) * 15;
    const cn0 = Array.from({ length: 8 }, (_, i) => {
      const antennaAz = antennaAzimuth(config, i);
      const noise = jammer ? 10 * Math.log10(1 + 10 ** ((jammer.db + gain(antennaAz, jammer.az, 0)) / 10)) : 0;
      return Math.round(40 + gain(antennaAz, az, el) - noise);
    });
    sats.push({ c: "G", prn: k + 1, az, el, cn0 });
  }
  return { sats, modules: Array.from({ length: 8 }, () => ({ alive: true, fix: true })) };
}

test("harmonic fit recovers mean, amplitude and phase", () => {
  const fit = new HarmonicFit();
  for (const angle of [0, 40, 95, 130, 200, 260, 310]) fit.add(angle, 2 + 3 * Math.cos((angle - 70) * RAD));
  const solved = fit.solve();
  assert.ok(Math.abs(solved.mean - 2) < 1e-9);
  assert.ok(Math.abs(solved.amplitude - 3) < 1e-9);
  assert.ok(Math.abs(angleDiff(solved.phase, 70)) < 1e-6);
});

test("monitor stays quiet without interference", () => {
  const monitor = new Monitor();
  let result;
  for (let i = 0; i < 60; i++) result = monitor.update(snapshot(null), config);
  assert.equal(result.detected, false);
  assert.ok(Math.abs(result.meanDrop) < 0.5);
  assert.ok(result.modules.every((m) => m.state === "ok"));
});

test("monitor detects a jammer and finds its bearing", () => {
  for (const az of [20, 135, 250, 340]) {
    const monitor = new Monitor();
    for (let i = 0; i < 30; i++) monitor.update(snapshot(null), config);
    let result;
    for (let i = 0; i < 20; i++) result = monitor.update(snapshot({ az, db: 14 }), config);
    assert.equal(result.detected, true);
    assert.ok(result.meanDrop > 8);
    assert.ok(Math.abs(angleDiff(result.direction.azimuth, az)) < 20, `bearing ${result.direction.azimuth} for ${az}`);
    for (let i = 0; i < 10; i++) result = monitor.update(snapshot(null), config);
    assert.equal(result.detected, false);
  }
});

test("a silent module does not break the bearing", () => {
  const monitor = new Monitor();
  for (let i = 0; i < 30; i++) monitor.update(snapshot(null), config);
  let result;
  for (let i = 0; i < 20; i++) {
    const s = snapshot({ az: 135, db: 14 });
    s.modules[2] = { alive: false };
    result = monitor.update(s, config);
  }
  assert.equal(result.modules[2].state, "silent");
  assert.ok(Math.abs(angleDiff(result.direction.azimuth, 135)) < 20);
});

test("sky calibration recovers heading and wiring", () => {
  const calibration = new SkyCalibration();
  for (let i = 0; i < 40; i++) calibration.add(snapshot(null));
  const wrongHeading = calibration.result({ ...config, heading: 0 });
  assert.ok(wrongHeading.ready);
  assert.ok(Math.abs(angleDiff(wrongHeading.heading, 30)) < 5, `heading ${wrongHeading.heading}`);
  assert.ok(wrongHeading.contrast > 0.5);

  const shuffled = { ...config, pockets: [3, 1, 2, 0, 4, 5, 6, 7] };
  assert.deepEqual(calibration.result(shuffled).pockets, DEFAULT_CONFIG.pockets);
});
