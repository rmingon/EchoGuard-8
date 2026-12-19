export const MODULES = 8;
export const POCKET_STEP_DEG = 45;

const RAD = Math.PI / 180;
const WARMUP = 15; // snapshots averaged to seed a module's reference
const REFERENCE_TAU = 180; // snapshots, slow tracking of the reference outside interference
const LOST_DROP = 25; // dB assumed for a module that tracks nothing any more
const ON_COUNT = 3;
const OFF_COUNT = 5;
const DIRECTION_WINDOW = 15;
const MIN_HALF_WIDTH = 22.5; // half the antenna spacing: the array cannot do better
const MAX_HALF_WIDTH = 75;
const MIN_CONTRAST = 1; // dB between the most and least exposed antenna, below this no bearing
const CALIBRATION_MIN_SAMPLES = 200;

export const DEFAULT_CONFIG = { heading: 0, pockets: [0, 1, 2, 3, 4, 5, 6, 7], threshold: 3, view: "sky" };

export const wrap360 = (deg) => ((deg % 360) + 360) % 360;
export const angleDiff = (a, b) => ((((a - b) % 360) + 540) % 360) - 180;
const mean = (values) => values.reduce((a, b) => a + b, 0) / values.length;

function median(values) {
  const sorted = [...values].sort((a, b) => a - b);
  const mid = sorted.length >> 1;
  return sorted.length % 2 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2;
}

/* Pocket 0 is opposite the J13 cable slot; pockets go counter-clockwise seen from above. */
export function antennaAzimuth(config, module) {
  return wrap360(config.heading - POCKET_STEP_DEG * config.pockets[module]);
}

/* Least-squares fit of value = mean + amplitude * cos(angle - phase). */
export class HarmonicFit {
  constructor(sums) {
    this.sums = sums ? [...sums] : new Array(9).fill(0);
  }

  get count() {
    return this.sums[0];
  }

  add(angleDeg, value) {
    const c = Math.cos(angleDeg * RAD);
    const s = Math.sin(angleDeg * RAD);
    const terms = [1, c, s, c * c, c * s, s * s, value, value * c, value * s];
    terms.forEach((term, i) => (this.sums[i] += term));
  }

  solve() {
    const [n, c, s, cc, cs, ss, y, yc, ys] = this.sums;
    const det = n * (cc * ss - cs * cs) - c * (c * ss - cs * s) + s * (c * cs - cc * s);
    if (n < 3 || det < 1e-6 * n ** 3) return null;
    const m = (y * (cc * ss - cs * cs) - c * (yc * ss - cs * ys) + s * (yc * cs - cc * ys)) / det;
    const a = (n * (yc * ss - ys * cs) - y * (c * ss - cs * s) + s * (c * ys - yc * s)) / det;
    const b = (n * (cc * ys - cs * yc) - c * (c * ys - yc * s) + y * (c * cs - cc * s)) / det;
    return { mean: m, a, b, amplitude: Math.hypot(a, b), phase: wrap360(Math.atan2(b, a) / RAD) };
  }
}

/* Mean of the 4 strongest C/N0, the same figure as the firmware console. */
export function top4(cn0) {
  const best = cn0.filter((c) => c > 0).sort((a, b) => b - a).slice(0, 4);
  return best.length ? mean(best) : null;
}

function moduleSignals(snapshot) {
  return Array.from({ length: MODULES }, (_, i) => {
    const module = snapshot.modules[i];
    const cn0 = snapshot.sats.map((sat) => sat.cn0[i]).filter((c) => c !== null);
    const alive = Boolean(module && module.alive);
    return { alive, tracked: cn0.filter((c) => c > 0).length, top4: alive ? top4(cn0) : null };
  });
}

/*
 * Follows each module's top4 C/N0 against its own reference. A drop on the whole array is
 * interference; the antennas facing the source drop more, which gives its bearing.
 */
export class Monitor {
  constructor() {
    this.reset();
  }

  reset() {
    this.reference = new Array(MODULES).fill(null);
    this.warmup = Array.from({ length: MODULES }, () => []);
    this.detected = false;
    this.streak = 0;
    this.vectors = [];
  }

  update(snapshot, config) {
    const signals = moduleSignals(snapshot);
    const drop = signals.map((s, i) => {
      if (!s.alive || this.reference[i] === null) return null;
      return s.top4 === null ? LOST_DROP : this.reference[i] - s.top4;
    });
    const known = drop.filter((d) => d !== null);
    const meanDrop = known.length ? mean(known) : null;
    const above = meanDrop !== null && meanDrop >= config.threshold;

    if (!this.detected) {
      this.streak = above ? this.streak + 1 : 0;
      if (this.streak >= ON_COUNT) this.switch(true);
    } else {
      this.streak = meanDrop === null || meanDrop < config.threshold / 2 ? this.streak + 1 : 0;
      if (this.streak >= OFF_COUNT) this.switch(false);
    }

    signals.forEach((s, i) => {
      if (s.top4 === null) return;
      if (this.reference[i] === null) {
        this.warmup[i].push(s.top4);
        if (this.warmup[i].length >= WARMUP) this.reference[i] = mean(this.warmup[i]);
      } else if (!this.detected && !above) {
        this.reference[i] += (s.top4 - this.reference[i]) / REFERENCE_TAU;
      }
    });

    let direction = null;
    if (this.detected) {
      const fit = new HarmonicFit();
      drop.forEach((d, i) => d !== null && fit.add(antennaAzimuth(config, i), d));
      const solved = fit.solve();
      if (solved) {
        this.vectors.push([solved.a, solved.b]);
        if (this.vectors.length > DIRECTION_WINDOW) this.vectors.shift();
      }
      direction = this.direction();
    }

    const tops = signals.map((s) => s.top4).filter((v) => v !== null);
    const arrayTop4 = tops.length ? median(tops) : null;
    const modules = signals.map((s, i) => {
      let state = "ok";
      if (!s.alive) state = "silent";
      else if (s.tracked === 0) state = "lost";
      else if (this.detected && drop[i] !== null && drop[i] >= config.threshold) state = "jammed";
      else if (s.top4 < arrayTop4 - config.threshold) state = "weak";
      return { state, tracked: s.tracked, top4: s.top4, reference: this.reference[i], drop: drop[i] };
    });

    return { modules, meanDrop, detected: this.detected, direction };
  }

  switch(detected) {
    this.detected = detected;
    this.streak = 0;
    this.vectors = [];
  }

  /* Bearing from the last fits; the half width covers twice their scatter. */
  direction() {
    const n = this.vectors.length;
    if (n < 3) return null;
    const a = mean(this.vectors.map((v) => v[0]));
    const b = mean(this.vectors.map((v) => v[1]));
    const amplitude = Math.hypot(a, b);
    const contrast = 2 * amplitude;
    const variance = this.vectors.reduce((sum, v) => sum + (v[0] - a) ** 2 + (v[1] - b) ** 2, 0) / (2 * (n - 1));
    const halfWidth = Math.max(MIN_HALF_WIDTH, Math.atan2(2 * Math.sqrt(variance / n), amplitude) / RAD);
    if (contrast < MIN_CONTRAST || halfWidth > MAX_HALF_WIDTH) return { azimuth: null, contrast };
    return { azimuth: wrap360(Math.atan2(b, a) / RAD), halfWidth, contrast };
  }
}

/*
 * Uses the satellites as known sources: a satellite is heard a little louder by the antennas
 * tilted toward it. Fitting that difference against the satellite azimuth gives, per module,
 * where its antenna really points and how directive the dome is.
 */
export class SkyCalibration {
  constructor(saved) {
    this.fits = Array.from({ length: MODULES }, (_, i) => new HarmonicFit(saved && saved[i]));
  }

  save() {
    return this.fits.map((fit) => fit.sums);
  }

  add(snapshot) {
    for (const sat of snapshot.sats) {
      if (sat.el < 5 || sat.el > 60) continue;
      const tracked = sat.cn0.filter((c) => c > 0);
      if (tracked.length < 6) continue;
      const level = mean(tracked);
      sat.cn0.forEach((c, i) => c > 0 && this.fits[i].add(sat.az, c - level));
    }
  }

  result(config) {
    const samples = Math.min(...this.fits.map((fit) => fit.count));
    const modules = this.fits.map((fit) => {
      const solved = fit.count >= CALIBRATION_MIN_SAMPLES ? fit.solve() : null;
      return solved && { azimuth: solved.phase, amplitude: solved.amplitude };
    });
    const measured = modules.filter(Boolean);
    if (measured.length < MODULES) return { samples, needed: CALIBRATION_MIN_SAMPLES, modules, ready: false };

    /* Heading if the wiring is right; wiring if the heading is right. */
    let x = 0;
    let y = 0;
    modules.forEach((m, i) => {
      const heading = (m.azimuth + POCKET_STEP_DEG * config.pockets[i]) * RAD;
      x += Math.cos(heading);
      y += Math.sin(heading);
    });
    const pockets = modules.map((m) => wrap360(Math.round((config.heading - m.azimuth) / POCKET_STEP_DEG) * POCKET_STEP_DEG) / POCKET_STEP_DEG);
    return {
      samples,
      modules,
      ready: true,
      contrast: 2 * mean(measured.map((m) => m.amplitude)),
      heading: wrap360(Math.atan2(y, x) / RAD),
      pockets: new Set(pockets).size === MODULES ? pockets : null,
    };
  }
}
