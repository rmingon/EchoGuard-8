import { MODULES } from "./analysis.js";

const WINDOW_S = 600;
const MAX_DROP = 20; // dB, top of both scales
const RAMP = ["#1f2a36", "#0e3d7e", "#1b64be", "#338ced", "#84b9f3", "#cce3fd"];
const LEFT = 34;
const RIGHT = 12;
const LINE_TOP = 16;
const LINE_HEIGHT = 58;
const ROW = 12;
const HEAT_TOP = LINE_TOP + LINE_HEIGHT + 24;
const HEIGHT = HEAT_TOP + MODULES * ROW + 18;

function ramp(drop) {
  const x = (Math.min(MAX_DROP, Math.max(0, drop)) / MAX_DROP) * (RAMP.length - 1);
  const i = Math.min(RAMP.length - 2, Math.floor(x));
  const mix = (shift) => {
    const a = (parseInt(RAMP[i].slice(1), 16) >> shift) & 255;
    const b = (parseInt(RAMP[i + 1].slice(1), 16) >> shift) & 255;
    return Math.round(a + (b - a) * (x - i));
  };
  return `rgb(${mix(16)},${mix(8)},${mix(0)})`;
}

/* Mean C/N0 drop of the array (line) and drop per module (one row each) over the last 10 minutes. */
export class Timeline {
  constructor(canvas, tooltip) {
    this.canvas = canvas;
    this.tooltip = tooltip;
    this.samples = [];
    this.threshold = 3;
    this.hover = null;
    canvas.addEventListener("pointermove", (event) => {
      this.hover = event.offsetX;
      this.draw();
    });
    canvas.addEventListener("pointerleave", () => {
      this.hover = null;
      this.draw();
    });
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  clear() {
    this.samples = [];
  }

  push(t, analysis) {
    this.samples.push({ t, mean: analysis.meanDrop, drops: analysis.modules.map((m) => m.drop), detected: analysis.detected });
    while (this.samples.length && t - this.samples[0].t > WINDOW_S) this.samples.shift();
  }

  draw() {
    const { canvas } = this;
    const width = canvas.clientWidth;
    const ratio = window.devicePixelRatio || 1;
    if (!width) return;
    canvas.width = width * ratio;
    canvas.style.height = `${HEIGHT}px`;
    canvas.height = HEIGHT * ratio;
    const ctx = canvas.getContext("2d");
    ctx.scale(ratio, ratio);
    ctx.font = "11px system-ui, sans-serif";
    ctx.textBaseline = "middle";

    const plot = width - LEFT - RIGHT;
    const now = this.samples.length ? this.samples[this.samples.length - 1].t : 0;
    const x = (t) => LEFT + plot * (1 - (now - t) / WINDOW_S);
    const y = (drop) => LINE_TOP + LINE_HEIGHT * (1 - Math.min(MAX_DROP, Math.max(0, drop)) / MAX_DROP);
    const step = Math.max(1, plot / WINDOW_S);

    ctx.fillStyle = "rgba(220,60,61,0.16)";
    for (const s of this.samples) if (s.detected) ctx.fillRect(x(s.t) - step, LINE_TOP, step + 0.5, LINE_HEIGHT);

    ctx.strokeStyle = "#2e2e2e";
    ctx.fillStyle = "#9c9c9c";
    ctx.textAlign = "right";
    for (const drop of [0, 10, 20]) {
      ctx.beginPath();
      ctx.moveTo(LEFT, y(drop) + 0.5);
      ctx.lineTo(width - RIGHT, y(drop) + 0.5);
      ctx.stroke();
      ctx.fillText(`${drop}`, LEFT - 6, y(drop));
    }
    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = "#9c9c9c";
    ctx.beginPath();
    ctx.moveTo(LEFT, y(this.threshold));
    ctx.lineTo(width - RIGHT, y(this.threshold));
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.textAlign = "left";
    ctx.fillText(`Mean C/N0 drop (dB), threshold ${this.threshold} dB`, LEFT, 7);

    ctx.strokeStyle = "#338ced";
    ctx.lineWidth = 2;
    ctx.lineJoin = "round";
    ctx.beginPath();
    let pen = false;
    let previous = 0;
    for (const s of this.samples) {
      if (s.mean === null || s.t - previous > 5) pen = false;
      if (s.mean !== null) {
        ctx[pen ? "lineTo" : "moveTo"](x(s.t), y(s.mean));
        pen = true;
      }
      previous = s.t;
    }
    ctx.stroke();
    ctx.lineWidth = 1;

    for (let m = 0; m < MODULES; m++) {
      const top = HEAT_TOP + m * ROW;
      ctx.fillStyle = "#9c9c9c";
      ctx.textAlign = "right";
      ctx.fillText(`${m + 1}`, LEFT - 6, top + ROW / 2);
      for (const s of this.samples) {
        if (s.drops[m] === null) continue;
        ctx.fillStyle = ramp(s.drops[m]);
        ctx.fillRect(x(s.t) - step, top, step + 0.5, ROW - 1);
      }
    }

    const legend = HEAT_TOP - 11;
    ctx.fillStyle = "#9c9c9c";
    ctx.textAlign = "left";
    ctx.fillText("Drop per module (dB)", LEFT, legend);
    const scale = Math.min(120, plot / 4);
    const scaleLeft = LEFT + 140;
    for (let i = 0; i < scale; i++) {
      ctx.fillStyle = ramp((i / scale) * MAX_DROP);
      ctx.fillRect(scaleLeft + i, legend - 4, 1.5, 8);
    }
    ctx.fillStyle = "#9c9c9c";
    ctx.fillText("0", scaleLeft - 10, legend);
    ctx.fillText(`${MAX_DROP} and above`, scaleLeft + scale + 6, legend);

    const bottom = HEAT_TOP + MODULES * ROW + 9;
    ctx.textAlign = "right";
    ctx.fillText("now", width - RIGHT, bottom);
    ctx.textAlign = "center";
    for (const minutes of [2, 4, 6, 8]) ctx.fillText(`-${minutes} min`, x(now - minutes * 60), bottom);

    this.drawHover(ctx, x, now, width);
  }

  drawHover(ctx, x, now, width) {
    const sample = this.hover === null ? null : this.nearest(now - (1 - (this.hover - LEFT) / (width - LEFT - RIGHT)) * WINDOW_S);
    this.tooltip.hidden = !sample;
    if (!sample) return;
    const sx = x(sample.t);
    ctx.strokeStyle = "#efefef";
    ctx.beginPath();
    ctx.moveTo(sx + 0.5, LINE_TOP);
    ctx.lineTo(sx + 0.5, HEAT_TOP + MODULES * ROW);
    ctx.stroke();
    const value = (drop) => (drop === null ? "n/a" : `${(Math.abs(drop) < 0.05 ? 0 : drop).toFixed(1)} dB`);
    const time = new Date(sample.t * 1000).toLocaleTimeString("en-GB");
    const rows = sample.drops.map((drop, m) => `<span>Module ${m + 1}</span><span>${value(drop)}</span>`).join("");
    this.tooltip.innerHTML = `<strong>${time}${sample.detected ? " · interference" : ""}</strong><span>Mean</span><span>${value(sample.mean)}</span>${rows}`;
    this.tooltip.style.left = `${Math.min(sx + 12, width - 170)}px`;
  }

  nearest(t) {
    let best = null;
    for (const s of this.samples) if (!best || Math.abs(s.t - t) < Math.abs(best.t - t)) best = s;
    return best && Math.abs(best.t - t) < 5 ? best : null;
  }
}
