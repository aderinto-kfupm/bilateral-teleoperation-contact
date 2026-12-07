// The Simulation page: live numbers and a force chart during a free run, then a table of this visit's runs.
// Nothing is saved or uploaded; the numbers are never shown during a user study.
const el = (tag, props = {}, ...children) => {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children);
  return node;
};

export const SURFACES = { plate: "Flat panel", slope: "20° slope", cylinder: "Cylinder", dome: "Dome, circular path", wall: "Wall, writing ACG" };
export const METHODS = {
  baseline: "Baseline: direct control, no compliance, no feedback",
  A: "A: compliant arm, you feel the measured force",
  B: "B: compliant arm, you feel the virtual force",
  C: "C: B + depth limit at 10 N (the paper’s method)",
  X: "X: the robot holds 5 N for you (trigger and vibration inactive)",
};
export const OPERATORS = {
  dualsense: "PS5 DualSense (USB)",
  gamepad: "8BitDo / Xbox pad",
  keyboard: "Keyboard",
  auto: "Automatic: eases off when warned",
  careless: "Automatic: presses fully, ignores warnings",
};
const SERIES = [["fn", "force on surface", "#1F5130"], ["est", "estimate from joint torques", "#4A7FB5"], ["felt", "force you feel", "#B5540C"]];

function chart(canvas, samples, seconds) {          // seconds: width of a rolling window, or 0 for the whole run
  const w = canvas.clientWidth || 300, h = canvas.clientHeight || 160, r = devicePixelRatio || 1;
  canvas.width = w * r;
  canvas.height = h * r;
  const g = canvas.getContext("2d");
  g.scale(r, r);
  const end = samples.length ? samples[samples.length - 1].t : 0;
  const from = seconds ? Math.max(0, end - seconds) : 0;
  const span = seconds || Math.max(end, 1);
  const shown = samples.filter((s) => s.t >= from);
  const top = 1.05 * shown.reduce((m, s) => Math.max(m, s.fn, s.est, s.felt), 25);
  const x = (t) => ((t - from) / span) * w, y = (f) => h - (f / top) * h;
  g.font = "11px Segoe UI, sans-serif";
  for (const [level, color] of [[10, "#8A5A12"], [20, "#B03A2E"]]) {
    g.strokeStyle = g.fillStyle = color;
    g.setLineDash([5, 4]);
    g.beginPath();
    g.moveTo(0, y(level));
    g.lineTo(w, y(level));
    g.stroke();
    g.fillText(`${level} N`, 3, y(level) - 3);
  }
  g.setLineDash([]);
  g.lineWidth = 1.5;
  for (const [key, , color] of SERIES) {
    g.strokeStyle = color;
    g.beginPath();
    shown.forEach((s, i) => (i ? g.lineTo(x(s.t), y(s[key])) : g.moveTo(x(s.t), y(s[key]))));
    g.stroke();
  }
  g.fillStyle = "#5A665D";
  g.fillText(`${top.toFixed(0)} N`, w - 32, 11);
}

const legend = () => el("p", { className: "legend" }, ...SERIES.map(([key, label]) => el("span", { className: key, textContent: label })));

export class Monitor {
  constructor(panel) {
    this.values = {};
    const list = el("dl");
    for (const [key, label] of [["fn", "Force on surface"], ["est", "Estimated from joint torques"], ["felt", "Force you feel"],
      ["peak", "Peak so far"], ["cue", "Vibration"], ["trig", "Trigger resistance"], ["sat", "Depth limit"], ["off", "Off the line"], ["t", "Time"]]) {
      this.values[key] = el("dd");
      list.append(el("dt", { textContent: label }), this.values[key]);
    }
    this.canvas = el("canvas", { className: "chart" });
    panel.append(list, this.canvas, legend());
    this.runs = [];
    this.samples = [];
  }

  start(request) {
    this.request = request;
    this.samples = [];
    this.peak = 0;
    this.summary = null;
    for (const v of Object.values(this.values)) { v.textContent = "-"; v.className = ""; }
    chart(this.canvas, [], 10);
  }

  sample(s) {
    if (this.samples.length && s.t <= this.samples[this.samples.length - 1].t) return;
    this.samples.push(s);
    this.peak = Math.max(this.peak, s.fn);
    const v = this.values, N = (f) => `${f.toFixed(1)} N`;
    v.fn.textContent = N(s.fn);
    v.fn.className = s.fn > 20 ? "over" : s.fn > 10 ? "high" : "";
    v.est.textContent = N(s.est);
    v.felt.textContent = N(s.felt);
    v.peak.textContent = N(this.peak);
    v.cue.textContent = !s.vib ? "off" : !this.request.vib ? `${Math.round(100 * s.vib)} %`
      : s.felt < 0.5 ? "off" : s.felt < 10 ? "soft hum" : s.felt < 20 ? "thumps" : "solid";
    v.trig.textContent = `${Math.round(100 * s.trig)} %`;
    v.sat.textContent = s.sat ? "holding" : "not active";
    v.off.textContent = `${s.off.toFixed(1)} mm`;
    v.t.textContent = `${s.t.toFixed(1)} s`;
    chart(this.canvas, this.samples, 10);
  }

  finish({ m, csv }) {
    this.summary = { request: this.request, m, csv };
    this.runs.unshift(this.summary);
  }

  // The end-of-run screen: verdict, the whole run's chart, and every run of this visit side by side.
  results(buttons) {
    const { request, m, csv } = this.summary;
    const canvas = el("canvas", { className: "chart whole" });
    const head = ["Surface", "Method", "Operator", "Peak N", "Mean N", "Off line mm", "Covered %", "Time s", "Result"];
    const rows = this.runs.map((r) => el("tr", {}, ...[SURFACES[r.request.surface], r.request.method + (r.request.guide ? " + path help" : ""),
      OPERATORS[r.request.operator].replace("Automatic: ", "auto, "), r.m.fn_peak.toFixed(1), r.m.fn_mean.toFixed(1), r.m.path_err_rms_mm.toFixed(1),
      String(r.m.coverage_pct), r.m.time_s.toFixed(1), r.m.success ? "pass" : "fail"].map((text) => el("td", { textContent: text }))));
    const file = el("a", { className: "download", textContent: "Download this run (CSV, 240 Hz)",
      href: URL.createObjectURL(new Blob([csv], { type: "text/csv" })), download: `run_${request.surface}_${request.method}.csv` });
    const nodes = [
      el("div", { className: `banner ${m.success ? "goal" : "bad"}`, textContent: m.success ? "✓  Passed" : `✗  Failed: ${m.fail_reason}` }),
      canvas, legend(), el("div", { className: "row" }, ...buttons, file),
      el("h4", { textContent: "Runs in this visit (newest first)" }),
      el("div", { className: "scroll" }, el("table", {}, el("tr", {}, ...head.map((h) => el("th", { textContent: h }))), ...rows)),
    ];
    requestAnimationFrame(() => chart(canvas, this.samples, 0));
    return nodes;
  }
}
