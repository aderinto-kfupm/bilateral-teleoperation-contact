// The site: home, the Simulation page (sim.js) and the user-study launcher (what study_ui.py is on the desktop):
// setup page, the on-screen questions, the trial view, and saving.
import { Pad } from "./pad.js";
import { View } from "./view.js";
import { Monitor, METHODS, OPERATORS, SURFACES } from "./sim.js";

const $ = (id) => document.getElementById(id);
const el = (tag, props = {}, ...children) => {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children);
  return node;
};
const supported = self.crossOriginIsolated && typeof SharedArrayBuffer !== "undefined";
const shared = (type, length) => new type(supported ? new SharedArrayBuffer(length * type.BYTES_PER_ELEMENT)
  : new ArrayBuffer(length * type.BYTES_PER_ELEMENT));
const input = shared(Float64Array, 16), flag = shared(Int32Array, 2), answer = shared(Uint8Array, 65536);
const pad = new Pad(input);
const view = new View($("trial"), input);
const monitor = new Monitor($("panel"));
const unsaved = new Map();
let worker, studies = [], ready = false, session = null, uploading = false;

// ------------------------------------------------------------------------------------------------------ the worker
function startWorker() {
  ready = false;
  setButtons();
  Atomics.store(flag, 0, 0);
  worker = new Worker("worker.js", { type: "module" });
  worker.onmessage = ({ data }) => onWorker(typeof data === "string" ? JSON.parse(data) : data);
  worker.onerror = (e) => env(`The simulator could not start: ${e.message || "see the browser console"}`);
  worker.postMessage({ t: "init", input, flag, text: answer });
}

function onWorker(m) {
  if (m.t === "frame") { view.frame(m); if (m.m && session?.sim) monitor.sample(m.m); }
  else if (m.t === "summary") monitor.finish(m);
  else if (m.t === "haptic") pad.haptic(m.out);
  else if (m.t === "rumble") pad.rumble(m.left, m.right);
  else if (m.t === "light") pad.light(m.rgb);
  else if (m.t === "asset") view.asset(m.name, m.bytes);
  else if (m.t === "scene") view.load(m);
  else if (m.t === "ui") onQuestion(m.msg);
  else if (m.t === "log") log(m.line);
  else if (m.t === "file") queueUpload(m.path, m.text);
  else if (m.t === "timing" && m.rtf < 0.95) log(`[web] WARNING: this computer ran at ${(100 * m.rtf).toFixed(0)} % of real time`);
  else if (m.t === "done") finished(m.code, m.error);
  else if (m.t === "loading") env(m.line);
  else if (m.t === "ready") onReady(m.studies);
  else if (m.t === "preview") { $("previewbody").replaceChildren(...briefingNodes(m.briefing)); $("preview").showModal(); }
  else if (m.t === "order") onOrder(m);
  else if (m.t === "crash") {
    if (session?.running) finished(1, m.error);
    else env(`The simulator could not start: ${m.error}`);
  }
}

function onReady(list) {
  ready = true;
  const chosen = $("study").value;
  studies = list;
  $("study").replaceChildren(...studies.map((s) => el("option", { value: s.script, textContent: s.title })));
  if (chosen) $("study").value = chosen;
  env("");
  if (!$("setup").hidden) refresh();
  else setButtons();
}

function env(line) {                                     // the loading / failure line above every page
  $("env").textContent = line;
  $("env").hidden = !line;
}

// ------------------------------------------------------------------------------------------------------ setup page
const study = () => studies.find((s) => s.script === $("study").value);
const operator = () => document.querySelector("input[name=op]:checked").value;
const code = () => $("code").value.trim();
const kindFor = (op) => (op === "dualsense" ? "results" : "results_test");
const validId = (pid) => /^[A-Za-z0-9_-]{1,32}$/.test(pid);

function setButtons() {
  for (const id of ["start", "preview-btn", "testrun", "simstart"]) $(id).disabled = !ready || !supported;
}

function note(text) { $("note").textContent = text; }

function refresh() {
  setButtons();
  const s = study(), op = operator();
  if (pad.mode !== op) pad.setMode(op);
  $("story").textContent = s ? s.story : "";
  $("connect").hidden = op !== "dualsense";
  $("padtest").hidden = op === "keyboard";
  $("savemode").textContent = !code() ? "PRACTICE MODE: nothing is saved. An experimenter code is needed to record data."
    : op === "dualsense" ? "Recording: saved on the server as study data."
      : "TEST MODE: saved apart from the study data (results_test) and never analysed.";
  $("hint").textContent = "";
  const pid = $("pid").value.trim();
  if (ready && !session?.running && code() && s && validId(pid)) worker.postMessage({ t: "order", script: s.script, pid });
}

function onOrder({ pid, text }) {
  if (pid === $("pid").value.trim()) $("hint").textContent = `Condition order for ${pid} (experimenter only): ${text}`;
}

const api = (path) => fetch(path, { headers: { "X-Code": code() } });

async function nextId() {
  if (!code()) return note("The next free ID needs the experimenter code.");
  const r = await api(`api/ids?kind=${kindFor(operator())}&study=${study().key}`);
  if (!r.ok) return note(r.status === 401 ? "Wrong experimenter code." : `Server error ${r.status}.`);
  const used = (await r.json()).ids.map((id) => Number(/^P(\d+)$/.exec(id)?.[1] || 0));
  $("pid").value = `P${String(Math.max(0, ...used) + 1).padStart(2, "0")}`;
  refresh();
}

let again = "";                        // a finished participant needs a second click
async function start() {
  const s = study(), pid = $("pid").value.trim(), op = operator();
  note("");
  if (!validId(pid)) return note("Type a participant ID such as P01 (letters, digits, - and _ only).");
  if (op !== "keyboard" && !input[7]) return note(pad.describe());
  let files = {};
  if (code()) {
    let r;
    try { r = await api(`api/session?kind=${kindFor(op)}&study=${s.key}&pid=${pid}`); } catch { return note("Cannot reach the server."); }
    if (!r.ok) return note(r.status === 401 ? "Wrong experimenter code." : `Server error ${r.status}.`);
    files = (await r.json()).files;
  }
  const done = files[`${s.key}/session.json`]?.includes('"finished"');
  if (done && again !== pid) {
    again = pid;
    return note(`${pid} already completed this study (finished conditions are skipped). Press Start again to run it anyway.`);
  }
  if (!done && files[`${s.key}/questionnaire.csv`]) log(`[web] resuming ${pid}: conditions already rated are skipped`);
  const argv = ["--operator", op, "--trials", String(Math.min(5, Math.max(1, Number($("trials").value) || 2))), "--ui"];
  if (!$("practice").checked) argv.push("--no-practice");
  if (!$("vib").checked) argv.push("--no-vib-pattern");
  launch({ script: s.script, pid, argv, files }, `${s.title}   |   participant ${pid}`, code(), kindFor(op));
}

function testRun() {
  launch({ script: study().script, pid: "P99", argv: ["--dry-run", "--trials", "1", "--no-practice"], files: {} },
    `Test run of ${study().title}`, "", "results_test");
  showLog(true);
  card("Test run", "A scripted operator, no picture, random answers: this checks the whole flow. Nothing is saved. About a minute.");
}

function launch(request, title, saveCode, kind) {
  session = { running: true, pending: null, pid: request.pid, code: saveCode, kind };
  $("log").textContent = "";
  $("saved").textContent = saveCode ? "" : "Practice: nothing is saved.";
  $("title").textContent = title;
  $("status").hidden = true;
  $("stop").disabled = false;
  $("stop").textContent = "Stop session";
  openSession();
  showLog(false);
  card("Please wait...", "");
  worker.postMessage({ t: "run", request });
}

// ------------------------------------------------------------------------------------------------------ pages
const PAGES = { "#sim": "simsetup", "#studies": "setup" };
const pageIds = ["home", "simsetup", "setup"];
function route() {
  if (session?.running) return;                          // a run on screen is not left by a link
  const page = PAGES[location.hash] || "home";
  for (const id of pageIds) $(id).hidden = id !== page;
  $("session").hidden = true;
  if (page === "setup") refresh();
  if (page === "simsetup") simRefresh();
}

function openSession() {
  for (const id of pageIds) $(id).hidden = true;
  $("session").hidden = false;
  $("panel").hidden = true;
}

// ------------------------------------------------------------------------------------------------------ simulation
const KEYS = {
  dualsense: "Left stick: slide   Right stick: lower / raise   R2: press into the surface\nTriangle: view   Options: restart   Circle: end the run",
  gamepad: "Left stick: slide   Right stick: lower / raise   RT: press into the surface\nY: view   Start: restart   B: end the run",
  keyboard: "Arrow keys: slide   Page Down / Up: lower / raise   S / W: press more / less\nV: view   R: restart   Q: end the run",
};
const AUTO = "Nothing to hold: the automatic operator lowers the probe, presses and follows the line.";
const driver = () => document.querySelector("input[name=drv]:checked").value;
const usesPad = (op) => op === "dualsense" || op === "gamepad";

function simRefresh() {
  const op = driver();
  if (KEYS[op] && pad.mode !== op) pad.setMode(op);
  $("simconnect").hidden = op !== "dualsense";
  $("simpadtest").hidden = !usesPad(op);
  $("simpadstate").hidden = !usesPad(op);
  $("simcontrols").textContent = KEYS[op] || AUTO;
  setButtons();
}

function simStart() {
  const op = driver();
  const request = { surface: $("surface").value, method: $("method").value, guide: $("guide").checked, operator: op, vib: $("simvib").checked };
  $("simnote").textContent = "";
  if (usesPad(op) && !input[7]) { location.hash = "#sim"; $("simnote").textContent = pad.describe(); return; }
  session = { running: true, pending: null, pid: "", code: "", kind: "", sim: request };
  $("title").textContent = `Simulation: ${SURFACES[request.surface]}, ${request.method}${request.guide ? " + path help" : ""}`;
  $("saved").textContent = "Free run: nothing is saved.";
  $("status").hidden = true;
  $("rescue").hidden = true;
  $("stop").disabled = false;
  $("stop").textContent = "End run";
  openSession();
  showLog(false);
  input[14] = 0;
  monitor.start(request);
  showTrial(KEYS[op]?.split("\n").join("   ") || AUTO);
  $("panel").hidden = false;
  worker.postMessage({ t: "sim", request });
}

function simFinished(rc, error) {
  session.running = false;
  pad.quiet();
  $("stop").disabled = true;
  const back = button("Change settings", () => { location.hash = "#sim"; route(); });
  const again = button("Run again", simStart, true);
  if (rc !== 0) { showLog(true); return card("The run could not start", error || "See the log below.", again, back); }
  if (!monitor.summary) return card("Nothing was recorded", "The run ended before it began.", again, back);
  screen(monitor.results([again, back]), simStart);
}

// ------------------------------------------------------------------------------------------------------ questions
function reply(value, abort = false) {
  if (!session?.running || (session.pending === null && !abort)) return;
  const bytes = new TextEncoder().encode(JSON.stringify(abort ? { abort: true } : { id: session.pending, value }));
  answer.set(bytes.subarray(0, answer.length));
  flag[1] = Math.min(bytes.length, answer.length);
  Atomics.store(flag, 0, 1);
  Atomics.notify(flag, 0);
  session.pending = null;
  card("Please wait...", "");
}

function onQuestion(msg) {
  if (msg.kind === "status") {
    $("status").textContent = msg.text;
    $("status").hidden = !msg.text;
    if (msg.text.includes("in progress")) showTrial(msg.text.split("in progress.").pop().trim());
    return;
  }
  pad.quiet();                                        // no cue may outlive its trial
  session.pending = msg.id;
  if (msg.kind !== "form") $("status").hidden = true;
  ({ info: showInfo, confirm: showConfirm, form: showForm, briefing: showBriefing, result: showResult })[msg.kind](msg);
}

let enter = null;                                      // what the Enter key does on the current screen
function screen(nodes, onEnter = null) {
  $("trial").hidden = true;
  $("panel").hidden = true;
  pad.capture = false;
  $("prompt").hidden = false;
  $("prompt").replaceChildren(...nodes);
  $("prompt").scrollIntoView({ block: "nearest" });
  enter = onEnter;
  document.activeElement?.blur();
}
addEventListener("keydown", (e) => {
  if (e.key === "Enter" && enter && !e.repeat && !$("session").hidden && e.target === document.body) enter();
});

const button = (textContent, onclick, primary = false) => el("button", { textContent, onclick, className: primary ? "primary" : "" });
const card = (title, text, ...more) => screen([el("h2", { textContent: title }), el("p", { className: "text", textContent: text }), ...more]);

function showTrial(hint) {
  $("prompt").hidden = true;
  $("trial").hidden = false;
  $("hud").textContent = hint;
  pad.capture = true;
  enter = null;
  document.activeElement?.blur();
}

function showInfo(m) {
  const go = () => reply(true);
  screen([el("h2", { textContent: m.title }), el("p", { className: "text", textContent: m.text }),
    ...(m.mono ? [el("pre", { textContent: m.mono })] : []), button(m.button, go, true)], go);
}

function showConfirm(m) {
  screen([el("h2", { textContent: "Consent" }), el("p", { className: "text", textContent: m.text }),
    el("div", { className: "row" }, button("Yes, agreed", () => reply(true), true), button("No", () => reply(false)))]);
}

function briefingNodes(b) {
  const box = (title, body, kind = "") => el("div", { className: `card ${kind}` }, el("h4", { textContent: title }),
    el("p", { className: "text", textContent: body }));
  return [el("h2", { textContent: b.title }), el("p", { className: "muted", textContent: "Read this before you start." }),
    el("div", { className: "columns" },
      el("figure", {}, el("img", { src: `bundle/surface_${b.image}.png`, alt: `The ${b.image} scene` }),
        el("figcaption", { textContent: "The green flag is START, the red flag is FINISH and the yellow line is your path." })),
      el("div", {}, box("THE SITUATION", b.situation), box("YOUR OBJECTIVE", b.objective, "goal"), box("HOW", b.how),
        box("YOU FAIL IF", b.fails.map((f) => `✗  ${f}`).join("\n"), "bad"))),
    el("pre", { textContent: `CONTROLS\n${b.controls}` })];
}

function showBriefing(m) {
  const go = () => reply(true);
  screen([...briefingNodes(m), button(m.button, go, true)], go);
}

function showResult(m) {
  const go = () => reply(true);
  const title = m.title[0].toUpperCase() + m.title.slice(1);
  screen([el("div", { className: `banner ${m.passed ? "goal" : "bad"}`, textContent: `${m.passed ? "✓" : "✗"}  ${title}` }),
    ...m.rules.map((r) => el("div", { className: `card rule ${r.ok ? "" : "bad"}`, textContent: `${r.ok ? "✓" : "✗"}  ${r.text}` })),
    el("p", { className: "muted", textContent: m.time + (m.practice ? "   |   a practice trial: not scored" : "") }),
    button(m.button, go, true)], go);
}

function showForm(m) {
  const values = {};
  const submit = button("Submit", () => reply(values), true);
  const left = el("span", { className: "muted" });
  const update = () => {
    const n = m.items.filter((it) => it.kind !== "text" && values[it.key] === undefined).length;
    submit.disabled = n > 0;
    left.textContent = n ? `${n} question${n > 1 ? "s" : ""} still to answer` : "";
  };
  const cards = m.items.map((it) => {
    const box = el("fieldset", { className: "card" }, el("legend", { textContent: it.label }));
    if (it.kind === "text") {
      values[it.key] = "";
      box.append(el("input", { type: "text", maxLength: 500, className: "wide", ariaLabel: it.label,
        oninput: (e) => { values[it.key] = e.target.value.trim(); } }));
      return box;
    }
    const options = it.kind === "scale" ? Array.from({ length: it.hi - it.lo + 1 }, (_, k) => it.lo + k) : it.choices;
    box.append(el("div", { className: "scale" }, ...options.map((value) => el("label", {},
      el("input", { type: "radio", name: it.key, onchange: () => { values[it.key] = value; update(); } }),
      el("span", { textContent: String(value) })))));
    return box;
  });
  screen([el("h2", { textContent: m.title }), ...cards, el("div", { className: "row" }, submit, left)]);
  update();
}

// ------------------------------------------------------------------------------------------------------ end and stop
function finished(rc, error) {
  if (session.sim) return simFinished(rc, error);
  const test = $("title").textContent.startsWith("Test run");
  const stopped = session?.stopping;
  session.running = false;
  pad.quiet();
  $("stop").disabled = true;
  $("status").hidden = true;
  const back = button("Back to start", () => { $("session").hidden = true; $("setup").hidden = false; refresh(); }, true);
  if (stopped) card("Session stopped", "What was already rated is saved. Start the same participant again to continue.", back);
  else if (rc === 0 && test) card("Test run finished", "The whole flow ran without errors (see the log below).", back);
  else if (rc === 0) card("Thank you!", session.code ? "The session is finished. Wait for 'All data saved' before closing the page."
    : "The practice session is finished. Nothing was recorded.", back);
  else { showLog(true); card("Something went wrong", error || "See the log below.", back); }
}

let armed = 0;
function stop() {
  if (!session?.running) return;
  if (session.sim) { input[14] = 1; return; }           // a free run: end it like Circle does
  if (session.pending !== null) { session.stopping = true; return reply(null, true); }       // at a question: clean stop
  if (Date.now() - armed > 4000) {                    // during a trial: ask by a second click
    armed = Date.now();
    $("stop").textContent = "Click again: the trial in progress is lost";
    setTimeout(() => { $("stop").textContent = "Stop session"; }, 4000);
    return;
  }
  $("stop").textContent = "Stop session";
  worker.terminate();
  session.stopping = true;
  finished(1, "");
  startWorker();
}

// ------------------------------------------------------------------------------------------------------ saving and log
function queueUpload(path, text) {
  if (!session?.code) return;
  const item = { kind: session.kind, pid: session.pid, path, text, code: session.code };
  unsaved.set(`${item.kind}/${item.pid}/${path}`, item);
  upload();
}

async function upload() {
  if (uploading) return;
  uploading = true;
  let wait = 2000;
  while (unsaved.size) {
    const [key, item] = unsaved.entries().next().value;
    $("saved").textContent = `Saving... (${unsaved.size} left)`;
    try {
      const json = JSON.stringify({ kind: item.kind, pid: item.pid, files: { [item.path]: item.text } });
      const body = await new Response(new Blob([json]).stream().pipeThrough(new CompressionStream("gzip"))).blob();
      const r = await fetch("api/save", { method: "POST", body, headers: { "X-Code": item.code, "Content-Encoding": "gzip" } });
      if (!r.ok) throw new Error(`server answered ${r.status}`);
      if (unsaved.get(key) === item) unsaved.delete(key);
      wait = 2000;
      $("rescue").hidden = true;
    } catch (e) {
      $("saved").textContent = `NOT SAVED yet (${unsaved.size} file(s)): ${e.message}. Retrying: keep this page open.`;
      $("rescue").hidden = false;
      await new Promise((done) => setTimeout(done, wait));
      wait = Math.min(30000, 2 * wait);
    }
  }
  uploading = false;
  $("saved").textContent = "All data saved.";
}

function rescue() {                                    // the server is unreachable: keep a copy on this computer
  const data = [...unsaved.values()].map(({ kind, pid, path, text }) => ({ kind, pid, path, text }));
  const a = el("a", { href: URL.createObjectURL(new Blob([JSON.stringify(data)], { type: "application/json" })),
    download: "unsaved-study-data.json" });
  a.click();
}

function log(line) {
  $("log").append(line + "\n");
  $("log").scrollTop = $("log").scrollHeight;
}

function showLog(show) {
  $("log").hidden = !show;
  $("logbtn").textContent = show ? "Hide log" : session?.sim ? "Show log" : "Show log (experimenter only)";
}

// ------------------------------------------------------------------------------------------------------ wiring
const fromLink = new URLSearchParams(location.hash.slice(1)).get("code");     // an experimenter's link: ...#code=XXXX
if (fromLink) {
  sessionStorage.setItem("code", fromLink);
  history.replaceState(null, "", `${location.pathname}#studies`);
}
$("code").value = sessionStorage.getItem("code") || "";
$("code").oninput = () => { sessionStorage.setItem("code", code()); refresh(); };
$("study").onchange = refresh;
$("pid").oninput = refresh;
document.querySelectorAll("input[name=op]").forEach((r) => { r.onchange = refresh; });
$("nextid").onclick = nextId;
$("start").onclick = start;
$("testrun").onclick = testRun;
$("preview-btn").onclick = () => worker.postMessage({ t: "briefing", script: study().script, operator: operator() });
$("connect").onclick = () => pad.connect().then(() => note("")).catch((e) => note(e.message));
$("padtest").onclick = () => pad.test();
$("stop").onclick = stop;
$("rescue").onclick = rescue;
$("logbtn").onclick = () => showLog($("log").hidden);
setInterval(() => {
  if (!$("setup").hidden) $("padstate").textContent = pad.describe();
  if (!$("simsetup").hidden) $("simpadstate").textContent = pad.describe();
}, 150);
const options = (map) => Object.entries(map).map(([value, textContent]) => el("option", { value, textContent }));
$("surface").replaceChildren(...options(SURFACES));
$("method").replaceChildren(...options(METHODS));
$("method").value = "C";
$("drivers").replaceChildren(...Object.entries(OPERATORS).map(([value, label]) => el("label", {},
  el("input", { type: "radio", name: "drv", value, checked: value === "dualsense", onchange: simRefresh }), ` ${label}`)));
$("simstart").onclick = simStart;
$("simconnect").onclick = () => pad.connect().then(() => { $("simnote").textContent = ""; }).catch((e) => { $("simnote").textContent = e.message; });
$("simpadtest").onclick = () => pad.test();
addEventListener("hashchange", route);
route();
addEventListener("beforeunload", (e) => { if (unsaved.size || (session?.running && session.code)) e.preventDefault(); });
document.addEventListener("visibilitychange", () => {
  if (document.hidden && session?.running && !$("trial").hidden) log("[web] WARNING: the tab was hidden during a trial");
});
if (navigator.hid) pad.connect().catch(() => {});      // a pad allowed earlier reconnects by itself, without a prompt
if (supported) startWorker();
else env("This browser cannot run the simulator. Use a recent Chrome or Edge on a computer.");
setButtons();
