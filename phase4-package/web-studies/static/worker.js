// Runs the study scripts (Python, via Pyodide) off the main thread. While a session runs, Python blocks this worker,
// so the page talks to it through shared memory: `input` (pad state) and `flag`/`text` (answers to the questions).
import { loadPyodide } from "https://cdn.jsdelivr.net/pyodide/v0.29.4/full/pyodide.mjs";

const WHEEL = "pybullet-3.2.7-cp313-cp313-pyemscripten_2025_0_wasm32.whl";
let py, bridge;

async function init({ input, flag, text }) {
  self.webHost = {
    input,
    post: (json) => postMessage(json),
    asset: (name, bytes) => postMessage({ t: "asset", name, bytes }, [bytes.buffer]),
  };
  const progress = (line) => postMessage({ t: "loading", line });
  progress("Loading Python...");
  py = await loadPyodide();
  py.setStdout({ batched: (line) => line.startsWith("@@UI ")
    ? postMessage({ t: "ui", msg: JSON.parse(line.slice(5)) }) : postMessage({ t: "log", line }) });
  py.setStderr({ batched: (line) => postMessage({ t: "log", line }) });
  // The raw `read` form on purpose: the line-based `stdin` form asks for more before it hands a line to Python,
  // which would block for ever here.
  let pending = new Uint8Array(0);
  py.setStdin({
    isatty: true,
    read: (buffer) => {                              // block until the page has an answer
      if (!pending.length) {
        Atomics.wait(flag, 0, 0);
        pending = new Uint8Array(flag[1] + 1);
        pending.set(text.subarray(0, flag[1]));
        pending[flag[1]] = 10;                       // newline
        Atomics.store(flag, 0, 0);
      }
      const n = Math.min(buffer.length, pending.length);
      buffer.set(pending.subarray(0, n));
      pending = pending.subarray(n);
      return n;
    },
  });
  progress("Loading numpy...");
  await py.loadPackage("numpy", { messageCallback: () => {} });
  progress("Loading the physics engine...");
  await py.loadPackage(new URL(`bundle/${WHEEL}`, self.location).href, { messageCallback: () => {} });
  progress("Loading the studies and the robot model...");
  const zip = await fetch("bundle/app.pack");
  if (zip.status !== 200) throw new Error(`bundle/app.pack: HTTP ${zip.status}`);
  py.unpackArchive(await zip.arrayBuffer(), "zip", { extractDir: "/app" });
  py.runPython(`
import shutil, sys, pybullet_data
shutil.copytree("/app/pybullet_data", pybullet_data.getDataPath(), dirs_exist_ok=True)
sys.path.insert(0, "/app")
`);
  bridge = py.pyimport("web_bridge");
  postMessage({ t: "ready", studies: JSON.parse(bridge.meta()) });
}

self.onmessage = async ({ data }) => {
  try {
    if (data.t === "init") await init(data);
    else if (data.t === "run") bridge.run(JSON.stringify(data.request));
    else if (data.t === "sim") bridge.simulate(JSON.stringify(data.request));
    else if (data.t === "briefing") postMessage({ t: "preview", briefing: JSON.parse(bridge.briefing(data.script, data.operator)) });
    else if (data.t === "order") postMessage({ t: "order", pid: data.pid, text: bridge.order(data.script, data.pid) });
  } catch (e) {
    postMessage({ t: "crash", error: String(e && e.message || e).slice(-1500) });
  }
};
