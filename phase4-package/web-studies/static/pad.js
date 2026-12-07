// Controllers. Input goes into the shared array in the units the desktop device classes expect; haptics come back.
//   DualSense: WebHID, the same input bytes and output report as pydualsense (sticks, R2, rumble, R2 resistance)
//   Gamepad:   Gamepad API, in XInput units (testing only: rumble, no trigger resistance)
//   Keyboard:  arrows, Page Up/Down, s w v r q
const SONY = 0x054c, DUALSENSE = [0x0ce6, 0x0df2];
const HELD = { ArrowLeft: 1, ArrowRight: 2, ArrowUp: 4, ArrowDown: 8, PageUp: 16, PageDown: 32 };
const PRESS = ["s", "w", "v", "r", "q"];

export class Pad {
  constructor(input) {
    this.input = input;               // Float64Array on shared memory (see web_bridge.py)
    this.mode = "dualsense";
    this.hid = null;
    this.color = [0, 80, 255];
    this.out = [0, 0, 0, 0, 0];       // left, right, trigger mode, force 0, force 1
    this.note = "";
    setInterval(() => this.poll(), 4);
    addEventListener("keydown", (e) => this.key(e, true));
    addEventListener("keyup", (e) => this.key(e, false));
    addEventListener("blur", () => { this.input[8] = 0; });
    addEventListener("pagehide", () => this.quiet());
    navigator.hid?.addEventListener("disconnect", ({ device }) => {
      if (device === this.hid) { this.hid = null; this.input.fill(0, 0, 5); this.input[7] = 0; }
    });
    this.capture = false;             // true during a trial: keys drive the arm instead of the page
  }

  setMode(mode) {
    this.mode = mode;
    this.input.fill(0, 0, 5);
    this.input[7] = mode === "keyboard" || (mode === "dualsense" && this.hid) ? 1 : 0;
  }

  async connect() {
    if (!navigator.hid) throw new Error("This browser has no WebHID. Use Chrome or Edge on a computer.");
    const known = (await navigator.hid.getDevices()).filter((d) => d.vendorId === SONY && DUALSENSE.includes(d.productId));
    const device = known[0] || (await navigator.hid.requestDevice(
      { filters: DUALSENSE.map((productId) => ({ vendorId: SONY, productId })) }))[0];
    if (!device) throw new Error("No DualSense was chosen.");
    if (!device.opened) await device.open();
    device.oninputreport = (e) => this.report(e);
    this.hid = device;
    this.note = "";
    this.input[7] = this.mode === "dualsense" ? 1 : 0;
    this.send();
  }

  report({ reportId, data }) {
    if (this.mode !== "dualsense" || reportId !== 1) return;
    if (data.byteLength < 60) { this.note = "Bluetooth is not supported: connect the pad with a USB cable."; this.input[7] = 0; return; }
    const d = new Uint8Array(data.buffer, data.byteOffset, data.byteLength), i = this.input;
    i[0] = d[0] - 128; i[1] = d[1] - 128; i[2] = d[3] - 128; i[3] = d[5];
    i[4] = (d[8] & 0x20 ? 1 : 0) | (d[7] & 0x40 ? 2 : 0) | (d[7] & 0x80 ? 4 : 0);      // Options, Circle, Triangle
    i[7] = 1;
  }

  gamepad() {
    return [...(navigator.getGamepads?.() || [])].find((g) => g && g.connected && g.mapping === "standard");
  }

  poll() {
    if (this.mode !== "gamepad") return;
    const g = this.gamepad(), i = this.input;
    if (!g) { i.fill(0, 0, 5); i[7] = 0; return; }
    i[0] = Math.round(g.axes[0] * 32767); i[1] = Math.round(-g.axes[1] * 32767); i[2] = Math.round(-g.axes[3] * 32767);
    i[3] = Math.round(g.buttons[7].value * 255);
    i[4] = (g.buttons[9].pressed ? 1 : 0) | (g.buttons[1].pressed ? 2 : 0) | (g.buttons[3].pressed ? 4 : 0);   // Start, B, Y
    i[7] = 1;
  }

  key(e, down) {
    if (this.mode !== "keyboard" || !this.capture) return;
    const bit = HELD[e.key], n = PRESS.indexOf(e.key.toLowerCase());
    if (bit) this.input[8] = down ? this.input[8] | bit : this.input[8] & ~bit;
    else if (n >= 0 && down && !e.repeat) this.input[9 + n] += 1;
    if (bit || n >= 0) e.preventDefault();
  }

  haptic(out) { this.out = out; this.send(); }

  light(rgb) { this.color = rgb; this.send(); }

  send() {
    if (!this.hid?.opened) return;
    const r = new Uint8Array(47), [left, right, mode, f0, f1] = this.out;     // pydualsense's USB report without its id
    r[0] = 0xff; r[1] = 0x1 | 0x2 | 0x4 | 0x10 | 0x40;
    r[2] = right; r[3] = left;
    r[10] = mode; r[11] = f0; r[12] = f1;
    r[38] = 0x3; r[42] = 0x2; r[43] = 0x4;
    r.set(this.color, 44);
    this.hid.sendReport(0x02, r).catch((e) => { this.note = `Could not write to the pad: ${e.message}`; });
  }

  rumble(left, right) {
    const a = this.gamepad()?.vibrationActuator;
    if (!a) return;
    // Python repeats the command at 60 Hz; restarting the effect that often can stall the motors, so only send changes
    // (and refresh a steady one before its 5 s run out).
    const key = `${left},${right}`, now = performance.now();
    if (key === this.sent && now - this.sentAt < 2000) return;
    this.sent = key;
    this.sentAt = now;
    if (!left && !right) a.reset?.();
    else a.playEffect("dual-rumble", { duration: 5000, strongMagnitude: left, weakMagnitude: right }).catch(() => {});
  }

  quiet() {
    this.out = [0, 0, 0, 0, 0];
    this.send();
    this.rumble(0, 0);
  }

  describe() {
    const i = this.input;
    if (this.note) return this.note;
    if (this.mode === "keyboard") return "Keyboard: no haptic cues.";
    if (!i[7]) return this.mode === "dualsense" ? "No DualSense yet: connect it by USB and press 'Connect pad'."
      : "No gamepad yet: connect it and press any button.";
    const scale = this.mode === "dualsense" ? 127 : 32767;
    return `Pad ok. left stick ${(i[0] / scale).toFixed(2)}, ${(i[1] / scale).toFixed(2)}   right stick ${(i[2] / scale).toFixed(2)}` +
      `   trigger ${Math.round(i[3] / 2.55)} %   buttons ${i[4]}`;
  }

  async test() {                     // one second of rumble and trigger resistance, so the participant can feel it
    if (this.mode === "gamepad") this.rumble(0.8, 0.5);
    else this.haptic([200, 120, 1, 0, 180]);
    await new Promise((done) => setTimeout(done, 1000));
    this.quiet();
  }
}
