// Draws what PyBullet's window draws on the desktop: the overview (mouse turns and zooms it), and the four close-up
// cameras that follow the probe. Shapes, poses and camera frames all come from Python.
import * as THREE from "https://cdn.jsdelivr.net/npm/three@0.170.0/+esm";
import { OrbitControls } from "https://cdn.jsdelivr.net/npm/three@0.170.0/examples/jsm/controls/OrbitControls.js/+esm";
import { OBJLoader } from "https://cdn.jsdelivr.net/npm/three@0.170.0/examples/jsm/loaders/OBJLoader.js/+esm";
import { MTLLoader } from "https://cdn.jsdelivr.net/npm/three@0.170.0/examples/jsm/loaders/MTLLoader.js/+esm";

const SPHERE = 2, BOX = 3, CYLINDER = 4, MESH = 5;      // PyBullet geometry types
const NAMES = ["side", "wide", "top", "behind"];
const ON_TOP = 1;                                        // layer of debug lines and labels: overview only, as on the desktop
const decoder = new TextDecoder();

export class View {
  constructor(box, input) {
    this.box = box;
    this.input = input;
    this.assets = new Map();
    this.meshes = new Map();
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.setScissorTest(true);
    box.prepend(this.renderer.domElement);
    this.camera = new THREE.PerspectiveCamera(90, 1, 0.01, 100);      // PyBullet's window: 90 degrees vertical
    this.camera.up.set(0, 0, 1);
    this.camera.layers.enable(ON_TOP);
    this.close = new THREE.PerspectiveCamera(50, 4 / 3, 0.005, 3);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.labels = [...box.querySelectorAll(".tile")];
    this.scene = new THREE.Scene();
    this.moving = [];
    this.lines = [];
    this.tiles = null;
    this.mode = "all";
    const loop = () => { requestAnimationFrame(loop); if (this.box.offsetParent) this.draw(); };
    loop();
  }

  asset(name, bytes) { this.assets.set(name, bytes); }

  mesh(name) {
    if (!this.meshes.has(name)) {
      // link5/link6 contain a few "l" records; OBJLoader would then draw that whole object as lines
      const obj = decoder.decode(this.assets.get(name)).replace(/^l .*$/gm, "");
      const dir = name.replace(/[^/]*$/, "");
      const lib = /^mtllib\s+(.+?)\s*$/m.exec(obj)?.[1];
      const loader = new OBJLoader();
      if (lib && this.assets.has(dir + lib)) {
        const manager = new THREE.LoadingManager();
        manager.setURLModifier((url) => {
          const bytes = this.assets.get(dir + url.replace(/^.*\//, ""));
          return bytes ? URL.createObjectURL(new Blob([bytes], { type: "image/png" })) : url;
        });
        const materials = new MTLLoader(manager).parse(decoder.decode(this.assets.get(dir + lib)), "");
        materials.preload();
        loader.setMaterials(materials);
      }
      this.meshes.set(name, loader.parse(obj));
    }
    return this.meshes.get(name).clone(true);
  }

  shape(s) {
    const color = new THREE.Color().setRGB(s.rgba[0], s.rgba[1], s.rgba[2], THREE.SRGBColorSpace);
    if (s.type === MESH) {
      const group = this.mesh(s.mesh);
      group.scale.set(...s.dims);
      group.traverse((node) => {
        if (!node.isMesh) return;
        const tint = (m) => {
          const c = m.clone();
          if (c.map || !c.name) c.color.copy(color);
          c.shininess = 20;                         // the Franka .mtl files say Ns -1.96, which renders blown out
          c.specular?.setScalar(0.05);
          return c;
        };
        node.material = Array.isArray(node.material) ? node.material.map(tint) : tint(node.material);
      });
      return group;
    }
    let geometry;
    if (s.type === BOX) geometry = new THREE.BoxGeometry(...s.dims);
    else if (s.type === SPHERE) geometry = new THREE.SphereGeometry(s.dims[0], 48, 32);
    else if (s.type === CYLINDER) geometry = new THREE.CylinderGeometry(s.dims[1], s.dims[1], s.dims[0], 96).rotateX(Math.PI / 2);
    else return new THREE.Group();
    return new THREE.Mesh(geometry, new THREE.MeshPhongMaterial({ color, shininess: 20 }));
  }

  label({ text, pos, rgb }) {
    const canvas = document.createElement("canvas");
    const pen = canvas.getContext("2d");
    pen.font = "bold 48px Segoe UI, sans-serif";
    canvas.width = Math.ceil(pen.measureText(text).width) + 8;
    canvas.height = 60;
    pen.font = "bold 48px Segoe UI, sans-serif";
    pen.fillStyle = `rgb(${rgb.map((v) => Math.round(v * 255)).join(",")})`;
    pen.fillText(text, 4, 46);
    const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(canvas), depthTest: false }));
    sprite.position.set(...pos);
    sprite.scale.set(0.0004 * canvas.width, 0.0004 * canvas.height, 1);
    sprite.layers.set(ON_TOP);
    return sprite;
  }

  load({ shapes, texts, camera }) {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color("#b3b3cc");
    const sky = new THREE.HemisphereLight(0xffffff, 0x777777, 1.9);
    sky.position.set(0, 0, 1);
    const sun = new THREE.DirectionalLight(0xffffff, 1.2);
    sun.position.set(0.5, -1, 2);
    sky.layers.enableAll();
    sun.layers.enableAll();
    this.scene.add(sky, sun);
    this.moving = [];
    for (const s of shapes) {
      const holder = new THREE.Group();
      holder.add(this.shape(s));
      holder.position.set(...s.pos);
      holder.quaternion.set(...s.orn);
      this.scene.add(holder);
      if (s.moving !== undefined) this.moving[s.moving] = holder;
    }
    for (const t of texts) this.scene.add(this.label(t));
    this.lines = [0, 1, 2].map(() => {
      const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.0009, 0.0009, 1, 8), new THREE.MeshBasicMaterial());
      rod.layers.set(ON_TOP);
      rod.visible = false;
      this.scene.add(rod);
      return rod;
    });
    const [distance, yaw, pitch, target] = camera;
    const y = (yaw * Math.PI) / 180, q = (pitch * Math.PI) / 180;
    const forward = new THREE.Vector3(-Math.cos(q) * Math.sin(y), Math.cos(q) * Math.cos(y), Math.sin(q));
    this.controls.target.set(...target);
    this.camera.position.copy(this.controls.target).addScaledVector(forward, -distance);
    this.controls.update();
    this.tiles = null;
    this.stickFollows();
  }

  frame({ pose, lines, tiles, view }) {
    this.moving.forEach((holder, k) => {
      holder.position.fromArray(pose, 7 * k);
      holder.quaternion.fromArray(pose, 7 * k + 3);
    });
    const up = new THREE.Vector3(0, 1, 0);
    this.lines.forEach((rod, k) => {
      rod.visible = Boolean(lines[k]);
      if (!lines[k]) return;
      const [a, b, rgb] = lines[k];
      const from = new THREE.Vector3(...a), way = new THREE.Vector3(...b).sub(from);
      const length = way.length();
      rod.scale.set(1, Math.max(length, 1e-6), 1);
      rod.position.copy(from).addScaledVector(way, 0.5);
      rod.quaternion.setFromUnitVectors(up, way.normalize());
      rod.material.color.setRGB(rgb[0], rgb[1], rgb[2], THREE.SRGBColorSpace);
    });
    this.tiles = tiles;
    this.mode = view;
  }

  stickFollows() {                   // tell Python where the overview camera looks, so the left stick matches the screen
    const f = this.controls.target.clone().sub(this.camera.position).normalize();
    this.input[5] = (Math.atan2(-f.x, f.y) * 180) / Math.PI;
    this.input[6] = (Math.asin(f.z) * 180) / Math.PI;
  }

  draw() {
    const w = this.box.clientWidth, h = this.box.clientHeight, r = this.renderer;
    if (r.domElement.clientWidth !== w || r.domElement.clientHeight !== h) r.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.stickFollows();
    r.setViewport(0, 0, w, h);
    r.setScissor(0, 0, w, h);
    r.render(this.scene, this.camera);

    const iw = Math.round(Math.min(0.42 * w, (0.62 * h * 4) / 3)), ih = Math.round(iw * 0.75);
    const grid = this.mode === "all";
    const shown = !this.tiles || this.mode === null ? [] : grid ? [0, 1, 2, 3] : [NAMES.indexOf(this.mode)];
    this.labels.forEach((el) => { el.hidden = true; });
    shown.forEach((k, slot) => {
      const tw = grid ? iw / 2 - 1 : iw, th = grid ? ih / 2 - 1 : ih;
      const x = w - iw - 8 + (grid ? (slot % 2) * (iw / 2 + 1) : 0);
      const top = 8 + (grid ? Math.floor(slot / 2) * (ih / 2 + 1) : 0);
      const [eye, target, up] = this.tiles[k];
      this.close.position.set(...eye);
      this.close.up.set(...up);
      this.close.lookAt(...target);
      r.setViewport(x, h - top - th, tw, th);
      r.setScissor(x, h - top - th, tw, th);
      r.render(this.scene, this.close);
      const el = this.labels[slot];
      el.hidden = false;
      el.textContent = NAMES[k];
      el.style.left = `${x + 6}px`;
      el.style.top = `${top + 2}px`;
    });
  }
}
