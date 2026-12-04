/* ======================================================================
   Aero element linkage views (shared by the Aero elements tab and the pit wall's Aero elements card).

   One panel per actuator channel: side view of that wing's moving elements, the motor/servo and the
   couplers, from GET /api/aero/geometry (sim/active_aero_sim/linkage.py, geometry traced from the FW3 and
   RW2 concept sketches, NOT CAD). Each mechanism has a single travel parameter u: 0 = HDF end,
   1 = LD end. The server sends every body's rotation at 101 values of u, and the panel interpolates them.

   A panel shows either
     live:  `u` = measured / plant position (solid) and `uCmd` = commanded position (dashed ghost), or
     hand:  the user drags any moving element along its path of motion; nothing is sent to a simulator.
   `u = null` in live mode means no measured position: the solid elements are hidden, never guessed.

   Loaded after index.html's main script; uses its `el` helper. Top-level names are prefixed `av`.
   ====================================================================== */
const AV = { geo: null, loading: null, panels: new Set(), last: 0 };

function avLoadGeometry(force = false) {
  if (AV.geo && !force) return Promise.resolve(AV.geo);
  if (!AV.loading || force) {
    AV.loading = fetch("/api/aero/geometry").then(r => r.json()).then(g => { AV.geo = g; return g; })
      .finally(() => { AV.loading = null; });
  }
  return AV.loading;
}

const avRot = ([x, y], [ox, oy], deg) => {
  const a = deg * Math.PI / 180, c = Math.cos(a), s = Math.sin(a);
  return [ox + c * (x - ox) - s * (y - oy), oy + s * (x - ox) + c * (y - oy)];
};

// Body rotation (deg from its HDF pose) at travel fraction u, interpolated from the server's table.
function avRotAt(body, u) {
  const n = body.rot.length - 1, x = Math.min(Math.max(u, 0), 1) * n, i = Math.min(Math.floor(x), n - 1), f = x - i;
  return body.rot[i] * (1 - f) + body.rot[i + 1] * f;
}

class AvPanel {
  /* parent: element to append to. mech: geometry for this channel. opts: {title, sub, compact, onHandMove(u)} */
  constructor(parent, mech, opts = {}) {
    this.mech = mech; this.opts = opts;
    this.bodies = Object.fromEntries(mech.bodies.map(b => [b.id, b]));
    this.moving = mech.bodies.filter(b => b.rot);
    this.u = 0; this.target = 0; this.uCmd = null; this.hand = false; this.drag = null;
    AV.panels.add(this);
    this.root = document.createElement("div");
    this.root.className = "av-panel" + (opts.compact ? " compact" : "");
    this.root.innerHTML = `<div class="av-head"><b>${opts.title || ""}</b><span>${opts.sub || ""}</span><i class="av-pill"></i></div>`;
    parent.appendChild(this.root);
    this.pill = this.root.querySelector(".av-pill");
    this._buildSvg();
    this.readout = document.createElement("div");
    this.readout.className = "av-readout";
    this.root.appendChild(this.readout);
    this.render();
  }

  _buildSvg() {
    const m = this.mech, xs = m.outline.map(p => p[0]), ys = m.outline.map(p => p[1]);
    for (const b of m.bodies) for (const p of b.shape || []) { xs.push(p[0]); ys.push(p[1]); }
    const pad = 14, x0 = Math.min(...xs) - pad, x1 = Math.max(...xs) + pad, y0 = Math.min(...ys) - pad, y1 = Math.max(...ys) + pad;
    this.svg = el("svg", { viewBox: `${x0} ${-y1} ${x1 - x0} ${y1 - y0}`, class: "av-svg" }, this.root);
    const w = el("g", { transform: "scale(1,-1)" }, this.svg);  // y up inside, like the geometry
    this.world = w;
    el("path", { d: "M" + m.outline.map(p => p.join(",")).join(" L") + " Z", class: "av-outline" }, w);
    // path of motion: every moving element's trailing edge from HDF to LD
    this.paths = el("g", { class: "av-paths" }, w);
    for (const b of this.moving.filter(b => b.shape)) {
      const te = b.shape.reduce((best, p) => (Math.hypot(p[0] - b.pivot[0], p[1] - b.pivot[1]) >
        Math.hypot(best[0] - b.pivot[0], best[1] - b.pivot[1]) ? p : best), b.shape[0]);
      const pts = b.rot.map(r => avRot(te, b.pivot, r).map(v => v.toFixed(1)).join(","));
      el("polyline", { points: pts.join(" "), class: "av-travel" }, this.paths);
    }
    for (const b of m.bodies.filter(b => b.kind === "fixed")) el("polygon", { points: b.shape.map(p => p.join(",")).join(" "), class: "av-fixed" }, w);
    this.ghost = el("g", { class: "av-ghost" }, w);
    this.ghostShapes = this.moving.filter(b => b.shape).map(b => [b, el("polygon", { points: b.shape.map(p => p.join(",")).join(" ") }, this.ghost)]);
    this.live = el("g", { class: "av-live" }, w);
    this.dragPath = el("polyline", { class: "av-dragpath" }, w);
    const g = this.live;
    this.els = { shapes: [], horns: [], couplers: [], pins: [] };
    for (const b of this.moving) {
      if (b.servo) el("rect", { x: b.pivot[0] - b.servo.w / 2, y: b.pivot[1] - b.servo.h / 2, width: b.servo.w, height: b.servo.h, rx: 2, class: "av-servo" }, w);
      if (b.motor_r) el("circle", { cx: b.pivot[0], cy: b.pivot[1], r: b.motor_r, class: "av-motor" }, w);
    }
    for (const b of this.moving) {
      if (b.shape) {
        const poly = el("polygon", { points: b.shape.map(p => p.join(",")).join(" "), class: "av-flap" + (b.kind === "driver" ? " driver" : "") }, g);
        poly.dataset.body = b.id;
        this.els.shapes.push([b, poly]);
      }
      if (b.kind === "rocker") {  // bellcrank plate: pivot plus its pins
        const plate = el("polygon", { class: "av-rocker" }, g);
        plate.dataset.body = b.id;
        this.els.shapes.push([b, plate, true]);
      }
      for (const pin of Object.keys(b.pins)) {
        const line = el("line", { class: "av-horn" + (b.kind === "driver" && b.motor_r ? " crank" : "") }, g);
        line.dataset.body = b.id;
        this.els.horns.push([b, pin, line]);
      }
    }
    for (const c of m.couplers) {
      const line = el("line", { class: "av-coupler" }, g);
      const hit = el("line", { class: "av-hit" }, g);  // wider invisible grab zone over the thin pushrod
      hit.dataset.body = c.to[0];
      this.els.couplers.push([c, line], [c, hit]);
    }
    for (const b of this.moving) {
      el("circle", { cx: b.pivot[0], cy: b.pivot[1], r: 3.2, class: "av-pivot" }, g);
      for (const pin of Object.keys(b.pins)) this.els.pins.push([b, pin, el("circle", { r: 2.6, class: "av-pin" }, g)]);
    }
    // labels: in the unflipped frame so text reads the right way up
    this.labels = [];
    for (const b of this.moving) {
      const t = el("text", { class: "av-lbl" + (b.shape ? "" : " dim") }, this.svg);
      t.textContent = b.label.replace(/\s*\(servo\)/i, "");
      this.labels.push([b, t]);
      if (b.servo) {  // fixed box at the driven element's pivot
        const sl = el("text", { x: b.pivot[0] + b.servo.w / 2 + 3, y: -b.pivot[1] + b.servo.h / 2 + 10, class: "av-lbl servo" }, this.svg);
        sl.textContent = "Servo";
      }
    }
    for (const b of m.bodies.filter(b => b.kind === "fixed")) {
      const c = b.shape.reduce((a, p) => [a[0] + p[0] / b.shape.length, a[1] + p[1] / b.shape.length], [0, 0]);
      el("text", { x: c[0], y: -c[1] + 4, class: "av-lbl fixed" }, this.svg).textContent = b.label;
    }
    this.svg.addEventListener("pointerdown", e => this._down(e));
    this.svg.addEventListener("pointermove", e => this._move(e));
    for (const ev of ["pointerup", "pointercancel"]) this.svg.addEventListener(ev, e => this._up(e));
  }

  pinAt(b, pin, u) { return avRot(b.pins[pin], b.pivot, avRotAt(b, u)); }

  // Live data: the drawing glides to `u` (polls arrive every 100 ms); an unknown position shows at once.
  setLive(u, uCmd, status) {
    if (this.hand) this._up({ pointerId: this.drag && this.drag.id });
    this.hand = false;
    this.target = u;
    if (u === null || u === undefined || this.u === null || this.u === undefined) this.u = u;
    this.uCmd = uCmd; this.status = status;
    this.render();
  }

  // By hand. No argument: stay where the live view left off. With u: glide there (the HDF / LD buttons).
  setHand(u) {
    if (!this.hand) { if (this.u === null || this.u === undefined) this.u = 0; this.target = this.u; }
    this.hand = true; this.uCmd = null; this.status = null;
    if (u !== undefined && u !== null) this.target = Math.min(Math.max(u, 0), 1);
    this.render();
  }

  // One animation frame: ease toward the target. Returns nothing; renders only when something moved.
  step(dt) {
    if (this.drag || this.u === null || this.u === undefined || this.target === null || this.target === undefined) return;
    const d = this.target - this.u;
    if (Math.abs(d) < 1e-4) { if (d !== 0) { this.u = this.target; this.render(); } return; }
    this.u += d * Math.min(1, dt / (this.hand ? 0.12 : 0.06));
    this.render();
  }

  render() {
    const known = this.u !== null && this.u !== undefined, u = known ? this.u : 0;
    this.live.style.display = known ? "" : "none";
    this.root.classList.toggle("hand", this.hand);
    for (const [b, node, plate] of this.els.shapes) {
      const r = avRotAt(b, u);
      if (plate) node.setAttribute("points", [b.pivot, ...Object.keys(b.pins).map(p => this.pinAt(b, p, u))].map(p => p.join(",")).join(" "));
      else node.setAttribute("transform", `rotate(${r.toFixed(3)} ${b.pivot[0]} ${b.pivot[1]})`);
    }
    for (const [b, pin, line] of this.els.horns) {
      const q = this.pinAt(b, pin, u);
      Object.entries({ x1: b.pivot[0], y1: b.pivot[1], x2: q[0], y2: q[1] }).forEach(([k, v]) => line.setAttribute(k, v));
    }
    for (const [c, line] of this.els.couplers) {
      const p = this.pinAt(this.bodies[c.from[0]], c.from[1], u), q = this.pinAt(this.bodies[c.to[0]], c.to[1], u);
      Object.entries({ x1: p[0], y1: p[1], x2: q[0], y2: q[1] }).forEach(([k, v]) => line.setAttribute(k, v));
    }
    for (const [b, pin, dot] of this.els.pins) {
      const q = this.pinAt(b, pin, u);
      dot.setAttribute("cx", q[0]); dot.setAttribute("cy", q[1]);
    }
    for (const [b, t] of this.labels) {  // beside the pivot, on the side away from the element
      const r = avRotAt(b, u), off = b.shape ? avRot([b.pivot[0] - 16, b.pivot[1] + 14], b.pivot, r) : [b.pivot[0] - 18, b.pivot[1] - 26];
      t.setAttribute("x", off[0]); t.setAttribute("y", -off[1]);
      t.setAttribute("text-anchor", "end");
    }
    const ghost = this.uCmd !== null && this.uCmd !== undefined && !this.hand;
    this.ghost.style.display = ghost ? "" : "none";
    if (ghost) for (const [b, poly] of this.ghostShapes) poly.setAttribute("transform", `rotate(${avRotAt(b, this.uCmd).toFixed(3)} ${b.pivot[0]} ${b.pivot[1]})`);
    this._readout(known);
  }

  _readout(known) {
    const fmt = v => (v >= 0 ? "" : "−") + Math.abs(v).toFixed(1) + "°";
    const drv = this.bodies[this.mech.driver];
    const parts = [];
    if (known) {
      parts.push(`<div class="av-travelbar" title="0 % = HDF end · 100 % = LD end${this.uCmd != null && !this.hand ? " · ▼ command" : ""}">
        <span>HDF</span><div class="bar"><i style="width:${(this.u * 100).toFixed(1)}%"></i>${this.uCmd != null && !this.hand ? `<b style="left:${(this.uCmd * 100).toFixed(1)}%"></b>` : ""}</div><span>LD</span>
        <em>${(this.u * 100).toFixed(0)}%</em></div>`);
      const items = [[drv.motor_r ? "Motor" : "Servo", fmt(avRotAt(drv, this.u))]];
      for (const b of this.moving.filter(b => b.kind === "flap" || (b.kind === "driver" && b.hdf_deg !== undefined)))
        items.push([b.label.replace(/\s*\(servo\)/i, ""), fmt(b.hdf_deg + avRotAt(b, this.u))]);
      parts.push(`<div class="av-angles">${items.map(([k, v]) => `<div><span>${k}</span><b>${v}</b></div>`).join("")}</div>`);
    } else {
      parts.push(`<div class="av-unknown">No measured position: output sensor not reporting. Dashed = command only.</div>`);
    }
    this.readout.innerHTML = parts.join("");
    if (this.hand) { this.pill.textContent = "by hand"; this.pill.style.background = ""; this.pill.className = "av-pill hand"; }
    else if (this.status) { this.pill.textContent = this.status.text; this.pill.style.background = this.status.color; this.pill.className = "av-pill"; }
    else { this.pill.textContent = ""; this.pill.className = "av-pill"; }
  }

  // ---------------------------------------------------------------- hand dragging
  _svgPoint(e) {
    const pt = this.svg.createSVGPoint();
    pt.x = e.clientX; pt.y = e.clientY;
    const p = pt.matrixTransform(this.svg.getScreenCTM().inverse());
    return [p.x, -p.y];
  }

  _down(e) {
    if (!this.hand) return;
    const id = e.target.dataset && e.target.dataset.body;
    if (!id) return;
    const b = this.bodies[id], here = this._svgPoint(e);
    // remember the grabbed point in the body's HDF frame, then follow its path of motion
    const grab = avRot(here, b.pivot, -avRotAt(b, this.u));
    const n = 400, path = [];
    for (let k = 0; k <= n; k++) path.push(avRot(grab, b.pivot, avRotAt(b, k / n)));
    this.drag = { path, id: e.pointerId };
    this.dragPath.setAttribute("points", path.map(p => p.join(",")).join(" "));
    this.svg.setPointerCapture(e.pointerId);
    this.root.classList.add("dragging");
    e.preventDefault();
  }

  _move(e) {
    if (!this.drag || e.pointerId !== this.drag.id) return;
    const [x, y] = this._svgPoint(e), path = this.drag.path;
    let best = 0, bd = Infinity;
    for (let k = 0; k < path.length; k++) {
      const d = (path[k][0] - x) ** 2 + (path[k][1] - y) ** 2;
      if (d < bd) { bd = d; best = k; }
    }
    this.u = this.target = best / (path.length - 1);
    this.render();
    if (this.opts.onHandMove) this.opts.onHandMove(this.u);
  }

  _up(e) {
    if (!this.drag || e.pointerId !== this.drag.id) return;
    this.drag = null;
    this.dragPath.setAttribute("points", "");
    this.root.classList.remove("dragging");
  }
}

/* A set of panels, one per channel, in `container`. channels: ["FRONT_LEFT", ...].
   Returns { panels: {channel: AvPanel}, error } once the geometry has loaded. */
const AV_TITLES = { FRONT_LEFT: "Front left", FRONT_RIGHT: "Front right", REAR_MAIN: "Rear", REAR_AUX: "Rear (2nd)" };
async function avBuildPanels(container, channels, opts = {}) {
  const geo = await avLoadGeometry();
  container.innerHTML = "";
  if (geo.error) {
    container.innerHTML = `<p class="av-error">Linkage geometry can't be drawn: ${geo.error}</p>`;
    return { panels: {}, error: geo.error };
  }
  const panels = {};
  for (const ch of channels) {
    const mname = geo.channels[ch], mech = geo.mechanisms[mname];
    if (!mech) continue;
    panels[ch] = new AvPanel(container, mech, { title: AV_TITLES[ch] || ch, sub: mech.label, compact: opts.compact });
  }
  return { panels, error: null };
}

// Plant / sensor position (deg) -> travel fraction for a channel; null stays null (never guessed).
function avFrac(pos, hdf, ld) {
  if (pos === null || pos === undefined || !Number.isFinite(pos) || ld === hdf) return null;
  return Math.min(Math.max((pos - hdf) / (ld - hdf), 0), 1);
}

function avAnimate(t) {
  const dt = AV.last ? Math.min((t - AV.last) / 1000, 0.1) : 0;
  AV.last = t;
  for (const p of AV.panels) {
    if (!p.root.isConnected) { AV.panels.delete(p); continue; }
    if (p.root.offsetParent !== null) p.step(dt);  // skip panels on hidden tabs / collapsed cards
  }
  requestAnimationFrame(avAnimate);
}
requestAnimationFrame(avAnimate);

/* ---------------------------------------------------------------- pit wall card
   Same drawings, driven by the pit wall source: the ESP32's output sensor (solid) and command (dashed).
   With the replay stopped / paused (or no live link), the elements can be dragged by hand. */
const AV_CHANNELS = ["FRONT_LEFT", "FRONT_RIGHT", "REAR_MAIN", "REAR_AUX"];
const AVP = { panels: null, building: false, key: "" };

async function renderPitAero(s) {
  if (!$("pAero") || !P.cat) return;
  const aero = P.cat.aero || {}, chans = AV_CHANNELS.slice(0, aero.count || 3);
  if (!AVP.panels || AVP.key !== chans.join()) {
    if (AVP.building) return;
    AVP.building = true;
    try {
      AVP.panels = (await avBuildPanels($("pAero"), chans, { compact: true })).panels;
      AVP.key = chans.join();
      $("pavHdf").onclick = () => Object.values(AVP.panels).forEach(p => p.setHand(0));
      $("pavLd").onclick = () => Object.values(AVP.panels).forEach(p => p.setHand(1));
    } finally { AVP.building = false; }
  }
  const replay = !!s.mock, running = replay ? (s.started && !s.paused) : (s.link && s.link.state === "live");
  $("pavLamp").className = "lamp " + (running ? "live" : "");
  $("pavSrc").textContent = running ? "LIVE · output sensor" : "BY HAND";
  $("pavBtns").hidden = running;
  $("pavNote").textContent = running ? "solid = measured · dashed = command"
    : replay ? "replay not running: drag any element along its path" : "no live data: drag any element along its path";
  for (const [i, ch] of chans.entries()) {
    const p = AVP.panels[ch];
    if (!p) continue;
    if (!running) { p.setHand(); continue; }
    const c = s.drs && s.drs.channels.find(c => c.name === ch);
    const hdf = aero.hdf_position_deg[i], ld = aero.ld_position_deg[i];
    const st = c ? { text: c.status.replace(/_/g, " "), color: css(STATUS_COLOR[c.status] || "--muted") } : { text: "no data", color: css("--muted") };
    p.setLive(c ? avFrac(c.sensor, hdf, ld) : null, c ? avFrac(c.cmd, hdf, ld) : null, st);
  }
}
