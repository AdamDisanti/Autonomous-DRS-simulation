/* ======================================================================
   Aero elements tab: side view of each aero element, its motor and linkage.

   STARTER VIEW for the actuator/linkage visualizer. Geometry is invented
   (config/linkage_geometry_example_only.json); the kinematics live in
   sim/active_aero_sim/linkage.py and arrive pre-solved from /api/actuators.
   Runs the same simulation as the DRS tab, so faults injected there show here.

   Loaded after the main script in index.html, so it uses its helpers:
   $, el, css, control, PRESETS, ACT_INFO, FAULT_LABELS, STATES, WHY, STATUS_COLOR, syncHeader.
   ====================================================================== */
const A = { built: false, cards: {}, s: null, t: 0 };

function actPoint(p, view) {  // linkage mm (x rearward, z up) -> SVG (y down)
  return [p[0] - view.x0, view.z1 - p[1]];
}

function actBounds(ch) {
  const pts = [];
  for (const p of [ch.hdf, ch.ld, ch.pose]) pts.push(p.le, p.te, p.horn, p.crank_pin, p.motor, p.pivot);
  const xs = pts.map(p => p[0]), zs = pts.map(p => p[1]), pad = 30;
  return { x0: Math.min(...xs) - pad, x1: Math.max(...xs) + pad, z0: Math.min(...zs) - pad, z1: Math.max(...zs) + pad };
}

// Thin cambered section in chord coordinates, scaled to the element's LE..TE span.
function actFoil(pose) {
  const [le, te] = [pose.le, pose.te];
  const dx = te[0] - le[0], dz = te[1] - le[1], c = Math.hypot(dx, dz), ux = dx / c, uz = dz / c;
  const nx = -uz, nz = ux, up = [], lo = [];
  for (let i = 0; i <= 16; i++) {
    const x = (1 - Math.cos(Math.PI * i / 16)) / 2;
    const t = 0.6 * 0.12 * c * (0.2969 * Math.sqrt(x) - 0.126 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1036 * x ** 4);
    const camber = 0.05 * c * 4 * x * (1 - x);
    const bx = le[0] + ux * x * c + nx * camber, bz = le[1] + uz * x * c + nz * camber;
    up.push([bx + nx * t, bz + nz * t]);
    lo.unshift([bx - nx * t, bz - nz * t]);
  }
  return up.concat(lo);
}

function buildAct(s) {
  const root = $("viewAct");
  A.cards = {};
  root.innerHTML = `
    <section class="card act-top">
      <div class="act-state"><span class="dot" id="actDot"></span><b id="actState">—</b><span id="actWhy" class="muted"></span></div>
      <div class="act-presets" id="actPresets"></div>
      <div class="act-presets"><button class="mini" id="actReset">Fault reset</button><button class="mini" id="actClear">Clear all faults</button></div>
      <span class="badge">PLACEHOLDER GEOMETRY · NOT FROM CAD</span>
    </section>
    <div class="act-grid" id="actGrid"></div>
    <p class="act-note muted">Side view, nose to the left. Solid: true element position (sim ground truth).
      Dashed: commanded position. Dots at each end of the travel arc are the limit switches (filled = pressed).
      Motor angle is the crank angle relative to the HDF end. Transmission angle outside 40–140° means the
      motor has poor leverage on the element. Inject faults here or in the DRS simulator tab.</p>`;
  for (const [name, v] of Object.entries(PRESETS)) {
    const b = document.createElement("button");
    b.className = "mini"; b.textContent = name; b.title = "Manual drive mode only";
    b.onclick = () => control({ vehicle: v });
    $("actPresets").appendChild(b);
  }
  $("actReset").onclick = () => control({ fault_reset: true });
  $("actClear").onclick = () => control({ clear_injections: true });
  for (const ch of s.channels) {
    const card = document.createElement("section");
    card.className = "card act-card";
    const info = ACT_INFO[ch.channel] || { name: ch.channel, hw: "" };
    card.innerHTML = `<h2>${info.name}<span>${info.hw}</span></h2>`;
    $("actGrid").appendChild(card);
    if (ch.error) { card.insertAdjacentHTML("beforeend", `<p class="bad">${ch.error}</p>`); continue; }
    const view = actBounds(ch);
    const svg = el("svg", { viewBox: `0 0 ${view.x1 - view.x0} ${view.z1 - view.z0}`, class: "act-svg" }, card);
    const g = {};
    // travel arc at the trailing-edge radius, HDF to LD
    const r = Math.hypot(...ch.hdf.te), [hx, hy] = actPoint(ch.hdf.te, view), [lx, ly] = actPoint(ch.ld.te, view);
    const sweep = ch.ld.element_deg < ch.hdf.element_deg ? 1 : 0;
    el("path", { d: `M${hx},${hy} A${r},${r} 0 0 ${sweep} ${lx},${ly}`, class: "act-arc" }, svg);
    el("text", { x: hx + 8, y: hy, class: "act-lbl" }, svg).textContent = "HDF";
    el("text", { x: lx + 8, y: ly + 4, class: "act-lbl" }, svg).textContent = "LD";
    g.lsH = el("circle", { cx: hx, cy: hy, r: 5, class: "act-ls" }, svg);
    g.lsL = el("circle", { cx: lx, cy: ly, r: 5, class: "act-ls" }, svg);
    g.ghost = el("polygon", { class: "act-ghost" }, svg);
    g.foil = el("polygon", { class: "act-foil" }, svg);
    g.horn = el("line", { class: "act-link" }, svg);
    g.coupler = el("line", { class: "act-link act-coupler" }, svg);
    g.crank = el("line", { class: "act-link act-crank" }, svg);
    for (const p of [ch.pose.pivot, ch.pose.motor]) {
      const [x, y] = actPoint(p, view);
      el("path", { d: `M${x - 10},${y + 12} h20 M${x - 8},${y + 12} l-5,6 M${x},${y + 12} l-5,6 M${x + 8},${y + 12} l-5,6`, class: "act-ground" }, svg);
    }
    g.motor = el("circle", { r: 9, class: "act-motor" }, svg);
    g.pins = ["pivot", "horn", "crank_pin"].map(() => el("circle", { r: 3.5, class: "act-pin" }, svg));
    const ro = document.createElement("div");
    ro.className = "act-readout";
    card.appendChild(ro);
    const fl = document.createElement("div");
    fl.className = "act-faults";
    for (const f of Object.keys(ch.faults)) {
      const b = document.createElement("button");
      b.className = "mini"; b.textContent = FAULT_LABELS[f] || f; b.dataset.fault = f;
      b.onclick = () => control({ channels: { [ch.channel]: { [f]: !A.s.channels.find(c => c.channel === ch.channel).faults[f] } } });
      fl.appendChild(b);
    }
    card.appendChild(fl);
    A.cards[ch.channel] = { view, g, ro, fl };
  }
  A.built = true;
}

const actFmt = (v, d = 1) => (v === null || v === undefined ? "—" : v.toFixed(d) + "°");
const actPts = (arr, view) => arr.map(p => actPoint(p, view).join(",")).join(" ");
function actSetLine(line, a, b, view) {
  const [x1, y1] = actPoint(a, view), [x2, y2] = actPoint(b, view);
  Object.entries({ x1, y1, x2, y2 }).forEach(([k, v]) => line.setAttribute(k, v));
}

function renderAct(s) {
  const st = STATES[s.state] || { short: s.state || "—", color: "--muted" };
  $("actState").textContent = st.short;
  $("actDot").style.background = css(st.color);
  $("actWhy").textContent = WHY[s.reason] || s.reason || "";
  for (const ch of s.channels) {
    const c = A.cards[ch.channel];
    if (!c || ch.error) continue;
    const { view, g } = c, p = ch.pose;
    g.foil.setAttribute("points", actPts(actFoil(p), view));
    if (ch.command_pose) g.ghost.setAttribute("points", actPts(actFoil(ch.command_pose), view));
    g.ghost.style.display = ch.command_pose ? "" : "none";
    actSetLine(g.horn, p.pivot, p.horn, view);
    actSetLine(g.coupler, p.horn, p.crank_pin, view);
    actSetLine(g.crank, p.motor, p.crank_pin, view);
    const [mx, my] = actPoint(p.motor, view);
    g.motor.setAttribute("cx", mx); g.motor.setAttribute("cy", my);
    [p.pivot, p.horn, p.crank_pin].forEach((q, i) => {
      const [x, y] = actPoint(q, view);
      g.pins[i].setAttribute("cx", x); g.pins[i].setAttribute("cy", y);
    });
    g.lsH.classList.toggle("on", !!ch.ls_hdf);
    g.lsL.classList.toggle("on", !!ch.ls_ld);
    const bad = !!ch.ls_fault && ch.ls_fault !== "OK";
    g.lsH.classList.toggle("bad", bad); g.lsL.classList.toggle("bad", bad);
    const tx = p.transmission_deg, txBad = tx < 40 || tx > 140;
    const statusColor = css(STATUS_COLOR[ch.status] || "--muted");
    c.ro.innerHTML = `
      <div><span>Status</span><b style="color:${statusColor}">${ch.status || "—"}</b></div>
      <div><span>Command</span><b>${actFmt(ch.cmd)}</b></div>
      <div><span>Output sensor</span><b>${ch.sensor === null ? "failed" : actFmt(ch.sensor)}</b></div>
      <div><span>True (sim)</span><b>${actFmt(ch.true_deg)}</b></div>
      <div><span>Motor (crank)</span><b>${actFmt(p.motor_rel_deg)}</b></div>
      <div><span>Transmission</span><b class="${txBad ? "bad" : ""}">${actFmt(tx, 0)}</b></div>`;
    c.fl.querySelectorAll("button").forEach(b => b.classList.toggle("on", !!ch.faults[b.dataset.fault]));
  }
}

async function pollAct() {
  try {
    const s = await (await fetch("/api/actuators")).json();
    if (!A.built || s.t_ms < A.t) buildAct(s);  // rebuild after Restart: geometry is re-read then
    A.s = s; A.t = s.t_ms;
    syncHeader(s);
    renderAct(s);
  } catch (e) { console.warn(e); }
}
