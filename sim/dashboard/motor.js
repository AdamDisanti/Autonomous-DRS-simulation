/* ======================================================================
   Actuator testing tab: can a servo swing the wing through a given angle
   with a given accel/decel profile, and what does that ask of the supply?

   The physics is in sim/active_aero_sim/motion_profile.py; this page sends
   the inputs to POST /api/motion on every edit and draws what comes back.
   Stateless: it doesn't use the live simulation the other tabs share.

   Loaded after the main script in index.html and shares its global scope,
   so top-level names here start with "motor"/"MOTOR" (plus showMotor).
   Uses $ and el from index.html.
   ====================================================================== */
const MOTOR_INPUTS = [
  { key: "peak_torque_nm", label: "Peak motor torque",      unit: "N·m",   step: 0.1,   def: 3 },
  { key: "max_rpm",        label: "Maximum motor speed",    unit: "RPM",   step: 5,     def: 100 },
  { key: "inertia_kgm2",   label: "Wing moment of inertia", unit: "kg·m²", step: 0.001, def: 0.01 },
  { key: "accel_ms",       label: "Acceleration time",      unit: "ms",    step: 5,     def: 60 },
  { key: "decel_ms",       label: "Deceleration time",      unit: "ms",    step: 5,     def: 60 },
  { key: "travel_deg",     label: "Angular travel",         unit: "°",     step: 1,     def: 40 },
];
const MOTOR_ELEC_INPUTS = [
  { key: "supply_v",    label: "Actuator supply voltage",          unit: "V",     step: 0.5,  def: 24 },
  { key: "wiring_ohm",  label: "Supply wiring resistance, out and back", unit: "Ω", step: 0.01, def: 0.05 },
  { key: "kt_nm_per_a", label: "Motor torque constant Kt",         unit: "N·m/A", step: 0.01, def: 0.25 },
  { key: "winding_ohm", label: "Motor winding resistance",         unit: "Ω",     step: 0.05, def: 0.5 },
];
const MOTOR_ALL_INPUTS = MOTOR_INPUTS.concat(MOTOR_ELEC_INPUTS);
const MOTOR_PHASES = [
  { key: "accel",  label: "Accel",  fill: "rgba(63,182,224,.10)" },
  { key: "cruise", label: "Cruise", fill: "rgba(139,152,169,.08)" },
  { key: "decel",  label: "Decel",  fill: "rgba(255,157,46,.10)" },
];
// Series colours, checked with the dataviz palette validator against the panel (#131a22).
const MOTOR_C1 = "#2f9cc8", MOTOR_C2 = "#d8720c";
const motorSym = (...vals) => { const m = Math.max(...vals.map(Math.abs)); return [-m, m]; };
const motorSpan = (...arrs) => { const all = arrs.flat(); return [Math.min(0, ...all), Math.max(...all)]; };

const MOTOR_CHARTS = [
  { title: "Angular position", unit: "°", digits: 1,
    series: [{ key: "pos_deg", label: "Position", color: MOTOR_C1 }],
    domain: r => [0, r.inputs.travel_deg] },
  { title: "Angular velocity", unit: "RPM", digits: 1,
    series: [{ key: "rpm", label: "Speed", color: MOTOR_C1 }],
    domain: r => [0, Math.max(r.inputs.max_rpm, r.peak_rpm)],
    limits: r => [[r.inputs.max_rpm, `max ${motorFmt(r.inputs.max_rpm, 0)} RPM`]] },
  { title: "Required motor torque", unit: "N·m", digits: 3,
    series: [{ key: "torque_nm", label: "Torque", color: MOTOR_C1 }],
    domain: r => motorSym(r.inputs.peak_torque_nm, r.accel_torque_nm, r.brake_torque_nm),
    limits: r => [[r.inputs.peak_torque_nm, `+peak ${motorFmt(r.inputs.peak_torque_nm, 2)} N·m`],
                  [-r.inputs.peak_torque_nm, `−peak ${motorFmt(r.inputs.peak_torque_nm, 2)} N·m`]],
    flags: r => {  // the phases that ask for more than the motor has
      const out = [], v = r.inputs, a = r.phases_ms.accel, d0 = a + r.phases_ms.cruise;
      if (r.accel_torque_nm > v.peak_torque_nm) out.push([a / 2, r.accel_torque_nm, `✖ needs ${motorFmt(r.accel_torque_nm, 2)} N·m`]);
      if (r.brake_torque_nm > v.peak_torque_nm) out.push([(d0 + r.total_ms) / 2, -r.brake_torque_nm, `✖ needs −${motorFmt(r.brake_torque_nm, 2)} N·m`]);
      return out;
    } },
];
const MOTOR_ELEC_CHARTS = [
  { title: "Current", unit: "A", digits: 2,
    series: [{ key: "motor_current_a", label: "Motor", color: MOTOR_C1 },
             { key: "supply_current_a", label: "From supply", color: MOTOR_C2 }],
    domain: r => motorSym(...r.series.motor_current_a, ...r.series.supply_current_a, r.electrical.current_at_peak_torque_a),
    limits: r => [[r.electrical.current_at_peak_torque_a, `at peak torque ${motorFmt(r.electrical.current_at_peak_torque_a, 1)} A`],
                  [-r.electrical.current_at_peak_torque_a, `at peak torque −${motorFmt(r.electrical.current_at_peak_torque_a, 1)} A`]] },
  { title: "Supply wiring voltage drop", unit: "V", digits: 3,
    series: [{ key: "wiring_drop_v", label: "Drop", color: MOTOR_C2 }],
    domain: r => motorSpan(r.series.wiring_drop_v, [1e-3]),
    flags: r => {  // negative drop = braking current flowing back, raising the actuator voltage
      const s = r.series, i = s.wiring_drop_v.indexOf(Math.min(...s.wiring_drop_v));
      return s.wiring_drop_v[i] < -1e-9 ? [[s.t_ms[i], s.wiring_drop_v[i], "below 0: current flowing back", "right"]] : [];
    } },
  { title: "Voltage at the actuator", unit: "V", digits: 2,
    series: [{ key: "motor_voltage_v", label: "Motor needs", color: MOTOR_C1 },
             { key: "actuator_voltage_v", label: "Reaches the actuator", color: MOTOR_C2 }],
    domain: r => motorSpan(r.series.motor_voltage_v, r.series.actuator_voltage_v, [r.electrical.inputs.supply_v]),
    limits: r => [[r.electrical.inputs.supply_v, `supply ${motorFmt(r.electrical.inputs.supply_v, 1)} V`]],
    flags: r => {  // first point where the motor needs more than it gets
      const s = r.series, i = s.motor_voltage_v.findIndex((vm, k) => Math.abs(vm) > s.actuator_voltage_v[k] + 1e-9);
      return i < 0 ? [] : [[s.t_ms[i], Math.abs(s.motor_voltage_v[i]), "✖ not enough voltage"]];
    } },
  { title: "Power from the supply", unit: "W", digits: 1,
    series: [{ key: "power_w", label: "Power", color: MOTOR_C2 }],
    domain: r => motorSpan(r.series.power_w),
    flags: r => {
      const s = r.series, i = s.power_w.indexOf(Math.min(...s.power_w));
      return s.power_w[i] < -1e-6 ? [[s.t_ms[i], s.power_w[i], "below 0: returned while braking", "right"]] : [];
    } },
];
const motorState = { built: false, result: null, seq: 0, cursors: [] };

function motorValues() {
  const v = {};
  for (const f of MOTOR_ALL_INPUTS) v[f.key] = $("mi_" + f.key).value === "" ? null : +$("mi_" + f.key).value;
  return v;
}

function motorFields(host, list, saved) {
  for (const f of list) {
    const row = document.createElement("label");
    row.className = "motor-field";
    row.innerHTML = `<span>${f.label}</span>
      <span class="motor-box"><input type="number" id="mi_${f.key}" min="0" step="${f.step}" inputmode="decimal"><em>${f.unit}</em></span>
      <small class="motor-err" id="me_${f.key}"></small>`;
    host.appendChild(row);
    const input = row.querySelector("input");
    input.value = saved[f.key] ?? f.def;
    input.addEventListener("input", motorRecalc);
  }
}

function motorBuild() {
  let saved = {};
  try { saved = JSON.parse(localStorage.getItem("motor.inputs") || "{}"); } catch (e) { /* storage blocked */ }
  const legend = MOTOR_PHASES.map(p =>
    `<span><i style="background:${p.fill.replace(/[\d.]+\)$/, ".45)")}"></i>${p.label}</span>`).join("") +
    `<span><i class="lim"></i>Limit</span>`;
  $("viewMotor").innerHTML = `
    <div class="motor-col">
    <section class="card motor-inputs">
      <h2>Motion inputs <span><button class="mini" id="motorDefaults">Example values</button></span></h2>
      <div id="motorFields"></div>
      <h2 class="motor-sub">Electrical inputs</h2>
      <div id="motorElecFields"></div>
      <p class="motor-note">From a datasheet: Kt ≈ stall torque ÷ stall current, winding resistance ≈ rated
        voltage ÷ stall current, or Kt ≈ 9.55 ÷ Kv (Kv in RPM/V).</p>
      <p class="motor-note">Example values are made up, not from a datasheet or CAD.</p>
    </section>
    <section class="card motor-assume">
      <h2>Assumptions</h2>
      <ul>
        <li>Direct drive: the motor shaft turns the wing. No gearbox or linkage.</li>
        <li>No aerodynamic load, friction or other resistance. Only the wing's inertia.</li>
        <li>Motor rotor inertia is ignored.</li>
        <li>Peak torque is available at every speed up to the maximum RPM.</li>
        <li>The move starts and ends at rest.</li>
        <li>Constant acceleration, then a cruise at maximum RPM only if needed, then constant deceleration.</li>
        <li>No PID or other feedback control: this is the requested motion, not a controlled response.</li>
      </ul>
      <h2 class="motor-sub">Electrical</h2>
      <ul>
        <li>Treated as a DC motor: current = torque ÷ Kt, back-EMF = Kt × speed.</li>
        <li>Voltage the motor needs = current × winding resistance + back-EMF. Inductance is ignored.</li>
        <li>The driver is lossless and has no current limit; no idle current for the controller.</li>
        <li>Braking power flows back into the supply. A boost converter usually can't accept it.</li>
      </ul>
      <p class="motor-note">Because there is no aero load or friction, a feasible result here is a best case.
        The 300 ms transition target (R.ACT.1) is for a loaded wing.</p>
    </section>
    </div>
    <div class="motor-col">
    <section class="card motor-verdict" id="motorVerdict"></section>
    <section class="card motor-results"><h2>Results</h2><div class="motor-grid" id="motorResults"></div></section>
    <section class="card motor-charts">
      <h2>Motion profile <span class="motor-legend">${legend}</span></h2>
      <div id="motorCharts"></div>
    </section>
    <section class="card motor-charts">
      <h2>Electrical estimate <span class="motor-legend">${legend}</span></h2>
      <div class="motor-grid" id="motorElecResults"></div>
      <p class="motor-note" id="motorRegen"></p>
      <div id="motorElecCharts"></div>
    </section>
    </div>`;
  motorFields($("motorFields"), MOTOR_INPUTS, saved);
  motorFields($("motorElecFields"), MOTOR_ELEC_INPUTS, saved);
  $("motorDefaults").onclick = () => {
    for (const f of MOTOR_ALL_INPUTS) $("mi_" + f.key).value = f.def;
    motorRecalc();
  };
  new ResizeObserver(() => motorState.result && motorDrawAll(motorState.result)).observe($("motorCharts"));
  motorState.built = true;
}

async function motorRecalc() {
  const values = motorValues(), seq = ++motorState.seq;
  try { localStorage.setItem("motor.inputs", JSON.stringify(values)); } catch (e) { /* storage blocked */ }
  try {
    const r = await (await fetch("/api/motion", {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(values),
    })).json();
    if (seq !== motorState.seq) return;  // a newer edit is already on its way
    motorRender(r);
  } catch (e) { console.warn(e); }
}

const motorFmt = (v, d = 1) => (v === null || v === undefined ? "—" : (+v).toFixed(d));
const motorCells = cells => cells.map(([k, val, bad]) =>
  `<div class="${bad ? "over" : ""}"><span>${k}</span><b>${val}</b></div>`).join("");

function motorRender(r) {
  for (const f of MOTOR_ALL_INPUTS) {
    const msg = r.errors && r.errors[f.key];
    $("me_" + f.key).textContent = msg || "";
    $("mi_" + f.key).classList.toggle("bad", !!msg);
  }
  if (r.errors) {
    $("motorVerdict").className = "card motor-verdict";
    $("motorVerdict").innerHTML = `<div class="motor-big">Fix the highlighted inputs</div>`;
    return;
  }
  motorState.result = r;
  const ok = r.feasible, v = r.inputs, e = r.electrical;
  const cruise = r.cruise_added
    ? `<p>Reaching ${motorFmt(v.travel_deg)}° in the requested times needs ${motorFmt(r.needed_rpm_without_cruise)} RPM,
        above the ${motorFmt(v.max_rpm, 0)} RPM limit, so the move cruises at ${motorFmt(v.max_rpm, 0)} RPM for
        ${motorFmt(r.phases_ms.cruise)} ms.</p>`
    : `<p>No cruise needed: the peak speed of ${motorFmt(r.peak_rpm)} RPM is within the ${motorFmt(v.max_rpm, 0)} RPM limit.</p>`;
  const why = !ok && r.mechanical_feasible ? "The motor has the torque and speed, but the electrical supply can't deliver this move."
    : "The motor can't make this move as requested under the assumptions. The profile was not changed to fit the motor.";
  $("motorVerdict").className = "card motor-verdict " + (ok ? "ok" : "no");
  $("motorVerdict").innerHTML = `
    <div class="motor-big">${ok ? "✔ Feasible" : "✖ Not feasible"}</div>
    <p>${ok ? `The motor can make this ${motorFmt(v.travel_deg)}° move in ${motorFmt(r.total_ms)} ms under the assumptions.` : why}</p>
    ${r.issues.concat(e.issues).map(i => `<p class="motor-issue">${i}</p>`).join("")}
    ${cruise}`;
  const pct = p => `<small class="${p > 100 ? "bad" : ""}">${motorFmt(p, 0)}% of peak</small>`;
  $("motorResults").innerHTML = motorCells([
    ["Total move time", `${motorFmt(r.total_ms)} ms`],
    ["Accel / cruise / decel", `${motorFmt(r.phases_ms.accel)} / ${motorFmt(r.phases_ms.cruise)} / ${motorFmt(r.phases_ms.decel)} ms`],
    ["Peak speed", `${motorFmt(r.peak_rpm)} RPM`],
    ["Acceleration", `${motorFmt(r.accel_rad_s2, 0)} rad/s²`],
    ["Deceleration", `${motorFmt(r.decel_rad_s2, 0)} rad/s²`],
    ["Accel torque needed", `${motorFmt(r.accel_torque_nm, 3)} N·m ${pct(r.accel_torque_pct)}`, r.accel_torque_pct > 100],
    ["Braking torque needed", `${motorFmt(r.brake_torque_nm, 3)} N·m ${pct(r.brake_torque_pct)}`, r.brake_torque_pct > 100],
    ["Fastest possible move", `${motorFmt(r.fastest_possible_ms)} ms <small>full torque both ways</small>`],
  ]);
  const shortV = e.min_headroom_v < 0, slow = e.no_load_rpm < v.max_rpm;
  $("motorElecResults").innerHTML = motorCells([
    ["Peak motor current", `${motorFmt(e.peak_motor_current_a, 2)} A <small>${motorFmt(e.current_at_peak_torque_a, 1)} A at peak torque</small>`],
    ["RMS motor current", `${motorFmt(e.rms_motor_current_a, 2)} A <small>over the move; sets winding heating</small>`],
    ["Peak supply current", `${motorFmt(e.peak_supply_current_a, 2)} A <small>RMS ${motorFmt(e.rms_supply_current_a, 2)} A; sizes wiring and fuse</small>`],
    ["Peak wiring voltage drop", `${motorFmt(e.peak_wiring_drop_v, 3)} V <small>lowest at the actuator ${motorFmt(e.min_actuator_voltage_v, 2)} V</small>`],
    ["Peak voltage the motor needs", `${motorFmt(e.peak_motor_voltage_v, 2)} V <small class="${shortV ? "bad" : ""}">headroom ${motorFmt(e.min_headroom_v, 2)} V</small>`, shortV],
    ["Back-EMF at max RPM", `${motorFmt(e.back_emf_at_max_rpm_v, 2)} V <small class="${slow ? "bad" : ""}">no-load speed at this supply ${motorFmt(e.no_load_rpm, 0)} RPM</small>`, slow],
    ["Peak supply power", `${motorFmt(e.peak_power_w, 1)} W`],
    ["Energy per move", `${motorFmt(e.energy_drawn_j, 2)} J <small>returned while braking ${motorFmt(e.energy_returned_j, 2)} J</small>`],
    ["Heat per move", `${motorFmt(e.winding_heat_j, 2)} J <small>winding; wiring ${motorFmt(e.wiring_heat_j, 3)} J</small>`],
  ]);
  $("motorRegen").textContent = e.energy_returned_j > 1e-6
    ? `Braking sends ${motorFmt(e.energy_returned_j, 2)} J back into the supply, lifting the actuator voltage to ` +
      `${motorFmt(e.max_actuator_voltage_v, 2)} V here. A boost converter usually can't take current back, so that energy ` +
      `charges the bus capacitors and the voltage rises further unless there is a braking resistor or clamp.`
    : "";
  motorDrawAll(r);
}

/* ---------- charts: stacked plots, all sharing one time axis and one hover ---------- */
function motorNice(max, divisions = 5) {  // a round axis top and step
  const raw = max / divisions, mag = 10 ** Math.floor(Math.log10(raw)), n = raw / mag;
  const step = (n <= 1 ? 1 : n <= 2 ? 2 : n <= 2.5 ? 2.5 : n <= 5 ? 5 : 10) * mag;
  return { step, top: Math.ceil(max / step) * step };
}

function motorDrawAll(r) {
  motorState.cursors = [];
  motorDrawCharts($("motorCharts"), MOTOR_CHARTS, r, true);
  motorDrawCharts($("motorElecCharts"), MOTOR_ELEC_CHARTS, r, false);
}

function motorDrawCharts(host, charts, r, phaseLabels) {
  const W = Math.max(280, host.clientWidth || $("motorCharts").clientWidth), H = 170;
  const pad = { l: 58, r: 14, t: 18, b: 24 }, pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  const s = r.series, tEnd = r.total_ms;
  const x = t => pad.l + (t / tEnd) * pw;
  const bounds = [0, r.phases_ms.accel, r.phases_ms.accel + r.phases_ms.cruise, tEnd];
  host.innerHTML = "";
  charts.forEach((c, ci) => {
    const [lo0, hi0] = c.domain(r), neg = lo0 < -1e-9;
    const n = motorNice((hi0 - Math.min(lo0, 0)) * 1.08 || 1, neg ? 4 : 5);  // one step size, round ends on both sides
    const lo = neg ? -Math.ceil(-lo0 * 1.04 / n.step) * n.step : 0, hi = Math.max(n.step, Math.ceil(hi0 * 1.04 / n.step) * n.step);
    const y = val => pad.t + (1 - (val - lo) / (hi - lo)) * ph;
    const svg = el("svg", { width: W, height: H, class: "motor-chart", role: "img",
      "aria-label": `${c.title} (${c.unit}) versus time (ms)` }, host);
    const title = el("text", { x: pad.l, y: 12, class: "motor-title" }, svg);
    title.textContent = `${c.title} (${c.unit})`;
    if (c.series.length > 1) {  // legend beside the title: identity is never colour alone
      let lx = pad.l + title.getComputedTextLength() + 16;
      for (const sr of c.series) {
        el("line", { x1: lx, x2: lx + 14, y1: 8, y2: 8, stroke: sr.color, "stroke-width": 2.5 }, svg);
        const t = el("text", { x: lx + 19, y: 12, class: "motor-tick" }, svg);
        t.textContent = sr.label;
        lx += 19 + t.getComputedTextLength() + 14;
      }
    }
    MOTOR_PHASES.forEach((p, i) => {
      const x0 = x(bounds[i]), x1 = x(bounds[i + 1]);
      if (x1 - x0 < 0.5) return;
      el("rect", { x: x0, y: pad.t, width: x1 - x0, height: ph, fill: p.fill }, svg);
      if (phaseLabels && ci === 0 && x1 - x0 > 34) el("text", { x: (x0 + x1) / 2, y: pad.t + 12, class: "motor-phase" }, svg).textContent = p.label;
    });
    for (let g = lo; g <= hi + n.step * 1e-6; g += n.step) {
      el("line", { x1: pad.l, x2: W - pad.r, y1: y(g), y2: y(g), class: Math.abs(g) < n.step * 1e-6 ? "motor-zero" : "motor-gridline" }, svg);
      el("text", { x: pad.l - 6, y: y(g) + 4, class: "motor-tick", "text-anchor": "end" }, svg)
        .textContent = +g.toPrecision(4);
    }
    const tStep = motorNice(tEnd, 6).step;
    for (let t = 0; t <= tEnd + 1e-9; t += tStep) {
      if (x(t) > W - pad.r - 30) break;  // leave room for the "ms" unit label
      el("text", { x: x(t), y: H - 6, class: "motor-tick", "text-anchor": "middle" }, svg).textContent = +t.toFixed(3);
    }
    el("text", { x: W - pad.r, y: H - 6, class: "motor-tick", "text-anchor": "end" }, svg).textContent = "ms";
    for (const [val, label] of (c.limits ? c.limits(r) : [])) {
      if (val < lo || val > hi) continue;
      el("line", { x1: pad.l, x2: W - pad.r, y1: y(val), y2: y(val), class: "motor-limit" }, svg);
      el("text", { x: W - pad.r - 4, y: y(val) + (val < 0 ? 14 : -5), class: "motor-limit-lbl", "text-anchor": "end" }, svg)
        .textContent = label;
    }
    for (const sr of c.series) {
      el("polyline", { points: s.t_ms.map((t, i) => `${x(t)},${y(s[sr.key][i])}`).join(" "),
        class: "motor-line", stroke: sr.color }, svg);
    }
    for (const [t, val, label, side] of (c.flags ? c.flags(r) : [])) {  // side "right": beside the point, not over the line
      const cls = label.startsWith("✖") ? "motor-over-lbl" : "motor-limit-lbl";
      if (side === "right") {
        el("text", { x: x(t) + 8, y: Math.min(y(val) + 4, pad.t + ph - 4), class: cls }, svg).textContent = label;
      } else {
        el("text", { x: Math.min(Math.max(x(t), pad.l + 70), W - pad.r - 70), y: y(val) + (val > 0 ? 14 : -6),
          class: cls, "text-anchor": "middle" }, svg).textContent = label;
      }
    }
    const cursor = el("line", { y1: pad.t, y2: pad.t + ph, class: "motor-cursor", visibility: "hidden" }, svg);
    const dots = c.series.map(sr => el("circle", { r: 4, class: "motor-dot", fill: sr.color, visibility: "hidden" }, svg));
    motorState.cursors.push({ cursor, dots, x, y, chart: c });
    const hit = el("rect", { x: pad.l, y: 0, width: pw, height: H, fill: "transparent" }, svg);
    hit.addEventListener("pointermove", ev => {
      const box = svg.getBoundingClientRect();
      motorHover(Math.min(tEnd, Math.max(0, ((ev.clientX - box.left - pad.l) / pw) * tEnd)), r, host);
    });
    hit.addEventListener("pointerleave", () => motorHover(null, r, host));
  });
  const tip = document.createElement("div");
  tip.className = "motor-tip"; tip.hidden = true;
  host.appendChild(tip);
}

function motorAt(r, t) {  // sample index nearest t (series include both sides of each step)
  const ts = r.series.t_ms;
  let best = 0;
  for (let i = 0; i < ts.length; i++) if (Math.abs(ts[i] - t) < Math.abs(ts[best] - t)) best = i;
  return best;
}

function motorHover(t, r, host) {
  document.querySelectorAll("#viewMotor .motor-tip").forEach(tp => { tp.hidden = true; });
  if (t === null) {
    motorState.cursors.forEach(c => [c.cursor, ...c.dots].forEach(n => n.setAttribute("visibility", "hidden")));
    return;
  }
  const i = motorAt(r, t), tt = r.series.t_ms[i];
  for (const c of motorState.cursors) {
    const px = c.x(tt);
    c.cursor.setAttribute("x1", px); c.cursor.setAttribute("x2", px);
    c.cursor.setAttribute("visibility", "visible");
    c.chart.series.forEach((sr, k) => {
      c.dots[k].setAttribute("cx", px); c.dots[k].setAttribute("cy", c.y(r.series[sr.key][i]));
      c.dots[k].setAttribute("visibility", "visible");
    });
  }
  const a = r.phases_ms.accel, cr = r.phases_ms.cruise;
  const phase = tt < a ? "Accel" : tt < a + cr ? "Cruise" : tt < r.total_ms ? "Decel" : "Stopped";
  const tip = host.querySelector(".motor-tip");
  tip.innerHTML = `<b>${motorFmt(tt)} ms · ${phase}</b>` + MOTOR_CHARTS.concat(MOTOR_ELEC_CHARTS).flatMap(c => c.series.map(sr =>
    `<div><span>${c.series.length > 1 ? `${c.title}, ${sr.label.toLowerCase()}` : c.title}</span>` +
    `<b>${motorFmt(r.series[sr.key][i], c.digits)} ${c.unit}</b></div>`)).join("");
  tip.hidden = false;
  const left = motorState.cursors[0].x(tt);
  tip.style.left = `${left + 16 + tip.offsetWidth < host.clientWidth ? left + 16 : left - 16 - tip.offsetWidth}px`;
}

function showMotor() {
  if (!motorState.built) { motorBuild(); motorRecalc(); }
}
