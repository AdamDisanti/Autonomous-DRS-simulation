/* Pit wall lap-time sim: edit the aero map and the DRS strategy, rerun, compare lap times.
   DRS zones are the primary strategy (kr27-01ZONE-dec): zones come from the car's own locked-HDF lap
   (straights), DRS opens inside them under the zone gates; the reactive triggers are the backup and
   are also run alone for comparison. "Reactive only" runs the old strategy by itself.
   Python model: POST /api/lapsim (sim/active_aero_sim/lapsim.py, ~0.05-0.5 s).
   MATLAB check: POST /api/lapsim/matlab starts the friend's workbench in the background, GET polls it.
   Uses $, P, css, canvasCtx from index.html. The DRS-open speed comes from the "DRS opens above" slider. */
(() => {
const STEER_RATIO = 4.62;  // team workbench config, road wheel -> steering wheel
const AERO_FIELDS = [["cl", "Cl", 0.05], ["cd", "Cd", 0.05], ["front_pct", "Front %", 0.5], ["area_m2", "Area m²", 0.01]];
const ZONE_FIELDS = [  // [key, label before, unit, step, min, max, tip]
  ["map_max_lat_g", "straights below", "g", 0.1, 0, 3, "Zone map: the reference (wings closed) lap must stay below this lateral g. 0 = power-on stretches incl. corners."],
  ["min_len_s", "at least", "s", 0.1, 0.1, 10, "Shortest stretch kept as a zone. Below ~0.4 s, openings get cancelled (kr27-03ZONE-iter)."],
  ["min_gap_s", "apart ≥", "s", 0.5, 0, 10, "Zones closer than this keep only the longest one, so DRS doesn't close and re-open in under a second in S-bends (kr27-04ZONE-iter). 0 = off."],
  ["speed_kmh", "· open above", "km/h", 5, 0, 200, "Inside a zone, DRS opens above this speed"],
  ["throttle_pct", "throttle ≥", "%", 5, 0, 100, "... at or above this throttle"],
  ["ay_g", "below", "g", 0.1, 0, 3, "... below this lateral g (it still closes under braking / the exit gates)"],
];
const L = { info: null, runs: [], cur: null, busy: false, mat: null, matTimer: null, mode: "zones" };
try { L.runs = JSON.parse(localStorage.getItem("lapsimRuns") || "[]"); } catch { L.runs = []; }

const fmtS = (v, d = 3) => v == null ? "—" : v.toFixed(d);
const signed = (v, d = 3) => (v > 0 ? "+" : v < 0 ? "−" : "±") + Math.abs(v).toFixed(d);

function build() {
  const root = $("lapsim");
  const rows = ["hd", "ld"].map(m => `<tr class="${m}"><td>${m === "hd" ? "HDF" : "LD"}</td>` +
    AERO_FIELDS.map(([k, , st]) => `<td><input type="number" id="ls_${m}_${k}" step="${st}"></td>`).join("") + "</tr>").join("");
  root.innerHTML = `
    <table class="lsaero" title="Aero map per mode. Defaults: team map from AoA sweeps, kr27-02AERO-dec (2026-11-29); LD is an estimate.">
      <thead><tr><th></th>${AERO_FIELDS.map(([, h]) => `<th>${h}</th>`).join("")}</tr></thead><tbody>${rows}</tbody>
    </table>
    <div class="lsderived" id="lsDerived"></div>
    <div class="lsmode">
      <div class="seg" id="lsMode" role="group" aria-label="DRS strategy">
        <button data-m="zones" title="DRS zones from the track (primary): opens on straights from the zone map, reactive thresholds as backup">DRS zones</button>
        <button data-m="reactive" title="The old strategy alone: opens wherever the reactive thresholds hold">Reactive only</button>
      </div>
      <div class="lszone" id="lsZone">${ZONE_FIELDS.map(([k, lab, u, st, lo, hi, tip]) =>
        `<label title="${tip}">${lab} <input type="number" id="lsz_${k}" step="${st}" min="${lo}" max="${hi}"><i>${u}</i></label>`).join("")}</div>
    </div>
    <div class="lsbar">
      <select id="lsTrack" title="Track for the lap-time sim"></select>
      <button class="primary" id="lsRun" title="Rerun the Python lap sim with these values (Enter in any box)">▶ Rerun lap sim</button>
      <button id="lsMatlab" title="Run the same inputs on the MATLAB DRS workbench (slow, this computer only)">Check in MATLAB</button>
      <span class="grow"></span>
      <button id="lsReset" title="Back to the team preliminary aero map and workbench triggers">Team values</button>
    </div>
    <div class="lsres">
      <div class="lslap" id="lsLap">—</div>
      <div class="lsdeltas" id="lsDeltas"></div>
    </div>
    <div class="lsmsg" id="lsMsg"></div>
    <canvas id="lsChart"></canvas>
    <div class="lsmat" id="lsMat" hidden></div>
    <table class="lshist" id="lsHist" hidden>
      <thead><tr><th>#</th><th>Track</th><th>HDF Cl/Cd/F%</th><th>LD Cl/Cd/F%</th><th>DRS strategy</th><th style="text-align:right">Lap</th><th style="text-align:right">vs prev</th></tr></thead>
      <tbody></tbody>
    </table>
    <div class="lsfoot">Quick point-mass model tuned to the MATLAB workbench's locked-HDF laps (autocross 41.3 s, endurance 126.6 s).
      Research estimate: trust the differences between runs more than the absolute time. Click a past run to load its values.</div>`;
  $("lsRun").onclick = run;
  $("lsMode").onclick = e => { const b = e.target.closest("button"); if (b) { setMode(b.dataset.m); run(); } };
  $("lsMatlab").onclick = startMatlab;
  $("lsReset").onclick = () => { fill(L.info.defaults); derived(); };
  $("lsTrack").onchange = () => { renderMatlab(); run(); };
  for (const el of [...root.querySelectorAll("input"), $("lsThr"), $("lsBrk"), $("lsStr")]) {
    el.addEventListener("keydown", e => { if (e.key === "Enter") run(); });
    el.addEventListener("input", () => { el.classList.remove("bad"); derived(); });
  }
  $("lsHist").querySelector("tbody").onclick = e => {
    const tr = e.target.closest("tr"); if (!tr) return;
    const r = L.runs[+tr.dataset.i]; if (!r) return;
    fill(r.inputs); $("lsTrack").value = r.track.id; derived(); show(r);
  };
  $("ldSpeed").addEventListener("change", () => run());  // the slider is the lap sim's DRS-open speed too
  window.addEventListener("resize", () => L.cur && chart(L.cur));
}

function setMode(m) {
  L.mode = m === "reactive" ? "reactive" : "zones";
  for (const b of $("lsMode").children) { b.classList.toggle("on", b.dataset.m === L.mode); b.setAttribute("aria-pressed", b.dataset.m === L.mode); }
  $("lsZone").classList.toggle("off", L.mode !== "zones");
}

function fill(d) {
  for (const m of ["hd", "ld"]) for (const [k] of AERO_FIELDS) $(`ls_${m}_${k}`).value = d[m][k];
  const z = d.zones || L.info.defaults.zones;  // runs saved before zones existed: team zone defaults
  for (const [k] of ZONE_FIELDS) $(`lsz_${k}`).value = z[k];
  setMode(d.zones ? "zones" : d.drs_mode || "reactive");  // a run without zone inputs was reactive
  $("lsThr").value = d.triggers.throttle_pct;
  $("lsBrk").value = d.triggers.brake_pct;
  $("lsStr").value = d.triggers.steer_deg;
}

function speedTrigger() {  // the "DRS opens above" slider drives both the replay supervisor and the lap sim
  const sl = $("ldSpeed");
  if (sl.min !== "") return +sl.value;
  return (P.cat && P.cat.ld_entry_kmh_default) || L.info.defaults.triggers.speed_kmh;
}

function read() {
  const num = el => { const v = parseFloat(el.value); const ok = Number.isFinite(v) && (el.min === "" || v >= +el.min) && (el.max === "" || v <= +el.max); el.classList.toggle("bad", !ok); return ok ? v : null; };
  const mode = m => Object.fromEntries(AERO_FIELDS.map(([k]) => [k, num($(`ls_${m}_${k}`))]));
  const req = { track: $("lsTrack").value, hd: mode("hd"), ld: mode("ld"), drs_mode: L.mode,
    triggers: { speed_kmh: speedTrigger(), throttle_pct: num($("lsThr")), brake_pct: num($("lsBrk")), steer_deg: num($("lsStr")) },
    zones: Object.fromEntries(ZONE_FIELDS.map(([k]) => [k, num($(`lsz_${k}`))])) };
  const bad = [req.hd, req.ld, req.triggers, L.mode === "zones" ? req.zones : {}].some(o => Object.values(o).some(v => v == null));
  if (L.mode !== "zones") delete req.zones;
  return bad ? null : req;
}

function derived() {
  const v = id => parseFloat($(id).value);
  const hdA = v("ls_hd_area_m2"), ldA = v("ls_ld_area_m2");
  const clA = [v("ls_hd_cl") * hdA, v("ls_ld_cl") * ldA], cdA = [v("ls_hd_cd") * hdA, v("ls_ld_cd") * ldA];
  const bal = v("ls_ld_front_pct") - v("ls_hd_front_pct"), st = v("lsStr");
  $("lsStrNote").textContent = Number.isFinite(st) ? `road-wheel angle · ≈ ${(st * STEER_RATIO).toFixed(0)}° at the steering wheel` : "";
  if ([...clA, ...cdA, bal].some(x => !Number.isFinite(x))) { $("lsDerived").textContent = ""; return; }
  const pct = (a, b) => `${b <= a ? "−" : "+"}${Math.abs(100 * (b / a - 1)).toFixed(0)}%`;
  $("lsDerived").innerHTML = `LD vs HDF: drag area <b>${pct(cdA[0], cdA[1])}</b> · downforce <b>${pct(clA[0], clA[1])}</b> · ` +
    `balance <b>${bal >= 0 ? "+" : "−"}${Math.abs(bal).toFixed(1)} pts</b> ${bal >= 0 ? "forward" : "rearward"} · L/D ${(clA[0] / cdA[0]).toFixed(2)} → ${(clA[1] / cdA[1]).toFixed(2)}`;
}

async function run() {
  const req = read();
  if (!req) { msg("Fix the boxes outlined in red first.", "err"); return; }
  if (L.busy) return;
  L.busy = true; $("lsRun").disabled = true; msg("Running…");
  try {
    const r = await fetch("/api/lapsim", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(req) });
    if (!r.ok) throw new Error(await r.text());
    const res = await r.json();
    res.when = new Date().toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit" });
    const prev = L.runs.find(p => p.track.id === res.track.id);
    res.prev_lap_s = prev ? prev.lap_time_s : null;
    res.prev_trace = prev ? prev.trace : null;
    res.n = (L.runs[0]?.n || 0) + 1;
    L.runs.unshift(res);
    L.runs = L.runs.slice(0, 12);
    try { localStorage.setItem("lapsimRuns", JSON.stringify(L.runs.map(({ prev_trace, ...k }) => k))); } catch { /* storage full: history just won't persist */ }
    show(res);
  } catch (e) {
    msg(`Lap sim failed: ${e.message}`, "err");
  } finally {
    L.busy = false; $("lsRun").disabled = false;
  }
}

function msg(text, cls = "") { const m = $("lsMsg"); m.textContent = text; m.className = "lsmsg " + cls; }

function show(res) {
  L.cur = res;
  $("lsLap").innerHTML = `${res.lap_time_s.toFixed(3)}<small>s</small>`;
  const d = [];
  const cls = v => v < -0.0005 ? "faster" : v > 0.0005 ? "slower" : "";
  if (res.prev_lap_s != null) { const x = res.lap_time_s - res.prev_lap_s; d.push(`<span>vs previous run <b class="${cls(x)}">${signed(x)} s</b></span>`); }
  d.push(`<span>${res.drs_mode === "zones" ? "Zones" : "Reactive"} gain vs locked HDF <b class="${cls(-res.drs_gain_s)}">${signed(-res.drs_gain_s)} s</b></span>`);
  if (res.reactive_gain_s != null) {
    const x = res.drs_gain_s - res.reactive_gain_s;
    d.push(`<span title="The same car with only the reactive thresholds (the old strategy, now the backup)">reactive only <b>${signed(-res.reactive_gain_s)} s</b> · zones ${x >= 0 ? "faster" : "slower"} by <b class="${cls(-x)}">${Math.abs(x).toFixed(3)} s</b></span>`);
  }
  d.push(`<span>locked HDF <b>${res.locked_hd_lap_time_s.toFixed(3)} s</b></span>`);
  d.push(`<span>DRS fully open <b>${res.ld_time_pct.toFixed(0)}%</b> of the lap · opened <b>${res.ld_openings}</b>×` +
    (res.ld_aborted ? ` <span title="Started opening, then an immediate-HDF condition (cornering, braking, steering, lift) sent it back before it got there">(+${res.ld_aborted} cut short)</span>` : "") + `</span>`);
  d.push(`<span>top speed <b>${res.max_speed_kmh.toFixed(0)} km/h</b></span>`);
  $("lsDeltas").innerHTML = d.join("");
  const note = `${res.track.name} · ${res.track.length_m} m · ${strategy(res.inputs, res.zones)} · run #${res.n} at ${res.when}`;
  if (!res.converged) msg(`Not fully settled: the DRS pattern flips between passes somewhere a gate sits right at its threshold (lap times within ${(res.unsettled_spread_s * 1000).toFixed(0)} ms; the slower one is shown). ${note}`, "warn");
  else msg(note);
  chart(res);
  history();
  renderMatlab();
}

function strategy(inp, zones) {
  const t = inp.triggers, z = inp.zones;
  const react = `DRS opens above ${t.speed_kmh.toFixed(0)} km/h, throttle ≥ ${t.throttle_pct}%, brake ≤ ${t.brake_pct}%, steering ≤ ${t.steer_deg}°`;
  if (!z) return `reactive only: ${react}`;
  return `${zones ? zones.length + " " : ""}DRS zones (straights < ${z.map_max_lat_g} g, ≥ ${z.min_len_s} s; open above ${z.speed_kmh} km/h, throttle ≥ ${z.throttle_pct}%, < ${z.ay_g} g)`;
}

function chart(res) {
  const [g, w, h] = canvasCtx($("lsChart"));
  const tr = res.trace, left = 34, right = 8, zb = res.zones ? 6 : 0, band = 9 + zb, top = band + 8, bottom = 16;
  const mat = matMatches(res) ? L.mat.result.trace : null;
  const series = [tr.v_kmh, tr.v_hd_kmh, res.prev_trace?.v_kmh, mat?.v_kmh].filter(Boolean);
  const vmax = Math.max(40, Math.ceil(Math.max(...series.flat()) / 20) * 20), s0 = tr.s[0], s1 = tr.s[tr.s.length - 1];
  const x = s => left + (s - s0) / (s1 - s0) * (w - left - right), y = v => top + (1 - v / vmax) * (h - top - bottom);
  g.font = "10px sans-serif"; g.fillStyle = "#5f6d7f"; g.strokeStyle = "#1c2631"; g.lineWidth = 1;
  for (let v = 0; v <= vmax; v += 20) { g.beginPath(); g.moveTo(left, y(v)); g.lineTo(w - right, y(v)); g.stroke(); g.fillText(v, 6, y(v) + 3); }
  g.fillText(`${Math.round(s1 - s0)} m`, w - right - 34, h - 4);
  // DRS band: flap position along the lap (green = LD)
  for (let i = 0; i < tr.s.length - 1; i++) {
    const f = tr.ld[i];
    g.fillStyle = f > 0.02 ? `rgba(60,207,122,${0.25 + 0.75 * f})` : "rgba(61,139,253,.35)";
    g.fillRect(x(tr.s[i]), zb, Math.max(1, x(tr.s[i + 1]) - x(tr.s[i])) + 0.5, band - zb);
  }
  if (res.zones) {  // zone map along the lap, above the flap band
    g.fillStyle = "rgba(47,191,113,.9)";
    for (const [a, b] of res.zones) g.fillRect(x(a), 0, Math.max(2, x(b) - x(a)), zb - 2);
    g.fillStyle = "#5f6d7f"; g.fillText("zones", 2, zb + 1);
  }
  const line = (s, v, color, dash = [], width = 1.6) => {
    g.strokeStyle = color; g.lineWidth = width; g.setLineDash(dash); g.beginPath();
    v.forEach((vi, i) => i ? g.lineTo(x(s[i]), y(vi)) : g.moveTo(x(s[i]), y(vi))); g.stroke(); g.setLineDash([]);
  };
  line(tr.s, tr.v_hd_kmh, css("--s-hdf"), [], 1.4);
  if (res.prev_trace) line(res.prev_trace.s, res.prev_trace.v_kmh, "#8b98a9", [4, 4], 1.2);
  if (mat) line(mat.s, mat.v_kmh, css("--sw"), [6, 3], 1.4);
  line(tr.s, tr.v_kmh, "#e6edf3", [], 1.8);
  const legend = [["#e6edf3", "this run (km/h)"], [css("--s-hdf"), "locked HDF"]];
  if (res.prev_trace) legend.push(["#8b98a9", "previous run"]);
  if (mat) legend.push([css("--sw"), "MATLAB"]);
  let lx = left + 6;
  for (const [c, t] of legend) { g.fillStyle = c; g.fillRect(lx, top + 6, 10, 3); g.fillStyle = "#c9d3de"; g.fillText(t, lx + 14, top + 11); lx += g.measureText(t).width + 30; }
}

function history() {
  const tb = $("lsHist").querySelector("tbody");
  $("lsHist").hidden = L.runs.length < 1;
  const a = m => `${m.cl}/${m.cd}/${m.front_pct}`;
  tb.innerHTML = L.runs.map((r, i) => {
    const t = r.inputs.triggers, z = r.inputs.zones, dv = r.prev_lap_s == null ? "" : signed(r.lap_time_s - r.prev_lap_s);
    return `<tr data-i="${i}" class="${r === L.cur ? "cur" : ""}" title="Click to load these values">
      <td>${r.n}</td><td>${r.track.id}</td><td>${a(r.inputs.hd)}</td><td>${a(r.inputs.ld)}</td>
      <td class="strat">${z ? `zones ${r.zones ? r.zones.length : ""} · &lt;${z.map_max_lat_g} g · ≥${z.min_len_s} s · ≥${z.speed_kmh} km/h` : `reactive ≥${t.speed_kmh.toFixed(0)} km/h · ${t.throttle_pct}% · ${t.brake_pct}% · ${t.steer_deg}°`}</td>
      <td class="num">${r.lap_time_s.toFixed(3)}${r.converged ? "" : "*"}</td><td class="num">${dv}</td></tr>`;
  }).join("");
}

/* ---------- MATLAB check ---------- */
const sameInputs = (a, b) => !!a && !!b && ["hd", "ld", "triggers", "zones"].every(k =>
  !a[k] || !b[k] ? !a[k] === !b[k] : Object.keys(a[k]).every(f => Math.abs(a[k][f] - b[k][f]) < 1e-9));
const matMatches = res => !!(L.mat && L.mat.status === "done" && res && L.mat.result.track === res.track.id && sameInputs(L.mat.inputs, res.inputs));

async function startMatlab() {
  const req = read();
  if (!req) { msg("Fix the boxes outlined in red first.", "err"); return; }
  const r = await fetch("/api/lapsim/matlab", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(req) });
  if (!r.ok) { L.mat = { status: "error", error: await r.text(), available: true }; renderMatlab(); return; }
  L.mat = await r.json();
  renderMatlab(); pollMatlab();
}

function pollMatlab() {
  clearTimeout(L.matTimer);
  L.matTimer = setTimeout(async () => {
    try {
      const st = await (await fetch("/api/lapsim/matlab")).json();
      L.mat = st;
      renderMatlab();
      if (st.status === "done" && L.cur) chart(L.cur);
      if (st.status === "done" && P.cat) {  // the run was exported to the replay list: refresh it
        try { const c = await (await fetch("/api/pitwall/catalog")).json(); P.cat.matlab_runs = c.matlab_runs; P.cat.matlab_run_labels = c.matlab_run_labels; } catch { /* next reload */ }
      }
      if (st.status === "running") pollMatlab();
    } catch { pollMatlab(); }
  }, 1000);
}

function renderMatlab() {
  const st = L.mat, box = $("lsMat"), btn = $("lsMatlab");
  if (!st) { box.hidden = true; return; }
  const trackOk = (st.tracks || ["autocross", "endurance"]).includes($("lsTrack").value);
  btn.disabled = !st.available || st.status === "running" || !trackOk;
  btn.title = !st.available ? st.reason : !trackOk ? "The MATLAB workbench only has the autocross and endurance tracks" : "Run the same inputs on the MATLAB DRS workbench (slow, this computer only)";
  if (st.status === "idle") { box.hidden = true; return; }
  box.hidden = false;
  if (st.status === "running") { box.innerHTML = `MATLAB workbench running on <b>${st.track}</b>${st.inputs && st.inputs.zones ? " (DRS zones: reference lap, zone map, then the active lap)" : ""}… <b>${Math.round(st.elapsed_s || 0)} s</b> (usually a minute or more)`; return; }
  if (st.status === "error") { box.innerHTML = `<span class="err">MATLAB check failed:</span> ${st.error}`; return; }
  const r = st.result, py = L.runs.find(p => p.track.id === r.track && sameInputs(st.inputs, p.inputs));
  const t = st.inputs && st.inputs.triggers, same = matMatches(L.cur);
  box.innerHTML = `MATLAB workbench, <b>${r.track}</b>: lap <b>${r.lap_time_s.toFixed(3)} s</b> · locked HDF <b>${r.locked_hd_lap_time_s.toFixed(3)} s</b> · ` +
    `${r.drs_mode === "zones" ? `zones gain (${r.zones ? r.zones.length : "?"} zones)` : "reactive gain"} <b>${signed(-r.drs_gain_s)} s</b>${r.converged ? "" : " (controller coupling not converged)"}` +
    (py ? ` · Python said <b>${py.lap_time_s.toFixed(3)} s</b> (gain ${signed(-py.drs_gain_s)} s)` : "") +
    (same ? "" : ` · <span class="warn">for different inputs than the run shown${st.inputs ? ` (${strategy(st.inputs, r.zones)})` : ""}, so it isn't on the chart</span>`) +
    ` · took ${Math.round(r.run_s)} s · files in <code>${st.out_dir}</code>` +
    (r.replay_run ? `<br>Watch it: <b>Connection → MATLAB sim →</b> <code>${r.replay_run}</code>, then ▶ Start.` : "") +
    (r.replay_error ? `<br><span class="err">Not added to the replay list: ${r.replay_error}</span>` : "");
}

async function init() {
  try {
    L.info = await (await fetch("/api/lapsim/info")).json();
  } catch { $("lapsim").innerHTML = `<div class="lsmsg err">Lap sim unavailable: restart the dashboard server.</div>`; return; }
  build();
  $("lsTrack").innerHTML = L.info.tracks.map(t => `<option value="${t.id}">${t.name} · ${t.length_m} m</option>`).join("");
  const last = L.runs[0];
  // zones are the primary strategy: start from the last run only if it already used zones
  fill(last && last.inputs.zones ? last.inputs : L.info.defaults);
  if (last && L.info.tracks.some(t => t.id === last.track.id)) $("lsTrack").value = last.track.id;
  derived();
  L.mat = L.info.matlab;
  renderMatlab();
  if (L.mat.status === "running") pollMatlab();
  if (last && last.inputs.zones) { show(last); return; }
  // First run: wait (up to ~5 s) for the pit wall to load the slider's DRS-open speed.
  for (let i = 0; i < 50 && $("ldSpeed").min === "" && !(P.cat && P.cat.ld_entry_kmh_default); i++) await new Promise(r => setTimeout(r, 100));
  run();
}
init();
})();
