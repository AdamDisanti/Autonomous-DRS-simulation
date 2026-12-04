/* ======================================================================
   Aero elements tab: front-left, front-right and rear wing linkages (aeroviz.js panels).

   Geometry is traced from the FW3 (front) and RW2 (rear) concept sketches, NOT CAD
   (config/aero_linkages_example_only.json, solved in sim/active_aero_sim/linkage.py).

   Where the motion comes from:
     * pit wall replay playing (or a live ESP32 link)  -> the ESP32's output sensor readings
     * else the DRS simulator running (not paused)      -> the simulator's plant (ground truth)
     * else nothing running                             -> by hand: drag any element along its path
   Hand moves only change this drawing. Nothing is sent to either simulator.

   Loaded after the main script in index.html, so it uses its helpers:
   $, css, control, post, PRESETS, FAULT_LABELS, STATES, WHY, STATUS_COLOR, syncHeader.
   ====================================================================== */
const A = { built: false, building: false, panels: {}, extras: {}, s: null, pit: null, t: 0, source: null, chans: "" };

function actBuildShell() {
  const root = $("viewAct");
  root.innerHTML = `
    <section class="card act-top">
      <div class="act-src"><span class="lamp" id="actLamp"><i></i><span id="actSrc">—</span></span>
        <span class="act-state"><span class="dot" id="actDot"></span><b id="actState"></b><span id="actWhy" class="muted"></span></span></div>
      <div class="act-btns" id="actLiveBtns">
        <button class="mini" id="actStop" title="Pause the DRS simulator (and the pit wall replay) so you can move the elements by hand">❚❚ Pause simulations to move by hand</button>
      </div>
      <div class="act-btns" id="actHandBtns" hidden>
        <button class="mini" id="actAllHdf">All → HDF</button><button class="mini" id="actAllLd">All → LD</button>
        <button class="mini" id="actResume" title="Resume the DRS simulator">▶ Resume DRS simulator</button>
      </div>
      <span class="badge" title="config/aero_linkages_example_only.json">TRACED FROM CONCEPT SKETCHES · NOT CAD</span>
    </section>
    <div class="act-grid" id="actGrid"></div>
    <section class="card act-sim" id="actSimTools" hidden>
      <h2>DRS simulator inputs <span>manual drive presets · fault reset</span></h2>
      <div class="act-btns" id="actPresets"></div>
      <div class="act-btns"><button class="mini" id="actReset">Fault reset</button><button class="mini" id="actClear">Clear all faults</button></div>
    </section>
    <p class="act-note muted">Side view, nose to the left. <b>Red</b>: moving elements (servo-driven FA3 in amber);
      <b>teal</b>: couplers; dashed grey: each element's path of motion; <b>dashed teal outline</b>: commanded position.
      Live from the DRS simulator the solid elements are the plant's true position (simulation ground truth); live from the
      pit wall they are the ESP32's output sensor reading, and they disappear when there is no reading.
      With both simulations stopped, grab any red element, coupler or the bellcrank and drag it along its path.
      The motor/servo turns evenly from HDF to LD; the linkage sets every flap angle from it.</p>`;
  for (const [name, v] of Object.entries(PRESETS)) {
    const b = document.createElement("button");
    b.className = "mini"; b.textContent = name; b.title = "Manual drive mode only";
    b.onclick = () => control({ vehicle: v });
    $("actPresets").appendChild(b);
  }
  $("actReset").onclick = () => control({ fault_reset: true });
  $("actClear").onclick = () => control({ clear_injections: true });
  $("actStop").onclick = async () => {
    await post("/api/playback", { paused: true });
    if (A.pit && A.pit.running && A.pit.started) {
      await fetch("/api/pitwall/control", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ paused: true }) });
    }
    pollAct();
  };
  $("actResume").onclick = () => post("/api/playback", { paused: false }).then(pollAct);
  $("actAllHdf").onclick = () => Object.values(A.panels).forEach(p => p.setHand(0));
  $("actAllLd").onclick = () => Object.values(A.panels).forEach(p => p.setHand(1));
}

async function actBuildPanels(channels) {
  A.building = true;
  try {
    const { panels } = await avBuildPanels($("actGrid"), channels);
    A.panels = panels; A.extras = {};
    for (const [ch, p] of Object.entries(panels)) {  // per-channel details and fault buttons under each drawing
      const info = document.createElement("div");
      info.className = "act-info";
      p.root.appendChild(info);
      const fl = document.createElement("div");
      fl.className = "act-faults";
      p.root.appendChild(fl);
      A.extras[ch] = { info, fl, built: false };
    }
    A.chans = channels.join(",");
    A.built = true;
  } finally { A.building = false; }
}

const actFmt = v => (v === null || v === undefined ? "—" : v.toFixed(1) + "°");

function actFaultButtons(ch, x) {
  if (x.built) return;
  for (const f of Object.keys(ch.faults)) {
    const b = document.createElement("button");
    b.className = "mini"; b.textContent = FAULT_LABELS[f] || f; b.dataset.fault = f;
    b.onclick = () => control({ channels: { [ch.channel]: { [f]: !A.s.channels.find(c => c.channel === ch.channel).faults[f] } } });
    x.fl.appendChild(b);
  }
  x.built = true;
}

function actStatus(status) {
  return status ? { text: status.replace(/_/g, " "), color: css(STATUS_COLOR[status] || "--muted") } : null;
}

function renderAct() {
  const s = A.s, pit = A.pit;
  const pitLive = !!(pit && pit.running), simLive = !!(s && !s.paused);
  const source = pitLive ? "pit" : simLive ? "sim" : "hand";
  A.source = source;
  const lamp = $("actLamp");
  lamp.className = "lamp " + (source === "hand" ? "" : "live");
  $("actSrc").textContent = source === "pit" ? `LIVE · pit wall ${pit.kind === "matlab" ? "MATLAB replay" : pit.kind === "mock" ? "MoTeC replay" : "ESP32 link"}`
    : source === "sim" ? "LIVE · DRS simulator" : "BY HAND · drag any element";
  $("actLiveBtns").hidden = source === "hand";
  $("actHandBtns").hidden = source !== "hand";
  $("actSimTools").hidden = source !== "sim";
  const drs = source === "pit" ? pit.drs : source === "sim" ? s : null;
  const st = drs ? (STATES[drs.state] || { short: drs.state || "—", color: "--muted" }) : null;
  $("actDot").style.display = st ? "" : "none";
  if (st) $("actDot").style.background = css(st.color);
  $("actState").textContent = st ? st.short : "";
  $("actWhy").textContent = drs ? (WHY[drs.reason] || drs.reason || "") : "Nothing is sent to the simulators.";

  for (const ch of s.channels) {
    const p = A.panels[ch.channel], x = A.extras[ch.channel];
    if (!p) continue;
    const hdf = ch.hdf_position_deg, ld = ch.ld_position_deg;
    if (source === "hand") {
      p.setHand();
      x.info.innerHTML = "";
      x.fl.hidden = true;
      continue;
    }
    if (source === "sim") {
      p.setLive(avFrac(ch.true_deg, hdf, ld), avFrac(ch.cmd, hdf, ld), actStatus(ch.status));
      x.info.innerHTML = `<div><span>Command</span><b>${actFmt(ch.cmd)}</b></div>
        <div><span>Output sensor</span><b>${ch.sensor === null ? '<i class="bad">failed</i>' : actFmt(ch.sensor)}</b></div>
        <div><span>True (sim)</span><b>${actFmt(ch.true_deg)}</b></div>
        <div><span>Limit switches</span><b>${ch.ls_hdf ? "HDF" : ""}${ch.ls_ld ? "LD" : ""}${!ch.ls_hdf && !ch.ls_ld ? "none" : ""}${ch.ls_fault && ch.ls_fault !== "OK" ? ` <i class="bad">${ch.ls_fault.replace(/_/g, " ").toLowerCase()}</i>` : ""}</b></div>`;
      actFaultButtons(ch, x);
      x.fl.hidden = false;
      x.fl.querySelectorAll("button").forEach(b => b.classList.toggle("on", !!ch.faults[b.dataset.fault]));
    } else {
      const i = s.channels.indexOf(ch);
      const c = pit.drs && pit.drs.channels.find(c => c.name === ch.channel);
      const ph = pit.aero.hdf_position_deg[i], pl = pit.aero.ld_position_deg[i];
      p.setLive(c ? avFrac(c.sensor, ph, pl) : null, c ? avFrac(c.cmd, ph, pl) : null, c ? actStatus(c.status) : { text: "no data", color: css("--muted") });
      x.info.innerHTML = c ? `<div><span>Command</span><b>${actFmt(c.cmd)}</b></div>
        <div><span>Output sensor</span><b>${c.sensor === null ? '<i class="bad">no reading</i>' : actFmt(c.sensor)}</b></div>
        <div><span>Limit switches</span><b>${c.ls_hdf ? "HDF" : ""}${c.ls_ld ? "LD" : ""}${!c.ls_hdf && !c.ls_ld ? "none" : ""}</b></div>` : "";
      x.fl.hidden = true;
    }
  }
}

async function pollAct() {
  try {
    const [s, pit] = await Promise.all([fetch("/api/actuators").then(r => r.json()),
      fetch("/api/pitwall/aero").then(r => r.json()).catch(() => null)]);
    if (!$("actGrid")) actBuildShell();
    const chans = s.channels.map(c => c.channel).join(",");
    if ((!A.built || chans !== A.chans || s.t_ms < A.t) && !A.building) {  // rebuild after Restart (channel count may change)
      if (s.t_ms < A.t) await avLoadGeometry(true);
      await actBuildPanels(s.channels.map(c => c.channel));
    }
    if (!A.built) return;
    A.s = s; A.pit = pit; A.t = s.t_ms;
    syncHeader(s);
    renderAct();
  } catch (e) { console.warn(e); }
}
