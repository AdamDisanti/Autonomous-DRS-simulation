/* ======================================================================
   Pit wall layout: every pit wall section is a card you can show/hide, collapse, drag to a new
   place and resize, on a 12-column grid that packs cards tightly. Saved per browser (localStorage).

   * Left panel ("View"): tick which cards are shown; collapse/expand all; reset. The panel itself
     collapses to a thin rail.
   * Card header: drag it to move the card (other cards make room, snapping to the grid);
     ▾ collapses the card to its header.
   * Bottom-right corner: drag to snap the width (1-12 columns) and height (8 px rows).
     Double-click it to go back to automatic height.

   The cards are the <section class="card p-…"> elements inside <main id="viewPit"> in index.html;
   this file only rearranges them, so the pit wall's own code keeps finding its elements by id.
   Top-level names are prefixed `pl`.
   ====================================================================== */
const PL = {
  key: "pit.layout.v1", rowPx: 8, gapPx: 14, cols: 12,
  // default order and widths (columns of 12); anything not listed goes at the end, full width
  defaults: [["link", 12], ["drive", 8], ["alerts", 4], ["engine", 7], ["tires", 5], ["drs", 5], ["map", 4], ["gg", 3],
    ["aero", 12], ["chart", 8], ["inject", 4], ["chan", 12]],
  cards: {}, state: null, drag: null, ro: null,
};

function plDefaultState() {
  return { order: PL.defaults.map(d => d[0]), items: Object.fromEntries(PL.defaults.map(([k, w]) => [k, { w, h: null, hidden: false, collapsed: false }])), side: false };
}

function plLoad() {
  let st = null;
  try { st = JSON.parse(localStorage.getItem(PL.key) || "null"); } catch (e) { st = null; }
  const def = plDefaultState();
  if (!st || !Array.isArray(st.order) || typeof st.items !== "object") return def;
  for (const k of def.order) {  // cards added since the layout was saved: show them in their default place
    if (!st.order.includes(k)) st.order.splice(Math.min(def.order.indexOf(k), st.order.length), 0, k);
    st.items[k] = { ...def.items[k], ...(st.items[k] || {}) };
  }
  return st;
}

function plSave() {
  try { localStorage.setItem(PL.key, JSON.stringify(PL.state)); } catch (e) { /* storage blocked: layout lasts this visit */ }
}

function plTitle(card) {
  const h = card.querySelector(":scope > h2");
  return h ? [...h.childNodes].filter(n => n.nodeType === 3).map(n => n.textContent).join("").trim() : card.className;
}

function plInit() {
  const view = $("viewPit");
  if (!view || PL.grid) return;
  PL.state = plLoad();
  const side = document.createElement("aside");
  side.id = "pitSide";
  const grid = document.createElement("div");
  grid.id = "pitGrid";
  const stale = $("staleServer");
  const cards = [...view.querySelectorAll(":scope > section.card")];
  view.prepend(side);
  view.appendChild(grid);
  if (stale) grid.appendChild(stale);
  for (const card of cards) {
    const key = [...card.classList].find(c => /^p-/.test(c)).slice(2);
    card.classList.add("pcard");
    card.dataset.key = key;
    const h2 = card.querySelector(":scope > h2");
    const body = document.createElement("div");
    body.className = "pbody";
    while (h2.nextSibling) body.appendChild(h2.nextSibling);
    card.appendChild(body);
    h2.classList.add("phead");
    h2.title = "Drag to move this card";
    const col = document.createElement("button");
    col.className = "pcol"; col.type = "button"; col.title = "Collapse / expand";
    col.textContent = "▾";
    col.onclick = () => plSet(key, { collapsed: !PL.state.items[key].collapsed });
    h2.prepend(col);
    const hide = document.createElement("button");
    hide.className = "phide"; hide.type = "button"; hide.title = "Hide this card (bring it back from the View panel)";
    hide.textContent = "✕";
    hide.onclick = () => plSet(key, { hidden: true });
    h2.appendChild(hide);
    const rz = document.createElement("div");
    rz.className = "presize"; rz.title = "Drag to resize (snaps to the grid). Double-click: automatic height.";
    card.appendChild(rz);
    h2.addEventListener("pointerdown", e => plDragStart(e, card));
    rz.addEventListener("pointerdown", e => plResizeStart(e, card));
    rz.addEventListener("dblclick", () => plSet(key, { h: null }));
    PL.cards[key] = { card, title: plTitle(card) };
    if (!PL.state.items[key]) { PL.state.items[key] = { w: 12, h: null, hidden: false, collapsed: false }; PL.state.order.push(key); }
  }
  PL.state.order = PL.state.order.filter(k => PL.cards[k]);
  PL.grid = grid; PL.side = side;
  PL.ro = new ResizeObserver(entries => { for (const en of entries) plFitRows(en.target); });
  for (const { card } of Object.values(PL.cards)) PL.ro.observe(card);
  plBuildSide();
  plApply();
}

function plBuildSide() {
  const s = PL.side;
  s.innerHTML = `
    <div class="pside-head"><button class="pside-tog" id="plTog" type="button" title="Collapse / expand this panel">«</button><b>View</b></div>
    <div class="pside-body">
      <div class="pside-k">Cards on the pit wall</div>
      <div id="plList"></div>
      <div class="pside-btns">
        <button type="button" id="plAll">Show all</button>
        <button type="button" id="plCollapse">Collapse all</button>
        <button type="button" id="plExpand">Expand all</button>
        <button type="button" id="plReset" title="Default cards, order and sizes">Reset layout</button>
      </div>
      <p class="pside-tip">Drag a card by its title bar to move it. Drag its bottom-right corner to resize; double-click the corner for automatic height.</p>
    </div>
    <button class="pside-rail" id="plRail" type="button" title="Show the View panel"><span>☰</span><em>View</em></button>`;
  $("plTog").onclick = () => { PL.state.side = true; plSave(); plApply(); };
  $("plRail").onclick = () => { PL.state.side = false; plSave(); plApply(); };
  $("plAll").onclick = () => { for (const k of PL.state.order) PL.state.items[k].hidden = false; plSave(); plApply(); };
  $("plCollapse").onclick = () => { for (const k of PL.state.order) PL.state.items[k].collapsed = true; plSave(); plApply(); };
  $("plExpand").onclick = () => { for (const k of PL.state.order) PL.state.items[k].collapsed = false; plSave(); plApply(); };
  $("plReset").onclick = () => { const side = PL.state.side; PL.state = plDefaultState(); PL.state.side = side; plSave(); plApply(); };
  const list = $("plList");
  for (const k of PL.state.order) {
    const row = document.createElement("label");
    row.className = "pside-item"; row.dataset.key = k;
    row.innerHTML = `<input type="checkbox"><span>${PL.cards[k].title}</span><i title="collapsed">▸</i>`;
    row.querySelector("input").onchange = e => plSet(k, { hidden: !e.target.checked });
    list.appendChild(row);
  }
}

function plSet(key, patch) {
  Object.assign(PL.state.items[key], patch);
  plSave();
  plApply();
}

function plApply() {
  const st = PL.state;
  $("viewPit").classList.toggle("side-collapsed", !!st.side);
  for (const k of st.order) PL.grid.appendChild(PL.cards[k].card);  // DOM order = grid order
  for (const [k, { card }] of Object.entries(PL.cards)) {
    const it = st.items[k];
    card.hidden = !!it.hidden;
    card.classList.toggle("collapsed", !!it.collapsed);
    card.classList.toggle("fixedh", !!it.h && !it.collapsed);
    card.style.gridColumn = `span ${Math.min(Math.max(it.w || 12, 1), PL.cols)}`;
    card.style.height = it.h && !it.collapsed ? it.h + "px" : "";
    card.querySelector(".pcol").textContent = it.collapsed ? "▸" : "▾";
    plFitRows(card);
  }
  // keep the side list in the same order as the grid
  const list = $("plList");
  for (const k of st.order) {
    const row = list.querySelector(`[data-key="${k}"]`);
    list.appendChild(row);
    row.querySelector("input").checked = !st.items[k].hidden;
    row.classList.toggle("off", !!st.items[k].hidden);
    row.classList.toggle("coll", !!st.items[k].collapsed);
  }
  window.dispatchEvent(new Event("resize"));  // canvases redraw at their new size
}

// Each card spans as many 8 px rows as its height needs, so short cards pack under each other.
function plFitRows(card) {
  if (card.hidden) return;
  const h = card.getBoundingClientRect().height;
  const rows = Math.max(1, Math.ceil((h + PL.gapPx) / PL.rowPx));
  if (card.style.gridRowEnd !== `span ${rows}`) card.style.gridRowEnd = `span ${rows}`;
}

function plColWidth() {
  const w = PL.grid.getBoundingClientRect().width;
  return (w - PL.gapPx * (PL.cols - 1)) / PL.cols;
}

// ---------------------------------------------------------------- move
function plDragStart(e, card) {
  if (e.button !== 0 || e.target.closest("button, a, input, select, label, textarea")) return;
  e.preventDefault();
  const chip = document.createElement("div");
  chip.className = "pdrag-chip";
  chip.textContent = PL.cards[card.dataset.key].title;
  document.body.appendChild(chip);
  PL.drag = { card, chip, id: e.pointerId, last: null };
  card.classList.add("pdragging");
  document.body.classList.add("pl-moving");
  plDragMove(e);
  // window listeners, not pointer capture: moving the card in the DOM would drop the capture
  window.addEventListener("pointermove", plDragMove);
  window.addEventListener("pointerup", plDragEnd);
  window.addEventListener("pointercancel", plDragEnd);
}

function plDragMove(e) {
  const d = PL.drag;
  if (!d || e.pointerId !== d.id) return;
  d.chip.style.left = e.clientX + 14 + "px";
  d.chip.style.top = e.clientY + 10 + "px";
  const under = document.elementFromPoint(e.clientX, e.clientY);
  const target = under && under.closest("#pitGrid > .pcard");
  if (!target || target === d.card) return;
  const r = target.getBoundingClientRect();
  // left/top half of the card under the pointer: go before it; right/bottom half: after it
  const before = r.width >= r.height * 1.6 && r.width > PL.grid.getBoundingClientRect().width * 0.6
    ? e.clientY < r.top + r.height / 2 : e.clientX < r.left + r.width / 2;
  const sig = target.dataset.key + (before ? "<" : ">");
  if (sig === d.last) return;
  d.last = sig;
  PL.grid.insertBefore(d.card, before ? target : target.nextSibling);
}

function plDragEnd(e) {
  const d = PL.drag;
  if (!d || e.pointerId !== d.id) return;
  window.removeEventListener("pointermove", plDragMove);
  window.removeEventListener("pointerup", plDragEnd);
  window.removeEventListener("pointercancel", plDragEnd);
  d.chip.remove();
  d.card.classList.remove("pdragging");
  document.body.classList.remove("pl-moving");
  PL.drag = null;
  PL.state.order = [...PL.grid.querySelectorAll(":scope > .pcard")].map(c => c.dataset.key);
  plSave();
  plApply();
}

// ---------------------------------------------------------------- resize
function plResizeStart(e, card) {
  if (e.button !== 0) return;
  e.preventDefault(); e.stopPropagation();
  const rz = e.currentTarget, key = card.dataset.key;
  rz.setPointerCapture(e.pointerId);
  const r = card.getBoundingClientRect();
  const tag = document.createElement("div");
  tag.className = "pdrag-chip";
  document.body.appendChild(tag);
  card.classList.add("presizing");
  const move = ev => {
    const cw = plColWidth();
    const w = Math.min(PL.cols, Math.max(1, Math.round((ev.clientX - r.left + PL.gapPx) / (cw + PL.gapPx))));
    const rows = Math.max(6, Math.round((ev.clientY - r.top + PL.gapPx) / PL.rowPx));
    const h = rows * PL.rowPx - PL.gapPx;
    const it = PL.state.items[key];
    it.w = w; it.h = h; it.collapsed = false;
    card.style.gridColumn = `span ${w}`;
    card.style.height = h + "px";
    card.classList.add("fixedh"); card.classList.remove("collapsed");
    tag.textContent = `${w} / 12 columns · ${h} px`;
    tag.style.left = ev.clientX + 14 + "px"; tag.style.top = ev.clientY + 10 + "px";
  };
  move(e);
  rz.onpointermove = move;
  rz.onpointerup = rz.onpointercancel = () => {
    rz.onpointermove = rz.onpointerup = rz.onpointercancel = null;
    tag.remove();
    card.classList.remove("presizing");
    plSave();
    plApply();
  };
}
