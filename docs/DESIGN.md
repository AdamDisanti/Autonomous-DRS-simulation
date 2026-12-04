# KR27 Active Aero: dashboard design system

How the DRS workbench dashboard (`sim/dashboard/`) looks, and the rules for adding to it. The system lives in
**`sim/dashboard/theme.css`**, loaded last so it restyles every page without changing markup or element ids.

The purpose of the app decides the design. It is an engineering tool for optimising DRS configuration and
state switching, by watching faults, signal flow, actuation, linkages and vehicle data side by side. It is
dense, calm and precise, and colour means something. Reference for system and density: a dark, data-dense
engineering tool (Linear's surface ladder and hairlines, via the `awesome-design-md` library). Its identity
(name, mark, content) is ours.

## Tokens

| Role | Token | Value | Use |
|---|---|---|---|
| Canvas | `--canvas` | `#0a0b0d` | page, plot grounds |
| Surfaces | `--surface-1` … `--surface-4` | `#101215` → `#22272d` | card → inset tile → hover → selected |
| Hairlines | `--hairline`, `--hairline-strong` | `#22262c`, `#2f343c` | every border; strong for controls |
| Ink | `--ink`, `--ink-2`, `--ink-3`, `--ink-4` | `#eceef1` → `#5c6470` | text, secondary, labels, footnotes |
| Accent | `--accent` | `#33b6e0` | chrome only: current page, primary action, focus, live data |
| Meaning | `--good` `--warn` `--bad` | green / amber / red | status only |
| States | `--s-hdf` `--s-ld` `--s-wait` `--s-inh` `--s-fb` `--s-init` `--s-service` `--s-var` | blue, green, amber, orange, red, grey, violet, teal | supervisor states, everywhere the same |

Older names (`--bg`, `--panel`, `--panel2`, `--line`, `--muted`, `--teal`) are aliases of these, so existing code
keeps working. New code uses the new names.

- **Type:** system UI sans (`--font`: Inter / SF Pro / Segoe UI) at 13.5 px, and `--mono` for clocks, logs and
  IDs. Numbers are always `tabular-nums`. Weights stay at 400 / 500 / 600; 650 only for a state name; never 800.
- **Shape:** 4 px spacing grid; radius 4 (tags), 6 (small controls), 8 (controls, tiles), 10 (cards).

## Rules

1. **One card, one tile, one button family.** A card is `surface-1` with a hairline and a 10 px radius, with a
   13.5 px / 600 sentence-case title and quiet meta on the right. Inside it, tiles are `surface-2` with a hairline
   and 8 px radius, never nested deeper.
2. **Labels are sentence case, 12 px, `--ink-3`.** No uppercase tracking.
3. **Colour has meaning.** State colours appear only where they show that state. The accent is never a status.
   Warnings are amber, faults red, and nothing else is.
4. **Depth comes from surfaces and hairlines,** not shadows or gradients. The car diagram is the one exception:
   a faint ground glow.
5. **Simulation honesty is visible.** Synthetic values carry the amber "Synthetic values" / "Simulation build"
   tag. Estimates and placeholders keep their tags (`estimate`, `synthetic`, `matlab`,
   `TRACED FROM CONCEPT SKETCHES · NOT CAD`).
6. **App shell:**
   - A left rail holds the pages; it collapses to icons, and the choice is saved.
   - A sticky top bar holds the page title and one-line purpose, that page's controls (`.simonly`, `.pitonly`),
     the supervisor status chip, and the clock.
   - Pages never add a second header.
7. **Accessibility:** visible `:focus-visible` rings, an `aria-label` on every icon-only control, a skip link, a live
   status region, and `prefers-reduced-motion` respected.

## Adding a page or card

- Add the page with a rail button (`data-tab`, icon, label, `aria-label`), a `<main id="view…">` inside
  `.shell`, an entry in `PAGES` (title + purpose line), and a poll function in `setTab`.
- Give a pit wall card `class="card p-<key>"`. `pitlayout.js` turns it into a movable, collapsible card listed
  in the View panel.
- Build from the tokens. If you write a raw hex value, it should be a data-series colour in a chart, nothing
  else.

## Real CAD later (planned)

Once the car, linkage and aero-element CAD is final, the drawings move to the real geometry:

1. Export each assembly from the STEP files to glTF (`.glb`), with one node per moving body (flaps, horns,
   bellcrank, servo / motor output). FreeCAD or CAD Exchanger can do this. Keep the pivot of each body at its
   real hinge axis.
2. Replace the traced pivots in `config/aero_linkages_example_only.json` with the CAD pivots, lengths and angles.
   `linkage.py` keeps solving the motion, so the animation stays driven by the same kinematics and live data.
3. Render the `.glb` in the Aero elements page and the pit wall card. `three.js` would be vendored locally,
   since the track has no internet. Rotate each body node by the solved angle; the 2-D linkage view stays as the
   fallback and for reports.

Nothing in this plan changes the data contracts: `/api/aero/geometry` and the live channel data stay the source
of truth. The 3-D view is only a different way to draw them.
