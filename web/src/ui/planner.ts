// Planner tab: transfers to a target body, rendezvous with another ship, course corrections, circularize
// helpers, and per-node flying instructions for trackers. All planning happens on the server; this panel
// mirrors the shared plan state (PlanStateMsg) and sends commands.
import { AXIS_NAMES, type BodyInfo, type BurnTable, type Control, type NodeMsg, type PlanSettings, type PlanSummary, type V3 } from "../protocol";
import { store } from "../store";
import { el, fmtDeg, fmtDist, fmtDuration, fmtEnergy, fmtForce, fmtMass, fmtSpeed, kindsLabel } from "./format";

type NodeView = {
  root: HTMLElement; total: HTMLElement; tIn: HTMLInputElement; dvIns: HTMLInputElement[]; burn: HTMLElement; node: NodeMsg;
};

export class PlannerPanel {
  readonly root = el("div", { class: "panel planner" });
  private targetSel = el("select");
  private altInput = el("input", { type: "number", value: "0", step: "100", min: "0" });
  private objSel = el("select");
  private budgetIn = el("input", { type: "number", step: "10", min: "0", placeholder: "auto" });
  private captureChk = el("input", { type: "checkbox" });
  /** "Thrusters used for planning": one checkbox per thruster kind on the craft. */
  private kindsBox = el("div", { class: "row wrap kinds" });
  private kindsKey = "";
  private controlSel = el("select", { title: "How the burns will be flown. Trackers keep the thrust on prograde/zenith during the whole burn." });
  private leadIn = el("input", { type: "number", value: "60", step: "10", min: "0", title: "Earliest time the first burn may start (seconds from now)" });
  private planeSel = el("select", { title: "Plane of the final orbit at the target" });
  private incIn = el("input", { type: "number", value: "0", step: "1", min: "0", max: "180", title: "Inclination from the reference (°)" });
  private finiteChk = el("input", { type: "checkbox" });
  /** Rendezvous: how far behind the ship to stop, and belt avoidance. */
  private standoffIn = el("input", { type: "number", value: "250", step: "50", min: "0", title: "Stop this far behind the ship (along its direction of travel), then close in by hand" });
  private avoidChk = el("input", { type: "checkbox" });
  private cruiseChk = el("input", { type: "checkbox" });
  private cruiseRow = el("div", { class: "row wrap" });
  private liveTag = el("span", { class: "pill ok", title: "A live ship state feed is connected: the ion cruise is trimmed every few minutes" }, "live");
  private clearIn = el("input", { type: "number", step: "100", min: "0", placeholder: "auto", title: "How far above/below the belt plane counts as clear (the save doesn't record the belt's thickness)" });
  /** Transfer: arrive in one region of the target's belts (sets the Pe altitude and the plane). */
  private regionSel = el("select", { title: "Arrive in one region of a belt: sets the Pe altitude to the region's middle and the final plane to the belt" });
  private regionRow = el("div", { class: "row wrap" });
  /** Orbit change around the current body. */
  private orbitTitle = el("h3", {}, "Orbit change");
  private orbitRegionSel = el("select", { title: "Circular orbit in the middle of a belt region, in the belt's plane" });
  private orbitRegionLbl = el("label", {}, "Belt region ", this.orbitRegionSel);
  private orbitPeIn = el("input", { type: "number", step: "100", min: "0", placeholder: "current", title: "Periapsis altitude (m). Blank: keep the current Pe" });
  private orbitApIn = el("input", { type: "number", step: "100", min: "0", placeholder: "= Pe (circular)", title: "Apoapsis altitude (m). Blank: circular at the Pe altitude" });
  private orbitPlaneSel = el("select", { title: "Plane of the new orbit" });
  private orbitIncIn = el("input", { type: "number", value: "0", step: "1", min: "0", max: "180", title: "Inclination from the reference (°)" });
  private orbitBtn!: HTMLButtonElement;
  private regionsKey = "";
  private bodyOnly: HTMLElement[] = [];
  private shipOnly: HTMLElement[] = [];
  private shipsKey = "";
  private planesKey = "";
  private dvInfo = el("div", { class: "muted small" });
  private status = el("div", { class: "status muted" });
  private planBox = el("div", { class: "plan" });
  private optBox = el("div", { class: "options" });
  private pork = el("canvas", { class: "porkchop" });
  private nodeList = el("div", { class: "nodes" });
  private ca = el("div", { class: "muted" });
  private clockNow = el("span", { class: "muted", title: "Predicted HUD clock (GMT zone + local time) — should match the top of the game screen" });
  private planBtn!: HTMLButtonElement;
  private correctBtn!: HTMLButtonElement;

  constructor() {
    const btn = (label: string, fn: () => void, cls = "") => {
      const b = el("button", { class: cls }, label);
      b.onclick = fn;
      return b;
    };
    this.targetSel.onchange = () => {
      const v = this.targetSel.value;
      if (v.startsWith("s:")) store.cmd({ op: "target", ship: Number(v.slice(2)) });
      else if (v) store.cmd({ op: "target", body: Number(v) });
      else store.cmd({ op: "target" });
    };
    const send = (settings: Partial<PlanSettings>) => store.cmd({ op: "settings", settings });
    this.altInput.onchange = () => send({ alt: this.altInput.value });
    this.planeSel.onchange = () => send({ plane: this.planeSel.value });
    this.incIn.onchange = () => send({ inc: this.incIn.value });
    this.leadIn.onchange = () => send({ lead: this.leadIn.value });
    this.objSel.onchange = () => send({ objective: this.objSel.value as PlanSettings["objective"] });
    this.budgetIn.onchange = () => send({ budget: this.budgetIn.value });
    this.captureChk.onchange = () => send({ capture: this.captureChk.checked });
    this.standoffIn.onchange = () => send({ standoff: this.standoffIn.value });
    this.avoidChk.onchange = () => send({ avoid: this.avoidChk.checked });
    this.clearIn.onchange = () => send({ clear: this.clearIn.value });
    this.cruiseChk.onchange = () => send({ cruise: this.cruiseChk.checked });
    this.regionSel.onchange = () => {
      const b = store.target, v = this.regionSel.value;
      const g = b && regionOf(b, v);
      if (b && g) send({ plane: `belt:${v.split(":")[0]}`, alt: String(Math.round((g.inner + g.outer) / 2 - b.radius)) });
    };
    this.regionRow.append(el("label", {}, "Belt region ", this.regionSel));
    this.orbitPeIn.onchange = () => send({ orbitPe: this.orbitPeIn.value });
    this.orbitApIn.onchange = () => send({ orbitAp: this.orbitApIn.value });
    this.orbitPlaneSel.onchange = () => send({ orbitPlane: this.orbitPlaneSel.value });
    this.orbitIncIn.onchange = () => send({ orbitInc: this.orbitIncIn.value });
    this.orbitRegionSel.onchange = () => {
      const b = store.focusFrame, v = this.orbitRegionSel.value;
      const g = b && regionOf(b, v);
      if (!b || !g) return;
      send({ orbitPe: String(Math.round((g.inner + g.outer) / 2 - b.radius)), orbitAp: "", orbitPlane: `belt:${v.split(":")[0]}`, orbitInc: "0" });
    };
    this.cruiseRow.append(el("label", { title: "Main engines for leaving and arriving (escape, capture, plane change), the ion drive for the long burns in between: accelerate, coast, brake. Best with vector free-aim; the cruise is trimmed after each autosave (or every few minutes with live data)." },
      this.cruiseChk, " ion cruise (main engines near planets)"), this.liveTag);
    this.objSel.append(
      el("option", { value: "minDv" }, "Cheapest (min Δv)"),
      el("option", { value: "fastest" }, "Fastest arrival within budget"));
    this.avoidChk.checked = true;
    this.captureChk.checked = true;
    this.finiteChk.checked = true;
    this.finiteChk.onchange = () => store.cmd({ op: "finite", on: this.finiteChk.checked });
    this.pork.onclick = (ev) => this.pickPorkchop(ev);

    this.controlSel.append(
      el("option", { value: "free" }, "Free aim (hand-flown, no trackers)"),
      el("option", { value: "tracker1" }, "1 tracker: prograde / retrograde only"),
      el("option", { value: "tracker2" }, "2+ trackers: any direction (best engines per burn)"),
      el("option", { value: "vector" }, "Vector free-aim (theoretical: direction held relative to prograde)"));
    this.controlSel.onchange = () => store.cmd({ op: "control", control: this.controlSel.value as Control });
    this.root.append(
      el("div", { class: "row" }, this.clockNow),
      el("h3", {}, "Target"),
      el("div", { class: "row" }, this.targetSel, this.mark(el("label", {}, "Pe alt (m) ", this.altInput), "body"),
        this.mark(el("label", {}, "stop ", this.standoffIn, " m behind"), "ship")),
      el("div", { class: "row wrap adv" }, el("label", {}, "Optimize ", this.objSel),
        el("label", {}, "Δv budget ", this.budgetIn, " m/s"),
        this.mark(el("label", {}, this.captureChk, " include capture"), "body"),
        el("label", { title: "Integrate burns with real thrust and mass loss instead of instantaneous nodes" }, this.finiteChk, " finite burns")),
      this.mark(this.regionRow, "body"),
      el("div", { class: "row wrap" }, el("label", { title: "Rendezvous and orbit changes: route over or under asteroid belts when the direct path would cross one" }, this.avoidChk, " avoid the belt"),
        el("label", { class: "adv" }, "clearance ", this.clearIn, " m")),
      el("div", { class: "row wrap" }, this.mark(el("label", {}, "Final plane ", this.planeSel), "body"), this.mark(el("label", { class: "adv" }, "inclination ", this.incIn, "°"), "body"),
        el("label", { class: "adv" }, "first burn ≥ ", this.leadIn, " s out")),
      el("div", { class: "row wrap" }, el("label", {}, "Flight control ", this.controlSel)),
      this.mark(this.cruiseRow, "body"),
      this.kindsBox,
      this.dvInfo,
      el("div", { class: "row wrap" },
        this.planBtn = btn("Plan transfer", () => store.cmd({ op: "plan" }), "primary"),
        el("span", { title: "Already on the way: re-aim from the current path (keeps the planned arrival), then capture / match" },
          this.correctBtn = btn("Correct course", () => store.cmd({ op: "plan", correction: true }))),
        btn("Circularize @Ap", () => store.cmd({ op: "simple", kind: "cAp" })),
        btn("Circularize @Pe", () => store.cmd({ op: "simple", kind: "cPe" })),
        btn("Raise/lower Ap→alt @Pe", () => store.cmd({ op: "simple", kind: "apAt" }), "adv"),
        btn("+ Node (T+60s)", () => store.cmd({ op: "simple", kind: "add" }), "adv"),
        btn("Clear nodes", () => store.cmd({ op: "clear" })),
        btn("Download plan snapshot", () => this.downloadSnapshot(), "adv")),
      this.orbitTitle,
      el("div", { class: "row wrap" }, this.orbitRegionLbl),
      el("div", { class: "row wrap" }, el("label", {}, "Pe alt (m) ", this.orbitPeIn), el("label", {}, "Ap alt (m) ", this.orbitApIn)),
      el("div", { class: "row wrap" }, el("label", {}, "Plane ", this.orbitPlaneSel), el("label", { class: "adv" }, "inclination ", this.orbitIncIn, "°"),
        this.orbitBtn = btn("Plan orbit change", () => store.cmd({ op: "orbit" }), "primary")),
      this.status,
      this.planBox,
      el("div", { class: "adv" }, this.optBox, this.pork),
      this.ca,
      el("h3", {}, "Maneuver nodes"),
      this.nodeList,
    );
    this.renderTargetKind();
    store.on((w) => {
      if (w === "system") { this.fillTargets(); this.fillPlanes(); this.mirror(); }
      if (w === "tick") { this.fillRegions(); this.fillShips(); this.renderClock(); this.renderKinds(); this.renderNodesThrottled(); }
      if (w === "planState") { this.mirror(); this.renderPlan(); this.renderNodes(); this.renderCa(); }
      if (w === "prediction") this.renderCa();
    });
  }

  private mark(e: HTMLElement, kind: "body" | "ship") {
    (kind === "body" ? this.bodyOnly : this.shipOnly).push(e);
    return e;
  }

  /** Show the inputs that apply to the kind of target picked (body or ship). */
  private renderTargetKind() {
    const ship = store.targetShipUid != null;
    this.bodyOnly.forEach((e) => (e.style.display = ship ? "none" : ""));
    this.shipOnly.forEach((e) => (e.style.display = ship ? "" : "none"));
    this.planBtn.textContent = ship ? "Plan rendezvous" : "Plan transfer";
  }

  /** The target select's value for the shared target. */
  private targetValue() {
    return store.targetShipUid != null ? `s:${store.targetShipUid}` : store.targetBodyUid != null ? String(store.targetBodyUid) : "";
  }

  /** Mirror the shared plan state into the form (fields that have focus are left alone). */
  private mirror() {
    const ps = store.planState;
    if (!ps) return;
    const active = document.activeElement;
    this.fillPlanes();
    this.fillShips(true);
    this.renderTargetKind();
    const setV = (e: HTMLInputElement | HTMLSelectElement, v: string) => { if (e !== active && e.value !== v) e.value = v; };
    const setC = (e: HTMLInputElement, v: boolean) => { if (e !== active && e.checked !== v) e.checked = v; };
    const s = ps.settings;
    setV(this.targetSel, this.targetValue());
    setV(this.altInput, s.alt);
    setV(this.planeSel, s.plane);
    setV(this.incIn, s.inc);
    setV(this.leadIn, s.lead);
    setV(this.objSel, s.objective);
    setV(this.budgetIn, s.budget);
    setC(this.captureChk, s.capture);
    setV(this.standoffIn, s.standoff);
    setC(this.avoidChk, s.avoid);
    setC(this.cruiseChk, s.cruise);
    this.fillRegions();
    setV(this.orbitPeIn, s.orbitPe ?? "");
    setV(this.orbitApIn, s.orbitAp ?? "");
    setV(this.orbitPlaneSel, s.orbitPlane || "keep");
    setV(this.orbitIncIn, s.orbitInc ?? "0");
    setV(this.regionSel, matchRegion(store.target, s.plane, s.alt));
    setV(this.orbitRegionSel, s.orbitAp ? "" : matchRegion(store.focusFrame, s.orbitPlane, s.orbitPe));
    const canCruise = ps.mainKinds.length > 0 && ps.cruiseKinds.length > 0;
    this.cruiseChk.disabled = !canCruise;
    this.cruiseRow.title = canCruise ? "" : "Needs main engines and ion thrusters, both enabled for planning";
    this.liveTag.style.display = ps.live ? "" : "none";
    setV(this.clearIn, s.clear);
    setV(this.controlSel, ps.control);
    setC(this.finiteChk, ps.finiteBurns);
    this.status.textContent = ps.status.text;
    for (const b of [this.planBtn, this.correctBtn, this.orbitBtn]) b.disabled = ps.status.busy;
  }

  private downloadSnapshot() {
    const a = el("a", { href: "plan-snapshot.json", download: `astario-plan-${new Date().toISOString().replace(/[:.]/g, "-")}.json` });
    a.click();
  }

  /** Belt-region choices: the transfer target's, and the current body's (orbit change, with its planes). */
  private fillRegions() {
    const t = store.target, f = store.focusFrame;
    const key = `${t?.uid ?? ""}|${f?.uid ?? ""}|${t?.rings?.length ?? 0}|${f?.rings?.length ?? 0}`;
    if (key === this.regionsKey) return;
    this.regionsKey = key;
    this.regionSel.replaceChildren(el("option", { value: "" }, "—"), ...regionOptions(t));
    this.regionRow.style.display = this.regionSel.options.length > 1 ? "" : "none";
    this.orbitRegionSel.replaceChildren(el("option", { value: "" }, "— custom —"), ...regionOptions(f));
    this.orbitRegionLbl.style.display = this.orbitRegionSel.options.length > 1 ? "" : "none";
    this.orbitTitle.textContent = f ? `Orbit change around ${f.name}` : "Orbit change";
    const rings = f?.rings ?? [];
    this.orbitPlaneSel.replaceChildren(
      el("option", { value: "keep" }, "Keep the current plane"),
      ...rings.map((r, i) => el("option", { value: `belt:${i}` }, `${f!.name} belt${rings.length > 1 ? ` ${i + 1}` : ""} (${fmtDist(r.inner - f!.radius)}–${fmtDist(r.outer - f!.radius)} up)`)),
      el("option", { value: "y" }, "World Y (ecliptic)"));
    const ps = store.planState?.settings;
    if (ps) {
      if ([...this.orbitPlaneSel.options].some((o) => o.value === ps.orbitPlane)) this.orbitPlaneSel.value = ps.orbitPlane;
      this.regionSel.value = matchRegion(t, ps.plane, ps.alt);
      this.orbitRegionSel.value = ps.orbitAp ? "" : matchRegion(f, ps.orbitPlane, ps.orbitPe);
    }
  }

  /** Plane choices for the current target: its asteroid belts (default), world Y, or any. */
  private fillPlanes() {
    const b = store.target;
    const key = `${b?.uid ?? ""}|${(b?.rings ?? []).map((r) => `${r.inner},${r.outer},${r.motionNormal ? 1 : 0}`).join(";")}`;
    if (key === this.planesKey) return;
    this.planesKey = key;
    const rings = b?.rings ?? [];
    this.planeSel.replaceChildren(
      ...rings.map((r, i) => el("option", { value: `belt:${i}` },
        `${b!.name} belt${rings.length > 1 ? ` ${i + 1}` : ""} (${fmtDist(r.inner)}–${fmtDist(r.outer)})${r.motionNormal ? "" : " ⚠ direction unknown"}`)),
      el("option", { value: "y" }, "World Y (ecliptic)"),
      el("option", { value: "any" }, "Any (cheapest)"));
    const want = store.planState?.settings.plane;
    if (want && [...this.planeSel.options].some((o) => o.value === want)) this.planeSel.value = want;
  }

  private renderKinds() {
    const kinds = store.tick?.flight?.kinds ?? [];
    const key = kinds.map((k) => `${k.kind}:${k.enabled ? 1 : 0}:${k.count}`).join(",");
    if (key === this.kindsKey) return;
    this.kindsKey = key;
    // one kind: nothing to choose, unless it was switched off (the switches are kept per save, so
    // they can carry over from another ship); show it so it can be turned back on
    const allOn = kinds.every((k) => k.enabled);
    this.kindsBox.classList.toggle("adv", allOn); // always visible while something is switched off
    if (kinds.length < 2 && allOn) { this.kindsBox.replaceChildren(); return; }
    this.kindsBox.replaceChildren(
      el("span", { class: "muted", title: "Planning (burn times, Δv, main axis) uses only the checked kinds. Switch the other kinds off in game for these burns." }, "Plan with:"),
      ...kinds.map((k) => {
        const cb = el("input", { type: "checkbox" });
        cb.checked = k.enabled;
        cb.onchange = () => store.cmd({ op: "kind", kind: k.kind, enabled: cb.checked });
        return el("label", {}, cb, ` ${k.label} ×${k.count} (${fmtForce(k.force)})`);
      }));
  }

  private fillTargets() {
    this.targetSel.replaceChildren(el("option", { value: "" }, "— select target —"));
    const walk = (b: (typeof store.roots)[0], depth: number) => {
      this.targetSel.append(el("option", { value: String(b.uid) }, `${"  ".repeat(depth)}${b.name}`));
      (store.children.get(b.uid) ?? []).forEach((c) => walk(c, depth + 1));
    };
    store.roots.forEach((r) => walk(r, 0));
    this.shipsKey = "";
    this.fillShips(true);
  }

  /** Other ships as rendezvous targets (refreshed when the save's ship list changes). */
  private fillShips(force = false) {
    const t = store.tick;
    if (!store.system || !this.targetSel.options.length) return;
    if (!t) { this.targetSel.value = this.targetValue(); return; }
    const f = t.focus;
    const skip = new Set([f?.uid, ...(f?.docked ?? []).map((d) => d.uid)]);
    const ships = t.crafts.filter((c) => !skip.has(c.uid) && c.relPos);
    const key = ships.map((c) => `${c.uid}:${c.name}:${c.ref}`).join(",") + `|${f?.ref}`;
    if (!force && key === this.shipsKey) return;
    this.shipsKey = key;
    this.targetSel.querySelector("optgroup")?.remove();
    if (ships.length) {
      const same = (c: (typeof ships)[0]) => c.ref === f?.ref;
      const g = el("optgroup", { label: "Ships (rendezvous)" });
      for (const c of [...ships].sort((a, b) => Number(same(b)) - Number(same(a)) || a.name.localeCompare(b.name))) {
        const d = f ? Math.hypot(c.pos[0] - f.pos[0], c.pos[1] - f.pos[1], c.pos[2] - f.pos[2]) : 0;
        g.append(el("option", { value: `s:${c.uid}` }, `${c.name || "#" + c.uid} (${store.body(c.ref)?.name ?? "?"}${same(c) && f ? `, ${fmtDist(d)} away` : ", other SoI"})`));
      }
      this.targetSel.append(g);
    }
    if (this.targetSel !== document.activeElement) this.targetSel.value = this.targetValue();
  }

  /** Refresh the "Δv available" line (called ~15 Hz from main). */
  updateDvInfo() {
    const a = store.tick?.flight?.dv;
    if (!a) { this.dvInfo.textContent = ""; return; }
    const axis = AXIS_NAMES[a.axis];
    let text: string;
    if (isNaN(a.dv)) text = `Δv available (${axis}): unknown${a.unknown.length ? ` (no data for ${a.unknown.join(", ")})` : ""}.`;
    else if (!isFinite(a.dv)) text = `Δv available (${axis}): unlimited (propellant-free thrust).`;
    else text = `Δv available (${axis}): ${a.source === "networks" ? "" : "≤ "}${fmtSpeed(a.dv)} (exhaust ${fmtSpeed(a.ve)}; ` +
      (a.source === "networks" ? `${fmtMass(a.propellant)} usable propellant)` : "wet − dry mass estimate)");
    if (this.dvInfo.textContent !== text) this.dvInfo.textContent = text;
    const ph = isFinite(a.dv) ? a.dv.toFixed(0) : "∞";
    if (this.budgetIn.placeholder !== ph) this.budgetIn.placeholder = ph;
  }

  private renderPlan() {
    const p: PlanSummary | undefined = store.planState?.plan;
    this.planBox.replaceChildren();
    this.optBox.replaceChildren();
    this.pork.style.display = p?.porkchop ? "block" : "none";
    if (!p) return;
    const now = store.tick?.seconds ?? 0;
    const rows: [string, string][] = [["Mode", p.ship ? `rendezvous → ${p.ship.name} (around ${p.viaName})`
      : p.kind === "orbit" ? `orbit change around ${p.viaName}` : `${p.kind} → ${p.viaName}`]];
    if (p.orbit) {
      const o = p.orbit, alt = (r: number) => fmtDist(r - p.viaRadius);
      rows.push(["Wanted", `Pe ${alt(o.rp)} × Ap ${alt(o.ra)}`]);
      if (isFinite(o.rpGot)) rows.push(["Predicted", `Pe ${alt(o.rpGot)} × Ap ${alt(o.raGot)}`]);
      rows.push(["Δv", `${fmtSpeed(o.shapeDv + o.planeDv)}${o.planeDv > 0 ? ` (plane change ${fmtSpeed(o.planeDv)})` : ""}`]);
      if (o.beltTime > 0) rows.push(["In the belt", fmtDuration(o.beltTime)]);
    }
    const rdv = p.kind === "rendezvous";
    if (p.chosen && rdv) {
      const c = p.chosen;
      rows.push(["Chosen", `${fmtSpeed(c.total)} total · meet in ${fmtDuration((p.rendezvous?.arrival ?? c.arrival) - now)}`]);
      rows.push([c.midDv ? "Depart / mid / match" : "Depart / match", c.midDv ? `${fmtSpeed(c.depDv)} / ${fmtSpeed(c.midDv)} / ${fmtSpeed(c.capDv)}` : `${fmtSpeed(c.depDv)} / ${fmtSpeed(c.capDv)}`]);
      rows.push(["Depart in / TOF", `${fmtDuration(c.dep - now)} / ${fmtDuration(c.tof)}`]);
      if (p.rendezvous) rows.push(["Ends", `${fmtDist(p.rendezvous.miss)} from the aim point, ${fmtDist(p.rendezvous.standoff)} behind ${p.ship?.name}`]);
    } else if (p.chosen) {
      const c = p.chosen;
      rows.push(["Chosen", `${fmtSpeed(c.total)} total · arrive in ${fmtDuration(c.arrival - now)}`]);
      rows.push(["Departure / capture", `${fmtSpeed(c.depDv)} / ${fmtSpeed(c.capDv)}`]);
      if (p.planeLabel != null) rows.push(["Final plane", `${p.planeLabel || "custom"}${p.midcourseDv ? ` · ${fmtSpeed(p.midcourseDv)} mid-course` : ""}${p.planeDv ? ` · +${fmtSpeed(p.planeDv)} plane change` : ""}`]);
      rows.push(["Depart in / TOF", `${fmtDuration(c.dep - now)} / ${fmtDuration(c.tof)}`]);
    }
    const energy = store.planState?.energy;
    if (energy) rows.push(["Ion power", `${fmtEnergy(energy)} for all burns`]);
    if (p.cruise) {
      const c = p.cruise;
      rows.push(["Ion cruise", `accelerate ${fmtSpeed(c.accelDv)} (${fmtDuration(c.accelTime)}) · coast ${fmtDuration(c.coast)} · brake ${fmtSpeed(c.brakeDv)} (${fmtDuration(c.brakeTime)})`]);
      rows.push(["Main engines", `${fmtSpeed(c.mainDv)} (escape + capture${p.planeDv ? " + plane" : ""})`]);
      if (c.arrival > 0) rows.push(["Arrive in", fmtDuration(c.arrival - now)]);
    }
    if (p.hohmann) rows.push(["Hohmann ref.", `${fmtSpeed(p.hohmann.dv1)} + ${fmtSpeed(p.hohmann.dv2)}, TOF ${fmtDuration(p.hohmann.tof)}`]);
    if (p.phase) rows.push(["Phase now / Hohmann", `${fmtDeg(p.phase.current)} / ${fmtDeg(p.phase.required)} (window in ${fmtDuration(p.phase.waitTime)})`]);
    if (p.ejection) rows.push(["Ejection", `${fmtDeg(p.ejection.nuInf)} from asymptote, ${p.ejection.outOfPlaneDeg.toFixed(1)}° out of plane`]);
    if (p.refine && !rdv) {
      if (p.refine.encounter) rows.push(["Encounter", `Pe ${fmtDist(p.refine.targetPe - p.viaRadius)}`]);
      else rows.push(["Closest approach", fmtDist(p.refine.closest)]);
    }
    if (p.captureDv != null && !rdv) rows.push(["Capture Δv (refined)", fmtSpeed(p.captureDv)]);
    this.planBox.append(
      el("div", { class: "grid2" }, ...rows.flatMap(([k, v]) => [el("span", { class: "k" }, k), el("span", { class: "v" }, v)])),
      ...p.notes.map((n) => el("div", { class: "note" }, n)),
    );

    // trade-off table: earliest arrival first, each row cheaper than the one above
    if (p.options.length) {
      const budget = p.budget;
      const tbl = el("table", { class: "opts" },
        el("tr", {}, el("th", {}, "arrive in"), el("th", {}, "depart in"), el("th", {}, "TOF"),
          el("th", {}, "Δv dep"), el("th", {}, rdv ? "match" : "capture"), el("th", {}, "total")));
      p.options.forEach((o, i) => {
        const tr = el("tr", { class: `${i === p.chosenIndex ? "chosen" : ""} ${budget != null && o.total > budget ? "over" : ""}` },
          el("td", {}, fmtDuration(o.arrival - now)), el("td", {}, fmtDuration(o.dep - now)), el("td", {}, fmtDuration(o.tof)),
          el("td", {}, fmtSpeed(o.depDv)), el("td", {}, p.includeCapture ? fmtSpeed(o.capDv) + (o.midDv ? ` +${fmtSpeed(o.midDv)} mid` : "") : "—"), el("td", {}, fmtSpeed(o.total)));
        tr.onclick = () => store.cmd({ op: "choose", index: i });
        tbl.append(tr);
      });
      this.optBox.append(el("h3", {}, "Options (click to use) — faster ↔ cheaper"), tbl);
    }
    if (p.porkchop) this.drawPorkchop(p);
  }

  private drawPorkchop(p: PlanSummary) {
    const pc = p.porkchop!;
    const nD = pc.deps.length, nT = pc.tofs.length;
    const c = this.pork, ctx = c.getContext("2d")!;
    c.width = nD * 3; c.height = nT * 3;
    let lo = Infinity, hi = -Infinity;
    pc.dv.forEach((v) => { if (isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); } });
    hi = Math.min(hi, lo * 3);
    for (let i = 0; i < nD; i++) for (let j = 0; j < nT; j++) {
      const v = pc.dv[i * nT + j];
      const over = p.budget != null && v > p.budget;
      const u = isFinite(v) ? Math.min(1, (v - lo) / (hi - lo || 1)) : 1;
      const hue = 240 - 240 * (1 - u);
      ctx.fillStyle = !isFinite(v) ? "#111" : over ? `hsl(${hue}, 15%, ${12 + 10 * (1 - u)}%)` : `hsl(${hue}, 80%, ${30 + 30 * (1 - u)}%)`;
      ctx.fillRect(i * 3, (nT - 1 - j) * 3, 3, 3);
    }
    if (p.chosen) {
      const bi = pc.deps.indexOf(p.chosen.dep), bj = pc.tofs.indexOf(p.chosen.tof);
      ctx.strokeStyle = "#fff";
      if (bi >= 0 && bj >= 0) ctx.strokeRect(bi * 3 - 3, (nT - 1 - bj) * 3 - 3, 9, 9);
    }
    c.title = "Porkchop (total burn Δv): x = departure, y = time of flight; greyed = over budget. Click to choose.";
  }

  private pickPorkchop(ev: MouseEvent) {
    const pc = store.planState?.plan?.porkchop;
    if (!pc) return;
    const rect = this.pork.getBoundingClientRect();
    const i = Math.max(0, Math.min(pc.deps.length - 1, Math.floor(((ev.clientX - rect.left) / rect.width) * pc.deps.length)));
    const j = Math.max(0, Math.min(pc.tofs.length - 1,
      pc.tofs.length - 1 - Math.floor(((ev.clientY - rect.top) / rect.height) * pc.tofs.length)));
    if (!isFinite(pc.dv[i * pc.tofs.length + j])) return;
    store.cmd({ op: "choose", dep: pc.deps[i], tof: pc.tofs[j] });
  }

  private renderCa() {
    const a = store.prediction?.approach, now = store.tick?.seconds ?? 0;
    this.ca.textContent = a
      ? `Closest approach to ${a.name}: ${fmtDist(a.d)} in ${fmtDuration(a.t - now)}${a.kind === "ship" && a.vrel != null && isFinite(a.vrel) ? `, relative speed ${fmtSpeed(a.vrel)}` : ""}`
      : "";
  }

  private lastRender = 0;
  private renderNodesThrottled() {
    const now = performance.now();
    if (now - this.lastRender < 500) return;
    this.renderNodes();
  }

  /** Persistent editor widgets per node id: inputs are never recreated while the node exists,
   *  so typing/focus survive the frequent updates. Only readouts are refreshed. */
  private nodeViews = new Map<number, NodeView>();

  private nodeView(n: NodeMsg): NodeView {
    let v = this.nodeViews.get(n.id);
    if (v) { v.node = n; return v; }
    const id = n.id;
    const cur = () => this.nodeViews.get(id)!;
    const sendDv = (dv: V3) => store.cmd({ op: "editNode", id, dv });
    const dvIns = [0, 1, 2].map((k) => {
      const i = el("input", { type: "number", step: "1" });
      i.oninput = () => {
        const x = Number(i.value);
        if (i.value === "" || !isFinite(x)) return;
        const dv: V3 = [...cur().node.dv] as V3;
        cur().dvIns.forEach((o, j) => { const y = Number(o.value); if (o.value !== "" && isFinite(y)) dv[j] = y; });
        dv[k] = x;
        sendDv(dv);
      };
      return i;
    });
    const tIn = el("input", { type: "number", step: "1" });
    // time is shown relative to "now", so apply it on commit (Enter/blur), not per keystroke
    tIn.onchange = () => {
      const x = Number(tIn.value);
      if (store.tick && isFinite(x)) store.cmd({ op: "editNode", id, t: store.tick.seconds + x });
    };
    const nudge = (k: number, d: number) => {
      const b = el("button", { class: "nudge" }, d > 0 ? "+" : "−");
      b.onclick = () => {
        const dv: V3 = [...cur().node.dv] as V3;
        dv[k] += d;
        sendDv(dv);
      };
      return b;
    };
    const del = el("button", {}, "✕");
    del.onclick = () => store.cmd({ op: "deleteNode", id });
    const total = el("b");
    const burn = el("div");
    const labels = ["pro", "nrm", "rad"];
    const root = el("div", { class: "node" },
      el("div", { class: "row" }, total, el("span", { class: "spacer" }), el("label", { class: "adv" }, "T+ (s) ", tIn), del),
      el("div", { class: "row wrap adv" }, ...dvIns.map((i, k) =>
        el("label", {}, `${labels[k]} `, nudge(k, -1), i, nudge(k, 1)))),
      burn);
    v = { root, total, tIn, dvIns, burn, node: n };
    this.nodeViews.set(n.id, v);
    return v;
  }

  private renderNodes() {
    this.lastRender = performance.now();
    const t = store.tick, nodes = store.planState?.nodes ?? [];
    // keep DOM in node order; drop views of deleted nodes
    const ids = new Set(nodes.map((n) => n.id));
    for (const id of [...this.nodeViews.keys()]) if (!ids.has(id)) this.nodeViews.delete(id);
    const roots = nodes.map((n) => this.nodeView(n).root);
    const same = roots.length === this.nodeList.children.length && roots.every((r, i) => this.nodeList.children[i] === r);
    if (!same) this.nodeList.replaceChildren(...roots);

    const now = t?.seconds ?? 0, active = document.activeElement;
    for (const n of nodes) {
      const v = this.nodeView(n);
      v.total.textContent = `Δv ${fmtSpeed(n.dvMag)}${n.energy ? ` · ${fmtEnergy(n.energy)} power` : ""}${n.kinds?.length ? ` · ${kindsLabel(n.kinds)} only` : ""}`;
      if (v.tIn !== active) v.tIn.value = (n.t - now).toFixed(1);
      v.dvIns.forEach((i, k) => { if (i !== active) i.value = n.dv[k].toFixed(2); });
      if (n.hold) v.burn.replaceChildren(this.holdBlock(n));
      else if (n.track) v.burn.replaceChildren(this.trackerBlock(n));
      else if (n.table) v.burn.replaceChildren(this.burnTable(n, n.table, `Burn starts T-${fmtDuration(n.t - now)} minus half burn time`));
      else v.burn.replaceChildren(el("div", { class: "muted" }, "—"));
    }
  }

  private renderClock() {
    const fl = store.tick?.flight, c = fl?.hud;
    this.clockNow.textContent = c && fl ? `HUD now: ${c.label} · ${c.lonLabel} ${c.latLabel} · v ${fl.speed.toFixed(1)}` : "";
  }

  /** Vector free-aim burn: the attitude to hold and the thrust window. */
  private holdBlock(n: NodeMsg) {
    const h = n.hold!, now = store.tick?.seconds ?? 0;
    const pct = (x: number) => `${(x * 100).toFixed(0)}%`;
    return el("div", { class: "burn" },
      el("div", {}, `Vector aim: point ${h.axisName} along prograde ${pct(h.dir[0])} · normal ${pct(h.dir[1])} · radial ${pct(h.dir[2])} (held relative to ${h.relTo ? `your path around ${h.relTo}, even before entering its SoI` : "the orbit"})`),
      el("div", { class: "muted" }, `Full thrust in ${fmtDuration(n.start - now)}, for ${fmtDuration(n.end - n.start)}${n.startClock ? ` (${n.startClock} → ${n.endClock})` : ""}${n.stopAtEntry ? "; stop early on entering another SoI" : ""}.`));
  }

  /** How to fly a tracked node with this craft's tracker blocks: full-throttle key holds only. */
  private trackerBlock(n: NodeMsg) {
    const now = store.tick?.seconds ?? 0;
    if (n.noTrackers || !n.schedule) {
      return el("div", { class: "burn" }, el("div", {}, `Tracked burn of ${fmtSpeed(n.dvMag)}.`),
        el("div", { class: "muted" }, "No tracker blocks reported for this craft (the planner reads them from the save)."));
    }
    const sch = n.schedule;
    if (sch.problem) return el("div", { class: "burn" }, el("div", { class: "warn" }, sch.problem));
    const { start, holds, settings: insSettings } = sch;
    const hs = sch.hudStart, he = sch.hudEnd;
    const lines: (HTMLElement | string)[] = [
      el("div", {}, ...insSettings.map((s) => el("div", {}, s.mode === "Off" ? `• ${s.tracker} → Off` : `• ${s.tracker} → ${s.mode}${s.invert ? " (Invert ON)" : " (Invert off)"}`))),
      el("div", { class: "big" }, hs
        ? `START when longitude reads ${hs.lonLabel} (lat ${hs.latLabel}) — ≈ ${hs.label}, in ${fmtDuration(Math.max(0, start - now))}`
        : `START at ${sch.startClock ?? ""}, in ${fmtDuration(Math.max(0, start - now))}`),
      // one key at a time, full thrust, in order
      ...holds.map((h, i) => {
        const isLast = i === holds.length - 1;
        const rel = h.releaseClock ?? "";
        const stop = isLast && he && hs
          ? `release when v ${he.speed >= hs.speed ? "rises" : "drops"} to ${he.speed.toFixed(1)} (▼${he.peKm.toFixed(1)} ${isFinite(he.apKm) ? he.apKm.toFixed(1) + "▲" : "escape"}), ≈ ${rel}`
          : `release ≈ ${rel}`;
        if (h.axis < 0) // the game's orbit lock circularizes by itself
          return el("div", { class: "big" }, `${i + 1}. Enable ORBIT LOCK now (circularize assist); turn it off once ▼ ≈ ▲, ≈ ${rel} (~${fmtDuration(h.release - h.begin)})`);
        return el("div", { class: "big" }, `${i + 1}. ${i ? "then " : ""}hold ${h.name} → ${h.does} for ${fmtDuration(h.release - h.begin)}; ${stop}`);
      }),
      el("div", { class: "muted" }, holds.map((h) => `${h.word} ${fmtSpeed(h.dv)}`).join(", ") +
        (hs ? ` · v at start ${hs.speed.toFixed(1)}, ▼${hs.peKm.toFixed(1)} ${isFinite(hs.apKm) ? hs.apKm.toFixed(1) + "▲" : ""}` : "")),
    ];
    if (n.track === "orbital" && sch.fpaDeg != null && sch.fpaDeg > 1) {
      // both trackers on: the craft settles halfway between prograde and horizontal (modelled)
      const g = sch.fpaDeg;
      lines.push(el("div", { class: "muted" }, `Flight-path angle ≈ ${g.toFixed(0)}°: with both trackers on, the "prograde" axis sits ${(g / 2).toFixed(0)}° below true prograde (already accounted for in this plan).`));
    }
    if (sch.clockTick != null && sch.clockTick > 2) lines.push(el("div", { class: "warn" }, `The clock here only ticks every ${sch.clockTick.toFixed(1)} s; use the countdown above for precision.`));
    lines.push(el("div", { class: "muted" }, "Engage the tracker(s) before the start; the clock is the HUD's (zone + local time) for where you'll be."));
    return el("div", { class: "burn tracker" }, ...lines);
  }

  private burnTable(n: NodeMsg, bp: BurnTable, caption: string) {
    const when = n.startClock && n.endClock
      ? el("div", { class: "big" }, `At ${n.startClock}, burn ${bp.bestAxis} until ${n.endClock}`)
      : "";
    const rows = bp.axes.map((a) =>
      el("tr", {}, el("td", {}, a.axis), el("td", {}, fmtSpeed(a.dv)), el("td", {}, `${(a.throttle * 100).toFixed(0)}%`),
        el("td", {}, fmtDuration(a.time))));
    return el("div", { class: "burn" }, when,
      el("table", {}, el("tr", {}, el("th", {}, "axis"), el("th", {}, "Δv"), el("th", {}, "throttle"), el("th", {}, "alone")), ...rows),
      el("div", {}, `Mixed-axis burn: ${fmtDuration(bp.burnTime)} (efficiency ${(bp.efficiency * 100).toFixed(0)}%)`),
      el("div", {}, `Or rotate ${bp.bestAxis} onto the burn: ${fmtDuration(bp.bestBurnTime)}`),
      el("div", { class: "muted" }, caption));
  }
}

/** One option per region of each of b's belts (value "ring:region"). */
function regionOptions(b: BodyInfo | undefined): HTMLOptionElement[] {
  const rings = b?.rings ?? [];
  return rings.flatMap((r, i) => (r.regions ?? []).map((g, j) => el("option", { value: `${i}:${j}` },
    `${rings.length > 1 ? `Belt ${i + 1} · ` : ""}region ${j + 1}/${r.regions!.length}: ${fmtDist(g.inner - b!.radius)}–${fmtDist(g.outer - b!.radius)} up` +
    (g.ores.length ? ` · ${g.ores.slice(0, 4).join(", ")}` : ""))));
}

function regionOf(b: BodyInfo, v: string) {
  const [i, j] = v.split(":").map(Number);
  return b.rings?.[i]?.regions?.[j];
}

/** The region whose middle is at altitude alt (as typed) in plane "belt:i", else "". */
function matchRegion(b: BodyInfo | undefined, plane: string | undefined, alt: string | undefined): string {
  if (!b || !plane?.startsWith("belt:") || !alt) return "";
  const i = Number(plane.slice(5)), a = Number(alt);
  const j = (b.rings?.[i]?.regions ?? []).findIndex((g) => Math.abs((g.inner + g.outer) / 2 - b.radius - a) < 1);
  return j >= 0 ? `${i}:${j}` : "";
}
