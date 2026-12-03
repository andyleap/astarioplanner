// Flight tab: orbit readouts, available thrust per axis, propellant and delta-v, upcoming events.
import { AXIS_NAMES, massOf } from "../protocol";
import { store } from "../store";
import { el, fmtAccel, fmtDeg, fmtDist, fmtDuration, fmtForce, fmtMass, fmtSpeed } from "./format";

export class TelemetryPanel {
  readonly root = el("div", { class: "panel telemetry" });
  private readout = el("div", { class: "grid2" });
  private axes = el("div", { class: "axes" });
  private nextEvents = el("div", { class: "events" });
  private props = el("div", { class: "props" });
  private axisRows: { out: HTMLElement; avail: HTMLElement }[] = [];

  constructor() {
    AXIS_NAMES.forEach((n) => {
      const avail = el("div", { class: "bar-avail" });
      const out = el("span", { class: "num" });
      this.axes.append(el("div", { class: "axis-row" }, el("span", { class: `axis-name ax-${n[1]}` }, n),
        el("div", { class: "bar" }, avail), out));
      this.axisRows.push({ out, avail });
    });
    this.root.append(el("h3", {}, "Flight"), this.readout, el("h3", {}, "Thrust by axis (cockpit frame)"), this.axes,
      el("h3", {}, "Propellant"), this.props, el("h3", {}, "Upcoming"), this.nextEvents);
  }

  update() {
    const t = store.tick, f = t?.focus, fl = t?.flight, frame = store.focusFrame;
    if (!t || !f || !fl || !frame) {
      this.readout.replaceChildren(el("div", { class: "muted" }, "No ship in this save."));
      return;
    }
    const maxAvail = Math.max(...f.thrust.axes.map((a) => a.available));
    const kv: [string, string][] = [
      ["Reference", frame.name],
      ["Altitude", fmtDist(fl.altitude)],
      ["Speed", fmtSpeed(fl.speed)],
      ["Pe / Ap", `${fmtDist(fl.pe)} / ${fmtDist(fl.ap)}`],
      ["Eccentricity", fl.e.toFixed(4)],
      ["Inclination", fmtDeg(fl.inc)],
      ["Period", fmtDuration(fl.period)],
      ["Mass (dry)", `${fmtMass(f.mass)} (${fmtMass(f.dryMass)})`],
      ...(f.docked?.length ? [["Docked", `${f.docked.map((d) => d.name || "#" + d.uid).join(", ")} · stack ${fmtMass(massOf(f))}`] as [string, string]] : []),
      ["Gravity", fmtAccel(fl.gravity)],
      ["Δv (best axis)", isNaN(fl.dv.dv) ? "unknown" : isFinite(fl.dv.dv) ? fmtSpeed(fl.dv.dv) : "∞ (no propellant used)"],
      ["Max-axis TWR", fl.twr.toFixed(2)],
    ];
    this.readout.replaceChildren(...kv.flatMap(([k, val]) => [el("span", { class: "k" }, k), el("span", { class: "v" }, val)]));

    f.thrust.axes.forEach((ax, i) => {
      const row = this.axisRows[i];
      row.avail.style.width = `${Math.min(100, (ax.available / Math.max(maxAvail, 1e-9)) * 100)}%`;
      row.out.textContent = ax.count ? `${fmtForce(ax.available)} (${ax.count})` : "—";
    });

    // propellant: each feed once, with the thruster axes it supplies, and delta-v per axis
    const nets = f.fluidNets ?? [];
    const feeds = nets.map(() => new Map<string, number>());
    for (const th of f.thrust.thrusters)
      for (const n of th.nets ?? []) {
        const m = feeds[n];
        if (m) m.set(AXIS_NAMES[th.dir], (m.get(AXIS_NAMES[th.dir]) ?? 0) + 1);
      }
    const dvLine = AXIS_NAMES.map((n, k) => {
      const dv = fl.dvByAxis[k];
      if (dv == null) return "";
      return `${n} ${isNaN(dv) ? "?" : isFinite(dv) ? fmtSpeed(dv) : "∞"}`;
    }).filter(Boolean).join(" · ");
    this.props.replaceChildren(
      ...(nets.length ? nets.map((n, i) => el("div", { class: "net" },
        el("b", {}, `Feed ${i + 1}: ${fmtMass(n.massKg)}`),
        el("span", { class: "muted" }, ` supplies ${[...feeds[i]].map(([ax, cnt]) => `${ax}×${cnt}`).join(", ") || "—"}`),
        el("div", { class: "muted small" }, n.fluids.map((x) => `${x.name || x.id} ${fmtMass(x.massKg)}`).join(", ") || "empty")))
        : [el("div", { class: "muted small" }, "No propellant feeds (propellant-free thrusters only).")]),
      el("div", { class: "small" }, `Δv by axis: ${dvLine || "—"}`),
    );

    const now = store.now;
    const evs = (store.prediction?.events ?? []).filter((e) => e.t >= now).slice(0, 6);
    this.nextEvents.replaceChildren(...evs.map((e) =>
      el("div", { class: "ev" },
        el("span", { class: `tag ev-${e.kind}` }, e.kind),
        ` ${store.name(e.body ?? e.frame)} `,
        el("span", { class: "muted" }, e.kind === "Pe" || e.kind === "Ap" ? fmtDist(e.alt) : ""),
        el("span", { class: "spacer" }),
        `T-${fmtDuration(e.t - now)}`)));
  }
}
