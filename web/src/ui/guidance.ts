// Burn guidance for flying tracker plans by hand: "next burn in 4:52, set trackers…", then a timeline
// with one chunk per key (FORWARD, then DOWN…, flown one after another) and a cursor moving through
// it in real time. Game time comes from store.now (the server: the last autosave advanced at 1×).
//
// The DOM is built once and only text / widths / classes change per frame (no re-creation), so the
// view stays steady on a phone.
import type { BurnScheduleMsg } from "../protocol";
import { store } from "../store";
import { el, fmtSpeed, kindsLabel } from "./format";

/** Seconds of "get ready" shown on the timeline before the first key. */
const LEAD_IN = 10;

const clock = (s: number) => {
  const neg = s < 0;
  s = Math.abs(s);
  const m = Math.floor(s / 60), sec = s - m * 60;
  const h = Math.floor(m / 60);
  const body = h ? `${h}:${String(m % 60).padStart(2, "0")}:${sec.toFixed(0).padStart(2, "0")}` : `${m}:${sec.toFixed(1).padStart(4, "0")}`;
  return (neg ? "-" : "") + body;
};

/** Axis family colour (matches the craft-axis colours elsewhere: X red, Y green, Z blue). */
const axisClass = (axis: number) => (axis < 0 ? "ax-lock" : ["ax-x", "ax-x", "ax-y", "ax-y", "ax-z", "ax-z"][axis]);

const setText = (e: HTMLElement, t: string) => { if (e.textContent !== t) e.textContent = t; };
const setClass = (e: HTMLElement, c: string) => { if (e.className !== c) e.className = c; };

export class GuidancePanel {
  readonly root = el("div", { class: "guidance" });
  private title = el("h3", {}, "Burn guidance");
  private age = el("span", { class: "muted" });
  private note = el("div", { class: "warn gnote" });
  private countdown = el("div", { class: "countdown" });
  private settings = el("div", { class: "gsettings" });
  private timeline = el("div", { class: "timeline" });
  private lead = el("div", { class: "tchunk tlead" });
  private cursor = el("div", { class: "tcursor" });
  private chunks: { box: HTMLElement; label: HTMLElement }[] = [];
  private nowLine = el("div", { class: "gnow" });
  private nextLine = el("div", { class: "gnext muted" });
  private cue = el("div", { class: "muted gcue" });
  private hud = el("div", { class: "hudline muted" });
  private empty = el("div", { class: "muted" });
  private burnBox = el("div");
  private structKey = "";
  private settingsKey = "";

  /** big: the full-screen phone guide (also shows the live HUD line to check against the game). */
  constructor(private big = false) {
    this.timeline.append(this.lead, this.cursor);
    this.burnBox.append(this.countdown, this.settings, this.timeline, this.nowLine, this.nextLine, this.cue);
    this.root.append(el("div", { class: "row" }, this.title, el("span", { class: "spacer" }), this.age), this.note, this.burnBox, this.empty);
    if (big) { this.root.classList.add("big"); this.root.append(this.hud); }
  }

  private schedules(): BurnScheduleMsg[] {
    return (store.planState?.schedules ?? []).filter((s) => s.problem || s.holds.length).sort((a, b) => a.start - b.start); // a burn that can't be flown still counts (and says why)
  }

  update() {
    this.renderHeader();
    this.renderHud();
    const now = store.now;
    const all = this.schedules();
    const cur = all.find((s) => now <= s.end + 30); // keep a finished burn on screen for 30 s
    this.burnBox.style.display = cur ? "" : "none";
    this.empty.style.display = cur ? "none" : "";
    this.root.classList.toggle("active-burn", !!cur && now >= cur.start && now < cur.end);
    if (!cur) {
      setText(this.empty, all.length ? "All planned burns are done."
        : "No tracker burns planned — plan a transfer (or circularize) in the Planner with a tracker flight control.");
      return;
    }
    const idx = all.indexOf(cur) + 1;
    this.settings.style.display = this.timeline.style.display = cur.problem ? "none" : "";
    if (cur.problem) {
      setClass(this.countdown, "countdown");
      setText(this.countdown, `Burn ${idx}/${all.length} in ${clock(cur.start - now)} can't be flown with trackers`);
      setClass(this.nowLine, "gnow");
      setText(this.nowLine, cur.problem);
      setText(this.nextLine, "");
      setText(this.cue, "Check “Plan with” and the flight control in the Planner, then re-plan.");
      return;
    }
    this.renderSettings(cur, all.slice(0, idx - 1).reverse().find((s) => !s.problem));
    this.renderTimeline(cur, now);

    const hs = cur.hudStart, he = cur.hudEnd;
    const active = cur.holds.find((h) => now >= h.begin && now < h.release);
    const upcoming = cur.holds.find((h) => now < h.begin);
    if (now < cur.start) {
      const dt = cur.start - now;
      setClass(this.countdown, `countdown ${dt < 15 ? "ready" : ""}`);
      const lock = cur.holds[0]?.axis < 0;
      setText(this.countdown, dt < 15 ? (lock ? `ENABLE ORBIT LOCK in ${clock(dt)}` : `GET READY ${clock(dt)}`) : `Burn ${idx}/${all.length} in ${clock(dt)}`);
      const first = cur.holds[0];
      setText(this.nowLine, `First: ${first.key} for ${clock(first.release - first.begin)} (${first.does})`);
      setText(this.nextLine, cur.holds.length > 1 ? `then ${cur.holds.slice(1).map((h) => `${h.key} ${clock(h.release - h.begin)}`).join(", then ")}` : "");
      setText(this.cue, hs ? `${lock ? "Enable it" : "Start"} when longitude reads ${hs.lonLabel} · ${hs.label} · v ${hs.speed.toFixed(1)}` : "");
    } else if (now < cur.end) {
      setClass(this.countdown, "countdown burning");
      setText(this.countdown, `BURNING · ${clock(cur.end - now)} left`);
      if (active) {
        setClass(this.nowLine, `gnow ${active.release - now < 3 ? "soon" : ""}`);
        setText(this.nowLine, active.axis < 0 ? `ORBIT LOCK ON · turn it off in ${clock(active.release - now)}` : `HOLD ${active.key} · release in ${clock(active.release - now)}`);
      } else if (upcoming) {
        setClass(this.nowLine, "gnow pause");
        setText(this.nowLine, `RELEASE · next ${upcoming.key} in ${clock(upcoming.begin - now)}`);
      }
      const after = cur.holds.filter((h) => h.begin > now && h !== upcoming);
      setText(this.nextLine, active && upcoming
        ? `then ${upcoming.key} ${clock(upcoming.release - upcoming.begin)} (${upcoming.does})${after.length ? `, then ${after.map((h) => h.key).join(", ")}` : ""}`
        : active ? `${active.name} → ${active.does}` : "");
      const lockOn = active && active.axis < 0;
      setText(this.cue, lockOn ? "Turn the orbit lock off once ▼ and ▲ match (the orbit is circular)."
        : he ? `Last key off when v reaches ${he.speed.toFixed(1)} (▼${he.peKm.toFixed(1)} ${isFinite(he.apKm) ? he.apKm.toFixed(1) + "▲" : "escape"})` : "");
    } else {
      setClass(this.countdown, "countdown done");
      setText(this.countdown, `Burn ${idx} done ✓`);
      setClass(this.nowLine, "gnow");
      setText(this.nowLine, cur.holds.some((h) => h.axis < 0) ? "Orbit lock off — you're circular." : "All keys released.");
      setText(this.nextLine, "");
      setText(this.cue, he ? `Expect v ≈ ${he.speed.toFixed(1)}, ▼${he.peKm.toFixed(1)} ${isFinite(he.apKm) ? he.apKm.toFixed(1) + "▲" : ""}. If it's off, use Correct course.` : "");
    }
  }

  private renderHeader() {
    let age = "";
    if (store.savedAt) {
      const s = (Date.now() - store.savedAt) / 1000;
      age = `autosave ${s < 90 ? `${s.toFixed(0)} s` : `${(s / 60).toFixed(0)} min`} ago · assumes 1× time`;
      setClass(this.age, s > 900 ? "warn" : "muted");
    }
    setText(this.age, age);
    const pn = store.planState?.note;
    const note = pn?.startsWith("auto") ? `Plan ${pn}` : "";
    setText(this.note, note);
    this.note.style.display = note ? "" : "none";
  }

  private renderSettings(cur: BurnScheduleMsg, prev?: BurnScheduleMsg) {
    const kinds = store.planState?.nodes.find((n) => n.id === cur.nodeId)?.kinds;
    const trackersKey = (s: BurnScheduleMsg) => s.settings.map((x) => `${x.tracker}|${x.mode}|${x.invert}`).join(";");
    // the trackers need re-setting when this burn uses another attitude than the burn before it
    const changed = !!prev && prev.settings.length > 0 && cur.settings.length > 0 && trackersKey(prev) !== trackersKey(cur);
    const key = trackersKey(cur) + "|" + (kinds ?? []).join(",") + "|" + changed;
    if (key === this.settingsKey) return;
    this.settingsKey = key;
    this.settings.replaceChildren(
      ...(kinds?.length ? [el("div", { class: "big" }, `Thrusters: ${kindsLabel(kinds)} only (switch the others off)`)] : []),
      ...(changed ? [el("div", { class: "warn" }, "Tracker settings changed from the last burn:")] : []),
      ...cur.settings.map((s) => el("div", {}, s.mode === "Off" ? `${s.tracker} → Off` : `${s.tracker} → ${s.mode}${s.invert ? " (Invert ON)" : ""}`)));
  }

  /** Timeline: lead-in, then one chunk per key (with the pauses between), and the moving cursor. */
  private renderTimeline(cur: BurnScheduleMsg, now: number) {
    const key = `${cur.nodeId}|${cur.holds.map((h) => h.axis).join(",")}`;
    if (key !== this.structKey) {
      this.structKey = key;
      for (const c of this.chunks) c.box.remove();
      this.chunks = cur.holds.map((h) => {
        const label = el("span");
        const box = el("div", { class: `tchunk ${axisClass(h.axis)}` }, label);
        this.timeline.insertBefore(box, this.cursor);
        return { box, label };
      });
    }
    const t0 = cur.start - LEAD_IN, t1 = cur.end, span = Math.max(1e-6, t1 - t0);
    const pct = (t: number) => `${(((t - t0) / span) * 100).toFixed(3)}%`;
    this.lead.style.left = "0%";
    this.lead.style.width = pct(cur.start);
    cur.holds.forEach((h, i) => {
      const c = this.chunks[i];
      if (!c) return;
      c.box.style.left = pct(h.begin);
      c.box.style.width = `${(((h.release - h.begin) / span) * 100).toFixed(3)}%`;
      setText(c.label, `${h.key} ${clock(h.release - h.begin)}`);
      setClass(c.box, `tchunk ${axisClass(h.axis)}${now >= h.release ? " done" : now >= h.begin ? " active" : ""}`);
      c.box.title = `${h.name} → ${h.does} · ${fmtSpeed(h.dv)}`;
    });
    this.cursor.style.left = pct(Math.min(t1, Math.max(t0, now)));
    this.cursor.classList.toggle("waiting", now < t0);
  }

  private renderHud() {
    if (!this.big) return;
    const fl = store.tick?.flight, c = fl?.hud;
    setText(this.hud, c && fl ? `HUD now: ${c.label} · ${c.lonLabel} ${c.latLabel} · v ${fl.speed.toFixed(1)}` : "");
  }
}
