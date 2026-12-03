import NoSleep from "nosleep.js";
import { connect, send } from "./net/client";
import { MapView } from "./render/scene";
import { store } from "./store";
import { el, fmtDuration } from "./ui/format";
import { PlannerPanel } from "./ui/planner";
import { GuidancePanel } from "./ui/guidance";
import { TelemetryPanel } from "./ui/telemetry";

const view = new MapView(document.getElementById("view")!);
const telemetry = new TelemetryPanel();
const planner = new PlannerPanel();
const panels: Record<string, { root: HTMLElement }> = { telemetry, planner };
// burn guidance at the top of the Flight and Planner tabs
const guides = [new GuidancePanel(), new GuidancePanel()];
telemetry.root.prepend(guides[0].root);
planner.root.prepend(guides[1].root);
const host = document.getElementById("panels")!;
for (const [name, p] of Object.entries(panels)) {
  p.root.dataset.tab = name;
  host.append(p.root);
}
let active = new URLSearchParams(location.search).get("tab") ?? localStorageGet("tab") ?? "telemetry";
if (!(active in panels)) active = "telemetry";
const setTab = (name: string) => {
  active = name;
  localStorageSet("tab", name);
  document.querySelectorAll<HTMLButtonElement>("#tabs button").forEach((b) => b.classList.toggle("active", b.dataset.tab === name));
  Object.entries(panels).forEach(([n, p]) => p.root.classList.toggle("active", n === name));
};
document.querySelectorAll<HTMLButtonElement>("#tabs button").forEach((b) => (b.onclick = () => setTab(b.dataset.tab!)));
setTab(active);

// header
const conn = document.getElementById("conn")!;
const clock = document.getElementById("clock")!;
const focusSel = document.getElementById("focus") as HTMLSelectElement;
const soi = document.getElementById("soi") as HTMLInputElement;
const advanced = document.getElementById("advanced") as HTMLInputElement;
advanced.checked = localStorageGet("advanced") === "1";
document.body.classList.toggle("advanced", advanced.checked);
advanced.onchange = () => {
  localStorageSet("advanced", advanced.checked ? "1" : "0");
  document.body.classList.toggle("advanced", advanced.checked);
};
soi.onchange = () => (view.showSoi = soi.checked);
focusSel.onchange = () => {
  const v = focusSel.value;
  view.setFocus(v === "craft" ? { kind: "craft" } : { kind: "body", uid: Number(v) });
};

store.on((what) => {
  if (what === "connection") {
    conn.textContent = store.connected ? (store.source ?? "connected") : "disconnected";
    conn.title = store.version ? `Astario Planner ${store.version}` : "";
    conn.className = `pill ${store.connected ? "ok" : "bad"}`;
  }
  if (what === "system") {
    const cur = focusSel.value;
    focusSel.replaceChildren(el("option", { value: "craft" }, "My craft"),
      ...(store.system?.bodies ?? []).map((b) => el("option", { value: String(b.uid) }, b.name)));
    focusSel.value = cur || "craft";
  }
});

// UI refresh at ~15 Hz (readouts, countdowns); the 3D view renders every animation frame.
setInterval(() => {
  const t = store.tick;
  if (t) clock.textContent = `T ${fmtDuration(store.now)} (est. from autosave)${t.focus ? "  · " + t.focus.name : ""}`;
  if (active === "telemetry") { telemetry.update(); guides[0].update(); }
  if (active === "planner") { guides[1].update(); planner.updateDvInfo(); }
}, 66);

store.sendFn = (c) => send(c);

// ---- phone: full-screen burn guide (narrow screens, or ?view=guide; ?view=full opts out) -------
const bigGuide = new GuidancePanel(true);
document.getElementById("guide-host")!.append(bigGuide.root);
const viewParam = new URLSearchParams(location.search).get("view");
const narrow = matchMedia("(max-width: 760px)");
let guideWanted = viewParam === "guide" || (viewParam !== "full" && narrow.matches && localStorageGet("guide") !== "0");
// Keep the phone screen on while guiding. Browsers only start this from a tap. NoSleep uses the Wake
// Lock API where allowed (HTTPS) and otherwise a tiny silent looping video, which works over the
// plain-HTTP LAN address too.
const noSleep = new NoSleep();
const awakeBtn = document.getElementById("guide-awake") as HTMLButtonElement;
const renderAwake = () => {
  awakeBtn.textContent = noSleep.isEnabled ? "Screen stays on ✓ (tap to allow sleep)" : "Keep screen on";
  awakeBtn.classList.toggle("on", noSleep.isEnabled);
};
awakeBtn.onclick = async () => {
  try {
    if (noSleep.isEnabled) noSleep.disable();
    else await noSleep.enable();
  } catch { /* the browser refused; the button stays off */ }
  renderAwake();
};
// switching apps can drop it; show the real state when coming back
document.addEventListener("visibilitychange", () => renderAwake());
renderAwake();

const setGuide = (on: boolean) => {
  guideWanted = on;
  document.body.classList.toggle("guide-view", on);
  localStorageSet("guide", on ? "1" : "0");
  if (!on && noSleep.isEnabled) { noSleep.disable(); renderAwake(); }
};
document.getElementById("guide-off")!.onclick = () => setGuide(false);
document.getElementById("guide-on")!.onclick = () => setGuide(true);
setGuide(guideWanted);
setInterval(() => { if (guideWanted) bigGuide.update(); }, 100);
connect();

function localStorageGet(k: string) {
  try { return localStorage.getItem(`astarioplanner.${k}`); } catch { return null; }
}
function localStorageSet(k: string, v: string) {
  try { localStorage.setItem(`astarioplanner.${k}`, v); } catch { /* ignore */ }
}
