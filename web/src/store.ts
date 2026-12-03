// Central client state: the latest server messages (system, tick, shared plan, prediction) and body
// lookup helpers. The server owns all orbit maths; the client only holds and draws what it sends.
import type { BodyInfo, BodyState, Command, PlanStateMsg, PredictionMsg, SystemMsg, TickMsg } from "./protocol";

export class Store {
  system?: SystemMsg;
  tick?: TickMsg;
  planState?: PlanStateMsg;
  prediction?: PredictionMsg;
  connected = false;
  /** Data source shown in the header (e.g. "save: Good"). */
  source?: string;
  /** Server build version. */
  version?: string;
  /** When the shown autosave was written (ms since epoch) and its game time (s). */
  savedAt?: number;
  saveTime?: number;

  // ---- body helpers (built from the SystemMsg) ----
  byUid = new Map<number, BodyInfo>();
  children = new Map<number, BodyInfo[]>();
  /** Bodies without a parent, in system order. */
  roots: BodyInfo[] = [];
  /** Live body states of the latest tick, by uid. */
  live = new Map<number, BodyState>();

  private tickArrived = 0;
  private listeners = new Set<(what: string) => void>();
  /** Set by main.ts: sends a command to the server. */
  sendFn?: (c: Command) => boolean;

  /** Game time right now: the last tick advanced at 1× (the server runs time on from the autosave). */
  get now(): number {
    const t = this.tick;
    return t ? t.seconds + (performance.now() - this.tickArrived) / 1000 : 0;
  }

  on(fn: (what: string) => void) {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  }
  emit(what: string) {
    this.listeners.forEach((f) => f(what));
  }

  cmd(c: Command) {
    return this.sendFn?.(c) ?? false;
  }

  setSystem(s: SystemMsg) {
    this.system = s;
    this.byUid = new Map(s.bodies.map((b) => [b.uid, b]));
    this.children = new Map();
    this.roots = [];
    for (const b of s.bodies) {
      if (b.parent != null && this.byUid.has(b.parent)) {
        const l = this.children.get(b.parent);
        if (l) l.push(b); else this.children.set(b.parent, [b]);
      } else this.roots.push(b);
    }
    this.emit("system");
  }

  setTick(t: TickMsg) {
    this.tick = t;
    this.tickArrived = performance.now();
    this.live = new Map(t.bodies.map((b) => [b.uid, b]));
    this.emit("tick");
  }

  setPlanState(p: PlanStateMsg) {
    this.planState = p;
    this.emit("planState");
  }

  setPrediction(p: PredictionMsg) {
    this.prediction = p;
    this.emit("prediction");
  }

  body(uid?: number): BodyInfo | undefined {
    return uid == null ? undefined : this.byUid.get(uid);
  }

  name(uid?: number): string {
    return this.body(uid)?.name ?? (uid == null ? "?" : `#${uid}`);
  }

  parentOf(b: BodyInfo): BodyInfo | undefined {
    return this.body(b.parent);
  }

  /** Is `uid` strictly inside `anc` (a moon of a moon of ...)? */
  isDescendant(uid: number, anc: number): boolean {
    for (let b = this.body(uid)?.parent; b != null; b = this.body(b)?.parent) if (b === anc) return true;
    return false;
  }

  /** The body whose SoI the focus ship is in. */
  get focusFrame(): BodyInfo | undefined {
    return this.body(this.tick?.flight?.ref);
  }

  get targetBodyUid(): number | undefined { return this.planState?.targetBody; }
  get targetShipUid(): number | undefined { return this.planState?.targetShip; }
  get target(): BodyInfo | undefined { return this.body(this.targetBodyUid); }
}

export const store = new Store();
