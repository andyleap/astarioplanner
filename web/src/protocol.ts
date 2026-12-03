// Messages between the Go server (repo root) and this client, over the /ws WebSocket.
// Units: metres, seconds, kilograms, newtons; vectors in world axes unless noted.
//
// The server (Go) owns the whole orbit engine: prediction, planning, burn schedules and the shared
// plan. Pages only draw what it sends and send commands back ({type:"cmd"}). Every page sees the
// same plan state, so planning on one device and flying from another needs no syncing here.
//
// Numbers that aren't finite are sent as the strings "Infinity", "-Infinity" and "NaN" (JSON has no
// such numbers); net/client.ts turns them back into numbers while parsing.

export type V3 = [number, number, number];
export type Quat = [number, number, number, number]; // x, y, z, w

/** The solar system (sent on connect and whenever a save is (re)loaded). */
export interface SystemMsg {
  type: "system";
  g: number;
  ticksPerSecond: number;
  unitsPerMeter: number;
  bodies: BodyInfo[];
}

/** A star, planet or moon. Bodies move on circular rails around their parent. */
export interface BodyInfo {
  uid: number;
  name: string;
  kind: string;
  parent?: number;
  mass: number;
  radius: number;
  soiRadius: number;
  orbitalRadius: number;
  orbitalTrueSpeed: number;
  orbitalPeriodTicks: number;
  /** Orbit plane axes (unit): offset = R(sinφ X + cosφ Z). */
  orbitalX: V3;
  orbitalZ: V3;
  /** Spin vector (rad/s). */
  angularSpin: V3;
  /** Orientation at the time of the save. */
  initialRotation: Quat;
  /** Asteroid belts around this body. */
  rings?: RingInfo[];
  /** One full orbit around the parent as a closed polyline (positions relative to the parent, m), for drawing. */
  orbitPath?: V3[];
}

export interface RingInfo {
  /** Belt radii from the body's centre (m). */
  inner: number;
  outer: number;
  /** Belt plane normal. */
  axis: V3;
  /** Direction the belt's asteroids orbit (r×v), when known. */
  motionNormal?: V3 | null;
  /** The belt's regions: equal-width bands from the inner edge out, each with its own asteroid mix. */
  regions?: RingRegion[];
}

export interface RingRegion {
  /** Radii from the body's centre (m). */
  inner: number;
  outer: number;
  density: number;
  /** Materials other than plain rock, most abundant first. */
  ores: string[];
}

/** Twice a second: the save advanced to "now" (time runs on at 1× from the autosave). */
export interface TickMsg {
  type: "tick";
  ticks: number;
  seconds: number;
  bodies: BodyState[];
  focus?: CraftDetail;
  /** Readouts for the focus ship, worked out by the server (absent when there is none). */
  flight?: FlightInfo;
  crafts: CraftSummary[];
}

export interface BodyState {
  uid: number;
  pos: V3;
  rot: Quat;
}

/** Every construct in the save, for drawing. */
export interface CraftSummary {
  uid: number;
  name: string;
  ref?: number;
  pos: V3;
  vel: V3;
  /** Position / velocity relative to `ref`. */
  relPos?: V3;
  relVel?: V3;
  anchored: boolean;
}

/** The ship being planned for (the one the player is in, unless chosen otherwise). */
export interface CraftDetail {
  uid: number;
  name: string;
  /** Body whose sphere of influence the ship is in. */
  ref?: number;
  pos: V3;
  /** Position / velocity relative to `ref`. */
  relPos: V3;
  vel: V3;
  /** Orientation of the active cabin (the frame the thrust axes are given in). */
  rot: Quat;
  mass: number;
  dryMass: number;
  /** Mass including everything docked to this ship. */
  stackMass: number;
  stackDryMass: number;
  docked: { uid: number; name: string; mass: number }[];
  /** Propellant feeds: what each group of thrusters can actually burn (through its plumbing). */
  fluidNets?: FluidNetInfo[];
  /** Attitude tracker blocks: which cockpit axis each faces, and its saved setting. */
  trackers?: TrackerBlock[];
  thrust: ThrustInfo;
}

/** Axes order: +X, -X, +Y, -Y, +Z, -Z (direction of the push on the ship, cockpit frame). */
export const AXIS_NAMES = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"] as const;

export interface ThrustInfo {
  axes: AxisThrust[];
  thrusters: ThrusterInfo[];
}

export interface AxisThrust {
  /** Thrust available on this axis now (N). */
  available: number;
  max: number;
  count: number;
}

export interface ThrusterInfo {
  kind: string;
  /** Index into AXIS_NAMES. */
  dir: number;
  available: number;
  max: number;
  /** Indexes into CraftDetail.fluidNets this thruster draws from. */
  nets?: number[];
  /** Exhaust velocity (m/s) for the propellant it can reach; absent = propellant-free. */
  veHint?: number;
}

export interface FluidNetInfo {
  index: number;
  massKg: number;
  fluids: { id: string; name: string; massKg: number }[];
}

export interface TrackerBlock {
  pos: [number, number, number];
  /** Axis index (AXIS_NAMES) in the cockpit frame that the tracker points. */
  forward: number;
  on: boolean;
  mode: string;
  invert: boolean;
}

// ---- derived readouts for the focus ship (TickMsg.flight) -----------------------------------------

/** Delta-v available along one cockpit axis, using only the thruster kinds planning uses. */
export interface DvInfo {
  /** Axis index (AXIS_NAMES). */
  axis: number;
  /** m/s; Infinity for propellant-free thrust; NaN if unknown. */
  dv: number;
  /** Effective exhaust velocity (m/s). */
  ve: number;
  /** Labels of thruster kinds on this axis without a known exhaust velocity. */
  unknown: string[];
  /** Propellant (kg) those thrusters can reach. */
  propellant: number;
  /** "networks": from the thrusters' own feeds; "massDiff": wet − dry estimate; "none". */
  source: "networks" | "massDiff" | "none";
}

/** The HUD's clock / compass reading at a point ("GMT-11 14:23", "035.7°E", "-026.1°N"). */
export interface HudClock {
  label: string;
  lonLabel: string;
  latLabel: string;
}

/** What the HUD shows at a point along the path: clock, speed relative to the body, apsides (km). */
export interface HudReading extends HudClock {
  speed: number;
  peKm: number;
  /** Infinity when escaping. */
  apKm: number;
}

/** One thruster kind on the focus ship, for the "Plan with" checkboxes. */
export interface ThrusterKindInfo {
  kind: string;
  /** Human name ("Ion", "Chemical", …). */
  label: string;
  count: number;
  /** Total thrust of that kind (N). */
  force: number;
  /** Used for planning (not switched off under "Plan with"). */
  enabled: boolean;
}

export interface FlightInfo {
  /** Body whose SoI the ship is in. */
  ref: number;
  altitude: number;
  speed: number;
  /** Periapsis / apoapsis altitude above the surface (m); apoapsis Infinity when open. */
  pe: number;
  ap: number;
  e: number;
  /** Inclination from world Y (rad). */
  inc: number;
  /** Orbital period (s); Infinity when open. */
  period: number;
  /** Gravity at the ship (m/s²). */
  gravity: number;
  /** Strongest axis' thrust / weight. */
  twr: number;
  /** Orbital frame at the ship (unit vectors, world axes): prograde, normal, radial-out. */
  pro: V3;
  nrm: V3;
  rad: V3;
  /** HUD clock / compass right now. */
  hud?: HudClock;
  /** Delta-v on the best axis (planning thrusters only). */
  dv: DvInfo;
  /** Delta-v per axis (index = AXIS_NAMES); null where the axis has no thrusters. */
  dvByAxis: (number | null)[];
  /** Thruster kinds on the ship, for "Plan with". */
  kinds: ThrusterKindInfo[];
}

// ---- the shared plan (server → every page) ----------------------------------------------------------

/** vector: vector free-aim, the theoretical ideal: each burn's direction held relative to prograde / normal / radial throughout. */
export type Control = "free" | "tracker1" | "tracker2" | "vector";
export type Track = "velocity" | "radial" | "orbital" | "circularize" | "hold";

/**
 * Planner inputs exactly as typed in the form (strings for number fields, "" = blank/auto). The
 * server parses them; pages just mirror them so every device shows the same form.
 */
export interface PlanSettings {
  /** Wanted periapsis altitude at the target body (m). */
  alt: string;
  /** Final plane: "belt:<i>" (the target's i-th belt), "y" (world Y) or "any". */
  plane: string;
  /** Inclination from that plane (°). */
  inc: string;
  /** Earliest first burn, seconds from now. */
  lead: string;
  objective: "minDv" | "fastest";
  /** Δv budget (m/s); "" = what the ship has. */
  budget: string;
  /** Count the capture burn. */
  capture: boolean;
  /** Rendezvous: stop this far behind the ship (m). */
  standoff: string;
  /** Plan transfers as an ion cruise: main engines near planets, ion drive for the long burns between. */
  cruise: boolean;
  /** Orbit change around the current body: Pe / Ap altitude (m; "" Pe = keep the current Pe, "" Ap = circular). */
  orbitPe: string;
  orbitAp: string;
  /** Orbit change plane: "keep", "y" (world Y) or "belt:i" (a belt of the current body); inclination from it (°). */
  orbitPlane: string;
  orbitInc: string;
  /** Route over/under asteroid belts (rendezvous and orbit changes). */
  avoid: boolean;
  /** Rendezvous: belt clearance (m); "" = auto. */
  clear: string;
}

export interface PlanStateMsg {
  type: "planState";
  /** Bumped on every change. */
  rev: number;
  control: Control;
  /** The user picked the flight control (otherwise the server picks one from the ship's trackers). */
  controlChosen: boolean;
  /** Model burns as finite (integrated) instead of impulsive. */
  finiteBurns: boolean;
  /** Thruster kinds left out of planning. */
  disabledKinds: string[];
  /** Target body uid, or another ship's uid (rendezvous); at most one is set. */
  targetBody?: number;
  targetShip?: number;
  settings: PlanSettings;
  /** Why the plan last changed when it wasn't a user action (e.g. "auto-corrected after autosave: …"). */
  note?: string;
  /** Planner status line; busy while the server is planning. */
  status: { busy: boolean; text: string };
  /** Maneuver nodes, in time order. */
  nodes: NodeMsg[];
  /** Tracker burns to fly, in time order (burns that can't be flown are included, with `problem`). */
  schedules: BurnScheduleMsg[];
  /** Electric energy (J) all the plan's ion burns use; absent = none. */
  energy?: number;
  /** What an ion-cruise plan would fire: main engines and the ion drive (both non-empty = available). */
  mainKinds: string[];
  cruiseKinds: string[];
  /** A live craft state is coming in (live feed) rather than autosaves only. */
  live: boolean;
  /** The last planned transfer / rendezvous. */
  plan?: PlanSummary;
}

export interface NodeMsg {
  id: number;
  /** Game time of the burn centre (s). */
  t: number;
  /** [prograde, normal, radial] m/s. */
  dv: V3;
  track?: Track;
  circular?: boolean;
  dvMag: number;
  /** When the (finite) burn starts / ends (game s). */
  start: number;
  end: number;
  /** HUD clock at start / end along the predicted path. */
  startClock?: string;
  endClock?: string;
  /** Hand-flown (untracked) burn: how to split it over the thrust axes. */
  table?: BurnTable;
  /** Tracked burn flown with this ship's trackers. */
  schedule?: BurnScheduleMsg;
  /** Tracked burn but the ship has no tracker blocks. */
  noTrackers?: boolean;
  /** Thruster kinds this burn fires (e.g. ["ThrusterIon"]); absent = every kind enabled for planning. */
  kinds?: string[];
  /** Ion cruise burn: stop it early if the ship enters another body's SoI (the plan assumes so). */
  stopAtEntry?: boolean;
  /**
   * Vector free-aim burn (track "hold"): keep ship axis `axis` (AXIS_NAMES) pointing along `dir`, a unit
   * vector in the orbital frame [prograde, normal, radial-out] of the body whose SoI the ship is in
   * (re-aim continuously as the orbit turns), at full thrust from `start` to `end`.
   */
  /** Electric energy (J) this burn's ion thrusters use; absent = none. */
  energy?: number;
  hold?: {
    dir: V3; axis: number; axisName: string;
    /** The frame is the orbit relative to this body (a capture that may start before entering its SoI). */
    relTo?: string;
  };
}

export interface BurnTable {
  axes: { axis: string; dv: number; throttle: number; time: number }[];
  /** Mixed-axis burn time (s) and efficiency (0..1). */
  burnTime: number;
  efficiency: number;
  /** Rotate this axis onto the burn instead. */
  bestAxis: string;
  bestBurnTime: number;
}

export interface BurnHoldMsg {
  /** Craft axis (AXIS_NAMES index); -1 = orbit lock (the game's circularize assist). */
  axis: number;
  /** Short key name ("FORWARD", "ORBIT LOCK"). */
  key: string;
  /** Long name ("forward thrust (+Z)"). */
  name: string;
  /** Lower-case axis word ("forward", "orbit lock"). */
  word: string;
  /** What it does in orbit ("prograde", "zenith", …). */
  does: string;
  dv: number;
  /** Game time this key is pressed / released (keys are flown one after another). */
  begin: number;
  release: number;
  /** HUD clock at release. */
  releaseClock?: string;
}

export interface BurnScheduleMsg {
  nodeId: number;
  start: number;
  end: number;
  /** Why this burn can't be flown with the trackers (then holds may be empty). */
  problem?: string;
  /** Tracker settings to make before the burn. */
  settings: { tracker: string; mode: string; invert: boolean }[];
  holds: BurnHoldMsg[];
  hudStart?: HudReading;
  hudEnd?: HudReading;
  /** HUD clock at the start. */
  startClock?: string;
  /** Two trackers on a non-circular orbit: flight-path angle (°) at the burn. */
  fpaDeg?: number;
  /** Real seconds per HUD clock minute at the burn (the clock is coarse when large). */
  clockTick?: number;
}

export interface TransferOptionMsg {
  dep: number;
  tof: number;
  arrival: number;
  depDv: number;
  /** Capture burn (transfer) or match burn (rendezvous). */
  capDv: number;
  total: number;
  /** Rendezvous: mid-course burn of a route lifted over the belt. */
  midDv?: number;
}

export interface PlanSummary {
  kind: "local" | "interplanetary" | "parent" | "correction" | "rendezvous" | "orbit" | "unsupported";
  targetName: string;
  /** Body actually aimed at (an ancestor of the target in multi-hop cases; the ship's body for a rendezvous). */
  viaName: string;
  viaRadius: number;
  ship?: { uid: number; name: string };
  options: TransferOptionMsg[];
  /** Index into options; -1 when the chosen option isn't one of them (picked on the porkchop). */
  chosenIndex: number;
  chosen?: TransferOptionMsg;
  budget?: number;
  includeCapture: boolean;
  hohmann?: { dv1: number; dv2: number; tof: number };
  phase?: { current: number; required: number; waitTime: number };
  ejection?: { nuInf: number; outOfPlaneDeg: number };
  refine?: { encounter: boolean; targetPe: number; closest: number };
  captureDv?: number;
  planeLabel?: string;
  planeDv?: number;
  midcourseDv?: number;
  rendezvous?: { arrival: number; miss: number; standoff: number; drift?: number };
  /** Total Δv over departure × time-of-flight (row-major: index = i·tofs.length + j); non-finite = no solution. */
  porkchop?: { deps: number[]; tofs: number[]; dv: number[] };
  /** Ion cruise plan: the two cruise burns (Δv, duration), the coast between, main-engine Δv, SoI arrival. */
  /** Orbit change: wanted / predicted Pe and Ap radii (m from centre), shape and plane Δv, time in a belt (s). */
  orbit?: { rp: number; ra: number; rpGot: number; raGot: number; shapeDv: number; planeDv: number; beltTime: number };
  cruise?: { accelDv: number; brakeDv: number; accelTime: number; brakeTime: number; coast: number; mainDv: number; arrival: number };
  notes: string[];
}

// ---- the predicted path, for drawing (server → every page, when it changes) -------------------------

/**
 * Patched-conic display: a section is drawn relative to its frame body. Where that body is drawn
 * depends on the page's display frame D (the focused body, or the ship's SoI body): a frame that is
 * D, or not inside D, sits at its live position (TickMsg.bodies). A frame inside D (an encounter)
 * sits at liveD + (anchor.bodies[frame] − anchor.bodies[D]), i.e. where it will be at the anchor time.
 */
export interface PredictionMsg {
  type: "prediction";
  /** Game time the prediction starts. */
  t0: number;
  anchors: Anchor[];
  sections: SectionMsg[];
  events: EventMsg[];
  /** Δv direction of each planned burn, at the node. */
  arrows: { frame: number; anchor: number; r: V3; dir: V3 }[];
  /** Dashed joins where a section ends in one frame and the next starts in another. */
  links: { a: AnchoredPoint; b: AnchoredPoint }[];
  /** Closest approach to the target body or ship. */
  approach?: ApproachMsg;
  /** Rendezvous target ship's orbit (closed polyline relative to its frame). */
  shipOrbit?: { frame: number; anchor: number; points: V3[] };
}

export interface Anchor {
  t: number;
  /** World position of every body at time t, by uid. */
  bodies: Record<number, V3>;
}

export interface AnchoredPoint {
  frame: number;
  anchor: number;
  r: V3;
}

export interface SectionMsg {
  frame: number;
  anchor: number;
  t0: number;
  t1: number;
  /** Polyline relative to the frame body (m). */
  points: V3[];
  /** A finite burn (integrated thrust arc). */
  burn: boolean;
  /** After a planned burn (drawn dashed). */
  planned: boolean;
  /** Node applied at the start of this section. */
  node?: number;
  /** First section of a visit to this frame (an encounter ghost is drawn there). */
  firstInFrame: boolean;
}

export type EventKind = "Pe" | "Ap" | "Exit" | "Entry" | "Impact" | "Node" | "BurnEnd" | "Closest";

export interface EventMsg {
  kind: EventKind;
  t: number;
  frame: number;
  anchor: number;
  /** Section index (for colour). */
  section: number;
  /** Position relative to the frame body (m). */
  r: V3;
  /** Altitude above the frame body's surface (m). */
  alt: number;
  /** Entry / Exit: the body entered / left. */
  body?: number;
}

export interface ApproachMsg {
  kind: "body" | "ship";
  name: string;
  frame: number;
  anchor: number;
  t: number;
  /** Our position and the target's, relative to the frame (m). */
  a: V3;
  b: V3;
  d: number;
  /** Ship: relative speed there (m/s). */
  vrel?: number;
  /** Body: its radius, for the ghost. */
  radius?: number;
}

// ---- other server messages ----------------------------------------------------------------------------

export interface LogMsg {
  type: "log";
  level: string;
  text: string;
}

export interface HelloMsg {
  type: "hello";
  /** Shown in the header (e.g. "save: Good"). */
  source?: string;
  /** Wall-clock time (ms since epoch) the autosave being shown was written. */
  savedAt?: number;
  /** Game time (s) of that autosave. */
  saveTime?: number;
  /** Server build version. */
  version?: string;
}

export type ServerMsg = SystemMsg | TickMsg | LogMsg | HelloMsg | PlanStateMsg | PredictionMsg;

// ---- page → server ----------------------------------------------------------------------------------

export type Command =
  | { op: "target"; body?: number; ship?: number }
  /** Change some planner inputs (merged into the current settings). */
  | { op: "settings"; settings: Partial<PlanSettings> }
  | { op: "control"; control: Control }
  | { op: "kind"; kind: string; enabled: boolean }
  | { op: "finite"; on: boolean }
  /** Plan a transfer / rendezvous to the target; correction = re-aim from the current path keeping the arrival. */
  | { op: "plan"; correction?: boolean }
  /** Use another option of the current plan: a table row, or a porkchop cell. */
  | { op: "choose"; index: number }
  | { op: "choose"; dep: number; tof: number }
  | { op: "simple"; kind: "cAp" | "cPe" | "apAt" | "add" }
  /** Plan an orbit change around the current body from the orbit* settings. */
  | { op: "orbit" }
  | { op: "editNode"; id: number; t?: number; dv?: V3 }
  | { op: "deleteNode"; id: number }
  | { op: "clear" };

/**
 * Live craft state (any client → server): the focus ship's position and velocity relative to the body
 * whose SoI it is in (game world axes, m and m/s) at game time `seconds`. Send about once a second;
 * while it keeps coming (within 15 s), the server uses it instead of the autosave and trims an ion
 * cruise every few minutes.
 */
export interface LiveMsg {
  type: "live";
  /** The ship's construct uid (0 = the focus ship). */
  uid: number;
  /** uid of the body whose SoI the ship is in. */
  ref: number;
  pos: V3;
  vel: V3;
  seconds: number;
}

export interface CommandMsg {
  type: "cmd";
  cmd: Command;
}

/** Last plan's inputs and result, for bug reports: GET /plan-snapshot.json. */

export const massOf = (f: CraftDetail) => (f.stackMass > 0 ? f.stackMass : f.mass);
export const dryMassOf = (f: CraftDetail) => (f.stackDryMass > 0 ? f.stackDryMass : f.dryMass);
