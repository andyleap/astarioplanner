// three.js map view. Floating origin around the focused object; 1 scene unit = 1 km.
// Game axes are left-handed (Unity); we flip Z to get three.js' right-handed space.
//
// Patched-conic display follows KSP's convention: everything is drawn relative to a *display
// frame* (the focused body, or the craft's current SoI body). Patches in that frame or any
// ancestor frame are drawn around the body's current position. Patches inside a *descendant*
// SoI (encounters) are drawn around where that body will be at the encounter, offset from the
// display body, with a ghost of the body there.
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { CSS2DObject, CSS2DRenderer } from "three/examples/jsm/renderers/CSS2DRenderer.js";
import { Line2 } from "three/examples/jsm/lines/Line2.js";
import { LineGeometry } from "three/examples/jsm/lines/LineGeometry.js";
import { LineMaterial } from "three/examples/jsm/lines/LineMaterial.js";
import type { AnchoredPoint, BodyInfo, PredictionMsg, Quat, RingInfo, V3 } from "../protocol";
import { store } from "../store";
import { fmtDist, fmtDuration } from "../ui/format";

const add = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
function qRotate(q: Quat, v: V3): V3 {
  const [x, y, z, w] = q;
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)];
}

const S = 1 / 1000;
/** KSP-like patch palette: current orbit, then successive patches. */
const PATCH_COLORS = [0x4fc3f7, 0xffa726, 0xce93d8, 0x9ccc65, 0xef5350, 0xfff176, 0x4dd0e1, 0xf48fb1];
const AXIS_COLORS = [0xff5252, 0xff5252, 0x69f0ae, 0x69f0ae, 0x448aff, 0x448aff];
const KIND_COLORS: Record<string, number> = {
  Star: 0xffd54f, SurfaceBody: 0x8d9fb5, GasBody: 0xd7a86e, BlackHole: 0x222222,
};

export type Focus = { kind: "craft" } | { kind: "body"; uid: number };

/**
 * Remove all children of `group`, freeing GPU resources and CSS2D label elements.
 * (CSS2DObject only removes its DOM element when *it* is removed, not when an ancestor is,
 * and Object3D.clear() never disposes geometries/materials.)
 * ArrowHelper geometries and the shared SoI ring geometry are never disposed.
 */
function disposeChildren(group: THREE.Object3D) {
  for (const child of [...group.children]) {
    child.traverse((o) => {
      if (o instanceof CSS2DObject) o.element.remove();
      const shared = o.parent instanceof THREE.ArrowHelper || o instanceof THREE.ArrowHelper || o.userData.sharedGeometry;
      const m = o as THREE.Mesh;
      if (m.geometry && !shared) m.geometry.dispose();
      const mat = m.material as THREE.Material | THREE.Material[] | undefined;
      if (Array.isArray(mat)) mat.forEach((x) => x.dispose());
      else mat?.dispose();
    });
    group.remove(child);
  }
}

/** Unit circle in the XY plane, used for camera-facing SoI rings. */
const RING_GEOMETRY = (() => {
  const pts: number[] = [];
  for (let i = 0; i <= 128; i++) {
    const a = (i / 128) * Math.PI * 2;
    pts.push(Math.cos(a), Math.sin(a), 0);
  }
  return new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
})();

function soiRing(radius: number, color: number, opacity: number) {
  const ring = new THREE.Line(RING_GEOMETRY, new THREE.LineBasicMaterial({ color, transparent: true, opacity, depthWrite: false }));
  ring.scale.setScalar(radius * S);
  ring.userData = { billboard: true, sharedGeometry: true };
  return ring;
}

/** Asteroid belt: translucent annulus in the ring plane (not rotating with the body). */
function beltMesh(ring: RingInfo) {
  const m = new THREE.Mesh(
    new THREE.RingGeometry(ring.inner * S, ring.outer * S, 160, 1),
    new THREE.MeshBasicMaterial({ color: 0xbcaaa4, transparent: true, opacity: 0.18, side: THREE.DoubleSide, depthWrite: false }),
  );
  const n = new THREE.Vector3(ring.axis[0], ring.axis[1], -ring.axis[2]).normalize(); // scene flips Z
  if (n.lengthSq() > 0) m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), n);
  const edges = [ring.inner, ring.outer].map((r) => {
    const l = new THREE.Line(RING_GEOMETRY, new THREE.LineBasicMaterial({ color: 0xd7ccc8, transparent: true, opacity: 0.45, depthWrite: false }));
    l.scale.setScalar(r * S);
    l.userData = { sharedGeometry: true };
    return l;
  });
  m.add(...edges);
  return m;
}

function label(text: string, cls: string, cx = 0.5, cy = 1.4) {
  const el = document.createElement("div");
  el.className = `label ${cls}`;
  el.textContent = text;
  const o = new CSS2DObject(el);
  o.center.set(cx, cy);
  return o;
}

interface BodyObj {
  body: BodyInfo;
  group: THREE.Group;
  mesh: THREE.Mesh;
  dot: THREE.Points;
  soi?: THREE.Line;
  orbit?: THREE.Line;
  label: CSS2DObject;
}

/** Anchored object: positioned each frame at anchor(frame, anchor) + r. */
interface Anchored {
  obj: THREE.Object3D;
  frame: number;
  anchor: number;
  r: V3;
}

/** Connector between the end of one patch and the start of the next (drawn in different frames). */
interface Link {
  line: THREE.Line;
  a: AnchoredPoint;
  b: AnchoredPoint;
}

export class MapView {
  readonly renderer: THREE.WebGLRenderer;
  readonly labels: CSS2DRenderer;
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  focus: Focus = { kind: "craft" };
  showSoi = true;

  private origin: V3 = [0, 0, 0];
  private bodies = new Map<number, BodyObj>();
  private trajGroup = new THREE.Group();
  private craftGroup = new THREE.Group();
  private othersGroup = new THREE.Group();
  private gizmo = new THREE.Group();
  private axisArrows: THREE.ArrowHelper[] = [];
  private orbArrows: THREE.ArrowHelper[] = [];
  private anchored: Anchored[] = [];
  private links: Link[] = [];
  private lineMaterials: LineMaterial[] = [];
  private lastFocusKey = "";
  private builtFor?: number;
  /** The prediction the current trajectory objects were built from (anchors are read from it). */
  private pred?: PredictionMsg;

  constructor(private host: HTMLElement) {
    this.renderer = new THREE.WebGLRenderer({ antialias: true, logarithmicDepthBuffer: true });
    this.renderer.setPixelRatio(window.devicePixelRatio);
    host.appendChild(this.renderer.domElement);
    this.labels = new CSS2DRenderer();
    this.labels.domElement.className = "labels";
    host.appendChild(this.labels.domElement);

    this.camera = new THREE.PerspectiveCamera(50, 1, 1e-6, 1e9);
    this.camera.position.set(0, 2000, 4000);
    this.controls = new OrbitControls(this.camera, this.labels.domElement);
    this.controls.enableDamping = true;
    this.controls.zoomSpeed = 1.6;
    this.controls.minDistance = 1e-3;
    this.controls.maxDistance = 1e8;

    this.scene.add(new THREE.AmbientLight(0xffffff, 0.35));
    const sun = new THREE.DirectionalLight(0xffffff, 1.2);
    sun.position.set(1, 1, 1);
    this.scene.add(sun);
    this.scene.add(this.trajGroup, this.craftGroup, this.othersGroup);

    const marker = new THREE.Points(
      new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute([0, 0, 0], 3)),
      new THREE.PointsMaterial({ color: 0x00e5ff, size: 9, sizeAttenuation: false }),
    );
    this.craftGroup.add(marker, this.gizmo);
    for (let k = 0; k < 6; k++) {
      const a = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, AXIS_COLORS[k], 0.25, 0.12);
      this.axisArrows.push(a);
      this.gizmo.add(a);
    }
    for (const c of [0xc6ff00, 0xe040fb, 0x40c4ff]) {
      const a = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, c, 0.2, 0.1);
      this.orbArrows.push(a);
      this.gizmo.add(a);
    }

    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
    store.on((what) => {
      if (what === "system") this.buildBodies();
      if (what === "prediction") this.buildTrajectory();
    });
    const loop = () => {
      requestAnimationFrame(loop);
      this.frame();
    };
    loop();
  }

  setFocus(f: Focus) {
    this.focus = f;
    this.lastFocusKey = "";
    this.buildTrajectory();
  }

  private resize() {
    const w = this.host.clientWidth, h = this.host.clientHeight;
    this.renderer.setSize(w, h);
    this.labels.setSize(w, h);
    this.camera.aspect = w / Math.max(1, h);
    this.camera.updateProjectionMatrix();
    for (const m of this.lineMaterials) m.resolution.set(w, h);
  }

  private toScene(p: V3, out = new THREE.Vector3()) {
    return out.set((p[0] - this.origin[0]) * S, (p[1] - this.origin[1]) * S, -(p[2] - this.origin[2]) * S);
  }
  private static dir(p: V3, s = S) {
    return new THREE.Vector3(p[0] * s, p[1] * s, -p[2] * s);
  }

  private bodyWorld(uid: number): V3 | undefined {
    return store.live.get(uid)?.pos;
  }

  /** The body everything is drawn relative to (uid). */
  private displayFrame(): number | undefined {
    if (this.focus.kind === "body") return this.focus.uid;
    return store.tick?.flight?.ref;
  }

  /**
   * Where to draw something expressed in `frame` coordinates, for the anchor it was predicted at.
   * A frame that is the display frame D, or isn't inside D, sits at its live position. A frame inside
   * D (an encounter) sits at liveD + (where it will be - where D will be) at the anchor time.
   */
  private anchor(frame: number, anchor: number): V3 | undefined {
    const live = this.bodyWorld(frame), D = this.displayFrame();
    if (D == null || frame === D || !store.isDescendant(frame, D)) return live;
    const liveD = this.bodyWorld(D);
    const a = this.pred?.anchors[anchor];
    const f = a?.bodies[frame], d = a?.bodies[D];
    if (!liveD || !f || !d) return live;
    return add(liveD, sub(f, d));
  }

  private fatLine(points: THREE.Vector3[], color: number, width: number, dashed: boolean, opacity = 1) {
    const g = new LineGeometry();
    g.setPositions(points.flatMap((p) => [p.x, p.y, p.z]));
    const span = points.reduce((m, p) => Math.max(m, p.length()), 1e-9);
    const mat = new LineMaterial({
      color, linewidth: width, dashed, transparent: opacity < 1, opacity,
      dashSize: span * 0.05, gapSize: span * 0.035, worldUnits: false,
    });
    mat.resolution.set(this.host.clientWidth, this.host.clientHeight);
    this.lineMaterials.push(mat);
    const line = new Line2(g, mat);
    if (dashed) line.computeLineDistances();
    return line;
  }

  // ------------------------------------------------------------------ build

  private buildBodies() {
    for (const o of this.bodies.values()) {
      disposeChildren(o.group);
      this.scene.remove(o.group);
      if (o.orbit) {
        o.orbit.geometry.dispose();
        (o.orbit.material as THREE.Material).dispose();
        this.scene.remove(o.orbit);
      }
    }
    this.bodies.clear();
    for (const b of store.system?.bodies ?? []) {
      const group = new THREE.Group();
      const color = KIND_COLORS[b.kind] ?? 0x9e9e9e;
      const mesh = new THREE.Mesh(
        new THREE.SphereGeometry(b.radius * S, 48, 24),
        b.kind === "Star"
          ? new THREE.MeshBasicMaterial({ color })
          : new THREE.MeshStandardMaterial({ color, roughness: 0.9 }),
      );
      const dot = new THREE.Points(
        new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute([0, 0, 0], 3)),
        new THREE.PointsMaterial({ color, size: 6, sizeAttenuation: false }),
      );
      group.add(mesh, dot);
      let soi: THREE.Line | undefined;
      if (isFinite(b.soiRadius) && b.soiRadius > 0 && b.parent != null) {
        soi = soiRing(b.soiRadius, 0x7986cb, 0.35);
        group.add(soi);
      }
      const lbl = label(b.name, "body", -0.15, 1.1);
      lbl.element.onclick = () => this.setFocus({ kind: "body", uid: b.uid });
      group.add(lbl);
      for (const ring of b.rings ?? []) group.add(beltMesh(ring));

      let orbit: THREE.Line | undefined;
      if (b.parent != null && b.orbitPath && b.orbitPath.length > 1) {
        const pts = b.orbitPath.map((p) => MapView.dir(p));
        orbit = new THREE.Line(
          new THREE.BufferGeometry().setFromPoints(pts),
          new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.3 }),
        );
        this.scene.add(orbit);
      }
      this.scene.add(group);
      this.bodies.set(b.uid, { body: b, group, mesh, dot, soi, orbit, label: lbl });
    }
  }

  private place(obj: THREE.Object3D, frame: number, anchor: number, r: V3 = [0, 0, 0]) {
    this.trajGroup.add(obj);
    this.anchored.push({ obj, frame, anchor, r });
  }

  private point(p: THREE.Vector3, color: number, size: number) {
    return new THREE.Points(
      new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute([p.x, p.y, p.z], 3)),
      new THREE.PointsMaterial({ color, size, sizeAttenuation: false }));
  }

  private buildTrajectory() {
    disposeChildren(this.trajGroup);
    this.anchored = [];
    this.links = [];
    this.lineMaterials = []; // disposed with their lines above
    const pred = store.prediction, D = this.displayFrame();
    this.builtFor = D;
    this.pred = pred;
    if (!pred) return;
    const now = store.tick?.seconds ?? 0;
    const anchorT = (i: number) => pred.anchors[i]?.t ?? pred.t0;

    pred.sections.forEach((s, i) => {
      if (s.points.length < 2) return;
      const pts = s.points.map((p) => MapView.dir(p));
      const color = s.burn ? 0xff6d00 : PATCH_COLORS[i % PATCH_COLORS.length];
      const line = this.fatLine(pts, color, s.burn ? 4 : s.planned ? 2 : 2.5, s.planned && !s.burn);
      const group = new THREE.Group();
      group.add(line);
      // encounter patch: ghost body + SoI ring + label at its encounter-time position
      const fb = store.body(s.frame);
      if (fb && D != null && s.firstInFrame && s.frame !== D && store.isDescendant(s.frame, D)) {
        const ghost = new THREE.Mesh(
          new THREE.SphereGeometry(fb.radius * S, 24, 12),
          new THREE.MeshBasicMaterial({ color, wireframe: true, transparent: true, opacity: 0.35 }),
        );
        group.add(ghost, soiRing(fb.soiRadius, color, 0.35),
          label(`${fb.name} · T+${fmtDuration(anchorT(s.anchor) - now)}`, "ghost", -0.1, -0.4));
      }
      this.place(group, s.frame, s.anchor);
    });

    // event markers, anchored like their patch
    for (const ev of pred.events) {
      const color = PATCH_COLORS[ev.section % PATCH_COLORS.length];
      const css = `#${color.toString(16).padStart(6, "0")}`;
      const text =
        ev.kind === "Pe" || ev.kind === "Ap" ? `${ev.kind} ${fmtDist(ev.alt)}`
        : ev.kind === "Entry" ? `▶ ${ev.body != null ? store.name(ev.body) : ""}`
        : ev.kind === "Exit" ? `◀ ${ev.body != null ? store.name(ev.body) : ""}`
        : ev.kind === "Impact" ? "✕ Impact"
        : ev.kind === "Node" ? "◆ Burn start"
        : ev.kind === "BurnEnd" ? "■ Burn end" : ev.kind;
      const g = new THREE.Group();
      const l = label(text, `event ev-${ev.kind}`, 0.5, ev.kind === "Ap" || ev.kind === "Exit" ? 1.5 : -0.5);
      l.element.style.borderColor = css;
      l.element.title = `${ev.kind} in ${fmtDuration(ev.t - now)} (${store.name(ev.frame)})`;
      g.add(this.point(new THREE.Vector3(), color, 7), l);
      this.place(g, ev.frame, ev.anchor, ev.r);
    }

    // node dv arrows (anchored at the node point)
    for (const a of pred.arrows) {
      const d = new THREE.Vector3(a.dir[0], a.dir[1], -a.dir[2]);
      if (d.lengthSq() === 0) continue;
      const arr = new THREE.ArrowHelper(d.normalize(), new THREE.Vector3(), 1, 0xff9800);
      arr.userData.scaleWithCamera = 2.5;
      this.place(arr, a.frame, a.anchor, a.r);
    }

    // SoI transitions: connect where one patch ends and the next begins
    for (const l of pred.links) {
      const g = new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute(new Float32Array(6), 3));
      const line = new THREE.Line(g, new THREE.LineDashedMaterial({ color: 0xbdbdbd, dashSize: 1, gapSize: 1, transparent: true, opacity: 0.7 }));
      line.frustumCulled = false;
      this.trajGroup.add(line);
      this.links.push({ line, a: l.a, b: l.b });
    }

    // rendezvous target: its orbit (dashed)
    const so = pred.shipOrbit;
    if (so && so.points.length > 1)
      this.place(this.fatLine(so.points.map((p) => MapView.dir(p)), 0xff9800, 1.2, true, 0.6), so.frame, so.anchor);

    this.buildApproach(pred, now);
  }

  /** Where we pass closest to the target body or ship. */
  private buildApproach(pred: PredictionMsg, now: number) {
    const ca = pred.approach;
    if (!ca) return;
    if (ca.kind === "body" && ca.frame === store.targetBodyUid) return; // encounter: the patch itself shows it
    const a = MapView.dir(ca.a), b = MapView.dir(ca.b);
    const g = new THREE.Group();
    g.add(this.fatLine([a, b], 0xffffff, 1.2, true, 0.7));
    const text = ca.kind === "ship"
      ? `${ca.name} ${fmtDist(ca.d)} · ${ca.vrel != null && isFinite(ca.vrel) ? `${ca.vrel.toFixed(1)} m/s · ` : ""}T+${fmtDuration(ca.t - now)}`
      : `CA ${fmtDist(ca.d)} · T+${fmtDuration(ca.t - now)}`;
    const l = label(text, "ca", 0.5, -0.6);
    l.position.copy(a);
    g.add(this.point(a, 0xffffff, 8), this.point(b, 0xff9800, 8), l);
    if (ca.kind === "body" && ca.radius) {
      const ghost = new THREE.Mesh(
        new THREE.SphereGeometry(ca.radius * S, 24, 12),
        new THREE.MeshBasicMaterial({ color: 0xff9800, wireframe: true, transparent: true, opacity: 0.4 }),
      );
      ghost.position.copy(b);
      g.add(ghost);
    }
    this.place(g, ca.frame, ca.anchor);
  }

  // ------------------------------------------------------------------ per frame

  private frame() {
    const tick = store.tick;
    if (tick) {
      if (this.displayFrame() !== this.builtFor) this.buildTrajectory(); // SoI change / focus change
      const focusKey = this.focus.kind === "craft" ? "craft" : `b${this.focus.uid}`;
      let originNew: V3 | undefined;
      if (this.focus.kind === "craft" && tick.focus) originNew = tick.focus.pos;
      else if (this.focus.kind === "body") originNew = this.bodyWorld(this.focus.uid);
      if (!originNew && tick.focus) originNew = tick.focus.pos;
      if (originNew) this.origin = originNew;
      if (focusKey !== this.lastFocusKey && originNew) {
        this.lastFocusKey = focusKey;
        const b = this.focus.kind === "body" ? store.body(this.focus.uid) : store.focusFrame;
        const fl = tick.flight;
        const d = this.focus.kind === "body" && b ? b.radius * S * 8 : (fl && b ? (b.radius + fl.altitude) * S * 3 : 100);
        this.controls.target.set(0, 0, 0);
        this.camera.position.set(0, d * 0.6, d);
      }
      const camDist = this.camera.position.distanceTo(this.controls.target);
      const scaleK = camDist * 0.012;

      for (const o of this.bodies.values()) {
        const w = this.bodyWorld(o.body.uid);
        if (!w) continue;
        this.toScene(w, o.group.position);
        if (o.soi) o.soi.visible = this.showSoi;
        if (o.orbit && o.body.parent != null) {
          const pw = this.bodyWorld(o.body.parent);
          if (pw) this.toScene(pw, o.orbit.position);
        }
        o.label.element.classList.toggle("target", o.body.uid === store.targetBodyUid);
      }
      for (const a of this.anchored) {
        const w = this.anchor(a.frame, a.anchor);
        if (w) this.toScene(add(w, a.r), a.obj.position);
        const k = a.obj.userData.scaleWithCamera as number | undefined;
        if (k) (a.obj as THREE.ArrowHelper).setLength(scaleK * 6 * k, scaleK * 6 * k * 0.2, scaleK * 6 * k * 0.1);
      }
      for (const l of this.links) {
        const wa = this.anchor(l.a.frame, l.a.anchor), wb = this.anchor(l.b.frame, l.b.anchor);
        if (!wa || !wb) { l.line.visible = false; continue; }
        const pa = this.toScene(add(wa, l.a.r)), pb = this.toScene(add(wb, l.b.r));
        const pos = l.line.geometry.getAttribute("position") as THREE.BufferAttribute;
        pos.setXYZ(0, pa.x, pa.y, pa.z); pos.setXYZ(1, pb.x, pb.y, pb.z);
        pos.needsUpdate = true;
        l.line.visible = pa.distanceTo(pb) > scaleK * 0.5;
        const m = l.line.material as THREE.LineDashedMaterial;
        m.dashSize = m.gapSize = scaleK * 2;
        l.line.computeLineDistances();
      }
      // camera-facing SoI rings
      this.scene.traverse((o) => {
        if (o.userData.billboard) {
          const parentQ = o.parent ? o.parent.getWorldQuaternion(new THREE.Quaternion()) : new THREE.Quaternion();
          o.quaternion.copy(parentQ.invert().multiply(this.camera.quaternion));
        }
      });
      this.updateCraft(scaleK * 6);
      this.updateOthers();
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    this.labels.render(this.scene, this.camera);
  }

  private updateCraft(gizmoLen: number) {
    const f = store.tick?.focus;
    this.craftGroup.visible = !!f;
    if (!f) return;
    this.toScene(f.pos, this.craftGroup.position);
    // available thrust per cockpit axis (arrow length relative to the strongest axis)
    const maxAvail = Math.max(...f.thrust.axes.map((a) => a.available), 1e-9);
    f.thrust.axes.forEach((ax, k) => {
      const local: V3 = [0, 0, 0];
      local[k >> 1] = k & 1 ? -1 : 1;
      const w = qRotate(f.rot, local);
      const frac = ax.available / maxAvail;
      const a = this.axisArrows[k];
      a.visible = ax.count > 0;
      a.setDirection(MapView.dir(w, 1).normalize());
      a.setLength(Math.max(gizmoLen * (0.3 + 0.7 * frac), 1e-9), gizmoLen * 0.12, gizmoLen * 0.06);
    });
    const fl = store.tick?.flight;
    this.orbArrows.forEach((a) => (a.visible = !!fl));
    if (fl) [fl.pro, fl.nrm, fl.rad].forEach((d, i) => {
      const a = this.orbArrows[i];
      a.setDirection(MapView.dir(d, 1).normalize());
      a.setLength(gizmoLen * 1.2, gizmoLen * 0.15, gizmoLen * 0.08);
    });
  }

  private updateOthers() {
    const t = store.tick;
    if (!t) return;
    const want = t.crafts.filter((c) => c.uid !== t.focus?.uid);
    while (this.othersGroup.children.length > want.length) {
      const c = this.othersGroup.children[0] as THREE.Points;
      c.geometry.dispose();
      (c.material as THREE.Material).dispose();
      this.othersGroup.remove(c);
    }
    while (this.othersGroup.children.length < want.length) {
      const p = new THREE.Points(
        new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute([0, 0, 0], 3)),
        new THREE.PointsMaterial({ color: 0xb0bec5, size: 4, sizeAttenuation: false }),
      );
      this.othersGroup.add(p);
    }
    want.forEach((c, i) => {
      const p = this.othersGroup.children[i] as THREE.Points;
      this.toScene(c.pos, p.position);
      const m = p.material as THREE.PointsMaterial, target = c.uid === store.targetShipUid;
      m.color.setHex(target ? 0xff9800 : 0xb0bec5);
      m.size = target ? 8 : 4;
    });
  }
}
