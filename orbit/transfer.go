package orbit

import (
	"fmt"
	"math"
	"sort"
	"strconv"
	"strings"
)

// Transfer planning: Hohmann estimates, Lambert porkchops, SoI ejection burns, capture burns and
// node refinement against the full patched-conic predictor (so the plan matches what the game will do).
// A mechanical port of web/src/orbit/transfer.ts.

// Control says how burns will be flown.
//   - ControlFree:     manual aim, a fixed inertial direction (the default)
//   - ControlTracker1: one tracker block on (inverse) prograde: tracked prograde / retrograde only
//   - ControlTracker2: two perpendicular trackers ((inverse) prograde + (inverse) zenith, picked per
//     burn for the strongest engines): any orbital-frame direction, tracked
//   - ControlVector: vector free-aim, the theoretical ideal: each burn's direction is held relative
//     to prograde / normal / radial for the whole burn, firing the strongest thruster axis
const (
	ControlFree     = "free"
	ControlTracker1 = "tracker1"
	ControlTracker2 = "tracker2"
	ControlVector   = "vector"
)

// Objectives.
const (
	ObjectiveMinDv   = "minDv"
	ObjectiveFastest = "fastest"
	KindLocal        = "local"
	KindInterplanet  = "interplanetary"
	KindParent       = "parent"
	KindCorrection   = "correction"
	KindRendezvous   = "rendezvous"
	KindUnsupported  = "unsupported"
	MinKeySeconds    = 1.0 // shortest key press worth flying by hand (s)
	tooFast          = "Capture burn"
	captureUntuned   = "Capture (vector aim)"
)

// ---- small JavaScript-compat helpers -----------------------------------------------------------

func fptr(x float64) *float64 { return &x }

// jround is JavaScript Math.round (halves round toward +Infinity).
func jround(x float64) float64 { return math.Floor(x + 0.5) }

// jsign is JavaScript Math.sign.
func jsign(x float64) float64 {
	switch {
	case x > 0:
		return 1
	case x < 0:
		return -1
	}
	return x
}

// toFixed is JavaScript Number.prototype.toFixed (non-finite values print like JavaScript).
func toFixed(x float64, digits int) string {
	switch {
	case math.IsNaN(x):
		return "NaN"
	case math.IsInf(x, 1):
		return "Infinity"
	case math.IsInf(x, -1):
		return "-Infinity"
	}
	return strconv.FormatFloat(x, 'f', digits, 64)
}

func hypotN(xs ...float64) float64 {
	switch len(xs) {
	case 0:
		return 0
	case 3:
		return hypot3(xs[0], xs[1], xs[2])
	}
	s := 0.0
	for _, x := range xs {
		s += x * x
	}
	return math.Sqrt(s)
}

// cat returns a fresh slice: pre followed by more.
func cat(pre []*ManeuverNode, more ...*ManeuverNode) []*ManeuverNode {
	out := make([]*ManeuverNode, 0, len(pre)+len(more))
	out = append(out, pre...)
	return append(out, more...)
}

func hasNote(p *TransferPlan, prefix string) bool {
	for _, n := range p.Notes {
		if strings.HasPrefix(n, prefix) {
			return true
		}
	}
	return false
}

func withNote(p *TransferPlan, note string) *TransferPlan {
	p.Notes = append([]string{note}, p.Notes...)
	return p
}

// ---- final-orbit plane targeting ---------------------------------------------------------------

// PlaneTarget is the wanted plane of the final orbit: angular-momentum direction at angle Inc (rad)
// from Ref. Inc = 0 matches Ref exactly (e.g. an asteroid belt's motion normal); otherwise any
// normal on that cone is accepted (classic inclination target, longitude of node free).
type PlaneTarget struct {
	Ref   V3      `json:"ref"`
	Inc   float64 `json:"inc"`
	Label string  `json:"label,omitempty"`
}

// DesiredNormal is the acceptable orbit normal closest to W.
func DesiredNormal(W V3, pt PlaneTarget) V3 {
	ref := Norm(pt.Ref)
	u := Sub(W, Scale(ref, Dot(W, ref)))
	if Len(u) < 1e-9 {
		axis := V3{0, 1, 0}
		if math.Abs(ref[0]) < 0.9 {
			axis = V3{1, 0, 0}
		}
		u = Norm(Cross(ref, axis))
	} else {
		u = Norm(u)
	}
	return Add(Scale(ref, math.Cos(pt.Inc)), Scale(u, math.Sin(pt.Inc)))
}

// PlaneError is the angle (rad) between an orbit normal and the closest acceptable one.
func PlaneError(W V3, pt PlaneTarget) float64 {
	return math.Acos(jmax(-1, jmin(1, Dot(Norm(W), DesiredNormal(W, pt)))))
}

// MinPlaneAngle is the smallest plane error reachable for an arrival along vInf: B-plane steering
// can only produce orbit normals perpendicular to vInf, whose angles to ref span [a, pi - a] with
// a = asin|v.ref|.
func MinPlaneAngle(vInf V3, pt PlaneTarget) float64 {
	a := math.Asin(jmin(1, math.Abs(Dot(Norm(vInf), Norm(pt.Ref)))))
	return jmax(jmax(0, a-pt.Inc), pt.Inc-(math.Pi-a))
}

// highApo is the apoapsis radius used for the "capture high, change plane slow" route.
func highApo(target *Body, rp float64) float64 { return jmax(rp*1.05, 0.8*target.Soi) }

// PlaneChangeEstimate is the plane-change cost estimate for residual angle delta: the cheaper of a
// low circular orbit or a high-ellipse apoapsis.
func PlaneChangeEstimate(target *Body, rp, delta float64) float64 {
	if !(delta > 0) {
		return 0
	}
	ra := highApo(target, rp)
	vc := math.Sqrt(target.Mu / rp)
	vA := math.Sqrt((2 * target.Mu * rp) / (ra * (ra + rp)))
	return 2 * jmin(vc, vA) * math.Sin(delta/2)
}

// PlaneChangeNode is a plane change onto normal n at the cheaper of the two nodes (line of
// intersection) after t0. It keeps radial velocity and in-plane speed, only rotating the orbit
// plane about r. Nil when the planes coincide.
func PlaneChangeNode(c Conic, n V3, t0 float64) *ManeuverNode {
	l := Cross(c.W, n)
	if Len(l) < 1e-9 {
		return nil
	}
	ln := Norm(l)
	nuL := math.Atan2(Dot(ln, c.Q), Dot(ln, c.P))
	var best *ManeuverNode
	for _, nu := range [2]float64{nuL, nuL + math.Pi} {
		t := NextTimeOfTrue(c, WrapPi(nu), t0)
		if !finite(t) {
			continue
		}
		st := StateAt(c, t)
		r, v := st.R, st.V
		rh := Norm(r)
		vr := Dot(v, rh)
		vPerp := Len(Sub(v, Scale(rh, vr)))
		vNew := Add(Scale(rh, vr), Scale(Norm(Cross(n, rh)), vPerp))
		node := NewNode(t, WorldToDv(r, v, Sub(vNew, v)))
		if best == nil || DvMag(node) < DvMag(best) {
			best = node
		}
	}
	return best
}

// CraftState is the craft's state relative to Frame at time T.
type CraftState struct {
	Frame *Body
	R, V  V3
	T     float64
}

// Hohmann is a Hohmann transfer between circular orbits.
type Hohmann struct {
	R1, R2, Dv1, Dv2, Tof float64
	// Phase is the required phase angle of the target ahead of the departure point at burn time (rad).
	Phase float64
}

// HohmannTransfer is TS hohmann(): the Hohmann transfer between circular radii r1 and r2.
func HohmannTransfer(mu, r1, r2 float64) Hohmann {
	at := (r1 + r2) / 2
	v1, v2 := math.Sqrt(mu/r1), math.Sqrt(mu/r2)
	vp, va := math.Sqrt(mu*(2/r1-1/at)), math.Sqrt(mu*(2/r2-1/at))
	tof := math.Pi * math.Sqrt((at*at*at)/mu)
	nT := math.Sqrt(mu / (r2 * r2 * r2))
	return Hohmann{R1: r1, R2: r2, Dv1: vp - v1, Dv2: v2 - va, Tof: tof, Phase: Wrap2Pi(math.Pi - nT*tof)}
}

// PhaseAngle is the signed in-plane angle from a to b about normal n, in [0, 2pi).
func PhaseAngle(a, b, n V3) float64 {
	nn := Norm(n)
	return Wrap2Pi(math.Atan2(Dot(Cross(a, b), nn), Dot(a, b)))
}

// TimeToPhase is the time until phase(t) == required, given the current phase and relative angular
// rate (rad/s).
func TimeToPhase(current, required, rate float64) float64 {
	if math.Abs(rate) < 1e-15 {
		return math.Inf(1)
	}
	if rate > 0 {
		return Wrap2Pi(required-current) / rate
	}
	return Wrap2Pi(current-required) / -rate
}

// ---- simple burns ------------------------------------------------------------------------------

// CircularizeNode burns at the next apsis to circularize. Nil when impossible.
func CircularizeNode(c Conic, frame *Body, t float64, at string) *ManeuverNode {
	if at == "Ap" && c.E >= 1 {
		return nil
	}
	nu := 0.0
	if at == "Ap" {
		nu = math.Pi
	}
	tt := NextTimeOfTrue(c, nu, t)
	if !finite(tt) {
		return nil
	}
	st := StateAt(c, tt)
	vc := math.Sqrt(frame.Mu / Len(st.R))
	return circNode(tt, vc-Len(st.V))
}

// circNode is a circularizing node (flown with the game's orbit lock in tracker modes).
func circNode(t, dvPro float64) *ManeuverNode {
	n := NewNode(t, V3{dvPro, 0, 0})
	n.Circular = true
	return n
}

// SetApsisNode burns at the next Pe/Ap to set the opposite apsis to targetRadius. Nil when impossible.
func SetApsisNode(c Conic, frame *Body, t float64, at string, targetRadius float64) *ManeuverNode {
	nu := 0.0
	if at == "Ap" {
		nu = math.Pi
	}
	tt := NextTimeOfTrue(c, nu, t)
	if !finite(tt) {
		return nil
	}
	st := StateAt(c, tt)
	rr := Len(st.R)
	a := (rr + targetRadius) / 2
	vNew := math.Sqrt(frame.Mu * (2/rr - 1/a))
	return NewNode(tt, V3{vNew - Len(st.V), 0, 0})
}

// ---- porkchop (Lambert grid) between two bodies orbiting the same parent -----------------------

// PorkchopBest is the cheapest cell of a porkchop grid.
type PorkchopBest struct {
	Dep, Tof, Dv     float64
	VInfDep, VInfArr V3
}

// PorkchopGrid is the TS Porkchop & {frame, origin}.
type PorkchopGrid struct {
	Deps []float64
	Tofs []float64
	// Dv[i*len(Tofs)+j]: departure v_inf + (optionally) arrival v_inf.
	Dv      []float64
	DepVinf []float64
	ArrVinf []float64
	// ArrDir holds the arrival v_inf vectors, 3 per cell (for plane costing).
	ArrDir []float64
	Best   *PorkchopBest
	Frame  *Body
	Origin *Body
}

// Porkchop computes the Lambert grid from origin to target in frame. nDep/nTof of 0 mean 90/60.
func Porkchop(eph *Ephemeris, origin, target, frame *Body, t0, depSpan, tofMin, tofMax float64, nDep, nTof int, includeArrival bool) *PorkchopGrid {
	if nDep == 0 {
		nDep = 90
	}
	if nTof == 0 {
		nTof = 60
	}
	deps := make([]float64, nDep)
	for i := range deps {
		deps[i] = t0 + (depSpan*float64(i))/float64(nDep-1)
	}
	tofs := make([]float64, nTof)
	for j := range tofs {
		tofs[j] = tofMin + ((tofMax-tofMin)*float64(j))/float64(nTof-1)
	}
	nan := func(n int) []float64 {
		s := make([]float64, n)
		for i := range s {
			s[i] = math.NaN()
		}
		return s
	}
	pc := &PorkchopGrid{Deps: deps, Tofs: tofs, Dv: nan(nDep * nTof), DepVinf: nan(nDep * nTof), ArrVinf: nan(nDep * nTof), ArrDir: nan(nDep * nTof * 3)}
	o0 := eph.Relative(origin, frame, t0)
	normal := Cross(o0.R, o0.V)
	for i := 0; i < nDep; i++ {
		o := eph.Relative(origin, frame, deps[i])
		for j := 0; j < nTof; j++ {
			ta := deps[i] + tofs[j]
			tg := eph.Relative(target, frame, ta)
			sol := Lambert(o.R, tg.R, tofs[j], frame.Mu, normal)
			if sol == nil {
				continue
			}
			vd, va := Sub(sol.V1, o.V), Sub(sol.V2, tg.V)
			k := i*nTof + j
			pc.DepVinf[k] = Len(vd)
			pc.ArrVinf[k] = Len(va)
			pc.ArrDir[3*k], pc.ArrDir[3*k+1], pc.ArrDir[3*k+2] = va[0], va[1], va[2]
			arr := 0.0
			if includeArrival {
				arr = pc.ArrVinf[k]
			}
			pc.Dv[k] = pc.DepVinf[k] + arr
			if pc.Best == nil || pc.Dv[k] < pc.Best.Dv {
				pc.Best = &PorkchopBest{Dep: deps[i], Tof: tofs[j], Dv: pc.Dv[k], VInfDep: vd, VInfArr: va}
			}
		}
	}
	return pc
}

// ---- ejection from a parking orbit onto a hyperbola whose outgoing asymptote matches v_inf -----

// Ejection is an escape burn from a parking orbit.
type Ejection struct {
	Node *ManeuverNode
	// NuInf is the ejection angle: the burn point is this far behind the asymptote direction (rad).
	NuInf         float64
	HyperbolicE   float64
	OutOfPlaneDeg float64
}

// EjectionNode plans the ejection burn. tAround (optional, first element) picks the pass closest to
// the ideal departure time.
func EjectionNode(parking Conic, frame *Body, vInf V3, tEarliest float64, tAround ...float64) Ejection {
	W := parking.W
	// project v_inf into the parking-orbit plane (remaining out-of-plane part is fixed by refinement)
	vInfP := Sub(vInf, Scale(W, Dot(vInf, W)))
	vi := Len(vInf)
	rRef := Periapsis(parking)
	if finite(parking.A) && parking.A > 0 {
		rRef = parking.A
	}
	eH := 1 + (rRef*vi*vi)/frame.Mu
	nuInf := math.Acos(-1 / eH)
	// periapsis of the escape hyperbola: asymptote rotated back by nuInf (motion is +rotation about W)
	Pdir := RotateAbout(Norm(vInfP), W, -nuInf)
	nuBurn := math.Atan2(Dot(Pdir, parking.Q), Dot(Pdir, parking.P))
	tb := NextTimeOfTrue(parking, nuBurn, tEarliest)
	if len(tAround) > 0 && finite(parking.Period) {
		// pick the pass closest to the ideal departure time (minus a rough escape duration)
		k := jround((tAround[0] - tb) / parking.Period)
		tb = jmax(tb+k*parking.Period, NextTimeOfTrue(parking, nuBurn, tEarliest))
	}
	st := StateAt(parking, tb)
	r, v := st.R, st.V
	rr := Len(r)
	vNeed := math.Sqrt(vi*vi + (2*frame.Mu)/rr)
	along := Norm(Cross(W, r)) // in-plane, perpendicular to r, along motion
	vNew := Scale(along, vNeed)
	dvW := Sub(vNew, v)
	dv := WorldToDv(r, v, dvW)
	oop := (math.Asin(jmin(1, math.Abs(Dot(Norm(vInf), W)))) * 180) / math.Pi
	return Ejection{Node: NewNode(tb, dv), NuInf: nuInf, HyperbolicE: eH, OutOfPlaneDeg: oop}
}

// EntryToPeriapsis is the time (s) from SoI entry to periapsis on an arrival hyperbola (v_inf, periapsis rp).
func EntryToPeriapsis(target *Body, vInf, rp float64) float64 {
	mu := target.Mu
	aAbs := mu / jmax(vInf*vInf, 1e-9)
	e := 1 + (rp*vInf*vInf)/mu
	r := jmin(target.Soi, 1e12)
	if r <= rp {
		return 0
	}
	F := math.Acosh(jmax(1, (r/aAbs+1)/e))
	return (e*math.Sinh(F) - F) / math.Sqrt(mu/(aAbs*aAbs*aAbs))
}

// CaptureFeasible: a finite capture burn centred on periapsis must start inside the SoI (else it
// can't be flown as planned). early: the burn may start before SoI entry (vector aim brakes against
// the target from outside), up to a few times the fall time; the planner then tunes it on the
// flown result and steps to a slower option if that fails.
func CaptureFeasible(target *Body, vInf, rp, capDv float64, burn *BurnModel, early bool) bool {
	if burn == nil {
		return true
	}
	limit := 0.9
	if early {
		limit = 3
	}
	return BurnTiming(capDv, *burn).Half < limit*EntryToPeriapsis(target, vInf, rp)
}

// CaptureDv is the circular capture delta-v at periapsis radius rp from arrival v_inf.
func CaptureDv(mu, vInf, rp float64) float64 {
	return math.Sqrt(vInf*vInf+(2*mu)/rp) - math.Sqrt(mu/rp)
}

// ---- refinement --------------------------------------------------------------------------------

// RefineResult is a refined departure node and the trajectory it produces.
type RefineResult struct {
	Node *ManeuverNode
	Traj *Trajectory
	// TargetPe is the periapsis radius in the target SoI if reached, else NaN.
	TargetPe  float64
	Closest   float64
	Encounter bool
	// TargetW is the orbit normal of the arrival conic in the target SoI (nil if none).
	TargetW *V3
}

// EvalResult is the outcome of EvaluateNode.
type EvalResult struct {
	Traj      *Trajectory
	TargetPe  float64
	Closest   float64
	Encounter bool
	TargetW   *V3
}

// EvaluateNode predicts a single node and reports how it meets the target.
func EvaluateNode(eph *Ephemeris, craft CraftState, node *ManeuverNode, target *Body, horizon float64) EvalResult {
	traj := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{
		Nodes: []*ManeuverNode{node}, Horizon: horizon, MaxSections: 6, ScanSteps: 360,
	})
	var inTarget *Section
	for _, s := range traj.Sections {
		if s.Frame == target {
			inTarget = s
			break
		}
	}
	targetPe := math.NaN()
	var targetW *V3
	if inTarget != nil {
		c := inTarget.Conic
		nu0 := TrueAt(c, inTarget.T0)
		if nu0 < 0 || c.E < 1 {
			targetPe = Periapsis(c)
		} else {
			targetPe = Len(StateAt(c, inTarget.T0).R)
		}
		w := c.W
		targetW = &w
	}
	closest := math.Inf(1)
	if ca := ClosestApproach(eph, traj, target); ca != nil {
		closest = ca.D
	}
	return EvalResult{Traj: traj, TargetPe: targetPe, Closest: closest, Encounter: inTarget != nil, TargetW: targetW}
}

// RefineNode tweaks a node (time + 3 components) until the predicted trajectory reaches the target
// with the requested periapsis altitude, while keeping delta-v low. maxIter 0 means 250; earliest
// is the earliest game time the (finite) burn may start (TS default craft.t).
func RefineNode(eph *Ephemeris, craft CraftState, seed *ManeuverNode, target *Body, targetAltitude, horizon, timeStep float64, maxIter int, plane *PlaneTarget, earliest float64) RefineResult {
	if maxIter == 0 {
		maxIter = 250
	}
	rpWanted := target.Radius + targetAltitude
	// characteristic speed for the dv penalty / simplex steps; a ~zero seed must not make every burn "huge"
	dv0 := jmax(jmax(DvMag(seed), 0.02*Len(craft.V)), 5)
	only1D := seed.Track == TrackVelocity // one tracker: prograde/retrograde magnitude only
	mk := func(x []float64) *ManeuverNode {
		n := &ManeuverNode{ID: seed.ID, T: seed.T + x[0], Burn: seed.Burn, Track: seed.Track}
		if only1D {
			n.Dv = V3{x[1], 0, 0}
		} else {
			n.Dv = V3{x[1], x[2], x[3]}
		}
		return n
	}
	cost := func(x []float64) float64 {
		node := mk(x)
		if BurnStart(node) < earliest {
			return 1e9 + (earliest - BurnStart(node))
		}
		ev := EvaluateNode(eph, craft, node, target, horizon)
		// Periapsis error relative to the wanted periapsis (not the SoI, which can be 100x larger and
		// made impact trajectories look like near-misses), with a steep penalty for hitting the body.
		// Ordering matters: ANY encounter (even an impact) must score better than no encounter, or the
		// optimizer escapes to graze the SoI boundary. Encounter costs stay < 2.4, misses are >= 3.
		var miss float64
		if ev.Encounter {
			// log-scale periapsis error keeps a usable slope from "grazing the SoI" down to "inside the planet"
			x := math.Abs(math.Log(jmax(ev.TargetPe, 1) / rpWanted))
			miss = (2 * x) / (x + 3)
			if ev.TargetPe < target.Radius {
				miss += 0.3
			}
			// arrival plane (kept by the prograde capture burn) toward the wanted final plane; bounded < 0.6
			if plane != nil && ev.TargetW != nil {
				pe := PlaneError(*ev.TargetW, *plane)
				// sharp near zero, but keeps a slope all the way to 180 deg (so it can swing to the other side)
				miss += (0.3*pe)/(pe+0.15) + (0.3*pe)/math.Pi
			}
			// passing another body (a moon on the way): keep the clearance; bounded < 0.5
			miss += 0.25 * flybyShortfall(ev.Traj, craft.Frame, target)
		} else {
			miss = 3 + ev.Closest/jmax(target.Soi, 1)
		}
		dvPen := DvMag(node) / dv0
		return miss*miss + 1e-3*dvPen*dvPen
	}
	var x0, st []float64
	if only1D {
		x0 = []float64{0, seed.Dv[0]}
		st = []float64{timeStep, jmax(1, dv0*0.03)}
	} else {
		x0 = []float64{0, seed.Dv[0], seed.Dv[1], seed.Dv[2]}
		st = []float64{timeStep, jmax(1, dv0*0.03), jmax(0.5, dv0*0.02), jmax(0.5, dv0*0.02)}
	}
	scaled := func(f float64) []float64 {
		out := make([]float64, len(st))
		for i, s := range st {
			out[i] = s * f
		}
		return out
	}
	res := NelderMead(cost, x0, st, NMOptions{MaxIter: maxIter})
	// restart once from the result with smaller steps (classic NM polish)
	res = NelderMead(cost, res.X, scaled(0.2), NMOptions{MaxIter: maxIter})
	res = NelderMead(cost, res.X, scaled(0.04), NMOptions{MaxIter: int(math.Ceil(float64(maxIter) / 2))})
	node := mk(res.X)
	ev := EvaluateNode(eph, craft, node, target, horizon)
	return RefineResult{Node: node, Traj: ev.Traj, TargetPe: ev.TargetPe, Closest: ev.Closest, Encounter: ev.Encounter, TargetW: ev.TargetW}
}

// refineDeparture refines the departure burn. With a wanted arrival plane it refines twice, with
// and without steering the arrival plane, and keeps the cheaper whole: departure + capture + the
// plane change still left at the target. Steering at departure is a local search with a soft plane
// term; on its own it can spend tens of m/s out of plane and still arrive far off.
func refineDeparture(eph *Ephemeris, craft CraftState, seed *ManeuverNode, via *Body, plan *TransferPlan, horizon, step float64) RefineResult {
	earliest := craft.T + plan.Lead
	if plan.Plane == nil {
		return RefineNode(eph, craft, seed, via, plan.TargetAltitude, horizon, step, 250, nil, earliest)
	}
	pt := *plan.Plane
	held := plan.Burn != nil && (plan.Control == ControlVector || plan.Control == ControlTracker2)
	best := RefineNode(eph, craft, seed, via, plan.TargetAltitude, horizon, step, 250, nil, earliest)
	bestCost := arrivalCost(best, via, pt, held, plan)
	// which side of the target the arrival passes sets the arrival plane (and its direction); a
	// local search can't swing from one side to the other, so start it from a few normal offsets
	var steered RefineResult // the plane-steered refine from the seed itself: the fallback
	for i, dn := range []float64{0, -1, 1, -3, 3} {
		s := *seed
		s.Dv[1] += dn * jmax(2, 0.05*DvMag(seed))
		r := RefineNode(eph, craft, &s, via, plan.TargetAltitude, horizon, step, 250, plan.Plane, earliest)
		if i == 0 {
			steered = r
		}
		if c := arrivalCost(r, via, pt, held, plan); c < bestCost {
			best, bestCost = r, c
		}
	}
	if math.IsInf(bestCost, 1) {
		return steered // nothing clean: keep the plain plane-steered refine (the rest of the planner says why)
	}
	return best
}

// arrivalCost estimates a refined departure's total: its burn, the capture into a circular orbit at
// the arrival periapsis and the plane change to pt (Inf without a clean encounter). held: the plane
// change is a finite held-frame burn, which turns a large angle as a normal burn (angle x speed)
// rather than the impulsive chord. An arrival whose capture burn can't be flown at plan's thrust
// (CaptureFeasible) is no option at all.
func arrivalCost(r RefineResult, via *Body, pt PlaneTarget, held bool, plan *TransferPlan) float64 {
	if !r.Encounter || !(r.TargetPe > via.Radius) || r.TargetW == nil {
		return math.Inf(1)
	}
	vInf := 0.0
	for _, s := range r.Traj.Sections {
		if s.Frame == via {
			if s.Conic.A < 0 {
				vInf = math.Sqrt(-via.Mu / s.Conic.A)
			}
			break
		}
	}
	rp := via.Radius + plan.TargetAltitude
	capDv := CaptureDv(via.Mu, vInf, rp)
	if plan.IncludeCapture && !CaptureFeasible(via, vInf, rp, capDv, plan.Burn, plan.Control == ControlVector) {
		return math.Inf(1)
	}
	angle := PlaneError(*r.TargetW, pt)
	plane := PlaneChangeEstimate(via, r.TargetPe, angle)
	if held && angle > 0 {
		plane *= (angle / 2) / math.Sin(angle/2) // chord -> arc
	}
	return DvMag(r.Node) + capDv + plane
}

// sectionAfter is the first non-burn conic in frame starting at or after t (the orbit left by a node at t).
func sectionAfter(traj *Trajectory, frame *Body, t float64) *Section {
	for _, s := range traj.Sections {
		if s.Frame == frame && s.Arc == nil && s.T0 >= t-1e-6 {
			return s
		}
	}
	return nil
}

// ---- high-level: plan a transfer from the craft to a target body -------------------------------

// TransferOption is one candidate transfer (a Lambert grid cell), costed in actual burn delta-v.
// The Belt / Via / ViaT / MidDv fields are the rendezvous extension (TS RendezvousOption).
type TransferOption struct {
	Dep, Tof, Arrival float64
	// DepDv is the departure burn (m/s): direct burn (local) or ejection from the parking orbit (interplanetary).
	DepDv float64
	// CapDv is the circularising capture burn at the target periapsis (m/s).
	CapDv float64
	// Total is DepDv + CapDv if capture is included, else DepDv.
	Total float64
	// V1 is, for local transfers, the required departure velocity (frame-relative).
	V1 *V3
	// VInfDep / VInfArr are, for interplanetary transfers, the hyperbolic excess vectors.
	VInfDep, VInfArr *V3
	// PlaneDv is the estimated plane-change delta-v after arrival (when a final plane is requested).
	PlaneDv *float64
	// VInf is the arrival v_inf magnitude (m/s).
	VInf *float64

	// Rendezvous: seconds of the coast spent inside a belt (0 = clear).
	Belt float64
	// Via is the over/under route's mid-course waypoint (ViaT is its time); nil = direct.
	Via  *V3
	ViaT float64
	// MidDv is the mid-course burn (m/s) of an over/under route.
	MidDv float64
}

// PlanOptions configures PlanTransfer / PlanCorrection.
type PlanOptions struct {
	TargetAltitude float64 `json:"targetAltitude"`
	Refine         *bool   `json:"refine,omitempty"`
	// IncludeCapture counts the capture burn toward cost/budget (default true).
	IncludeCapture *bool  `json:"includeCapture,omitempty"`
	Objective      string `json:"objective,omitempty"`
	// Budget is the total delta-v budget for "fastest" (m/s).
	Budget *float64 `json:"budget,omitempty"`
	// Burn is the finite-burn model applied to the departure node (refinement then accounts for burn time).
	Burn *BurnModel `json:"burn,omitempty"`
	// Plane is the wanted plane of the final orbit at the target.
	Plane *PlaneTarget `json:"plane,omitempty"`
	// Lead is the minimum seconds from now before the first burn starts (default 60).
	Lead *float64 `json:"lead,omitempty"`
	// Control is how the burns will be flown (default "free").
	Control string `json:"control,omitempty"`
	// Grid resolution (0 = default).
	NDep int `json:"nDep,omitempty"`
	NTof int `json:"nTof,omitempty"`
}

// Phase is the current phase angle and required phase (rad), and seconds until the window.
type Phase struct {
	Current, Required, WaitTime float64
}

// ShipRef names the ship being met in a rendezvous plan.
type ShipRef struct {
	UID  uint64
	Name string
}

// RendezvousResult: Arrival = match burn; Miss = distance from the aim point after it (m);
// Drift = leftover relative speed (m/s).
type RendezvousResult struct {
	Arrival, Miss, Standoff float64
	Drift                   *float64
}

// TransferPlan is a planned transfer.
type TransferPlan struct {
	// Kind is local, interplanetary, parent, correction, rendezvous or unsupported.
	Kind   string
	Target *Body
	// Via is the body actually targeted (may be an ancestor of Target for multi-hop cases).
	Via       *Body
	Nodes     []*ManeuverNode
	Hohmann   *Hohmann
	Phase     *Phase
	Porkchop  *PorkchopGrid
	Ejection  *Ejection
	CaptureDv *float64
	Refine    *RefineResult
	// Options is the Pareto front: earliest arrival first; each later option is cheaper.
	Options        []*TransferOption
	Chosen         *TransferOption
	Objective      string
	Budget         *float64
	IncludeCapture bool
	TargetAltitude float64
	Burn           *BurnModel
	Plane          *PlaneTarget
	// PlaneDv is the plane-change burn after capture (m/s), when the arrival plane couldn't be matched directly.
	PlaneDv *float64
	// MidcourseDv is the mid-course correction (m/s) that tilts the transfer toward the wanted arrival plane.
	MidcourseDv *float64
	// Lead is the minimum seconds before the first burn starts.
	Lead float64
	// Control is how the burns will be flown ("" = free).
	Control string
	Notes   []string
	// Ship is the rendezvous target; Rendezvous says where/when the plan ends next to it.
	Ship       *ShipRef
	Rendezvous *RendezvousResult
	// Cruise is set on a mixed-propulsion plan (main engines + low-thrust cruise).
	Cruise *CruiseInfo
	// OrbitChange is set on an orbit-change plan (Kind "orbit").
	OrbitChange *OrbitChangeInfo
}

// ParetoFront is the earliest-arrival-first Pareto front, downsampled to at most max entries (0 = 10).
func ParetoFront(opts []*TransferOption, max int) []*TransferOption {
	if max == 0 {
		max = 10
	}
	var sorted []*TransferOption
	for _, o := range opts {
		if finite(o.Total) {
			sorted = append(sorted, o)
		}
	}
	sort.SliceStable(sorted, func(i, j int) bool { return sorted[i].Arrival < sorted[j].Arrival })
	var front []*TransferOption
	best := math.Inf(1)
	for _, o := range sorted {
		if o.Total < best*0.995 {
			front = append(front, o)
			best = o.Total
		}
	}
	if len(front) <= max {
		return front
	}
	var out []*TransferOption
	seen := map[*TransferOption]bool{}
	for i := 0; i < max; i++ {
		o := front[int(jround(float64(i*(len(front)-1))/float64(max-1)))]
		if !seen[o] {
			seen[o] = true
			out = append(out, o)
		}
	}
	return out
}

// ChooseOption picks from a Pareto front: the cheapest, or for "fastest" the earliest within budget
// (else the cheapest). Nil when the front is empty.
func ChooseOption(front []*TransferOption, objective string, budget *float64) *TransferOption {
	if len(front) == 0 {
		return nil
	}
	cheapest := front[len(front)-1]
	if objective == ObjectiveMinDv {
		return cheapest
	}
	if budget == nil || !finite(*budget) {
		return front[0] // no budget (e.g. ion only: no fuel to run out of): simply the earliest arrival
	}
	for _, o := range front {
		if o.Total <= *budget {
			return o
		}
	}
	return cheapest
}

func defaultAlt(opts PlanOptions, target *Body) float64 {
	if opts.TargetAltitude != 0 {
		return opts.TargetAltitude
	}
	return jmax(target.Radius*0.25, 1000)
}

func leadOf(opts PlanOptions) float64 {
	if opts.Lead != nil {
		return jmax(0, *opts.Lead)
	}
	return 60
}

// PlanTransfer plans a transfer from the craft to the target body.
func PlanTransfer(eph *Ephemeris, craft CraftState, target *Body, opts PlanOptions) *TransferPlan {
	// already inside the target's SoI, or the current path already gets there: correct, don't re-transfer
	if craft.Frame == target {
		return withNote(PlanCorrection(eph, craft, target, opts), fmt.Sprintf("Already inside %s's SoI: planned a correction + capture instead.", target.Name))
	}
	{
		c0 := FromState(craft.R, craft.V, craft.Frame.Mu, craft.T)
		horizon := 1e5
		if finite(c0.Period) {
			horizon = c0.Period * 1.5
		}
		probe := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Horizon: horizon, MaxSections: 4, ScanSteps: 360})
		for _, x := range probe.Sections {
			if x.Frame == target {
				return withNote(PlanCorrection(eph, craft, target, opts), fmt.Sprintf("Current path already reaches %s: planned a course correction instead.", target.Name))
			}
		}
	}
	var notes []string
	alt := defaultAlt(opts, target)
	includeCapture := opts.IncludeCapture == nil || *opts.IncludeCapture
	objective := opts.Objective
	if objective == "" {
		objective = ObjectiveMinDv
	}
	f := craft.Frame
	parking := FromState(craft.R, craft.V, f.Mu, craft.T)
	lead := leadOf(opts)
	var basePlane *PlaneTarget
	if opts.Control != ControlTracker1 {
		basePlane = opts.Plane
	}
	if opts.Control == ControlTracker1 && opts.Plane != nil {
		notes = append(notes, "One tracker can't hold a normal direction, so the final plane isn't targeted (use two trackers).")
	}
	mkPlan := func(kind string, target, via *Body, notes []string) *TransferPlan {
		return &TransferPlan{Kind: kind, Target: target, Via: via, Objective: objective, Budget: opts.Budget, IncludeCapture: includeCapture,
			TargetAltitude: alt, Burn: opts.Burn, Plane: basePlane, Lead: lead, Control: opts.Control, Notes: notes}
	}
	earliest := craft.T + lead
	// half of the burn duration for dv (burn starts this long before its node)
	half := func(dv float64) float64 {
		if opts.Burn != nil {
			return BurnTiming(dv, *opts.Burn).Half
		}
		return 0
	}

	// which body do we actually aim for?
	via := target
	if target != f.Parent {
		for via != nil && via.Parent != nil && via.Parent != f && via.Parent != f.Parent {
			via = via.Parent
		}
	}
	if via == nil {
		return mkPlan(KindUnsupported, target, target, []string{"No path to target."})
	}
	if via != target {
		notes = append(notes, fmt.Sprintf("Multi-hop: targeting %s first (then %s from inside its SoI).", via.Name, target.Name))
	}
	rp := via.Radius + alt

	var plan *TransferPlan
	var all []*TransferOption
	switch {
	case via.Parent == f:
		// ---- local transfer inside the current SoI (e.g. Sol -> planet, planet -> moon)
		r1 := Len(craft.R)
		aSrc := r1
		if finite(parking.A) && parking.A > 0 {
			aSrc = parking.A
		}
		h := HohmannTransfer(f.Mu, aSrc, via.R)
		tgt := eph.Local(via, craft.T)
		current := PhaseAngle(craft.R, tgt.R, parking.W)
		pt := via.PeriodTicks
		if pt == 0 {
			pt = 1
		}
		nT := (2 * math.Pi) / (pt / eph.Tps)
		wait := TimeToPhase(current, h.Phase, nT-parking.N)
		synodic := math.Abs((2 * math.Pi) / (nT - parking.N))
		sp := parking.Period * 4
		if finite(synodic) {
			sp = synodic
		}
		span := jmin(jmin(sp, parking.Period*40), 2e7)
		nDep, nTof := 140, 48
		if opts.NDep != 0 {
			nDep = opts.NDep
		}
		if opts.NTof != 0 {
			nTof = opts.NTof
		}
		for i := 0; i < nDep; i++ {
			td := earliest + 5 + (span*float64(i))/float64(nDep)
			sc := StateAt(parking, td)
			for j := 0; j < nTof; j++ {
				tof := h.Tof * (0.12 + (1.38*float64(j))/float64(nTof-1))
				tg := eph.Local(via, td+tof)
				sol := Lambert(sc.R, tg.R, tof, f.Mu, parking.W)
				if sol == nil {
					continue
				}
				depDv := Len(Sub(sol.V1, sc.V))
				if td-half(depDv) < earliest {
					continue
				}
				va := Sub(sol.V2, tg.V)
				capDv := CaptureDv(via.Mu, Len(va), rp)
				planeDv := 0.0
				if opts.Plane != nil {
					planeDv = PlaneChangeEstimate(via, rp, MinPlaneAngle(va, *opts.Plane))
				}
				total := depDv
				if includeCapture {
					total += capDv + planeDv
				}
				v1 := sol.V1
				all = append(all, &TransferOption{Dep: td, Tof: tof, Arrival: td + tof, DepDv: depDv, CapDv: capDv, PlaneDv: fptr(planeDv),
					VInf: fptr(Len(va)), Total: total, V1: &v1})
			}
		}
		plan = mkPlan(KindLocal, target, via, notes)
		plan.Hohmann = &h
		plan.Phase = &Phase{Current: current, Required: h.Phase, WaitTime: wait}
	case via.Parent == f.Parent && f.Parent != nil:
		// ---- interplanetary-style: leave current body's SoI, cross the parent's frame, arrive at sibling
		P := f.Parent
		o, tg := eph.Local(f, craft.T), eph.Local(via, craft.T)
		h := HohmannTransfer(P.Mu, Len(o.R), Len(tg.R))
		nO, nT := (2*math.Pi)/(f.PeriodTicks/eph.Tps), (2*math.Pi)/(via.PeriodTicks/eph.Tps)
		current := PhaseAngle(o.R, tg.R, Cross(o.R, o.V))
		wait := TimeToPhase(current, h.Phase, nT-nO)
		synodic := math.Abs((2 * math.Pi) / (nT - nO))
		sp := h.Tof * 4
		if finite(synodic) {
			sp = synodic * 1.1
		}
		span := jmin(sp, 5e7)
		nDep, nTof := 90, 70
		if opts.NDep != 0 {
			nDep = opts.NDep
		}
		if opts.NTof != 0 {
			nTof = opts.NTof
		}
		pc := Porkchop(eph, f, via, P, earliest+60, span, h.Tof*0.15, h.Tof*1.6, nDep, nTof, includeCapture)
		// cost cells in real burn delta-v from the current orbit
		r0 := Len(craft.R)
		if finite(parking.A) && parking.A > 0 {
			r0 = parking.A
		}
		v0 := math.Sqrt(f.Mu / r0)
		nTofs := len(pc.Tofs)
		for i := 0; i < len(pc.Deps); i++ {
			for j := 0; j < nTofs; j++ {
				k := i*nTofs + j
				if !finite(pc.DepVinf[k]) {
					continue
				}
				depDv := math.Sqrt(math.Pow(pc.DepVinf[k], 2)+(2*f.Mu)/r0) - v0
				if pc.Deps[i]-half(depDv) < earliest {
					// the departure burn would have to start before the lead time (or in the past)
					pc.Dv[k] = math.NaN()
					continue
				}
				capDv := CaptureDv(via.Mu, pc.ArrVinf[k], rp)
				va := V3{pc.ArrDir[3*k], pc.ArrDir[3*k+1], pc.ArrDir[3*k+2]}
				planeDv := 0.0
				if opts.Plane != nil {
					planeDv = PlaneChangeEstimate(via, rp, MinPlaneAngle(va, *opts.Plane))
				}
				pc.Dv[k] = depDv
				if includeCapture {
					pc.Dv[k] = depDv + (capDv + planeDv)
				}
				all = append(all, &TransferOption{Dep: pc.Deps[i], Tof: pc.Tofs[j], Arrival: pc.Deps[i] + pc.Tofs[j], DepDv: depDv, CapDv: capDv,
					PlaneDv: fptr(planeDv), VInf: fptr(pc.ArrVinf[k]), Total: pc.Dv[k]})
			}
		}
		pc.Frame, pc.Origin = P, f
		plan = mkPlan(KindInterplanet, target, via, notes)
		plan.Hohmann = &h
		plan.Phase = &Phase{Current: current, Required: h.Phase, WaitTime: wait}
		plan.Porkchop = pc
	case via == f.Parent:
		// ---- down to the body we're orbiting (moon -> its planet): leave the moon's SoI backwards so we
		// fall onto an ellipse whose periapsis is the wanted altitude, then capture there
		P := via
		rpP := P.Radius + alt
		tofOf := func(R float64) float64 { return math.Pi * math.Sqrt(math.Pow((R+rpP)/2, 3)/P.Mu) }
		period := 600.0
		if finite(parking.Period) {
			period = parking.Period
		}
		first := earliest + 5
		for k := 0; k < 6; k++ {
			// one ejection opportunity per parking orbit (the moon moves on meanwhile)
			tAround := first + float64(k)*period
			m := eph.Local(f, tAround)
			R, vm := Len(m.R), Len(m.V)
			vAt := math.Sqrt((P.Mu * 2 * rpP) / (R * (R + rpP))) // speed at R on the R <-> rp ellipse
			vInf := Scale(Norm(m.V), vAt-vm)
			ej := EjectionNode(parking, f, vInf, first, tAround)
			depDv := DvMag(ej.Node)
			if ej.Node.T-half(depDv) < earliest {
				continue
			}
			vPe := math.Sqrt((P.Mu * 2 * R) / (rpP * (R + rpP)))
			capDv := math.Abs(vPe - math.Sqrt(P.Mu/rpP))
			tof := tofOf(R)
			total := depDv
			if includeCapture {
				total += capDv
			}
			vi := vInf
			all = append(all, &TransferOption{Dep: ej.Node.T, Tof: tof, Arrival: ej.Node.T + tof, DepDv: depDv, CapDv: capDv, Total: total, VInfDep: &vi})
		}
		plan = mkPlan(KindParent, target, via, notes)
	default:
		msg := "Escape to a common parent first."
		if f.Parent != nil && f.Parent != target {
			msg = fmt.Sprintf("Leave %s first: plan a transfer to %s, then on to %s from there.", f.Name, f.Parent.Name, target.Name)
		}
		return mkPlan(KindUnsupported, target, via, append(append([]string(nil), notes...), msg))
	}

	// with finite burns, drop options whose capture burn is longer than the time spent falling to periapsis
	if includeCapture && opts.Burn != nil {
		var ok []*TransferOption
		inOk := map[*TransferOption]bool{}
		for _, o := range all {
			if o.VInf == nil || CaptureFeasible(via, *o.VInf, rp, o.CapDv, opts.Burn, opts.Control == ControlVector) {
				ok = append(ok, o)
				inOk[o] = true
			}
		}
		if len(ok) > 0 && len(ok) < len(all) {
			fastestDropped := math.Inf(1)
			for _, o := range all {
				if !inOk[o] {
					fastestDropped = jmin(fastestDropped, o.Arrival)
				}
			}
			fastestOk := math.Inf(1)
			for _, o := range ok {
				fastestOk = jmin(fastestOk, o.Arrival)
			}
			if fastestDropped < fastestOk {
				plan.Notes = append(plan.Notes, fmt.Sprintf("Faster options hidden: their capture burn takes longer than the fall through %s's SoI at this thrust.", via.Name))
			}
			all = ok
		}
	}
	plan.Options = ParetoFront(all, 0)
	choice := ChooseOption(plan.Options, objective, opts.Budget)
	if choice == nil {
		plan.Notes = append(plan.Notes, "No Lambert solutions in window.")
		return plan
	}
	if objective == ObjectiveFastest && opts.Budget != nil && choice.Total > *opts.Budget {
		plan.Notes = append(plan.Notes, fmt.Sprintf("No transfer fits the %s m/s budget; showing the cheapest (%s m/s).", toFixed(*opts.Budget, 0), toFixed(choice.Total, 0)))
	}
	doRefine := opts.Refine == nil || *opts.Refine
	ApplyOption(eph, craft, plan, choice, doRefine)
	// the refined arrival can be faster than the Lambert estimate: if the capture still can't be flown,
	// step to the next slower (cheaper) option
	if doRefine && includeCapture && opts.Burn != nil {
		i := -1
		for k, o := range plan.Options {
			if o == choice {
				i = k
				break
			}
		}
		skipped := 0
		for hasNote(plan, tooFast) {
			i++
			if i >= len(plan.Options) {
				break
			}
			ApplyOption(eph, craft, plan, plan.Options[i], true)
			skipped++
		}
		if skipped > 0 && !hasNote(plan, tooFast) {
			s := ""
			if skipped > 1 {
				s = "s"
			}
			plan.Notes = append([]string{fmt.Sprintf("Skipped %d faster option%s: capture burn would start before SoI entry.", skipped, s)}, plan.Notes...)
		}
	}
	FinalizeNodes(plan, eph, &craft)
	return plan
}

// applyNotes are the note prefixes a previously chosen option produced (dropped when re-applying).
var applyNotes = []string{tooFast, captureUntuned, "Refinement did not", "Refined trajectory still", "Mid-course correction", "Arrival plane is", "Burn takes",
	"Departure asymptote", "That departure"}

// ApplyOption builds (and optionally refines) the departure node for a chosen option. Mutates plan.
func ApplyOption(eph *Ephemeris, craft CraftState, plan *TransferPlan, opt *TransferOption, refine bool) {
	// the plan may outlive the ephemeris it was built with (system re-sent): re-bind Body objects by uid
	if b := eph.Get(plan.Via.UID); b != nil {
		plan.Via = b
	}
	if b := eph.Get(plan.Target.UID); b != nil {
		plan.Target = b
	}
	if plan.Porkchop != nil {
		if b := eph.Get(plan.Porkchop.Frame.UID); b != nil {
			plan.Porkchop.Frame = b
		}
		if b := eph.Get(plan.Porkchop.Origin.UID); b != nil {
			plan.Porkchop.Origin = b
		}
	}
	// forget everything the previously chosen option produced
	var kept []string
	for _, n := range plan.Notes {
		drop := false
		for _, p := range applyNotes {
			if strings.HasPrefix(n, p) {
				drop = true
				break
			}
		}
		if !drop {
			kept = append(kept, n)
		}
	}
	plan.Notes = kept
	plan.MidcourseDv = nil
	plan.PlaneDv = nil
	f, via := craft.Frame, plan.Via
	pre := 0.0
	if plan.Burn != nil && finite(opt.DepDv) {
		pre = BurnTiming(opt.DepDv, *plan.Burn).Half
	}
	if opt.Dep-pre < craft.T+plan.Lead {
		plan.Notes = append(plan.Notes, "That departure is too soon (or already passed) for the lead time — re-plan for fresh options.")
		return
	}
	parking := FromState(craft.R, craft.V, f.Mu, craft.T)
	plan.Chosen = opt
	plan.Ejection = nil
	var seed *ManeuverNode
	switch plan.Kind {
	case KindParent:
		h := 0.0
		if plan.Burn != nil {
			h = BurnTiming(opt.DepDv, *plan.Burn).Half
		}
		ej := EjectionNode(parking, f, *opt.VInfDep, craft.T+plan.Lead+h, opt.Dep)
		plan.Ejection = &ej
		seed = ej.Node
	case KindLocal:
		sc := StateAt(parking, opt.Dep)
		var v1 V3
		if opt.V1 != nil {
			v1 = *opt.V1
		} else {
			sol := Lambert(sc.R, eph.Local(via, opt.Arrival).R, opt.Tof, f.Mu, parking.W)
			if sol == nil {
				return
			}
			v1 = sol.V1
		}
		seed = NewNode(opt.Dep, WorldToDv(sc.R, sc.V, Sub(v1, sc.V)))
	default:
		pc := plan.Porkchop
		var vInf V3
		if opt.VInfDep != nil {
			vInf = *opt.VInfDep
		} else {
			o, tg := eph.Relative(pc.Origin, pc.Frame, opt.Dep), eph.Relative(via, pc.Frame, opt.Arrival)
			sol := Lambert(o.R, tg.R, opt.Tof, pc.Frame.Mu, Cross(o.R, o.V))
			if sol == nil {
				return
			}
			vInf = Sub(sol.V1, o.V)
			va := Sub(sol.V2, tg.V)
			opt.VInfArr = &va
			vd := vInf
			opt.VInfDep = &vd
		}
		h := 0.0
		if plan.Burn != nil {
			h = BurnTiming(Len(vInf)*1.5, *plan.Burn).Half
		}
		ej := EjectionNode(parking, f, vInf, craft.T+plan.Lead+h, opt.Dep)
		plan.Ejection = &ej
		seed = ej.Node
		// options picked from the porkchop arrive without per-burn costs
		if !finite(opt.DepDv) {
			opt.DepDv = DvMag(ej.Node)
		}
		if !finite(opt.CapDv) && opt.VInfArr != nil {
			opt.CapDv = CaptureDv(via.Mu, Len(*opt.VInfArr), via.Radius+plan.TargetAltitude)
		}
		if !finite(opt.Total) {
			opt.Total = opt.DepDv
			if plan.IncludeCapture {
				opt.Total += opt.CapDv
			}
		}
		if ej.OutOfPlaneDeg > 10 && !hasNote(plan, "Departure asymptote") {
			plan.Notes = append(plan.Notes, fmt.Sprintf("Departure asymptote is %s° out of the parking-orbit plane; refinement adds the normal component.", toFixed(ej.OutOfPlaneDeg, 1)))
		}
	}
	Fly(plan.Burn, plan.Control, seed)
	if plan.Burn != nil && finite(parking.Period) {
		T := BurnTiming(DvMag(seed), *plan.Burn).Duration
		if T > parking.Period*0.15 {
			plan.Notes = append(plan.Notes, fmt.Sprintf("Burn takes %s min (%s%% of an orbit): a single burn wastes a lot to gravity losses — split into several periapsis burns, or use the low-thrust planner.",
				toFixed(T/60, 1), toFixed((100*T)/parking.Period, 0)))
		}
	}
	plan.Nodes = []*ManeuverNode{seed}
	plan.CaptureDv = fptr(opt.CapDv)
	plan.Refine = nil
	if !refine {
		return
	}
	horizon := opt.Tof*1.6 + (seed.T - craft.T)
	minStep, div := 5.0, 60.0
	if plan.Kind == KindLocal {
		minStep, div = 10, 100
	}
	per := 600.0
	if finite(parking.Period) {
		per = parking.Period
	}
	step := jmax(minStep, per/div)
	r0 := refineDeparture(eph, craft, seed, via, plan, horizon, step)
	plan.Refine = &r0
	plan.Nodes = []*ManeuverNode{r0.Node}
	r := plan.Refine
	if plan.Kind == KindParent {
		opt.DepDv = DvMag(r.Node)
		opt.Total = opt.DepDv
		if plan.IncludeCapture {
			opt.Total += opt.CapDv
		}
	}
	if !r.Encounter {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Refinement did not reach an encounter (closest approach %s km, SoI %s km); showing best effort.", toFixed(r.Closest/1000, 1), toFixed(via.Soi/1000, 1)))
	} else if r.TargetPe < via.Radius {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Refined trajectory still impacts %s (Pe %s km from centre, radius %s km).", via.Name, toFixed(r.TargetPe/1000, 1), toFixed(via.Radius/1000, 1)))
	}
	flybyNotes(plan, r.Traj, craft.Frame, via)
	if plan.Kind != KindParent {
		if vArr, ok := arrivalVinf(plan, via); ok {
			plan.CaptureDv = fptr(CaptureDv(via.Mu, vArr, via.Radius+plan.TargetAltitude))
		}
	}
	// capture burn as a real node: circularise at periapsis inside the target's SoI
	if plan.IncludeCapture && r.Encounter && r.TargetPe > via.Radius {
		preN, arrTraj := []*ManeuverNode{plan.Refine.Node}, r.Traj
		// mid-course correction: tilt the transfer so we arrive closer to the wanted plane
		if plan.Plane != nil && plan.Control != ControlTracker1 && plan.Kind != KindParent {
			if m := midcourse(eph, craft, plan.Refine.Node, via, plan, horizon); m != nil {
				preN = []*ManeuverNode{plan.Refine.Node, m.node}
				arrTraj = m.traj
				plan.MidcourseDv = fptr(DvMag(m.node))
				plan.Notes = append(plan.Notes, fmt.Sprintf("Mid-course correction %s m/s saves ~%s m/s of capture/plane change.", toFixed(*plan.MidcourseDv, 0), toFixed(m.saved, 0)))
			}
		}
		cap := CaptureNode(arrTraj, via)
		if cap == nil {
			plan.Notes = append(plan.Notes, "Couldn't place a capture burn on this arrival (periapsis not reached inside the SoI).")
		}
		if cap != nil {
			var sIn *Section
			for _, x := range arrTraj.Sections {
				if x.Frame == via {
					sIn = x
					break
				}
			}
			Fly(plan.Burn, plan.Control, cap)
			tuned := false
			if plan.Control == ControlVector && plan.Burn != nil {
				// vector aim brakes against the velocity relative to via, even before entering its SoI;
				// there's no orbit lock to finish the job, so the burn is tuned on the flown result
				// (a long burn, or braking early, which lowers v_inf and so the periapsis)
				cap.AimRel = via
				rp := via.Radius + plan.TargetAltitude
				tuned = tuneCapture(eph, arrTraj, cap, via, rp, rp)
			}
			if plan.Burn != nil && sIn != nil && BurnStart(cap) < sIn.T0 && !tuned {
				plan.Notes = append(plan.Notes, fmt.Sprintf("%s (%s m/s) would have to start before entering %s's SoI — this arrival is too fast for the available thrust.", tooFast, toFixed(DvMag(cap), 0), via.Name))
			} else if plan.Control == ControlVector && plan.Burn != nil && !tuned {
				plan.Notes = append(plan.Notes, fmt.Sprintf("%s (%s m/s) couldn't be tuned to a circular orbit at this thrust; expect a correction burn after it.", captureUntuned, toFixed(DvMag(cap), 0)))
			}
			plan.Nodes = cat(preN, cap)
			plan.CaptureDv = fptr(DvMag(cap))
			if plan.Kind == KindParent {
				opt.CapDv = DvMag(cap)
				opt.Total = opt.DepDv + opt.CapDv
			}
			if plan.Plane != nil {
				finishWithPlane(eph, craft, plan, via, horizon, arrTraj)
			}
		}
	} else if plan.Plane != nil && r.Encounter && r.TargetW != nil {
		err := (PlaneError(*r.TargetW, *plan.Plane) * 180) / math.Pi
		if err > 0.5 {
			plan.Notes = append(plan.Notes, fmt.Sprintf("Arrival plane is %s° off the wanted plane (enable capture to add a plane-change burn).", toFixed(err, 1)))
		}
	}
}

// tuneCapture tunes a vector-aimed capture burn (aimed relative to via, possibly starting before
// entering its SoI): burn centre and held [prograde, normal, radial] mix, so the flown burn ends in
// the orbit rp x ra around via (ra = rp: circular). Flown from a state on the arrival trajectory
// before the burn. Reports whether the tuned burn gets there (Pe and Ap within 5 %); n is left as
// it was otherwise.
func tuneCapture(eph *Ephemeris, arrival *Trajectory, n *ManeuverNode, via *Body, rp, ra float64) bool {
	dur := BurnTiming(DvMag(n), *n.Burn).Duration
	t0 := BurnStart(n) - 0.5*dur - 60 // room to start earlier
	var from *Section
	for _, s := range arrival.Sections {
		if s.Arc == nil && s.T0 <= t0 && s.T1 > t0 {
			from = s
		}
	}
	if from == nil {
		return false
	}
	st := StateAt(from.Conic, t0)
	horizon := n.T - t0 + 2*dur + 600
	w0 := V3{}
	for _, s := range arrival.Sections {
		if s.Frame == via && s.Arc == nil {
			w0 = s.Conic.W
			break
		}
	}
	mk := func(x []float64) *ManeuverNode {
		c := *n
		c.T = n.T + x[0]
		c.Dv = V3{x[1], x[2], x[3]}
		return &c
	}
	result := func(c *ManeuverNode) (Conic, bool) {
		if BurnStart(c) < t0 {
			return Conic{}, false
		}
		tr := Predict(eph, from.Frame, st.R, st.V, t0, PredictOptions{Nodes: []*ManeuverNode{c}, Horizon: horizon, MaxSections: 6})
		for _, x := range tr.Sections {
			if x.End == EndImpact {
				return Conic{}, false
			}
		}
		s := sectionAfter(tr, via, c.T)
		if s == nil {
			return Conic{}, false
		}
		return s.Conic, true
	}
	dv0 := jmax(DvMag(n), 1)
	cost := func(x []float64) float64 {
		c, ok := result(mk(x))
		if !ok || !(c.E < 1) {
			return 1e12
		}
		dp := 100 * (Periapsis(c) - rp) / rp
		da := 100 * (Apoapsis(c) - ra) / ra
		tilt := 0.0
		if Len(w0) > 0 {
			tilt = math.Acos(jmax(-1, jmin(1, Dot(c.W, w0)))) * 180 / math.Pi
		}
		return dp*dp + da*da + tilt*tilt + 1e-2*(Len(V3{x[1], x[2], x[3]})/dv0)
	}
	x0 := []float64{0, n.Dv[0], n.Dv[1], n.Dv[2]}
	steps := []float64{0.1 * dur, 0.05 * dv0, 0.05 * dv0, 0.05 * dv0}
	res := NelderMead(cost, x0, steps, NMOptions{MaxIter: 300})
	for i := range steps {
		steps[i] *= 0.2
	}
	res = NelderMead(cost, res.X, steps, NMOptions{MaxIter: 200})
	best := mk(res.X)
	c, ok := result(best)
	if !ok || math.Abs(Periapsis(c)-rp) > 0.05*rp || !(c.E < 1) || math.Abs(Apoapsis(c)-ra) > 0.05*ra {
		return false
	}
	n.T, n.Dv = best.T, best.Dv
	return true
}

type midResult struct {
	node  *ManeuverNode
	traj  *Trajectory
	saved float64
}

// midcourse is a mid-course correction search: a second burn on the transfer (in the departure
// frame) that changes the arrival asymptote, so the arrival plane is closer to the wanted one.
// Scored as |mcc| + capture + estimated plane change (+ periapsis penalty); kept only if it saves >= 2 m/s.
func midcourse(eph *Ephemeris, craft CraftState, dep *ManeuverNode, via *Body, plan *TransferPlan, horizon float64) *midResult {
	pt, rpW := *plan.Plane, via.Radius+plan.TargetAltitude
	type scored struct {
		cost float64
		traj *Trajectory
		tIn  float64
	}
	score := func(nodes []*ManeuverNode) scored {
		traj := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: nodes, Horizon: horizon, MaxSections: 6, ScanSteps: 360})
		var s *Section
		for _, x := range traj.Sections {
			if x.Frame == via {
				s = x
				break
			}
		}
		if s == nil {
			return scored{1e6, traj, math.NaN()}
		}
		st := StateAt(s.Conic, s.T0)
		vinf := math.Sqrt(jmax(0, Dot(st.V, st.V)-(2*via.Mu)/Len(st.R)))
		pe := Periapsis(s.Conic)
		cost := CaptureDv(via.Mu, vinf, rpW) + PlaneChangeEstimate(via, rpW, PlaneError(s.Conic.W, pt))
		pen := 300 * flybyShortfall(traj, craft.Frame, via)
		if pe < via.Radius {
			pen += 500
		}
		cost += 150*math.Abs(math.Log(jmax(pe, 1)/rpW)) + pen
		return scored{cost, traj, s.T0}
	}
	base := score([]*ManeuverNode{dep})
	if !finite(base.tIn) {
		return nil
	}
	tDep := dep.T
	span := base.tIn - tDep
	if span < 60 {
		return nil
	}
	mk := func(x []float64) *ManeuverNode {
		f := jmin(0.95, jmax(0.1, x[0]))
		n := NewNode(tDep+f*span, V3{x[1], x[2], x[3]})
		Fly(plan.Burn, plan.Control, n)
		return n
	}
	cost := func(x []float64) float64 {
		n := mk(x)
		// A burn costing more than the whole arrival without it can never be kept (the result
		// must beat base.cost), so don't simulate it: big tracked burns are slow to integrate and
		// made some plans take minutes. The penalty still grows with Δv to steer the simplex back.
		if dv := DvMag(n); dv >= base.cost {
			return dv + base.cost
		}
		return DvMag(n) + score([]*ManeuverNode{dep, n}).cost
	}
	var best *NMResult
	for _, f0 := range [2]float64{0.5, 0.8} {
		res := NelderMead(cost, []float64{f0, 0, 0, 0}, []float64{0.1, 5, 5, 5}, NMOptions{MaxIter: 200})
		res = NelderMead(cost, res.X, []float64{0.03, 1, 1, 1}, NMOptions{MaxIter: 150})
		if best == nil || res.Fx < best.Fx {
			r := res
			best = &r
		}
	}
	if best == nil || best.Fx > base.cost-2 {
		return nil
	}
	node := mk(best.X)
	sc := score([]*ManeuverNode{dep, node})
	return &midResult{node: node, traj: sc.traj, saved: base.cost - best.Fx}
}

// finishWithPlane is capture + plane matching. If the arrival plane is off, compare
//
//	A) circular capture, then plane change in the low orbit, and
//	B) capture into a high ellipse, plane change near apoapsis (slow), then circularise at periapsis,
//
// and keep the cheaper. Mutates plan.Nodes / CaptureDv / PlaneDv.
func finishWithPlane(eph *Ephemeris, craft CraftState, plan *TransferPlan, via *Body, horizon float64, arrival *Trajectory) {
	pt := *plan.Plane
	pre := append([]*ManeuverNode(nil), plan.Nodes[:len(plan.Nodes)-1]...)
	capA := plan.Nodes[len(plan.Nodes)-1]
	run := func(nodes []*ManeuverNode) *Trajectory {
		return Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: nodes, Horizon: horizon * 2, MaxSections: 16, ScanSteps: 360})
	}
	after := func(nodes []*ManeuverNode) *Section {
		return sectionAfter(run(nodes), via, nodes[len(nodes)-1].T)
	}

	finA := after(cat(pre, capA))
	if finA == nil {
		return
	}
	err := PlaneError(finA.Conic.W, pt)
	errDeg := (err * 180) / math.Pi
	if errDeg < 0.5 {
		return
	}

	type option struct {
		nodes      []*ManeuverNode
		cap, plane float64
		how        string
	}
	var opts []option
	// flown: the option, as burned, ends in a usable orbit around via (a held-frame burn can't fly
	// every impulsive plane change; one that would brake the ship into the body, or miss the plane
	// or the circular orbit, is no option)
	flown := func(nodes []*ManeuverNode) bool {
		tr := run(nodes)
		for _, x := range tr.Sections {
			if x.End == EndImpact {
				return false
			}
		}
		fin := sectionAfter(tr, via, nodes[len(nodes)-1].T)
		return fin != nil && fin.Conic.E < 0.15 && Periapsis(fin.Conic) > via.Radius && PlaneError(fin.Conic.W, pt) < 5*math.Pi/180
	}
	pcA := PlaneChangeNode(finA.Conic, DesiredNormal(finA.Conic.W, pt), finA.T0+1)
	if pcA != nil {
		Fly(plan.Burn, plan.Control, pcA)
		fitHeldPlaneChange(eph, finA, pcA, pt)
		if nodes := cat(pre, capA, pcA); flown(nodes) {
			opts = append(opts, option{nodes, DvMag(capA), DvMag(pcA), "in the low orbit"})
		}
	}

	// B: high ellipse
	// the conic we're on when the capture burn happens (the last non-burn section in `via` starting before it)
	var s *Section
	for _, x := range arrival.Sections {
		if x.Frame == via && x.Arc == nil && x.T0 <= capA.T+1e-6 {
			s = x
		}
	}
	if s != nil {
		tPe := NextTimeOfTrue(s.Conic, 0, s.T0) // the arrival periapsis (capA.T may have been tuned off it)
		if !finite(tPe) {
			tPe = capA.T
		}
		st := StateAt(s.Conic, tPe)
		r, v := st.R, st.V
		rp := Len(r)
		ra := highApo(via, rp)
		vE := math.Sqrt(via.Mu * (2/rp - 2/(rp+ra)))
		capB := NewNode(tPe, V3{vE - Len(v), 0, 0})
		Fly(plan.Burn, plan.Control, capB)
		if capA.AimRel != nil {
			capB.AimRel = capA.AimRel
			tuneCapture(eph, arrival, capB, via, rp, ra)
		}
		ell := after(cat(pre, capB))
		if ell != nil && ell.Conic.E < 1 {
			pcB := PlaneChangeNode(ell.Conic, DesiredNormal(ell.Conic.W, pt), ell.T0+1)
			if pcB != nil {
				Fly(plan.Burn, plan.Control, pcB)
				fitHeldPlaneChange(eph, ell, pcB, pt)
				fin := after(cat(pre, capB, pcB))
				if fin != nil && fin.Conic.E < 1 {
					tP := NextTimeOfTrue(fin.Conic, 0, fin.T0+1)
					st := StateAt(fin.Conic, tP)
					circ := circNode(tP, math.Sqrt(via.Mu/Len(st.R))-Len(st.V))
					Fly(plan.Burn, plan.Control, circ)
					if nodes := cat(pre, capB, pcB, circ); flown(nodes) {
						opts = append(opts, option{nodes, DvMag(capB) + DvMag(circ), DvMag(pcB), "near apoapsis of a high capture ellipse"})
					}
				}
			}
		}
	}
	if len(opts) == 0 {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Arrival plane is %s° off; no plane change could be flown safely here, so the orbit stays in the arrival plane.", toFixed(errDeg, 1)))
		return
	}
	best := opts[0]
	for _, b := range opts[1:] {
		if !(best.cap+best.plane <= b.cap+b.plane) {
			best = b
		}
	}
	plan.Nodes = best.nodes
	plan.CaptureDv = fptr(best.cap)
	plan.PlaneDv = fptr(best.plane)
	label := "the wanted plane"
	if pt.Label != "" {
		label = pt.Label
	}
	plan.Notes = append(plan.Notes, fmt.Sprintf("Arrival plane is %s° off %s: plane change %s (%s m/s).", toFixed(errDeg, 1), label, best.how, toFixed(best.plane, 0)))
}

// fitHeldPlaneChange re-fits a finite plane change flown with a held [prograde, normal, radial]
// mix (vector hold, two trackers). The thrust follows the turning velocity, so the impulsive node
// (for a large angle mostly retrograde) would keep braking until the ship stops and falls. Starting
// from a pure normal burn (turns the velocity at constant speed: |dv| = angle x speed) and from the
// impulsive mix, the held mix is tuned on the flown result: the wanted plane, the same orbit shape.
// before is the conic the burn starts from; n.T stays.
func fitHeldPlaneChange(eph *Ephemeris, before *Section, n *ManeuverNode, pt PlaneTarget) {
	if n == nil || n.Burn == nil || (n.Track != TrackHold && n.Track != TrackOrbital) {
		return
	}
	ref := before.Conic
	t0 := before.T0 + 1e-3
	st := StateAt(ref, t0)
	at := StateAt(ref, n.T)
	speed := Len(at.V)
	angle := PlaneError(ref.W, pt)
	if !(speed > 0) || angle < 1e-4 {
		return
	}
	horizon := n.T - t0 + 2*BurnTiming(4*speed, *n.Burn).Duration + 60
	result := func(dv V3) (Conic, bool) {
		c := *n
		c.Dv = dv
		tr := Predict(eph, before.Frame, st.R, st.V, t0, PredictOptions{Nodes: []*ManeuverNode{&c}, Horizon: horizon, MaxSections: 4})
		for _, x := range tr.Sections {
			if x.End == EndImpact {
				return Conic{}, false
			}
		}
		s := sectionAfter(tr, before.Frame, n.T)
		if s == nil {
			return Conic{}, false
		}
		return s.Conic, true
	}
	cost := func(x []float64) float64 {
		dv := V3{x[0], x[1], x[2]}
		c, ok := result(dv)
		if !ok || !(c.E < 1) {
			return 1e12
		}
		deg := PlaneError(c.W, pt) * 180 / math.Pi
		dSlr := 100 * (c.Slr - ref.Slr) / ref.Slr
		dE := 100 * (c.E - ref.E)
		return deg*deg + dSlr*dSlr + dE*dE + 0.01*Len(dv)/speed*100
	}
	// pure normal either way round (the plane can be turned through the angle or the long way),
	// and the impulsive mix
	starts := [][]float64{{0, angle * speed, 0}, {0, -angle * speed, 0}, {n.Dv[0], n.Dv[1], n.Dv[2]}}
	var best *NMResult
	for _, x0 := range starts {
		st := speed * 0.1
		res := NelderMead(cost, x0, []float64{st, st, st}, NMOptions{MaxIter: 300})
		if best == nil || res.Fx < best.Fx {
			r := res
			best = &r
		}
	}
	if best != nil && best.Fx < 1e11 {
		n.Dv = V3{best.X[0], best.X[1], best.X[2]}
	}
}

// arrivalSection is the target-frame conic in effect after the last of nodes (or the first one
// reached if there are no nodes).
func arrivalSection(traj *Trajectory, target *Body, nodes []*ManeuverNode) *Section {
	last := math.Inf(-1)
	for _, n := range nodes {
		last = jmax(last, n.T)
	}
	for _, x := range traj.Sections {
		if x.Frame == target && x.Arc == nil && x.T0 >= last-1e-6 {
			return x
		}
	}
	if len(nodes) == 0 {
		for _, x := range traj.Sections {
			if x.Frame == target {
				return x
			}
		}
	}
	return nil
}

// captureAt is a circularising burn at the next periapsis of section s.
func captureAt(s *Section, target *Body) *ManeuverNode {
	tPe := NextTimeOfTrue(s.Conic, 0, s.T0)
	if !finite(tPe) || (tPe > s.T1+1e-6 && s.End != EndHorizon) {
		return nil
	}
	st := StateAt(s.Conic, tPe)
	return circNode(tPe, math.Sqrt(target.Mu/Len(st.R))-Len(st.V))
}

// CaptureNode is a circularising burn at the first periapsis inside target's SoI on the given trajectory.
func CaptureNode(traj *Trajectory, target *Body) *ManeuverNode {
	var s *Section
	for _, x := range traj.Sections {
		if x.Frame == target && x.Arc == nil {
			s = x
			break
		}
	}
	if s == nil {
		return nil
	}
	tPe := NextTimeOfTrue(s.Conic, 0, s.T0)
	// a section cut off by the prediction horizon still reaches its periapsis (inbound inside the SoI)
	if !finite(tPe) || (tPe > s.T1+1e-6 && s.End != EndHorizon) {
		return nil
	}
	if Periapsis(s.Conic) > target.Soi {
		return nil
	}
	st := StateAt(s.Conic, tPe)
	vc := math.Sqrt(target.Mu / Len(st.R))
	return circNode(tPe, vc-Len(st.V)) // negative prograde = retrograde
}

func arrivalVinf(plan *TransferPlan, target *Body) (float64, bool) {
	if plan.Refine == nil || plan.Refine.Traj == nil {
		return 0, false
	}
	for _, x := range plan.Refine.Traj.Sections {
		if x.Frame == target {
			st := StateAt(x.Conic, x.T0)
			return math.Sqrt(jmax(0, Dot(st.V, st.V)-(2*target.Mu)/Len(st.R))), true
		}
	}
	return 0, false
}

// Apsides is the apsides summary of a conic (for UI).
type Apsides struct{ Pe, Ap float64 }

// ApsidesOf summarises a conic's apsides.
func ApsidesOf(c Conic) Apsides { return Apsides{Pe: Periapsis(c), Ap: Apoapsis(c)} }

// NodeWorldDv is a node's delta-v in world axes at (r, v).
func NodeWorldDv(r, v V3, n *ManeuverNode) V3 { return DvToWorld(r, v, n.Dv) }

// PruneResult is the outcome of PruneShortBurns.
type PruneResult struct {
	Nodes   []*ManeuverNode
	Dropped int
}

// PruneShortBurns is for hand-flown (tracker) plans: drop key segments shorter than MinKeySeconds
// (a whole one-tracker burn, or one axis of a two-tracker burn) and nodes left empty. The small
// error this leaves is picked up by the next course correction.
func PruneShortBurns(control string, nodes []*ManeuverNode) PruneResult {
	if control != ControlTracker1 && control != ControlTracker2 {
		return PruneResult{nodes, 0}
	}
	out := []*ManeuverNode{}
	dropped := 0
	for _, n := range nodes {
		if n.Burn == nil || n.Track == TrackCircularize {
			out = append(out, n)
			continue
		}
		if n.Track == TrackOrbital && n.Burn.Axes != nil {
			at, _ := AxisTimes(n)
			dv := n.Dv
			for k := range dv {
				if math.Abs(dv[k]) > 1e-9 && at[k] < MinKeySeconds {
					dropped++
					dv[k] = 0
				}
			}
			if Len(dv) > 1e-9 {
				c := *n
				c.Dv = dv
				out = append(out, &c)
			}
			continue
		}
		mag := DvMag(n)
		if n.Track == TrackVelocity {
			mag = math.Abs(n.Dv[0])
		}
		if BurnTiming(mag, *n.Burn).Duration < MinKeySeconds {
			dropped++
			continue
		}
		out = append(out, n)
	}
	return PruneResult{out, dropped}
}

// FinalizeNodes is for hand-flown plans: remove key segments under MinKeySeconds where that is
// safe. Each short segment is dropped on trial and the whole plan re-simulated; the drop is kept
// only if the final orbit at the target stays essentially the same (Pe within 5 %, eccentricity
// not worse by > 0.02). Segments the plan depends on (e.g. a small mid-course component) stay,
// with a note. eph / craft may be nil (then every short segment is dropped).
func FinalizeNodes(plan *TransferPlan, eph *Ephemeris, craft *CraftState) {
	if plan.Control != ControlTracker1 && plan.Control != ControlTracker2 {
		return
	}
	if len(plan.Nodes) == 0 {
		return
	}
	target := plan.Via
	last := math.Inf(-1)
	for _, n := range plan.Nodes {
		last = jmax(last, n.T)
	}
	type outcome struct{ pe, e float64 }
	outcomeOf := func(nodes []*ManeuverNode) *outcome {
		if eph == nil || craft == nil {
			return nil
		}
		tr := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: nodes, Horizon: jmax(3600, (last-craft.T)*0.5), MaxSections: 12, ScanSteps: 360})
		var fin *Section
		for _, x := range tr.Sections {
			if x.Frame == target && x.Arc == nil {
				fin = x
			}
		}
		if fin == nil {
			return nil
		}
		for _, x := range tr.Sections {
			if x.End == EndImpact {
				return nil
			}
		}
		return &outcome{Periapsis(fin.Conic), fin.Conic.E}
	}
	ref := outcomeOf(plan.Nodes)
	nodes := plan.Nodes
	dropped, kept := 0, 0
	// candidate short segments: [node index, component (-1 = whole node)]
	shortOnes := func(ns []*ManeuverNode) [][2]int {
		var out [][2]int
		for i, n := range ns {
			if n.Burn == nil || n.Track == TrackCircularize {
				continue
			}
			if n.Track == TrackOrbital && n.Burn.Axes != nil {
				at, _ := AxisTimes(n)
				for k, T := range at {
					if math.Abs(n.Dv[k]) > 1e-9 && T < MinKeySeconds {
						out = append(out, [2]int{i, k})
					}
				}
			} else {
				mag := DvMag(n)
				if n.Track == TrackVelocity {
					mag = math.Abs(n.Dv[0])
				}
				if BurnTiming(mag, *n.Burn).Duration < MinKeySeconds {
					out = append(out, [2]int{i, -1})
				}
			}
		}
		return out
	}
	for _, ik := range shortOnes(nodes) {
		i, k := ik[0], ik[1]
		var n *ManeuverNode
		if i < len(nodes) {
			n = nodes[i]
		}
		var trial []*ManeuverNode
		if k < 0 {
			for _, x := range nodes {
				if x != n {
					trial = append(trial, x)
				}
			}
		} else {
			for _, x := range nodes {
				if x == n {
					c := *x
					c.Dv[k] = 0
					x = &c
				}
				if Len(x.Dv) > 1e-9 {
					trial = append(trial, x)
				}
			}
		}
		var q *outcome
		if ref != nil {
			q = outcomeOf(trial)
		}
		safe := true
		if ref != nil && eph != nil {
			safe = q != nil && math.Abs(q.pe-ref.pe)/ref.pe < 0.05 && q.e < ref.e+0.02
		}
		if safe {
			nodes = trial
			dropped++
		} else {
			kept++
		}
	}
	plan.Nodes = nodes
	if dropped > 0 {
		s := ""
		if dropped > 1 {
			s = "s"
		}
		plan.Notes = append(plan.Notes, fmt.Sprintf("Skipped %d burn segment%s shorter than %s s of thrust (no effect on the final orbit).", dropped, s, toFixed(MinKeySeconds, 0)))
	}
	if kept > 0 {
		w := " is"
		if kept > 1 {
			w = "s are"
		}
		plan.Notes = append(plan.Notes, fmt.Sprintf("%d burn segment%s under %s s but needed for the final orbit — tap the key briefly.", kept, w, toFixed(MinKeySeconds, 0)))
	}
}

// Fly attaches the burn model and applies the flight-control constraint to a planned node.
func Fly(burn *BurnModel, control string, n *ManeuverNode) *ManeuverNode {
	n.Burn = burn
	if n.Circular && (control == ControlTracker1 || control == ControlTracker2) {
		n.Track = TrackCircularize // the game's orbit lock does it: no keys; the trackers aim the best engine
		return n
	}
	if control == ControlTracker1 {
		s := 1.0
		if n.Dv[0] < 0 {
			s = -1
		}
		n.Dv = V3{s * DvMag(n), 0, 0}
		n.Track = TrackVelocity
	} else if control == ControlTracker2 {
		n.Track = TrackOrbital
	} else if control == ControlVector {
		n.Track = TrackHold
	}
	return n
}

// ---- course correction -------------------------------------------------------------------------

// PlanCorrection plans a course correction: already on the way (e.g. after the departure burn),
// optimise one burn from the current path, then capture / plane-match as usual.
func PlanCorrection(eph *Ephemeris, craft CraftState, target *Body, opts PlanOptions) *TransferPlan {
	alt := defaultAlt(opts, target)
	lead := leadOf(opts)
	var plane *PlaneTarget
	if opts.Control != ControlTracker1 {
		plane = opts.Plane
	}
	plan := &TransferPlan{
		Kind: KindCorrection, Target: target, Via: target, Objective: ObjectiveMinDv, IncludeCapture: opts.IncludeCapture == nil || *opts.IncludeCapture,
		TargetAltitude: alt, Burn: opts.Burn, Plane: plane, Lead: lead, Control: opts.Control,
	}
	rpW := target.Radius + alt
	parking := FromState(craft.R, craft.V, craft.Frame.Mu, craft.T)
	// how far ahead to look: current encounter / closest approach, else a couple of orbits
	horizon0 := 2e5
	if finite(parking.Period) {
		horizon0 = parking.Period * 2
	}
	probe := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Horizon: horizon0, MaxSections: 6, ScanSteps: 360})
	ca := ClosestApproach(eph, probe, target)
	if ca == nil {
		plan.Notes = append(plan.Notes, fmt.Sprintf("No approach to %s on the current path; plan a full transfer instead.", target.Name))
		return plan
	}
	var inside *Section
	for _, x := range probe.Sections {
		if x.Frame == target {
			inside = x
			break
		}
	}
	tArr := ca.T
	if inside != nil {
		tArr = inside.T0
	}
	if craft.Frame == target {
		// already in the SoI: correct before periapsis
		tArr = NextTimeOfTrue(parking, 0, craft.T)
		if !finite(tArr) || (tArr-craft.T-lead < 30 && parking.E >= 1) {
			if parking.E < 1 {
				plan.Notes = append(plan.Notes, "Already past periapsis; use Circularize @Pe / Ap instead.")
				return plan
			}
			// outbound on an escape path: brake now onto an ellipse that stays well inside the SoI
			t := craft.T + lead
			if plan.Burn != nil {
				t += BurnTiming(30, *plan.Burn).Half
			}
			st := StateAt(parking, t)
			r := Len(st.R)
			if r > 0.92*target.Soi {
				plan.Notes = append(plan.Notes, "Too close to the SoI edge to stay captured.")
				return plan
			}
			// ellipse through r with periapsis rpW and apoapsis ra (in the current plane, still outbound)
			rp := jmin(rpW, r*0.98)
			ra := jmax(r*1.02, 0.85*target.Soi)
			h := math.Sqrt((2 * target.Mu * rp * ra) / (rp + ra))
			v2 := target.Mu * (2/r - 2/(rp+ra))
			vt := h / r
			sg := Dot(st.R, st.V)
			if sg == 0 || math.IsNaN(sg) {
				sg = 1
			}
			vr := jsign(sg) * math.Sqrt(jmax(0, v2-vt*vt))
			rh := Norm(st.R)
			th := Norm(Cross(parking.W, rh))
			vNew := Add(Scale(rh, vr), Scale(th, vt))
			n := NewNode(t, WorldToDv(st.R, st.V, Sub(vNew, st.V)))
			Fly(plan.Burn, plan.Control, n)
			plan.Nodes = []*ManeuverNode{n}
			plan.CaptureDv = fptr(DvMag(n))
			what := "Past periapsis on an escape path"
			if finite(tArr) {
				what = "Periapsis is too close to correct first"
			}
			plan.Notes = append(plan.Notes, fmt.Sprintf("%s: brake %s m/s now to stay captured, then Circularize @Pe.", what, toFixed(DvMag(n), 0)))
			return plan
		}
	}
	earliest := craft.T + lead
	if tArr-earliest < 30 {
		plan.Notes = append(plan.Notes, "Arrival is too close to correct before it (lower the lead time?).")
		return plan
	}
	horizon := (tArr-craft.T)*1.6 + 600

	type scored struct {
		cost float64
		traj *Trajectory
		s    *Section
	}
	score := func(nodes []*ManeuverNode) scored {
		traj := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: nodes, Horizon: horizon, MaxSections: 6, ScanSteps: 360})
		s := arrivalSection(traj, target, nodes)
		if s == nil {
			d := 1e12
			if c := ClosestApproach(eph, traj, target); c != nil {
				d = c.D
			}
			return scored{1e4 + (1e3*d)/jmax(target.Soi, 1), traj, s}
		}
		pe := Periapsis(s.Conic)
		// circularising at the periapsis we actually get (works for hyperbolic and elliptic arrivals)
		vPe := math.Sqrt((target.Mu * (1 + s.Conic.E)) / jmax(pe, 1))
		cost := 0.0
		if plan.IncludeCapture {
			cost = math.Abs(vPe - math.Sqrt(target.Mu/jmax(pe, 1)))
		}
		if plan.Plane != nil {
			cost += PlaneChangeEstimate(target, rpW, PlaneError(s.Conic.W, *plan.Plane))
		}
		pen := 300 * flybyShortfall(traj, craft.Frame, target)
		if pe < target.Radius {
			pen += 500
		}
		cost += 150*math.Abs(math.Log(jmax(pe, 1)/rpW)) + pen
		return scored{cost, traj, s}
	}
	span := tArr - earliest
	only1D := plan.Control == ControlTracker1
	mk := func(x []float64) *ManeuverNode {
		f := jmin(0.97, jmax(0, x[0]))
		var n *ManeuverNode
		if only1D {
			n = NewNode(0, V3{x[1], 0, 0})
		} else {
			n = NewNode(0, V3{x[1], x[2], x[3]})
		}
		Fly(plan.Burn, plan.Control, n)
		// place the burn START at earliest + f*span
		n.T = earliest + f*span
		if plan.Burn != nil {
			n.T += BurnTiming(DvMag(n), *plan.Burn).Half
		}
		return n
	}
	cost := func(x []float64) float64 {
		n := mk(x)
		return DvMag(n) + score([]*ManeuverNode{n}).cost
	}
	base := score(nil).cost
	var best *NMResult
	dims := 4
	if only1D {
		dims = 2
	}
	steps := func(a, b float64) []float64 {
		s := make([]float64, dims)
		s[0] = a
		for i := 1; i < dims; i++ {
			s[i] = b
		}
		return s
	}
	for _, f0 := range [3]float64{0, 0.3, 0.7} {
		x0 := make([]float64, dims)
		x0[0] = f0
		res := NelderMead(cost, x0, steps(0.1, 5), NMOptions{MaxIter: 250})
		res = NelderMead(cost, res.X, steps(0.03, 1), NMOptions{MaxIter: 200})
		res = NelderMead(cost, res.X, steps(0.01, 0.2), NMOptions{MaxIter: 120})
		if best == nil || res.Fx < best.Fx {
			r := res
			best = &r
		}
	}
	node := mk(best.X)
	flyable := len(PruneShortBurns(plan.Control, []*ManeuverNode{node}).Nodes) > 0 || plan.Control == ControlFree || plan.Control == ControlVector || plan.Control == ""
	useNode := best.Fx < base-0.5 && DvMag(node) > 0.05 && flyable
	var evNodes []*ManeuverNode
	if useNode {
		evNodes = []*ManeuverNode{node}
	}
	ev := score(evNodes)
	closest := math.Inf(1)
	if c := ClosestApproach(eph, ev.traj, target); c != nil {
		closest = c.D
	}
	ref := &RefineResult{Node: node, Traj: ev.traj, Encounter: ev.s != nil, TargetPe: math.NaN(), Closest: closest}
	if ev.s != nil {
		ref.TargetPe = Periapsis(ev.s.Conic)
		w := ev.s.Conic.W
		ref.TargetW = &w
	}
	plan.Refine = ref
	if useNode {
		plan.Nodes = []*ManeuverNode{node}
	} else {
		plan.Nodes = []*ManeuverNode{}
	}
	switch {
	case useNode:
		plan.Notes = append(plan.Notes, fmt.Sprintf("Correction %s m/s (saves ~%s m/s downstream).", toFixed(DvMag(node), 1), toFixed(base-best.Fx, 0)))
	case !flyable:
		plan.Notes = append(plan.Notes, fmt.Sprintf("On course: the best correction would be under %s s of thrust, not worth flying.", toFixed(MinKeySeconds, 0)))
	default:
		plan.Notes = append(plan.Notes, "Current path is already as good as a correction can make it.")
	}
	flybyNotes(plan, ev.traj, craft.Frame, target)
	if ev.s == nil {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Correction did not reach %s's SoI.", target.Name))
		return plan
	}
	if Periapsis(ev.s.Conic) < target.Radius {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Still impacts %s.", target.Name))
	}
	if plan.IncludeCapture && Periapsis(ev.s.Conic) > target.Radius {
		if cap := captureAt(ev.s, target); cap != nil {
			Fly(plan.Burn, plan.Control, cap)
			if plan.Control == ControlVector && plan.Burn != nil {
				cap.AimRel = target
				tuneCapture(eph, ev.traj, cap, target, target.Radius+alt, target.Radius+alt)
			}
			plan.Nodes = cat(plan.Nodes, cap)
			plan.CaptureDv = fptr(DvMag(cap))
			if plan.Plane != nil {
				if len(plan.Nodes) == 1 {
					plan.Nodes = []*ManeuverNode{NewNode(craft.T+lead, V3{0, 0, 0}), cap} // finishWithPlane expects a prefix
				}
				finishWithPlane(eph, craft, plan, target, horizon, ev.traj)
				var nz []*ManeuverNode
				for _, n := range plan.Nodes {
					if DvMag(n) > 0 {
						nz = append(nz, n)
					}
				}
				plan.Nodes = nz
			}
		}
	}
	FinalizeNodes(plan, eph, &craft)
	return plan
}

// DefaultAltitude is the default target periapsis altitude: just above the target's outermost
// asteroid belt (outer edge + 10 %, at least 2 km), else a quarter of its radius (at least 1 km).
func DefaultAltitude(b *Body) float64 {
	outer := 0.0
	for _, r := range b.Info.Rings {
		outer = jmax(outer, r.Outer)
	}
	if outer > b.Radius {
		return jround(outer + jmax(2000, outer*0.1) - b.Radius)
	}
	return jround(jmax(b.Radius*0.25, 1000))
}
