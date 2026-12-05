package orbit

import (
	"math"
	"sort"
)

// Patched-conic trajectory prediction: conic per sphere of influence, transitions at SoI
// exit/entry, impacts, and maneuver nodes. Mirrors the game's model (Orbit / KepleranSection,
// IsWithinSphereOfInfluence, timeOfSOIEntry); verified against the game's TrajectoryTimeline.

// Section end reasons.
const (
	EndExit    = "exit"
	EndEntry   = "entry"
	EndImpact  = "impact"
	EndNode    = "node"
	EndHorizon = "horizon"
)

// Event kinds.
const (
	EventPe      = "Pe"
	EventAp      = "Ap"
	EventExit    = "Exit"
	EventEntry   = "Entry"
	EventImpact  = "Impact"
	EventNode    = "Node"
	EventBurnEnd = "BurnEnd"
	EventClosest = "Closest"
)

// Span is the time one axis key of a two-tracker burn is held.
type Span struct {
	Comp       int
	Start, End float64
}

// Section is one conic (or finite burn) of a trajectory, in one frame.
type Section struct {
	Frame *Body
	Conic Conic
	T0    float64
	T1    float64
	// End is one of the End* constants.
	End string
	// Node is the node applied at T0 (if this section starts with a burn).
	Node *ManeuverNode
	// Arc is, for a finite burn, the integrated thrust arc (positions relative to frame); Conic is
	// then the osculating orbit at burn end (= the orbit the burn produces). Nil otherwise.
	Arc []V3
	// Cutoffs is, for a two-tracker burn, the game time each [prograde, normal, radial] axis is
	// released (NaN = unused).
	Cutoffs *V3
	// Spans is, for a two-tracker burn, the axes in the order flown, each with its start / release time.
	Spans []Span
	// LockNeed is, for an orbit-lock burn, the change it had to make at its start (LockNeed):
	// what picked the tracker attitude, so the instructions pick the same one.
	LockNeed *V3
}

// TrajEvent is a notable point on a trajectory.
type TrajEvent struct {
	// Kind is one of the Event* constants.
	Kind  string
	T     float64
	Frame *Body
	// R is the position relative to the frame body (m).
	R V3
	// Alt is the altitude above the frame body surface (m).
	Alt float64
	// Body is, for Entry/Exit, the body entered/left.
	Body *Body
}

// Trajectory is a predicted path.
type Trajectory struct {
	Sections []*Section
	Events   []TrajEvent
}

// PredictOptions configures Predict. Zero values mean the defaults.
type PredictOptions struct {
	// MaxSections defaults to 8.
	MaxSections int
	// Horizon is the max total prediction time (s). 0 = default: 6.5 orbital periods of the start
	// orbit (see EncounterRevs), capped at 1e8.
	Horizon float64
	Nodes   []*ManeuverNode
	// ScanSteps is the samples per orbital revolution when scanning for SoI entry (default 720).
	ScanSteps int
	// EncounterRevs is how many revolutions of a closed orbit to search for encounters (default 6).
	EncounterRevs int
}

type burnResult struct {
	R, V    V3
	T       float64
	Arc     []V3
	Stop    string
	Entered *Body
	Cutoffs *V3
	Spans   []Span
	// Rest is the delta-v still to deliver when the burn stopped early (exit / entry), in the node's
	// own [prograde, normal, radial] terms; MassFrac is m/m0 at the stop.
	Rest     V3
	MassFrac float64
}

// Burn stop reasons.
const (
	stopDone   = "done"
	stopImpact = "impact"
	stopExit   = "exit"
	stopEntry  = "entry"
)

// Predict predicts the path of a craft with state (r0, v0) relative to frame at time t0. eph may be
// nil when no body has children (no SoI entry is searched for).
func Predict(eph *Ephemeris, frame *Body, r0, v0 V3, t0 float64, opts PredictOptions) *Trajectory {
	maxSections := opts.MaxSections
	if maxSections == 0 {
		maxSections = 8
	}
	nodes := make([]*ManeuverNode, 0, len(opts.Nodes))
	for _, n := range opts.Nodes {
		if n.T >= t0 {
			nodes = append(nodes, n)
		}
	}
	sort.SliceStable(nodes, func(i, j int) bool { return nodes[i].T-nodes[j].T < 0 })
	steps := opts.ScanSteps
	if steps == 0 {
		steps = 720
	}
	revs := opts.EncounterRevs
	if revs == 0 {
		revs = 6
	}
	first := FromState(r0, v0, frame.Mu, t0)
	horizon := opts.Horizon
	if horizon == 0 {
		h := 1e7
		if finite(first.Period) {
			h = first.Period * (float64(revs) + 0.5)
		}
		horizon = jmin(h, 1e8)
	}
	lastNode := t0
	if len(nodes) > 0 {
		lastNode = nodes[len(nodes)-1].T
	}
	tMax := jmax(t0+horizon, lastNode+horizon*0.5)

	sections := []*Section{}
	events := []TrajEvent{}
	f, r, v, t := frame, r0, v0, t0
	var pendingNode *ManeuverNode

	for s := 0; s < maxSections && t < tMax; s++ {
		c := FromState(r, v, f.Mu, t)
		tEnd, end := tMax, EndHorizon
		var entered *Body

		// finite burns start before the node time (centred on half the delta-v)
		startOf := func(n *ManeuverNode) float64 { return jmax(BurnStart(n), t) }
		var nextNode *ManeuverNode
		for _, n := range nodes {
			if n.T > t+1e-6 && startOf(n) <= tEnd {
				nextNode = n
				break
			}
		}
		if nextNode != nil {
			tEnd = startOf(nextNode)
			end = EndNode
		}
		// Closed orbit with nothing else happening: we still search `revs` revolutions for an
		// encounter, but if none is found the section is drawn as a single revolution.
		closedIdle := finite(c.Period) && nextNode == nil
		drawEnd := tEnd
		if closedIdle {
			drawEnd = jmin(tEnd, t+c.Period*1.0001)
		}

		// impact (descending through the surface)
		if Periapsis(c) < f.Radius {
			nu := TrueAtRadius(c, f.Radius)
			ti := NextTimeOfTrue(c, -nu, t)
			if finite(ti) && ti < tEnd {
				tEnd = ti
				end = EndImpact
			}
		}

		// SoI exit
		if f.Parent != nil && finite(f.Soi) && Apoapsis(c) > f.Soi {
			nu := TrueAtRadius(c, f.Soi)
			te := NextTimeOfTrue(c, nu, t)
			if finite(te) && te < tEnd {
				tEnd = te
				end = EndExit
			}
		}

		// SoI entry into a child body: scan then bisect
		if len(f.Children) > 0 {
			if hit := scanEntry(eph, f, c, t, tEnd, steps); hit != nil {
				tEnd = hit.t
				end = EndEntry
				entered = hit.body
			}
		}
		if end == EndHorizon && closedIdle {
			tEnd = drawEnd
		}

		sections = append(sections, &Section{Frame: f, Conic: c, T0: t, T1: tEnd, End: end, Node: pendingNode})
		pendingNode = nil
		pushApsides(&events, f, c, t, tEnd)

		st := StateAt(c, tEnd)
		r, v, t = st.R, st.V, tEnd
		ev := func(kind string, body *Body) {
			events = append(events, TrajEvent{Kind: kind, T: t, Frame: f, R: r, Alt: Len(r) - f.Radius, Body: body})
		}

		if end == EndHorizon {
			break
		}
		if end == EndImpact {
			ev(EventImpact, nil)
			break
		}
		if end == EndNode {
			ev(EventNode, nil)
			n := nextNode
			for i, x := range nodes {
				if x == n {
					nodes = append(nodes[:i:i], nodes[i+1:]...)
					break
				}
			}
			if n.Burn == nil {
				pendingNode = n
				switch {
				case n.Track == TrackCircularize:
					v = CircularVelocity(r, v, f.Mu)
				case n.Track != TrackNone:
					v = Add(v, Scale(TrackDir(n, r, v), math.Abs(TrackedDv(n))))
				default:
					v = ApplyNode(r, v, n.Dv)
				}
				continue
			}
			var b burnResult
			var dirW *V3 // untracked burn's world direction (kept by a continuation)
			var lockNeed *V3
			switch {
			case n.Track == TrackCircularize:
				need := LockNeed(r, v, f.Mu)
				lockNeed = &need
				m, ax := lockModel(n, lockNeed)
				b = IntegrateOrbitLock(f, r, v, t, m, ax, eph)
			case n.Track == TrackOrbital && n.Burn.Axes != nil:
				// two trackers: every needed axis at 100 % from the start, each released once its share is delivered
				b = IntegrateAxisBurn(f, r, v, t, n, eph)
			case n.Track != TrackNone:
				// tracker-flown: direction follows +-velocity / +-radial at every step
				nn := n
				dir := func(rr, vv V3, _ float64) V3 { return TrackDir(nn, rr, vv) }
				if aim := n.AimRel; aim != nil && aim != f && aim.Parent == f && eph != nil {
					// aimed relative to a moon we haven't reached yet (braking before SoI entry)
					dir = func(rr, vv V3, tt float64) V3 {
						l := eph.Local(aim, tt)
						return TrackDir(nn, Sub(rr, l.R), Sub(vv, l.V))
					}
				}
				b = IntegrateBurn(f, r, v, t, dir, math.Abs(TrackedDv(n)), *n.Burn, eph)
			default:
				// finite burn: fixed inertial direction = impulsive delta-v direction at the node time
				var dir V3
				if n.FixedDir != nil {
					dir = *n.FixedDir
				} else {
					ref := StateAt(c, jmax(n.T, t))
					dir = Norm(DvToWorld(ref.R, ref.V, n.Dv))
				}
				dirW = &dir
				b = IntegrateBurn(f, r, v, t, func(V3, V3, float64) V3 { return dir }, Len(n.Dv), *n.Burn, eph)
			}
			cEnd := FromState(b.R, b.V, f.Mu, b.T)
			sections = append(sections, &Section{Frame: f, Conic: cEnd, T0: t, T1: b.T, End: EndNode, Node: n, Arc: b.Arc, Cutoffs: b.Cutoffs, Spans: b.Spans, LockNeed: lockNeed})
			r, v, t = b.R, b.V, b.T
			events = append(events, TrajEvent{Kind: EventBurnEnd, T: t, Frame: f, R: r, Alt: Len(r) - f.Radius})
			if b.Stop == stopImpact {
				events = append(events, TrajEvent{Kind: EventImpact, T: t, Frame: f, R: r, Alt: 0})
				break
			}
			if b.Stop == stopEntry && b.Entered != nil {
				// entered a moon's SoI mid-burn: hand over (the rest of the burn is not modelled)
				events = append(events, TrajEvent{Kind: EventEntry, T: t, Frame: f, R: r, Alt: Len(r) - f.Radius, Body: b.Entered})
				l := eph.Local(b.Entered, t)
				r = Sub(r, l.R)
				v = Sub(v, l.V)
				f = b.Entered
			}
			if b.Stop == stopExit && f.Parent != nil {
				events = append(events, TrajEvent{Kind: EventExit, T: t, Frame: f, R: r, Alt: Len(r) - f.Radius, Body: f})
				l := eph.Local(f, t)
				r = Add(r, l.R)
				v = Add(v, l.V)
				f = f.Parent
			}
			// a long burn crossing an SoI boundary carries on in the new frame (same node, the rest of its delta-v)
			if (b.Stop == stopExit || (b.Stop == stopEntry && !n.StopAtEntry)) && n.Track != TrackCircularize {
				if rest := continuation(n, b, dirW, t); rest != nil {
					nodes = append([]*ManeuverNode{rest}, nodes...)
				}
			}
			continue
		}
		if end == EndExit {
			ev(EventExit, f)
			l := eph.Local(f, t)
			r = Add(r, l.R)
			v = Add(v, l.V)
			f = f.Parent
			continue
		}
		if end == EndEntry && entered != nil {
			ev(EventEntry, entered)
			l := eph.Local(entered, t)
			r = Sub(r, l.R)
			v = Sub(v, l.V)
			f = entered
			continue
		}
	}
	sort.SliceStable(events, func(i, j int) bool { return events[i].T-events[j].T < 0 })
	return &Trajectory{Sections: sections, Events: events}
}

// firstChildInside finds the first child of f whose SoI contains r at time t0+tau.
func firstChildInside(eph *Ephemeris, f *Body, r V3, t float64) *Body {
	for _, ch := range f.Children {
		if finite(ch.Soi) && Len(Sub(r, eph.Local(ch, t).R)) < ch.Soi {
			return ch
		}
	}
	return nil
}

// IntegrateBurn integrates a finite burn (RK4): gravity of f plus thrust along direction dir,
// acceleration a(tau) = a0 / (1 - a0*tau/ve) (mass loss), until dv has been delivered. Only
// model.Accel and model.Ve are used.
func IntegrateBurn(f *Body, r0, v0 V3, t0 float64, dir func(r, v V3, t float64) V3, dv float64, model BurnModel, eph *Ephemeris) burnResult {
	duration := BurnTiming(dv, model).Duration
	a0 := model.Accel
	ve := math.Inf(1)
	if finite(model.Ve) && model.Ve > 0 {
		ve = model.Ve
	}
	thrustAcc := func(tau float64) float64 {
		if finite(ve) {
			return a0 / jmax(1e-6, 1-(a0*tau)/ve)
		}
		return a0
	}
	acc := func(rr, vv V3, tau float64) V3 {
		d := Len(rr)
		return Add(Scale(rr, -f.Mu/(d*d*d)), Scale(dir(rr, vv, t0+tau), thrustAcc(tau)))
	}
	r, v, tau := r0, v0, 0.0
	arc := []V3{r0}
	stop := stopDone
	var entered *Body
	// adaptive step: resolve both the burn (>= 40 steps) and the orbit (~1/500 of the local timescale)
	const minSteps, maxSteps = 40, 200000
	i, lastArc := 0, 0.0
	arcEvery := jmax(duration/128, 1e-9)
	for tau < duration-1e-12 && i < maxSteps {
		dt := jmin(jmin(duration/minSteps, 0.0125*Len(r)/jmax(Len(v), 1e-3)), duration-tau)
		k1v, k1r := acc(r, v, tau), v
		k2r := Add(v, Scale(k1v, dt/2))
		k2v := acc(Add(r, Scale(k1r, dt/2)), k2r, tau+dt/2)
		k3r := Add(v, Scale(k2v, dt/2))
		k3v := acc(Add(r, Scale(k2r, dt/2)), k3r, tau+dt/2)
		k4r := Add(v, Scale(k3v, dt))
		k4v := acc(Add(r, Scale(k3r, dt)), k4r, tau+dt)
		r = Add(r, Scale(Add(Add(k1r, Scale(k2r, 2)), Add(Scale(k3r, 2), k4r)), dt/6))
		v = Add(v, Scale(Add(Add(k1v, Scale(k2v, 2)), Add(Scale(k3v, 2), k4v)), dt/6))
		tau += dt
		i++
		if tau-lastArc >= arcEvery {
			arc = append(arc, r)
			lastArc = tau
		}
		if Len(r) <= f.Radius {
			stop = stopImpact
			break
		}
		if f.Parent != nil && finite(f.Soi) && Len(r) >= f.Soi {
			stop = stopExit
			break
		}
		if eph != nil {
			if entered = firstChildInside(eph, f, r, t0+tau); entered != nil {
				stop = stopEntry
				break
			}
		}
	}
	arc = append(arc, r)
	delivered, mf := a0*tau, 1.0
	if finite(ve) {
		mf = jmax(1e-6, 1-(a0*tau)/ve)
		delivered = -ve * math.Log(mf)
	}
	return burnResult{R: r, V: v, T: t0 + tau, Arc: arc, Stop: stop, Entered: entered,
		Rest: V3{jmax(0, dv-delivered), 0, 0}, MassFrac: mf}
}

// IntegrateOrbitLock is the game's circularize assist: thrust toward circular velocity at the
// current radius until within 0.1 m/s of it (or 2x the planned time as a safety stop). The lock
// only fires thrusters, it never turns the ship: with ax set (attitude held by two trackers), each
// craft axis pinned to [prograde, normal, radial] (TrackerFrame) fires on its own toward its share
// of the needed change, up to its own thrust. Without ax, thrust a0 points straight at it.
func IntegrateOrbitLock(f *Body, r0, v0 V3, t0 float64, model BurnModel, ax *AxisAccel, eph *Ephemeris) burnResult {
	a0 := model.Accel
	ve := math.Inf(1)
	if finite(model.Ve) && model.Ve > 0 {
		ve = model.Ve
	}
	need := Len(Sub(CircularVelocity(r0, v0, f.Mu), v0))
	maxT := jmax(1, (2*need)/jmax(a0, 1e-9))
	if ax != nil {
		// the slowest axis sets the length
		want, e := Sub(CircularVelocity(r0, v0, f.Mu), v0), TrackerFrame(r0, v0)
		for k := 0; k < 3; k++ {
			w := Dot(want, e[k])
			a := ax.Neg[k]
			if w >= 0 {
				a = ax.Pos[k]
			}
			if math.Abs(w) > 0.1 && a > 0 {
				maxT = jmax(maxT, 2*math.Abs(w)/a)
			}
		}
	}
	massFrac := 1.0
	// thrust is the lock's thrust acceleration at (rr, vv) and its flow (start-mass accel, m/s^2)
	thrust := func(rr, vv V3) (V3, float64) {
		want := Sub(CircularVelocity(rr, vv, f.Mu), vv)
		wl := Len(want)
		if wl < 1e-9 {
			return V3{}, 0
		}
		if ax == nil {
			a := jmin(a0/massFrac, wl/0.5) // eases in at the end
			return Scale(want, a/wl), a * massFrac
		}
		e := TrackerFrame(rr, vv)
		out, flow := V3{}, 0.0
		for k := 0; k < 3; k++ {
			w := Dot(want, e[k])
			cap := ax.Neg[k]
			if w >= 0 {
				cap = ax.Pos[k]
			}
			a := jmin(cap/massFrac, math.Abs(w)/0.5)
			out = Add(out, Scale(e[k], jsign(w)*a))
			flow += a * massFrac
		}
		return out, flow
	}
	acc := func(rr, vv V3) V3 {
		d := Len(rr)
		a, _ := thrust(rr, vv)
		return Add(Scale(rr, -f.Mu/(d*d*d)), a)
	}
	r, v, tau, i := r0, v0, 0.0, 0
	arc := []V3{r0}
	stop := stopDone
	var entered *Body
	for tau < maxT && i < 100000 && Len(Sub(CircularVelocity(r, v, f.Mu), v)) > 0.1 {
		dt := jmin(jmin(maxT/80, (0.0125*Len(r))/jmax(Len(v), 1e-3)), 0.5)
		_, flow := thrust(r, v)
		k1v, k1r := acc(r, v), v
		k2r := Add(v, Scale(k1v, dt/2))
		k2v := acc(Add(r, Scale(k1r, dt/2)), k2r)
		k3r := Add(v, Scale(k2v, dt/2))
		k3v := acc(Add(r, Scale(k2r, dt/2)), k3r)
		k4r := Add(v, Scale(k3v, dt))
		k4v := acc(Add(r, Scale(k3r, dt)), k4r)
		r = Add(r, Scale(Add(Add(k1r, Scale(k2r, 2)), Add(Scale(k3r, 2), k4r)), dt/6))
		v = Add(v, Scale(Add(Add(k1v, Scale(k2v, 2)), Add(Scale(k3v, 2), k4v)), dt/6))
		if finite(ve) {
			massFrac = jmax(1e-6, massFrac-(flow/ve)*dt)
		}
		tau += dt
		i++
		if i%4 == 0 {
			arc = append(arc, r)
		}
		if Len(r) <= f.Radius {
			stop = stopImpact
			break
		}
		if f.Parent != nil && finite(f.Soi) && Len(r) >= f.Soi {
			stop = stopExit
			break
		}
		if eph != nil {
			if entered = firstChildInside(eph, f, r, t0+tau); entered != nil {
				stop = stopEntry
				break
			}
		}
	}
	arc = append(arc, r)
	return burnResult{R: r, V: v, T: t0 + tau, Arc: arc, Stop: stop, Entered: entered}
}

// IntegrateAxisBurn integrates a two-tracker burn: attitude locked to the orbital frame; the
// [prograde, normal, radial] axes the node needs are flown one after another (largest first), each
// at full thrust until it has delivered |dv[k]| (mass falls with the flow). Exactly what a pilot
// pressing one key at a time does. n.Burn.Axes must be set.
func IntegrateAxisBurn(f *Body, r0, v0 V3, t0 float64, n *ManeuverNode, eph *Ephemeris) burnResult {
	model := n.Burn
	ax := NodeAxes(n)
	ve := math.Inf(1)
	if finite(model.Ve) && model.Ve > 0 {
		ve = model.Ve
	}
	var a0, want, got [3]float64
	var sign [3]float64
	for k := 0; k < 3; k++ {
		switch {
		case math.Abs(n.Dv[k]) < 1e-9:
			a0[k] = 0
		case n.Dv[k] >= 0:
			a0[k] = ax.Pos[k]
		default:
			a0[k] = ax.Neg[k]
		}
		sign[k] = -1
		if n.Dv[k] >= 0 {
			sign[k] = 1
		}
		if a0[k] > 0 {
			want[k] = math.Abs(n.Dv[k])
		}
	}
	cut := V3{math.NaN(), math.NaN(), math.NaN()}
	massFrac := 1.0 // m(tau)/m0
	order := []int{}
	for k := 0; k < 3; k++ {
		if a0[k] > 0 {
			order = append(order, k)
		}
	}
	sort.SliceStable(order, func(i, j int) bool { return want[order[j]]-want[order[i]] < 0 })
	spans := []Span{}
	gapUntil := 0.0 // coasting between two axes until this tau
	tau := 0.0
	next := func() int {
		for _, c := range order {
			if got[c] < want[c]-1e-9 {
				return c
			}
		}
		return -1
	}
	active := func() []int {
		k := next()
		if k < 0 || tau < gapUntil-1e-9 {
			return nil
		}
		return []int{k}
	}
	thrust := func(rr, vv V3, on []int) V3 {
		e := TrackerFrame(rr, vv) // where the craft axes actually point with both trackers on
		a := V3{}
		for _, k := range on {
			a = Add(a, Scale(e[k], (sign[k]*a0[k])/massFrac))
		}
		return a
	}
	acc := func(rr, vv V3, on []int) V3 {
		d := Len(rr)
		return Add(Scale(rr, -f.Mu/(d*d*d)), thrust(rr, vv, on))
	}
	r, v := r0, v0
	arc := []V3{r0}
	stop := stopDone
	var entered *Body
	sum := 0.0
	for k := 0; k < 3; k++ {
		if a0[k] > 0 {
			sum += want[k] / a0[k]
		}
	}
	longest := jmax(sum, 1e-6)
	arcEvery := jmax(longest/128, 1e-9)
	i, lastArc := 0, 0.0
	for on := active(); next() >= 0 && i < 200000; on = active() {
		// step no further than the next axis release / end of the pause (and fine enough for the orbit)
		orbitStep := (0.0125 * Len(r)) / jmax(Len(v), 1e-3)
		dt := jmin(longest/40, orbitStep)
		if len(on) == 0 {
			// pause between keys: no thrust, so step as the orbit allows (not by the burn's length,
			// which for a tiny burn made a 1 s pause take ~200k steps)
			dt = jmin(orbitStep, jmax(1e-4, gapUntil-tau))
		}
		for _, k := range on {
			dt = jmin(dt, jmax(1e-4, ((want[k]-got[k])*massFrac)/a0[k]))
		}
		k1v, k1r := acc(r, v, on), v
		k2r := Add(v, Scale(k1v, dt/2))
		k2v := acc(Add(r, Scale(k1r, dt/2)), k2r, on)
		k3r := Add(v, Scale(k2v, dt/2))
		k3v := acc(Add(r, Scale(k2r, dt/2)), k3r, on)
		k4r := Add(v, Scale(k3v, dt))
		k4v := acc(Add(r, Scale(k3r, dt)), k4r, on)
		r = Add(r, Scale(Add(Add(k1r, Scale(k2r, 2)), Add(Scale(k3r, 2), k4r)), dt/6))
		v = Add(v, Scale(Add(Add(k1v, Scale(k2v, 2)), Add(Scale(k3v, 2), k4v)), dt/6))
		for _, k := range on {
			seen := false
			for _, s := range spans {
				if s.Comp == k {
					seen = true
					break
				}
			}
			if !seen {
				spans = append(spans, Span{Comp: k, Start: t0 + tau, End: math.NaN()})
			}
			got[k] += (a0[k] / massFrac) * dt
			if got[k] >= want[k]-1e-9 {
				cut[k] = t0 + tau + dt
				spans[len(spans)-1].End = cut[k]
				gapUntil = tau + dt + AxisGap // brief pause before the next key
			}
		}
		if finite(ve) {
			s := 0.0
			for _, k := range on {
				s += a0[k]
			}
			massFrac = jmax(1e-6, massFrac-(s/ve)*dt)
		}
		tau += dt
		i++
		if tau-lastArc >= arcEvery {
			arc = append(arc, r)
			lastArc = tau
		}
		if Len(r) <= f.Radius {
			stop = stopImpact
			break
		}
		if f.Parent != nil && finite(f.Soi) && Len(r) >= f.Soi {
			stop = stopExit
			break
		}
		if eph != nil {
			if entered = firstChildInside(eph, f, r, t0+tau); entered != nil {
				stop = stopEntry
				break
			}
		}
	}
	arc = append(arc, r)
	var rest V3
	for k := 0; k < 3; k++ {
		rest[k] = sign[k] * jmax(0, want[k]-got[k])
	}
	return burnResult{R: r, V: v, T: t0 + tau, Arc: arc, Stop: stop, Entered: entered, Cutoffs: &cut, Spans: spans, Rest: rest, MassFrac: massFrac}
}

// pushApsides adds the first Pe/Ap of the section only (later revolutions repeat the same point).
func pushApsides(events *[]TrajEvent, f *Body, c Conic, t0, t1 float64) {
	add1 := func(kind string, nu float64) {
		t := NextTimeOfTrue(c, nu, t0+1e-6)
		if finite(t) && t <= t1 {
			st := StateAt(c, t)
			*events = append(*events, TrajEvent{Kind: kind, T: t, Frame: f, R: st.R, Alt: Len(st.R) - f.Radius})
		}
	}
	add1(EventPe, 0)
	if c.E < 1 && c.E > 1e-6 {
		add1(EventAp, math.Pi)
	}
}

type entryHit struct {
	t    float64
	body *Body
}

func scanEntry(eph *Ephemeris, f *Body, c Conic, t0, t1 float64, steps int) *entryHit {
	if !(t1 > t0) {
		return nil
	}
	// `steps` samples per revolution (or across the whole span for open orbits), over the full span
	span := t1 - t0
	if finite(c.Period) {
		span = jmin(c.Period, t1-t0)
	}
	dt := span / float64(steps)
	total := math.Ceil((t1 - t0) / dt)
	var best *entryHit
	for _, ch := range f.Children {
		if !finite(ch.Soi) {
			continue
		}
		ch := ch
		g := func(t float64) float64 { return Len(Sub(StateAt(c, t).R, eph.Local(ch, t).R)) - ch.Soi }
		// quick reject: craft radius band vs child orbital radius band
		rp, ra := Periapsis(c), Apoapsis(c)
		if ch.R+ch.Soi < rp || ch.R-ch.Soi > ra {
			continue
		}
		// distance rate from relative velocity: d|dr|/dt = dr.dv / |dr|
		gdot := func(t float64) float64 {
			cs, b := StateAt(c, t), eph.Local(ch, t)
			dr, dv := Sub(cs.R, b.R), Sub(cs.V, b.V)
			return (dr[0]*dv[0] + dr[1]*dv[1] + dr[2]*dv[2]) / jmax(Len(dr), 1e-9)
		}
		prev, prevDot := g(t0), gdot(t0)
		if prev < 0 {
			continue // already inside (shouldn't happen when frame is correct)
		}
		hit, found := 0.0, false
		for i := 1.0; i <= total && !found; i++ {
			ta, tt := t0+dt*(i-1), jmin(t0+dt*i, t1)
			cur, curDot := g(tt), gdot(tt)
			if cur < 0 {
				hit, found = bisectEntry(g, ta, tt), true
				break
			}
			// Approaching at the start of the interval and receding at the end (or still approaching at
			// the very end of the span): a closest point lies inside. Every sample may be outside the
			// SoI while the true minimum dips in, so refine it.
			if prevDot < 0 && (curDot >= 0 || i == total) {
				tMin := tt
				if curDot >= 0 {
					tMin = goldenMin(g, ta, tt)
				}
				if g(tMin) < 0 {
					hit, found = bisectEntry(g, ta, tMin), true
				}
			}
			prev = cur
			prevDot = curDot
		}
		_ = prev
		if found && (best == nil || hit < best.t) {
			best = &entryHit{hit, ch}
		}
	}
	return best
}

// bisectEntry is the first time in [lo, hi] where g goes negative, given g(lo) >= 0 > g(hi).
func bisectEntry(g func(float64) float64, lo, hi float64) float64 {
	for k := 0; k < 60; k++ {
		mid := (lo + hi) / 2
		if g(mid) < 0 {
			hi = mid
		} else {
			lo = mid
		}
	}
	return hi
}

// goldenMin is a golden-section minimiser of a unimodal function on [lo, hi].
func goldenMin(f func(float64) float64, lo, hi float64) float64 {
	gr := (math.Sqrt(5) - 1) / 2
	a, b := hi-gr*(hi-lo), lo+gr*(hi-lo)
	fa, fb := f(a), f(b)
	for k := 0; k < 60; k++ {
		if fa < fb {
			hi = b
			b = a
			fb = fa
			a = hi - gr*(hi-lo)
			fa = f(a)
		} else {
			lo = a
			a = b
			fa = fb
			b = lo + gr*(hi-lo)
			fb = f(b)
		}
	}
	return (lo + hi) / 2
}

// PositionAt is the position of the trajectory at time t, relative to frame (any body); ok is
// false if t is out of range.
func PositionAt(eph *Ephemeris, traj *Trajectory, t float64, frame *Body) (V3, bool) {
	var s *Section
	for _, x := range traj.Sections {
		if t >= x.T0 && t <= x.T1 {
			s = x
			break
		}
	}
	if s == nil {
		return V3{}, false
	}
	r := StateAt(s.Conic, t).R
	if s.Frame == frame {
		return r, true
	}
	return Add(r, eph.Relative(s.Frame, frame, t).R), true
}

// Approach is the closest approach of a trajectory to a body.
type Approach struct {
	T       float64
	D       float64
	Section *Section
}

// ClosestApproach is the closest approach to a target body across all sections (golden-section
// refine per section); nil if there is none.
func ClosestApproach(eph *Ephemeris, traj *Trajectory, target *Body) *Approach {
	var best *Approach
	for _, s := range traj.Sections {
		if s.Frame == target {
			// already inside: periapsis is the closest approach
			var tPe float64
			if s.Conic.E < 1 || TrueAt(s.Conic, s.T0) < 0 {
				tPe = NextTimeOfTrue(s.Conic, 0, s.T0)
			} else {
				tPe = s.T0
			}
			tt := s.T0
			if finite(tPe) && tPe <= s.T1 {
				tt = tPe
			}
			d := Len(StateAt(s.Conic, tt).R)
			if best == nil || d < best.D {
				best = &Approach{tt, d, s}
			}
			continue
		}
		if s.Arc != nil {
			continue // burn arc: `conic` is the end-of-burn orbit, not the path during the burn
		}
		s := s
		d := func(t float64) float64 {
			return Len(Sub(StateAt(s.Conic, t).R, eph.Relative(target, s.Frame, t).R))
		}
		const N = 400
		dt := (s.T1 - s.T0) / N
		if !(dt > 0) {
			continue
		}
		bi, bd := 0, math.Inf(1)
		for i := 0; i <= N; i++ {
			di := d(s.T0 + float64(i)*dt)
			if di < bd {
				bd = di
				bi = i
			}
		}
		lo := s.T0 + float64(max(0, bi-1))*dt
		hi := s.T0 + float64(min(N, bi+1))*dt
		gr := (math.Sqrt(5) - 1) / 2
		for k := 0; k < 80; k++ {
			a, b := hi-gr*(hi-lo), lo+gr*(hi-lo)
			if d(a) < d(b) {
				hi = b
			} else {
				lo = a
			}
		}
		tt := (lo + hi) / 2
		dd := d(tt)
		if best == nil || dd < best.D {
			best = &Approach{tt, dd, s}
		}
	}
	return best
}

// continuation is what is left of node n after its burn stopped at an SoI boundary at time t: the
// same node (id, track, kinds) with the remaining delta-v, the thrust raised for the mass already
// burnt, starting right away. Nil when (essentially) nothing is left.
func continuation(n *ManeuverNode, b burnResult, dirW *V3, t float64) *ManeuverNode {
	var rest V3
	if n.Track == TrackOrbital && n.Burn.Axes != nil {
		rest = b.Rest
	} else {
		total := Len(n.Dv)
		if n.Track != TrackNone {
			total = math.Abs(TrackedDv(n))
		}
		if total <= 0 {
			return nil
		}
		rest = Scale(n.Dv, b.Rest[0]/total)
	}
	if Len(rest) < 0.01 {
		return nil
	}
	m := *n.Burn
	mf := b.MassFrac
	if !(mf > 0) {
		mf = 1
	}
	m.Accel /= mf
	if cur := NodeAxes(n); cur != nil {
		// keep flying the attitude already set up: the rest can't switch trackers mid-burn
		ax := AxisAccel{Pos: Scale(cur.Pos, 1/mf), Neg: Scale(cur.Neg, 1/mf)}
		m.Axes = &ax
	}
	m.Attitudes = nil
	c := *n
	c.Dv, c.Burn, c.FixedDir = rest, &m, dirW
	c.T = 0
	c.T = t - BurnStart(&c) + 1e-6 // starts now
	return &c
}
