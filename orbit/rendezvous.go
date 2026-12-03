package orbit

import (
	"fmt"
	"math"
	"sort"
	"strings"
)

// Rendezvous with another ship orbiting the same body: a Lambert intercept (depart, coast, match
// velocity), optionally routed over/under the body's asteroid belt (normal component at departure +
// a mid-course burn) when the direct arc would fly through it. A mechanical port of
// web/src/orbit/rendezvous.ts. Rendezvous options are TransferOption values using the
// Belt / Via / ViaT / MidDv fields.

// ShipTarget is the ship to meet: its orbit around Frame (from its state at the latest tick).
type ShipTarget struct {
	UID   uint64
	Name  string
	Frame *Body
	Conic Conic
}

// NewShipTarget is TS shipTarget(): nil when the ship's frame or state is unknown.
func NewShipTarget(eph *Ephemeris, c CraftSummary, t float64) *ShipTarget {
	if c.Ref == nil || c.RelPos == nil || c.RelVel == nil {
		return nil
	}
	frame := eph.Get(*c.Ref)
	if frame == nil {
		return nil
	}
	name := c.Name
	if name == "" {
		name = fmt.Sprintf("#%d", c.UID)
	}
	return &ShipTarget{UID: c.UID, Name: name, Frame: frame, Conic: FromState(*c.RelPos, *c.RelVel, frame.Mu, t)}
}

// ShipState is the ship's state around its frame at time t.
func ShipState(s *ShipTarget, t float64) State { return StateAt(s.Conic, t) }

// ---- asteroid belts ----------------------------------------------------------------------------

// BeltZone is a belt as a flat annulus with a keep-out half-thickness Clear above and below its plane.
type BeltZone struct {
	Inner, Outer float64
	Axis         V3
	Clear        float64
}

// DefaultBeltClearance is the default keep-out above/below the belt plane (the save doesn't record
// the belt's thickness).
func DefaultBeltClearance(inner, outer float64) float64 {
	return jmax(1000, 0.25*(outer-inner))
}

// ThinBeltClearance is the default keep-out for orbit changes: just off the belt plane (a few
// degrees of tilt clear it).
func ThinBeltClearance(inner, outer float64) float64 {
	return jmax(200, 0.03*(outer-inner))
}

// BeltZones lists the belts around f. clearance nil = default from each belt's width.
func BeltZones(f *Body, clearance *float64) []BeltZone {
	var out []BeltZone
	for _, r := range f.Info.Rings {
		clear := DefaultBeltClearance(r.Inner, r.Outer)
		if clearance != nil {
			clear = *clearance
		}
		out = append(out, BeltZone{Inner: r.Inner, Outer: r.Outer, Axis: Norm(r.Axis), Clear: clear})
	}
	return out
}

// InBelt reports whether p is inside any belt's keep-out volume.
func InBelt(p V3, zones []BeltZone) bool {
	for _, z := range zones {
		h := Dot(p, z.Axis)
		if math.Abs(h) > z.Clear {
			continue
		}
		rho := Len(Sub(p, Scale(z.Axis, h)))
		if rho >= z.Inner-z.Clear && rho <= z.Outer+z.Clear {
			return true
		}
	}
	return false
}

// Exposure is the result of BeltExposure.
type Exposure struct {
	Time   float64
	Mid    float64
	HasMid bool
}

// BeltExposure is the seconds of the arc (conic from t0 to t1) spent inside a belt, not counting a
// stretch that starts or ends inside (the ship or the target is in the belt anyway; that part can't
// be avoided). Mid = time at the middle of the worst avoidable stretch. n optionally overrides the
// 72 samples.
func BeltExposure(c Conic, t0, t1 float64, zones []BeltZone, n ...int) Exposure {
	N := 72
	if len(n) > 0 {
		N = n[0]
	}
	if len(zones) == 0 || !(t1 > t0) {
		return Exposure{}
	}
	dt := (t1 - t0) / float64(N)
	inside := make([]bool, 0, N+1)
	for i := 0; i <= N; i++ {
		inside = append(inside, InBelt(StateAt(c, t0+float64(i)*dt).R, zones))
	}
	a, b := 0, N
	for a <= N && inside[a] {
		a++ // skip the unavoidable start
	}
	for b >= 0 && inside[b] {
		b-- // and end
	}
	time, best := 0.0, 0.0
	runStart := -1
	var mid float64
	hasMid := false
	for i := a; i <= b+1; i++ {
		if i <= b && inside[i] {
			if runStart < 0 {
				runStart = i
			}
			continue
		}
		if runStart >= 0 {
			l := float64(i-runStart) * dt
			time += l
			if l > best {
				best = l
				mid = t0 + (float64(runStart+i-1)/2)*dt
				hasMid = true
			}
			runStart = -1
		}
	}
	return Exposure{Time: time, Mid: mid, HasMid: hasMid}
}

// ---- planning ----------------------------------------------------------------------------------

// RendezvousOptions configures PlanRendezvous.
type RendezvousOptions struct {
	PlanOptions
	// Standoff: stop this far behind the target (m), so you don't arrive inside it (default 250).
	Standoff *float64
	// BeltClearance is the keep-out above/below belt planes (m); default from the belt's width.
	BeltClearance *float64
	// AvoidBelts: avoid belts (default true).
	AvoidBelts *bool
	// ArriveAt: course correction, keep this arrival time.
	ArriveAt *float64
}

// aimPoint is `standoff` behind the target on its own orbit (so you trail it without drifting).
func aimPoint(s *ShipTarget, t, standoff float64) State {
	if !truthy(standoff) {
		return ShipState(s, t)
	}
	return ShipState(s, t-standoff/jmax(1, Len(ShipState(s, t).V)))
}

// ShipApproachResult is the closest approach of a predicted path to the ship.
type ShipApproachResult struct {
	T, D, Vrel float64
}

// ShipApproach is the closest approach of a predicted path to the ship (time, distance, relative
// speed) between from and to; to <= 0 means no upper limit, from <= 0 / NaN no lower limit.
func ShipApproach(eph *Ephemeris, traj *Trajectory, s *ShipTarget, from, to float64) (ShipApproachResult, bool) {
	if math.IsNaN(from) {
		from = math.Inf(-1)
	}
	if !(to > 0) {
		to = math.Inf(1)
	}
	first, last := 0.0, 0.0
	if len(traj.Sections) > 0 {
		first, last = traj.Sections[0].T0, traj.Sections[len(traj.Sections)-1].T1
	}
	t0 := jmax(from, first)
	t1 := jmin(to, last)
	if !(t1 > t0) {
		return ShipApproachResult{}, false
	}
	d := func(t float64) float64 {
		p, ok := PositionAt(eph, traj, t, s.Frame)
		if !ok {
			return math.Inf(1)
		}
		return Len(Sub(p, ShipState(s, t).R))
	}
	const N = 600
	dt := (t1 - t0) / N
	bi, bd := 0, math.Inf(1)
	for i := 0; i <= N; i++ {
		x := d(t0 + float64(i)*dt)
		if x < bd {
			bd = x
			bi = i
		}
	}
	lo, hi := t0+float64(max(0, bi-1))*dt, t0+float64(min(N, bi+1))*dt
	gr := (math.Sqrt(5) - 1) / 2
	for k := 0; k < 60; k++ {
		a, b := hi-gr*(hi-lo), lo+gr*(hi-lo)
		if d(a) < d(b) {
			hi = b
		} else {
			lo = a
		}
	}
	t := (lo + hi) / 2
	vrel := math.NaN()
	for _, x := range traj.Sections {
		if t >= x.T0 && t <= x.T1 && x.Frame == s.Frame {
			vrel = Len(Sub(StateAt(x.Conic, t).V, ShipState(s, t).V))
			break
		}
	}
	return ShipApproachResult{T: t, D: d(t), Vrel: vrel}, true
}

// PlanRendezvous plans a rendezvous with a ship in the craft's SoI.
func PlanRendezvous(eph *Ephemeris, craft CraftState, ship *ShipTarget, opts RendezvousOptions) *TransferPlan {
	f := craft.Frame
	lead := leadOf(opts.PlanOptions)
	objective := opts.Objective
	if objective == "" {
		objective = ObjectiveMinDv
	}
	plan := &TransferPlan{
		Kind: KindRendezvous, Target: f, Via: f, Ship: &ShipRef{UID: ship.UID, Name: ship.Name}, Objective: objective,
		Budget: opts.Budget, IncludeCapture: true, TargetAltitude: 0, Burn: opts.Burn, Lead: lead, Control: opts.Control,
	}
	if ship.Frame != f {
		plan.Notes = append(plan.Notes, fmt.Sprintf("%s is orbiting %s; get into %s's SoI first (pick %s as the target).", ship.Name, ship.Frame.Name, ship.Frame.Name, ship.Frame.Name))
		return plan
	}
	standoff := 250.0
	if opts.Standoff != nil {
		standoff = *opts.Standoff
	}
	standoff = jmax(0, standoff)
	var zones []BeltZone
	if opts.AvoidBelts == nil || *opts.AvoidBelts {
		zones = BeltZones(f, opts.BeltClearance)
	}
	parking := FromState(craft.R, craft.V, f.Mu, craft.T)
	earliest := craft.T + lead
	half := func(dv float64) float64 {
		if opts.Burn != nil {
			return BurnTiming(dv, *opts.Burn).Half
		}
		return 0
	}

	here := aimPoint(ship, craft.T, 0)
	if Len(Sub(craft.R, here.R)) < 2*standoff+200 && Len(Sub(craft.V, here.V)) < 2 {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Already with %s (%s m apart).", ship.Name, toFixed(Len(Sub(craft.R, here.R)), 0)))
		return plan
	}

	// ---- direct Lambert intercepts over a (departure, flight time) grid
	a1 := Len(craft.R)
	if finite(parking.A) && parking.A > 0 {
		a1 = parking.A
	}
	a2 := Len(here.R)
	if finite(ship.Conic.A) && ship.Conic.A > 0 {
		a2 = ship.Conic.A
	}
	h := HohmannTransfer(f.Mu, a1, a2)
	pPark, pShip := h.Tof*2, h.Tof*2
	if finite(parking.Period) {
		pPark = parking.Period
	}
	if finite(ship.Conic.Period) {
		pShip = ship.Conic.Period
	}
	P := jmax(pPark, pShip)
	synodic := math.Abs(2 * math.Pi / (parking.N - ship.Conic.N))
	var span float64
	if opts.ArriveAt != nil {
		span = jmax(0, *opts.ArriveAt-earliest-60)
	} else {
		sy := 3 * P
		if finite(synodic) {
			sy = synodic
		}
		span = jmin(sy, 3*P)
	}
	nDep := 140
	if opts.ArriveAt != nil {
		nDep = 120
	}
	if opts.NDep != 0 {
		nDep = opts.NDep
	}
	nTof := 44
	if opts.NTof != 0 {
		nTof = opts.NTof
	}
	if opts.ArriveAt != nil {
		nTof = 1
	}
	var all []*TransferOption
	for i := 0; i < nDep; i++ {
		td := earliest + 5 + (span*float64(i))/float64(nDep)
		sc := StateAt(parking, td)
		for j := 0; j < nTof; j++ {
			var tof float64
			if opts.ArriveAt != nil {
				tof = *opts.ArriveAt - td
			} else {
				tof = jmax(60, jmin(P*0.95, h.Tof*(0.15+(1.45*float64(j))/float64(nTof-1))))
			}
			if !(tof > 30) {
				continue
			}
			tg := aimPoint(ship, td+tof, standoff)
			sol := Lambert(sc.R, tg.R, tof, f.Mu, parking.W)
			if sol == nil {
				continue
			}
			depDv := Len(Sub(sol.V1, sc.V))
			if td-half(depDv) < earliest {
				continue
			}
			capDv := Len(Sub(tg.V, sol.V2))
			arc := FromState(sc.R, sol.V1, f.Mu, td)
			m := math.Inf(1)
			for _, k := range [3]float64{0.25, 0.5, 0.75} {
				m = jmin(m, Len(StateAt(arc, td+k*tof).R))
			}
			if m < f.Radius*1.02 {
				continue // through the body
			}
			belt := BeltExposure(arc, td, td+tof, zones).Time
			v1 := sol.V1
			all = append(all, &TransferOption{Dep: td, Tof: tof, Arrival: td + tof, DepDv: depDv, CapDv: capDv, Total: depDv + capDv, V1: &v1, Belt: belt})
		}
	}
	if len(all) == 0 {
		plan.Notes = append(plan.Notes, "No intercept found in the search window.")
		return plan
	}

	var clear []*TransferOption
	for _, o := range all {
		if o.Belt == 0 {
			clear = append(clear, o)
		}
	}
	frontAll, frontClear := ParetoFront(all, 0), ParetoFront(clear, 0)
	bestAny := ChooseOption(frontAll, plan.Objective, opts.Budget)
	if bestAny == nil {
		plan.Notes = append(plan.Notes, "No intercept found in the search window.")
		return plan
	}
	choice := bestAny
	if len(zones) > 0 && bestAny.Belt > 0 {
		bestClear := ChooseOption(frontClear, plan.Objective, opts.Budget)
		var lifted *TransferOption
		if plan.Control != ControlTracker1 {
			var inBelt []*TransferOption
			for _, o := range all {
				if o.Belt > 0 {
					inBelt = append(inBelt, o)
				}
			}
			sort.SliceStable(inBelt, func(i, j int) bool { return inBelt[i].Total < inBelt[j].Total })
			if len(inBelt) > 6 {
				inBelt = inBelt[:6]
			}
			lifted = liftOver(f, parking, ship, standoff, zones, inBelt)
		}
		var cands []*TransferOption
		for _, x := range [2]*TransferOption{bestClear, lifted} {
			if x != nil {
				cands = append(cands, x)
			}
		}
		sort.SliceStable(cands, func(i, j int) bool { return cands[i].Total < cands[j].Total })
		if len(cands) > 0 && cands[0].Total <= bestAny.Total*1.5+30 {
			choice = cands[0]
			if choice.Via != nil {
				hh := Dot(*choice.Via, zones[0].Axis)
				side := "below"
				if hh >= 0 {
					side = "above"
				}
				plan.Notes = append(plan.Notes, fmt.Sprintf("Routed %s km %s the belt plane to stay clear of the asteroids (+%s m/s, mid-course burn).",
					toFixed(math.Abs(hh)/1000, 1), side, toFixed(choice.Total-bestAny.Total, 0)))
			} else {
				plan.Notes = append(plan.Notes, fmt.Sprintf("Chose a path that stays clear of the belt (+%s m/s).", toFixed(choice.Total-bestAny.Total, 0)))
			}
		} else {
			why := "avoiding it would cost much more"
			if plan.Control == ControlTracker1 {
				why = "one tracker can't steer over it"
			}
			plan.Notes = append(plan.Notes, fmt.Sprintf("The path crosses %s's belt for ~%s s; %s. Watch for asteroids.", f.Name, toFixed(jround(bestAny.Belt), 0), why))
		}
	}
	shown := frontClear
	if choice.Belt > 0 || len(zones) == 0 {
		shown = frontAll
	}
	has := false
	for _, o := range shown {
		if o == choice {
			has = true
			break
		}
	}
	if has {
		plan.Options = shown
	} else {
		plan.Options = append([]*TransferOption{choice}, shown...)
	}
	ApplyRendezvous(eph, craft, ship, plan, choice, standoff)
	return plan
}

// liftOver is the over/under-the-belt route: depart toward a waypoint lifted out of the belt plane,
// then on to the target.
func liftOver(f *Body, parking Conic, ship *ShipTarget, standoff float64, zones []BeltZone, cands []*TransferOption) *TransferOption {
	var best *TransferOption
	for _, o := range cands {
		sc := StateAt(parking, o.Dep)
		arc := FromState(sc.R, *o.V1, f.Mu, o.Dep)
		ex := BeltExposure(arc, o.Dep, o.Arrival, zones)
		if !ex.HasMid {
			continue
		}
		tg := aimPoint(ship, o.Arrival, standoff)
		for _, frac := range [3]float64{-0.15, 0, 0.15} {
			tm := jmin(o.Arrival-0.1*o.Tof, jmax(o.Dep+0.1*o.Tof, ex.Mid+frac*o.Tof))
			pm := StateAt(arc, tm).R
			for _, z := range zones {
				hNow := Dot(pm, z.Axis)
				for _, sign := range [2]float64{1, -1} {
					for _, k := range [3]float64{1.3, 2, 3} {
						W := Add(pm, Scale(z.Axis, sign*k*z.Clear-hNow))
						l1, l2 := Lambert(sc.R, W, tm-o.Dep, f.Mu, parking.W), Lambert(W, tg.R, o.Arrival-tm, f.Mu, parking.W)
						if l1 == nil || l2 == nil {
							continue
						}
						c1, c2 := FromState(sc.R, l1.V1, f.Mu, o.Dep), FromState(W, l2.V1, f.Mu, tm)
						if BeltExposure(c1, o.Dep, tm, zones).Time > 0 || BeltExposure(c2, tm, o.Arrival, zones).Time > 0 {
							continue
						}
						depDv, midDv, capDv := Len(Sub(l1.V1, sc.V)), Len(Sub(l2.V1, l1.V2)), Len(Sub(tg.V, l2.V2))
						total := depDv + midDv + capDv
						if best == nil || total < best.Total {
							c := *o
							v1, via := l1.V1, W
							c.DepDv, c.CapDv, c.MidDv, c.Total, c.V1, c.Belt, c.Via, c.ViaT = depDv, capDv, midDv, total, &v1, 0, &via, tm
							best = &c
						}
					}
				}
			}
		}
	}
	return best
}

var rdvApplyNotes = []string{"Skipped", "Refined path", "One tracker can only", "Couldn't build"}

// ApplyRendezvous builds the burns for an option: departure (+ mid-course) refined against the
// finite-burn prediction so the path really ends at the aim point, then the velocity match there.
// standoff is the trailing distance (TS default 250).
func ApplyRendezvous(eph *Ephemeris, craft CraftState, ship *ShipTarget, plan *TransferPlan, o *TransferOption, standoff float64) {
	f := craft.Frame
	var kept []string
	for _, n := range plan.Notes {
		drop := false
		for _, x := range rdvApplyNotes {
			if strings.HasPrefix(n, x) {
				drop = true
				break
			}
		}
		if !drop {
			kept = append(kept, n)
		}
	}
	plan.Notes = kept
	plan.Chosen = o
	plan.MidcourseDv = nil
	if o.Via != nil {
		plan.MidcourseDv = fptr(o.MidDv)
	}
	plan.Rendezvous = nil
	parking := FromState(craft.R, craft.V, f.Mu, craft.T)
	sc := StateAt(parking, o.Dep)
	dep := Fly(plan.Burn, plan.Control, NewNode(o.Dep, WorldToDv(sc.R, sc.V, Sub(*o.V1, sc.V))))
	nodes := []*ManeuverNode{dep}
	if o.Via != nil {
		tg := aimPoint(ship, o.Arrival, standoff)
		arc := FromState(sc.R, *o.V1, f.Mu, o.Dep)
		at := StateAt(arc, o.ViaT)
		if l2 := Lambert(at.R, tg.R, o.Arrival-o.ViaT, f.Mu, parking.W); l2 != nil {
			nodes = append(nodes, Fly(plan.Burn, plan.Control, NewNode(o.ViaT, WorldToDv(at.R, at.V, Sub(l2.V1, at.V)))))
		}
	}
	aim := func(t float64) State { return aimPoint(ship, t, standoff) }
	horizon := o.Arrival - craft.T + o.Tof*0.5 + 600
	run := func(ns []*ManeuverNode) *Trajectory {
		return Predict(eph, f, craft.R, craft.V, craft.T, PredictOptions{Nodes: ns, Horizon: horizon, MaxSections: 8, ScanSteps: 360})
	}
	// missAt is the closest point to the (moving) aim point, shifted by off, near the planned arrival.
	missAt := func(traj *Trajectory, off V3) (float64, float64) {
		bt, bd := o.Arrival, math.Inf(1)
		lo, hi := o.Arrival-0.25*o.Tof, o.Arrival+0.25*o.Tof
		for i := 0; i <= 120; i++ {
			t := lo + ((hi-lo)*float64(i))/120
			p, ok := PositionAt(eph, traj, t, f)
			if !ok {
				continue
			}
			d := Len(Sub(p, Add(aim(t).R, off)))
			if d < bd {
				bd = d
				bt = t
			}
		}
		return bt, bd
	}
	// after is where we are relative to the aim point shortly after the match burn.
	type afterRes struct {
		dr, dv float64
		drv    V3
		traj   *Trajectory
	}
	after := func(pre []*ManeuverNode, mn *ManeuverNode) afterRes {
		tr := run(cat(pre, mn))
		te := 2*mn.T - BurnStart(mn) + 30
		var s2 *Section
		for _, x := range tr.Sections {
			if te >= x.T0 && te <= x.T1 && x.Frame == f && x.Arc == nil {
				s2 = x
				break
			}
		}
		if s2 == nil {
			return afterRes{math.Inf(1), math.Inf(1), V3{}, tr}
		}
		q, a := StateAt(s2.Conic, te), aim(te)
		drv := Sub(q.R, a.R)
		return afterRes{Len(drv), Len(Sub(q.V, a.V)), drv, tr}
	}
	refine := plan.Burn != nil || plan.Control == ControlTracker1
	free := []int{0, 1, 2}
	if plan.Control == ControlTracker1 {
		free = []int{0}
	}
	k := len(nodes) - 1
	base := nodes[k]
	withX := func(x []float64) []*ManeuverNode {
		out := make([]*ManeuverNode, len(nodes))
		for i, n := range nodes {
			if i != k {
				out[i] = n
				continue
			}
			dv := base.Dv
			for j, c := range free {
				dv[c] += x[j]
			}
			c := *n
			c.Dv = dv
			c.T = base.T
			if plan.Control == ControlTracker1 && len(free) < len(x) {
				c.T += x[len(free)]
			}
			out[i] = &c
		}
		return out
	}
	dims := len(free)
	if plan.Control == ControlTracker1 {
		dims++
	}
	scaleD := jmax(1000, Len(Sub(craft.R, aim(o.Arrival).R)))

	// Finite burns land a little off (and a long match burn fired one axis at a time shifts us),
	// so: refine the approach toward the aim point shifted by the leftover error, then the match; repeat.
	off := V3{}
	x := make([]float64, dims)
	type bestRes struct {
		nodes  []*ManeuverNode
		dr, dv float64
		t      float64
		traj   *Trajectory
		pruned int
	}
	var best *bestRes
	rounds := 1
	if refine {
		rounds = 4
	}
	for round := 0; round < rounds; round++ {
		if refine {
			offNow := off
			cost := func(y []float64) float64 {
				_, d := missAt(run(withX(y)), offNow)
				return d/scaleD*100 + hypotN(y[:len(free)]...)*0.01
			}
			sf := 0.05
			if round > 0 {
				sf = 0.01
			}
			var step []float64
			for range free {
				step = append(step, jmax(0.5, DvMag(base)*sf))
			}
			if dims > len(free) {
				step = append(step, o.Tof*0.02)
			}
			scaled := make([]float64, len(step))
			for i, v := range step {
				scaled[i] = v * 0.1
			}
			r := NelderMead(cost, x, step, NMOptions{MaxIter: 160})
			r = NelderMead(cost, r.X, scaled, NMOptions{MaxIter: 120})
			x = r.X
		}
		pre := withX(x)
		traj := run(pre)
		mt, md := missAt(traj, off)
		pruned := 0
		// hand-flown: drop sub-second key presses before arrival when the approach stays as good
		pr := PruneShortBurns(plan.Control, pre)
		if pr.Dropped > 0 {
			t2 := run(pr.Nodes)
			mt2, md2 := missAt(t2, off)
			if md2 < jmax(1.5*md, 60) {
				pre, traj, mt, md = pr.Nodes, t2, mt2, md2
				pruned = pr.Dropped
			}
		}
		var sec *Section
		for _, s := range traj.Sections {
			if mt >= s.T0 && mt <= s.T1 && s.Frame == f && s.Arc == nil {
				sec = s
				break
			}
		}
		if sec == nil {
			break
		}
		// velocity match, centered on the closest approach (a constant-thrust match then ends at the aim point)
		st := StateAt(sec.Conic, mt)
		match0 := Fly(plan.Burn, plan.Control, NewNode(mt, WorldToDv(st.R, st.V, Sub(aim(mt).V, st.V))))
		match := match0
		if refine {
			mfree := []int{0, 1, 2}
			if plan.Control == ControlTracker1 {
				mfree = []int{0}
			}
			mk := func(y []float64) *ManeuverNode {
				dv := match0.Dv
				for j, c := range mfree {
					dv[c] += y[j]
				}
				c := *match0
				c.Dv = dv
				c.T = match0.T + y[len(mfree)]
				return &c
			}
			preNow := pre
			mcost := func(y []float64) float64 {
				e := after(preNow, mk(y))
				return e.dr/10 + e.dv*5
			}
			var step []float64
			for range mfree {
				step = append(step, jmax(0.3, DvMag(match0)*0.05))
			}
			step = append(step, 5)
			scaled := make([]float64, len(step))
			for i, v := range step {
				scaled[i] = v * 0.1
			}
			r := NelderMead(mcost, make([]float64, len(mfree)+1), step, NMOptions{MaxIter: 200})
			r = NelderMead(mcost, r.X, scaled, NMOptions{MaxIter: 150})
			match = mk(r.X)
			// drop sub-second segments of the match when that doesn't leave us off or drifting
			pm := PruneShortBurns(plan.Control, []*ManeuverNode{match})
			if pm.Dropped > 0 && len(pm.Nodes) > 0 {
				e0, e1 := after(pre, match), after(pre, pm.Nodes[0])
				if e1.dv < e0.dv+0.1 && e1.dr < e0.dr+30 {
					match = pm.Nodes[0]
					pruned += pm.Dropped
				}
			}
		}
		e := after(pre, match)
		if best == nil || e.dr/10+e.dv*5 < best.dr/10+best.dv*5 {
			best = &bestRes{nodes: cat(pre, match), dr: e.dr, dv: e.dv, t: match.T, traj: e.traj, pruned: pruned}
		}
		if !refine || (e.dr < 25 && e.dv < 0.2) {
			break
		}
		off = Sub(off, e.drv)
	}
	if best == nil {
		plan.Notes = append(plan.Notes, "Couldn't build the approach to the ship; try another option.")
		plan.Nodes = nil
		return
	}
	plan.Nodes = best.nodes
	plan.CaptureDv = fptr(DvMag(best.nodes[len(best.nodes)-1]))
	plan.Refine = &RefineResult{Node: best.nodes[0], Traj: best.traj, Encounter: true, TargetPe: math.NaN(), Closest: best.dr}
	plan.Rendezvous = &RendezvousResult{Arrival: best.t, Miss: best.dr, Standoff: standoff, Drift: fptr(best.dv)}
	if best.pruned > 0 {
		s := ""
		if best.pruned > 1 {
			s = "s"
		}
		plan.Notes = append(plan.Notes, fmt.Sprintf("Skipped %d burn segment%s shorter than %s s of thrust.", best.pruned, s, toFixed(MinKeySeconds, 0)))
	}
	if best.dr > jmax(1000, standoff*4) {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Refined path still ends %s km from the aim point; correct course after the departure burn.", toFixed(best.dr/1000, 1)))
	}
	if plan.Control == ControlTracker1 {
		plan.Notes = append(plan.Notes, "One tracker can only push along prograde/retrograde: the final match leaves some sideways drift; close in by hand.")
	}
}
