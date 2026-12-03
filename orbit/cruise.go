package orbit

import (
	"fmt"
	"math"
	"sort"
	"strings"
)

// Mixed-propulsion ("cruise") transfers: the main engines do the high-thrust work deep in the
// planets' gravity wells (escape, capture, plane change) and a low-thrust, propellant-free drive
// (ion) does the long cruise between them: an acceleration burn after leaving the departure SoI
// and a braking burn before the arrival. Flown with vector free-aim, burns of hours cost
// nothing but power, so the cruise is planned for the earliest arrival.
//
// Planning goes in three steps:
//  1. a Sun-only (parent-frame) model of the cruise, seeded from Lambert arcs, picks the departure
//     window and the two cruise burns (accelerate, coast, brake) that reach the target slowly;
//  2. the real nodes (main-engine ejection, the two cruise burns) are refined against the full
//     patched-conic prediction to arrive at the wanted periapsis (and plane);
//  3. the main-engine capture / plane change finish the plan as for a normal transfer.
//
// While the cruise is flown, TrimCruise re-tunes only the cruise burns still ahead (the one in
// progress included) from the latest craft state: small changes, same node ids.

// CruiseOptions configures PlanCruise / TrimCruise. PlanOptions.Burn is the main-engine model.
type CruiseOptions struct {
	PlanOptions
	// Cruise is the low-thrust drive's burn model.
	Cruise *BurnModel
	// MainKinds / CruiseKinds are the thruster kinds each drive fires (put on the nodes).
	MainKinds, CruiseKinds []string
}

// CruiseInfo summarises a cruise plan.
type CruiseInfo struct {
	// AccelDv / BrakeDv: the low-thrust burns (m/s); AccelTime / BrakeTime their durations (s).
	AccelDv, BrakeDv, AccelTime, BrakeTime float64
	// Coast is the coast between them (s).
	Coast float64
	// MainDv is the main-engine delta-v of the plan (ejection + capture + plane change).
	MainDv float64
	// Arrival is the game time of the target SoI entry.
	Arrival float64
}

// IsCruiseNode: does node n fire the cruise drive?
func IsCruiseNode(n *ManeuverNode, cruiseKinds []string) bool {
	if len(n.Kinds) == 0 || len(cruiseKinds) == 0 {
		return false
	}
	set := map[string]bool{}
	for _, k := range cruiseKinds {
		set[k] = true
	}
	for _, k := range n.Kinds {
		if !set[k] {
			return false
		}
	}
	return true
}

// ---- the parent-frame model ---------------------------------------------------------------------------

// cruiseLeg is one cruise burn in the parent-frame model: delta-v in the node's own terms (tracked
// like the real node will be) and the acceleration.
type cruiseLeg struct {
	dv    V3
	accel float64
}

// surrogateRun flies accelerate / coast / brake around a single body (mu) from (r, v): RK4 with
// the thrust held in the tracker frame (tracked) or fixed at the start direction (free).
func surrogateRun(mu float64, r, v V3, legs [2]cruiseLeg, coast float64, control string, blend bool) (V3, V3, float64) {
	t := 0.0
	// one RK4 stretch of duration T with the thrust direction dir(r, v)
	push := func(T, a float64, dir func(rr, vv V3) V3) {
		if T <= 0 {
			return
		}
		acc := func(rr, vv V3) V3 {
			d := Len(rr)
			return Add(Scale(rr, -mu/(d*d*d)), Scale(dir(rr, vv), a))
		}
		n := int(math.Ceil(T / 240))
		if n < 24 {
			n = 24
		}
		dt := T / float64(n)
		for i := 0; i < n; i++ {
			k1v, k1r := acc(r, v), v
			k2r := Add(v, Scale(k1v, dt/2))
			k2v := acc(Add(r, Scale(k1r, dt/2)), k2r)
			k3r := Add(v, Scale(k2v, dt/2))
			k3v := acc(Add(r, Scale(k2r, dt/2)), k3r)
			k4r := Add(v, Scale(k3v, dt))
			k4v := acc(Add(r, Scale(k3r, dt)), k4r)
			r = Add(r, Scale(Add(Add(k1r, Scale(k2r, 2)), Add(Scale(k3r, 2), k4r)), dt/6))
			v = Add(v, Scale(Add(Add(k1v, Scale(k2v, 2)), Add(Scale(k3v, 2), k4v)), dt/6))
		}
		t += T
	}
	burn := func(l cruiseLeg) {
		if Len(l.dv) <= 0 || !(l.accel > 0) {
			return
		}
		switch {
		case control == ControlTracker2 && blend:
			// homotopy step: all axes at once (a smooth problem), before the real sequence
			node := &ManeuverNode{Dv: l.dv, Track: TrackOrbital}
			push(Len(l.dv)/l.accel, l.accel, func(rr, vv V3) V3 { return TrackDir(node, rr, vv) })
		case control == ControlTracker2:
			// the axes one after another, largest first (as IntegrateAxisBurn / a pilot flies them)
			order := []int{0, 1, 2}
			sort.SliceStable(order, func(i, j int) bool { return math.Abs(l.dv[order[j]])-math.Abs(l.dv[order[i]]) < 0 })
			for _, k := range order {
				k, sg := k, jsign(l.dv[k])
				push(math.Abs(l.dv[k])/l.accel, l.accel, func(rr, vv V3) V3 { return Scale(TrackerFrame(rr, vv)[k], sg) })
			}
		case control == ControlVector:
			dv := l.dv
			push(Len(l.dv)/l.accel, l.accel, func(rr, vv V3) V3 { return Norm(DvToWorld(rr, vv, dv)) })
		case control == ControlTracker1:
			sg := jsign(l.dv[0])
			push(math.Abs(l.dv[0])/l.accel, l.accel, func(rr, vv V3) V3 { return Scale(Norm(vv), sg) })
		default:
			fixed := Norm(DvToWorld(r, v, l.dv))
			push(Len(l.dv)/l.accel, l.accel, func(V3, V3) V3 { return fixed })
		}
	}
	burn(legs[0])
	if coast > 0 {
		c := FromState(r, v, mu, 0)
		st := StateAt(c, coast)
		r, v = st.R, st.V
		t += coast
	}
	burn(legs[1])
	return r, v, t
}

var debugCruise = false

type cruiseSeed struct {
	ts     float64 // cruise start (parent frame), game time
	r0, v0 V3      // parent-frame state at ts (after the main-engine escape)
	vInf   V3      // main-engine departure v_inf
	legs   [2]cruiseLeg
	coast  float64
	arr    float64 // arrival (end of braking)
	cost   float64
}

// ---- planning ---------------------------------------------------------------------------------------------

// PlanCruise plans a mixed-propulsion transfer to a sibling of the craft's current body (or, from
// the parent frame, straight to the target). Returns a plan with no nodes and a note when no cruise
// fits.
func PlanCruise(eph *Ephemeris, craft CraftState, target *Body, o CruiseOptions) *TransferPlan {
	alt := defaultAlt(o.PlanOptions, target)
	lead := leadOf(o.PlanOptions)
	includeCapture := o.IncludeCapture == nil || *o.IncludeCapture
	var plane *PlaneTarget
	if o.Control != ControlTracker1 {
		plane = o.Plane
	}
	plan := &TransferPlan{Kind: KindInterplanet, Target: target, Via: target, Objective: ObjectiveFastest, IncludeCapture: includeCapture,
		TargetAltitude: alt, Burn: o.Burn, Plane: plane, Lead: lead, Control: o.Control}
	f := craft.Frame
	if o.Cruise == nil || !(o.Cruise.Accel > 0) || o.Burn == nil || !(o.Burn.Accel > 0) {
		plan.Notes = append(plan.Notes, "Ion cruise needs both main engines and a low-thrust drive enabled.")
		return plan
	}
	if o.Control == ControlTracker1 {
		plan.Notes = append(plan.Notes, "Ion cruise needs two trackers (or free aim): prograde/retrograde alone can't steer the cruise onto the target.")
		return plan
	}
	var P *Body // the frame the cruise is flown in
	switch {
	case f.Parent != nil && target.Parent == f.Parent:
		P = f.Parent
	case target.Parent == f:
		P = f // already cruising in the parent frame
	default:
		plan.Notes = append(plan.Notes, fmt.Sprintf("Ion cruise plans go between bodies orbiting the same parent (%s isn't reachable that way from here).", target.Name))
		return plan
	}
	earliest := craft.T + lead
	aC := o.Cruise.Accel
	parking := FromState(craft.R, craft.V, f.Mu, craft.T)
	departing := P != f

	// main-engine escape speed (v_inf) and the time from the burn to the SoI edge
	vi0, tEsc, rPark := 0.0, 0.0, Len(craft.R)
	if departing {
		if finite(parking.A) && parking.A > 0 {
			rPark = parking.A
		}
		vi0 = 0.25 * math.Sqrt(2*f.Mu/rPark)
		tEsc = EntryToPeriapsis(f, vi0, rPark)
	}

	// 1. candidate windows from Lambert arcs whose two burns fit the flight time at cruise thrust
	var oR, tR float64
	if departing {
		oR = Len(eph.Relative(f, P, craft.T).R)
	} else {
		oR = Len(craft.R)
	}
	tR = Len(eph.Relative(target, P, craft.T).R)
	h := HohmannTransfer(P.Mu, oR, tR)
	span := h.Tof * 2
	if departing && f.PeriodTicks > 0 && target.PeriodTicks > 0 {
		nO, nT := (2*math.Pi)/(f.PeriodTicks/eph.Tps), (2*math.Pi)/(target.PeriodTicks/eph.Tps)
		if syn := math.Abs((2 * math.Pi) / (nT - nO)); finite(syn) {
			span = jmin(syn*1.05, 5e7)
		}
	}
	if !departing {
		span = 0
	}
	nDep, nTof := 72, 48
	if span == 0 {
		nDep = 1
	}
	type cand struct {
		seed cruiseSeed
		arr  float64
	}
	var cands []cand
	for i := 0; i < nDep; i++ {
		td := earliest + 30 + span*float64(i)/float64(jmax(1, float64(nDep-1)))
		ts := td + tEsc
		var r0, vBase V3
		if departing {
			st := eph.Relative(f, P, ts)
			r0, vBase = st.R, st.V
		} else {
			st := StateAt(parking, td)
			r0, vBase, ts = st.R, st.V, td
		}
		for j := 0; j < nTof; j++ {
			tof := h.Tof * (0.08 + 1.0*float64(j)/float64(nTof-1))
			tg := eph.Relative(target, P, ts+tof)
			sol := Lambert(r0, tg.R, tof, P.Mu, Cross(r0, vBase))
			if sol == nil {
				continue
			}
			need := Sub(sol.V1, vBase)
			vInf := V3{}
			v0 := vBase
			if departing {
				vInf = Scale(Norm(need), jmin(Len(need), vi0))
				v0 = Add(vBase, vInf)
			}
			d1w := Sub(sol.V1, v0)
			d2w := Sub(tg.V, sol.V2)
			T1, T2 := Len(d1w)/aC, Len(d2w)/aC
			if T1+T2 > 0.85*tof {
				continue
			}
			brakeAt := StateAt(FromState(r0, sol.V1, P.Mu, 0), tof-T2/2)
			legs := [2]cruiseLeg{{WorldToDv(r0, v0, d1w), aC}, {WorldToDv(brakeAt.R, brakeAt.V, d2w), aC}}
			if o.Control == ControlTracker1 {
				legs[0].dv = V3{Len(d1w) * jsign(legs[0].dv[0]), 0, 0}
				legs[1].dv = V3{Len(d2w) * jsign(legs[1].dv[0]), 0, 0}
			}
			cands = append(cands, cand{cruiseSeed{ts: ts, r0: r0, v0: v0, vInf: vInf, legs: legs, coast: tof - T1 - T2, arr: ts + tof}, ts + tof})
			break // earliest feasible arc for this departure
		}
	}
	if debugCruise {
		fmt.Printf("%d candidates (nDep %d, span %.1fh, hohmann %.1fh)\n", len(cands), nDep, span/3600, h.Tof/3600)
	}
	if len(cands) == 0 {
		plan.Notes = append(plan.Notes, fmt.Sprintf("No ion cruise found: at %s m/s² the cruise burns don't fit any transfer in the window.", toFixed(aC, 3)))
		return plan
	}
	sort.SliceStable(cands, func(i, j int) bool { return cands[i].arr < cands[j].arr })

	// refine the earliest few in the parent-frame model: reach the target slowly
	vs := 15.0
	vArr := cruiseArrivalSpeed(target, alt)
	rpW := target.Radius + alt
	impact := rpW * math.Sqrt(1+2*target.Mu/(rpW*vArr*vArr))
	refineSeed := func(s cruiseSeed) cruiseSeed {
		oneD := o.Control == ControlTracker1
		pack := func(s cruiseSeed) []float64 {
			if oneD {
				return []float64{s.legs[0].dv[0], s.coast, s.legs[1].dv[0], 0}
			}
			a, b := s.legs[0].dv, s.legs[1].dv
			return []float64{a[0], a[1], a[2], s.coast, b[0], b[1], b[2]}
		}
		unpack := func(x []float64) cruiseSeed {
			c := s
			if oneD {
				// prograde/retrograde only leaves too few unknowns: the departure time moves too
				c.legs[0].dv, c.coast, c.legs[1].dv = V3{x[0], 0, 0}, x[1], V3{x[2], 0, 0}
				c.ts = jmax(s.ts+x[3], earliest+tEsc)
				if departing {
					st := eph.Relative(f, P, c.ts)
					c.r0, c.v0 = st.R, Add(st.V, s.vInf)
				} else {
					st := StateAt(parking, c.ts)
					c.r0, c.v0 = st.R, st.V
				}
			} else {
				c.legs[0].dv, c.coast, c.legs[1].dv = V3{x[0], x[1], x[2]}, x[3], V3{x[4], x[5], x[6]}
			}
			return c
		}
		// residuals: braking ends just outside the target's SoI (inside it the trackers would follow
		// the target's own frame), heading in at vArr; coast >= 0
		blend := false
		resid := func(x []float64) []float64 {
			c := unpack(x)
			neg := math.Min(0, c.coast) / 600
			c.coast = jmax(0, c.coast)
			r, v, T := surrogateRun(P.Mu, c.r0, c.v0, c.legs, c.coast, o.Control, blend)
			tg := eph.Relative(target, P, c.ts+T)
			rel := Sub(r, tg.R)
			// head in off-centre by the impact parameter that gives the wanted periapsis
			u := Norm(rel)
			side := Norm(Cross(Norm(Cross(tg.R, tg.V)), u))
			th := math.Asin(jmin(1, impact/jmax(Len(rel), impact)))
			want := Scale(Add(Scale(u, -math.Cos(th)), Scale(side, math.Sin(th))), vArr)
			dv := Scale(Sub(Sub(v, tg.V), want), 1/vs)
			return []float64{(Len(rel) - 1.15*target.Soi) / (0.5 * target.Soi), dv[0], dv[1], dv[2], neg}
		}
		x0 := pack(s)
		if oneD {
			// prograde/retrograde only: the Lambert directions don't carry over; seed from a coarse grid
			bestF, V := math.Inf(1), 1.5*(Len(s.legs[0].dv)+Len(s.legs[1].dv))
			for _, a := range []float64{-0.75, -0.5, -0.25, 0.25, 0.5, 0.75, 1} {
				for _, b := range []float64{-1, -0.75, -0.5, -0.25, 0.25, 0.5, 0.75} {
					for _, c := range []float64{0, 0.15, 0.3, 0.5, 0.75} {
						for _, d := range []float64{0, 0.1, 0.2, 0.35, 0.5} {
							x := []float64{a * V, c * h.Tof, b * V, d * h.Tof}
							rr := resid(x)
							f := 0.0
							for _, q := range rr {
								f += q * q
							}
							if f < bestF {
								bestF, x0 = f, x
							}
						}
					}
				}
			}
		}
		hs := make([]float64, len(x0))
		for i, xv := range x0 {
			hs[i] = jmax(0.5, 1e-3*math.Abs(xv))
			if (!oneD && i == 3) || (oneD && (i == 1 || i == 3)) {
				hs[i] = 30 // coast / departure shift (s)
			}
		}
		sq := func(x []float64) float64 {
			f := 0.0
			for _, q := range resid(x) {
				f += q * q
			}
			return f
		}
		solve := func(x0 []float64, polish bool) ([]float64, float64) {
			x, f := LeastSquares(resid, x0, hs, 60)
			if f > 1e-3 && polish {
				st := make([]float64, len(x))
				for i, xv := range x {
					st[i] = jmax(5, 0.05*math.Abs(xv))
				}
				nm := NelderMead(sq, x, st, NMOptions{MaxIter: 800})
				x, f = LeastSquares(resid, nm.X, hs, 40)
			}
			return x, f
		}
		// with two trackers, solve with blended axes first (a smoother problem), then the real sequence
		if o.Control == ControlTracker2 {
			blend = true
			x0, _ = solve(x0, true)
			blend = false
		}
		xb, fb := solve(x0, true)
		res := NMResult{X: xb, Fx: fb}
		out := unpack(res.X)
		out.coast = jmax(0, out.coast)
		_, _, T := surrogateRun(P.Mu, out.r0, out.v0, out.legs, out.coast, o.Control, false)
		out.arr, out.cost = out.ts+T, res.Fx
		return out
	}
	var good []cruiseSeed
	for k := 0; k < len(cands) && k < 8; k++ {
		s := refineSeed(cands[k].seed)
		if debugCruise {
			fmt.Printf("cand %d: ts=T+%.1fh lambert arr=T+%.1fh legs %.0f/%.0f -> arr T+%.1fh cost %.3f legs %.0f/%.0f coast %.1fh\n", k, (cands[k].seed.ts-craft.T)/3600, (cands[k].arr-craft.T)/3600,
				Len(cands[k].seed.legs[0].dv), Len(cands[k].seed.legs[1].dv), (s.arr-craft.T)/3600, s.cost, Len(s.legs[0].dv), Len(s.legs[1].dv), s.coast/3600)
		}
		if s.cost < 1 {
			good = append(good, s)
		}
	}
	sort.SliceStable(good, func(i, j int) bool { return good[i].arr < good[j].arr })
	if len(good) == 0 {
		plan.Notes = append(plan.Notes, "No ion cruise converged on the target"+weakNote(eph, P, target, aC)+".")
		return plan
	}

	// 2. the real nodes, from the earliest window that ends in a clean arrival
	base := *plan
	var last *TransferPlan
	for i := 0; i < len(good) && i < 3; i++ {
		p := base
		p.Notes = append([]string(nil), base.Notes...)
		buildCruise(eph, craft, &p, &good[i], o, departing, parking, vi0, rPark, tEsc, earliest, aC, target, alt, plane)
		if cleanCruise(&p, o) {
			return &p
		}
		last = &p
	}
	plan.Notes = append(plan.Notes, "No ion cruise ends in a clean arrival"+weakNote(eph, P, target, aC)+".")
	if last != nil {
		for _, n := range last.Notes {
			if !strings.HasPrefix(n, "Ion cruise:") {
				plan.Notes = append(plan.Notes, "Best try: "+n)
				break
			}
		}
	}
	return plan
}

// weakNote explains a failed cruise when the drive is weak next to the parent's pull at the target.
func weakNote(eph *Ephemeris, P, target *Body, accel float64) string {
	r := Len(eph.Relative(target, P, 0).R)
	g := P.Mu / (r * r)
	if accel < 0.5*g {
		return fmt.Sprintf(" (the ion drive's %s m/s² is weak next to %s's pull at %s, %s m/s²)", toFixed(accel, 3), P.Name, target.Name, toFixed(g, 2))
	}
	return ""
}

// cleanCruise: does the plan arrive (no impact, periapsis reached) and capture when asked to?
func cleanCruise(p *TransferPlan, o CruiseOptions) bool {
	if len(p.Nodes) == 0 || p.Refine == nil || !p.Refine.Encounter || !(p.Refine.TargetPe > p.Via.Radius) {
		return false
	}
	if !p.IncludeCapture {
		return true
	}
	afterCruise := false
	for _, n := range p.Nodes {
		if IsCruiseNode(n, o.CruiseKinds) {
			afterCruise = true
		} else if afterCruise {
			return true // a main-engine capture after the cruise
		}
	}
	return false
}

// buildCruise turns a parent-frame cruise into nodes (escape, accelerate, brake), refines them
// against the full prediction and adds the capture. Fills plan.
func buildCruise(eph *Ephemeris, craft CraftState, plan *TransferPlan, best *cruiseSeed, o CruiseOptions, departing bool, parking Conic,
	vi0, rPark, tEsc, earliest, aC float64, target *Body, alt float64, plane *PlaneTarget) {
	f := craft.Frame
	var dep *ManeuverNode
	tx := earliest // cruise may start (SoI exit, or now when already in the parent frame)
	if departing {
		hh := BurnTiming(math.Sqrt(vi0*vi0+2*f.Mu/rPark)-math.Sqrt(f.Mu/rPark), *o.Burn).Half
		ej := EjectionNode(parking, f, best.vInf, earliest+hh, best.ts-tEsc)
		dep = ej.Node
		dep.Kinds = o.MainKinds
		Fly(o.Burn, o.Control, dep)
		plan.Ejection = &ej
		probe := Predict(eph, f, craft.R, craft.V, craft.T, PredictOptions{Nodes: []*ManeuverNode{dep}, Horizon: (best.ts - craft.T) * 3, MaxSections: 6, ScanSteps: 360})
		tx = math.NaN()
		for _, e := range probe.Events {
			if e.Kind == EventExit && e.Frame == f {
				tx = e.T
				break
			}
		}
		if !finite(tx) {
			plan.Notes = append(plan.Notes, fmt.Sprintf("The main-engine escape didn't leave %s's SoI.", f.Name))
			return
		}
	}
	accel := &ManeuverNode{ID: NewNode(0, V3{}).ID, Kinds: o.CruiseKinds}
	brake := &ManeuverNode{ID: NewNode(0, V3{}).ID, Kinds: o.CruiseKinds}
	start1 := tx + 30
	start2 := start1 + Len(best.legs[0].dv)/aC + best.coast
	place := func(n *ManeuverNode, dv V3, start float64) {
		n.Dv = dv
		Fly(o.Cruise, o.Control, n)
		n.T = 0
		n.T = start - BurnStart(n)
	}
	place(accel, best.legs[0].dv, start1)
	place(brake, best.legs[1].dv, start2)
	pre := []*ManeuverNode{}
	if dep != nil {
		pre = append(pre, dep)
	}
	horizon := (best.arr - craft.T) * 1.5
	fixed := cat(pre)
	nodes, ev := refineCruise(eph, craft, fixed, []*ManeuverNode{accel, brake}, []float64{start1, start2}, []bool{false, true},
		target, alt, plane, horizon, o, 1, 0)
	plan.Nodes = cat(fixed, nodes...)
	plan.Refine = ev
	info := &CruiseInfo{AccelDv: DvMag(nodes[0]), BrakeDv: DvMag(nodes[1])}
	info.AccelTime = 2 * (nodes[0].T - BurnStart(nodes[0]))
	info.BrakeTime = 2 * (nodes[1].T - BurnStart(nodes[1]))
	info.Coast = BurnStart(nodes[1]) - (BurnStart(nodes[0]) + info.AccelTime)
	plan.Cruise = info
	if dep != nil {
		plan.Chosen = &TransferOption{Dep: dep.T, DepDv: DvMag(dep), VInfDep: &best.vInf}
	}
	finishCruise(eph, craft, plan, target, horizon, o, true)
	if c := plan.Chosen; c != nil {
		c.Arrival, c.Tof = info.Arrival, info.Arrival-c.Dep
		c.CapDv, c.Total = 0, info.MainDv // main-engine delta-v (the ion cruise costs no propellant)
		if plan.CaptureDv != nil {
			c.CapDv = *plan.CaptureDv
		}
		if plan.PlaneDv != nil {
			c.PlaneDv = fptr(*plan.PlaneDv)
		}
	}
}

// cruiseEval is the refinement score of a full node set (same scale as RefineNode: an encounter
// costs < 3, a miss >= 3).
func cruiseEval(eph *Ephemeris, craft CraftState, nodes []*ManeuverNode, target *Body, alt float64, plane *PlaneTarget, horizon float64) (float64, RefineResult) {
	traj := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: nodes, Horizon: horizon, MaxSections: 16, ScanSteps: 360})
	var in *Section
	for _, s := range traj.Sections {
		if s.Frame == target {
			in = s
			break
		}
	}
	res := RefineResult{Traj: traj, TargetPe: math.NaN(), Closest: math.Inf(1)}
	if ca := ClosestApproach(eph, traj, target); ca != nil {
		res.Closest = ca.D
	}
	if in == nil {
		return 3 + res.Closest/jmax(target.Soi, 1), res
	}
	res.Encounter = true
	// periapsis of the first non-burn conic inside the target SoI (the braking burn may run into it)
	var coast *Section
	for _, s := range traj.Sections {
		if s.Frame == target && s.Arc == nil && s.T0 >= in.T0 {
			coast = s
			break
		}
	}
	// it must stay to reach periapsis: a path that runs through the SoI and out again (e.g. the
	// braking burn carrying on inside it) isn't an arrival, whatever its osculating periapsis says
	through := coast == nil
	if coast != nil && coast.End != EndImpact {
		tPe := NextTimeOfTrue(coast.Conic, 0, coast.T0)
		if !finite(tPe) || (tPe > coast.T1+1e-6 && coast.End != EndHorizon) {
			through = true
		}
	}
	if coast == nil {
		coast = in
	}
	res.Encounter = !through
	c := coast.Conic
	pe := Periapsis(c)
	if nu := TrueAt(c, coast.T0); nu >= 0 && c.E >= 1 {
		pe = Len(StateAt(c, coast.T0).R)
	}
	res.TargetPe = pe
	w := c.W
	res.TargetW = &w
	rpWanted := target.Radius + alt
	x := math.Abs(math.Log(jmax(pe, 1) / rpWanted))
	miss := (2 * x) / (x + 3)
	if pe < target.Radius {
		miss += 0.3
	}
	if plane != nil {
		e := PlaneError(w, *plane)
		miss += (0.3*e)/(e+0.15) + (0.3*e)/math.Pi
	}
	// a fast arrival (after the braking burn) makes the main-engine capture expensive: keep it slow
	vInf := 0.0
	if c.E >= 1 && c.A < 0 {
		vInf = math.Sqrt(target.Mu / -c.A)
	}
	// charge the main-engine capture beyond what the planned approach speed would need
	capOf := func(vi, rp float64) float64 {
		rp = jmax(rp, target.Radius)
		return math.Sqrt(vi*vi+2*target.Mu/rp) - math.Sqrt(target.Mu/rp)
	}
	extra := capOf(vInf, pe) - capOf(1.3*cruiseArrivalSpeed(target, alt), rpWanted)
	miss += 0.0025 * jmax(0, extra)
	if through {
		miss += 0.8
	}
	// a cruise burn running on inside the target's SoI would flip to its frame: keep braking outside
	for _, s := range traj.Sections {
		if s.Frame == target && s.Arc != nil && s.Node != nil && len(s.Node.Kinds) > 0 && s.Node.Burn != nil && s.Node.Burn.Ve > 1e9 {
			miss += 0.8 * jmin(1, (s.T1-s.T0)/300)
		}
	}
	miss += 0.25 * flybyShortfall(traj, craft.Frame, target)
	// and early: a gentle pull toward an earlier periapsis (hours)
	late := 0.0
	if tPe := NextTimeOfTrue(c, 0, coast.T0); finite(tPe) {
		late = 0.003 * (tPe - craft.T) / 3600
	}
	return miss*miss + late, res
}

// refineCruise tunes the cruise nodes (their delta-v and, where movable, start time) after the
// fixed nodes, against the full prediction. starts are the nodes' start times; movable says which
// may shift; scale shrinks the search (1 = planning, small = an in-flight trim); keep > 0 adds a
// pull toward the given values (trims stay small).
func refineCruise(eph *Ephemeris, craft CraftState, fixed, cruise []*ManeuverNode, starts []float64, movable []bool,
	target *Body, alt float64, plane *PlaneTarget, horizon float64, o CruiseOptions, scale, keep float64) ([]*ManeuverNode, *RefineResult) {
	oneD := o.Control == ControlTracker1
	comps := 3
	if oneD {
		comps = 1
	}
	var x0, st []float64
	for i, n := range cruise {
		for k := 0; k < comps; k++ {
			x0 = append(x0, n.Dv[k])
			st = append(st, scale*jmax(2, 0.05*DvMag(n)))
		}
		if movable[i] {
			x0 = append(x0, 0)
			st = append(st, scale*jmax(60, 0.03*2*(n.T-BurnStart(n))))
		}
	}
	mk := func(x []float64) []*ManeuverNode {
		out := make([]*ManeuverNode, len(cruise))
		j := 0
		for i, n := range cruise {
			c := *n
			var dv V3
			for k := 0; k < comps; k++ {
				dv[k] = x[j]
				j++
			}
			start := starts[i]
			if movable[i] {
				start += x[j]
				j++
			}
			c.Dv, c.Track, c.StopAtEntry = dv, "", true
			Fly(o.Cruise, o.Control, &c)
			if oneD {
				c.Dv = V3{dv[0], 0, 0}
			}
			c.T = 0
			c.T = start - BurnStart(&c)
			out[i] = &c
		}
		return out
	}
	cost := func(x []float64) float64 {
		ns := mk(x)
		// the burns must stay in order, after the fixed ones, and not start in the past
		pen := 0.0
		prevEnd := craft.T
		for _, n := range fixed {
			prevEnd = jmax(prevEnd, 2*n.T-BurnStart(n))
		}
		for i, n := range ns {
			if s := BurnStart(n); s < prevEnd-1 {
				pen += 1 + (prevEnd-s)/600
			}
			prevEnd = 2*n.T - BurnStart(n)
			// refinement re-aims the burns; it doesn't get to make them arbitrarily long
			if lim, d := 1.5*DvMag(cruise[i])+100, DvMag(n); d > lim {
				pen += 1 + (d-lim)/lim
			}
		}
		c, _ := cruiseEval(eph, craft, cat(fixed, ns...), target, alt, plane, horizon)
		reg := 0.0
		if keep > 0 {
			for i := range x {
				d := (x[i] - x0[i]) / jmax(st[i]/scale, 1e-9)
				reg += d * d
			}
			reg *= keep
		}
		return c + pen + reg
	}
	iters := 400
	if scale < 1 {
		iters = 150
	}
	res := NelderMead(cost, x0, st, NMOptions{MaxIter: iters})
	sc := func(f float64) []float64 {
		out := make([]float64, len(st))
		for i := range st {
			out[i] = st[i] * f
		}
		return out
	}
	res = NelderMead(cost, res.X, sc(0.25), NMOptions{MaxIter: iters})
	if scale >= 1 {
		res = NelderMead(cost, res.X, sc(0.05), NMOptions{MaxIter: iters / 2})
	}
	ns := mk(res.X)
	_, ev := cruiseEval(eph, craft, cat(fixed, ns...), target, alt, plane, horizon)
	truncateAtEntry(ev.Traj, ns)
	return ns, &ev
}

// truncateAtEntry shortens cruise nodes whose burn the prediction cut at an SoI entry to what they
// deliver before it (start unchanged), so the node's delta-v and end say what will be flown.
func truncateAtEntry(traj *Trajectory, ns []*ManeuverNode) {
	if traj == nil {
		return
	}
	for _, n := range ns {
		var cut float64 = math.NaN()
		for i, s := range traj.Sections {
			if s.Node != nil && s.Node.ID == n.ID && s.Arc != nil && i+1 < len(traj.Sections) && traj.Sections[i+1].Frame != s.Frame && traj.Sections[i+1].Frame.Parent == s.Frame {
				cut = s.T1
			}
		}
		if !finite(cut) || cut >= 2*n.T-BurnStart(n)-1 {
			continue
		}
		start := BurnStart(n)
		if rem := Remaining(n, cut); rem != nil {
			n.Dv = Sub(n.Dv, rem.Dv)
			n.T = 0
			n.T = start - BurnStart(n)
		}
	}
}

// finishCruise adds the main-engine capture (and plane change) after the cruise, and the notes.
func finishCruise(eph *Ephemeris, craft CraftState, plan *TransferPlan, target *Body, horizon float64, o CruiseOptions, summary bool) {
	r := plan.Refine
	var info *CruiseInfo = plan.Cruise
	if r != nil && r.Traj != nil {
		for _, e := range r.Traj.Events {
			if e.Kind == EventEntry && e.Body == target {
				info.Arrival = e.T
				break
			}
		}
	}
	if summary {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Ion cruise: accelerate %s m/s (%s), coast %s, brake %s m/s (%s).",
			toFixed(info.AccelDv, 0), fmtDur(info.AccelTime), fmtDur(info.Coast), toFixed(info.BrakeDv, 0), fmtDur(info.BrakeTime)))
	}
	if r == nil || !r.Encounter {
		c := math.Inf(1)
		if r != nil {
			c = r.Closest
		}
		plan.Notes = append(plan.Notes, fmt.Sprintf("Refinement did not reach an encounter (closest approach %s km, SoI %s km); showing best effort.", toFixed(c/1000, 1), toFixed(target.Soi/1000, 1)))
		return
	}
	if r.TargetPe < target.Radius {
		plan.Notes = append(plan.Notes, fmt.Sprintf("Refined trajectory still impacts %s.", target.Name))
	}
	flybyNotes(plan, r.Traj, craft.Frame, target)
	if plan.IncludeCapture && r.TargetPe > target.Radius {
		var last *ManeuverNode
		for _, n := range plan.Nodes {
			last = n
		}
		// capture at the first periapsis after the braking burn
		s := arrivalSection(r.Traj, target, plan.Nodes)
		var cap *ManeuverNode
		if s != nil {
			cap = captureAt(s, target)
		}
		if cap == nil {
			plan.Notes = append(plan.Notes, "Couldn't place a capture burn on this arrival (periapsis not reached inside the SoI).")
		} else {
			cap.Kinds = o.MainKinds
			Fly(o.Burn, o.Control, cap)
			if o.Control == ControlVector {
				cap.AimRel = target
			}
			if last != nil && BurnStart(cap) < 2*last.T-BurnStart(last) {
				plan.Notes = append(plan.Notes, "The capture burn overlaps the end of the braking burn: brake earlier or lower the arrival.")
			}
			plan.Nodes = cat(plan.Nodes, cap)
			plan.CaptureDv = fptr(DvMag(cap))
			if plan.Plane != nil {
				finishWithPlane(eph, craft, plan, target, horizon, r.Traj)
			}
		}
	}
	main := 0.0
	for _, n := range plan.Nodes {
		if len(n.Kinds) == 0 {
			n.Kinds = o.MainKinds
		}
		if !IsCruiseNode(n, o.CruiseKinds) {
			main += DvMag(n)
		}
	}
	info.MainDv = main
	FinalizeNodes(plan, eph, &craft)
	for _, n := range plan.Nodes {
		if len(n.Kinds) == 0 {
			n.Kinds = o.MainKinds
		}
	}
}

// Remaining is what is left of node n's burn at time t (nil once it has ended): the same node with
// the delta-v still to deliver, starting at t. A node whose burn hasn't started is returned as is.
func Remaining(n *ManeuverNode, t float64) *ManeuverNode {
	start := BurnStart(n)
	end := 2*n.T - start
	if n.Burn == nil || t <= start {
		return n
	}
	if t >= end {
		return nil
	}
	elapsed := t - start
	c := *n
	if at, ok := AxisTimes(n); ok {
		// axes flown largest first, AxisGap apart
		order := []int{0, 1, 2}
		sort.SliceStable(order, func(i, j int) bool { return math.Abs(n.Dv[order[j]])-math.Abs(n.Dv[order[i]]) < 0 })
		left := elapsed
		var dv V3
		for _, k := range order {
			if at[k] <= 0 {
				continue
			}
			if left >= at[k] {
				left -= at[k] + AxisGap
				continue
			}
			used := jmax(0, left)
			dv[k] = n.Dv[k] * (1 - used/at[k])
			left = -1e18
		}
		c.Dv = dv
	} else {
		T := end - start
		c.Dv = Scale(n.Dv, jmax(0, 1-elapsed/T))
	}
	if DvMag(&c) < 0.01 {
		return nil
	}
	c.T = 0
	c.T = t - BurnStart(&c)
	return &c
}

// TrimCruise re-tunes the cruise burns still ahead (the one in progress from where it is now) from
// the craft's current state, keeping each change small; the main-engine burns after the cruise
// are re-placed. nodes is the current plan (any order). ok is false when there is nothing to trim
// (no cruise burn left, or a main-engine burn comes first).
func TrimCruise(eph *Ephemeris, craft CraftState, nodes []*ManeuverNode, target *Body, o CruiseOptions) (*TransferPlan, bool) {
	alt := defaultAlt(o.PlanOptions, target)
	var plane *PlaneTarget
	if o.Control != ControlTracker1 {
		plane = o.Plane
	}
	plan := &TransferPlan{Kind: KindCorrection, Target: target, Via: target, Objective: ObjectiveFastest, IncludeCapture: o.IncludeCapture == nil || *o.IncludeCapture,
		TargetAltitude: alt, Burn: o.Burn, Plane: plane, Lead: leadOf(o.PlanOptions), Control: o.Control}
	sorted := append([]*ManeuverNode(nil), nodes...)
	sort.SliceStable(sorted, func(i, j int) bool { return sorted[i].T < sorted[j].T })
	var cruise []*ManeuverNode
	var starts []float64
	var movable []bool
	for _, n := range sorted {
		if !IsCruiseNode(n, o.CruiseKinds) {
			if len(cruise) == 0 && 2*n.T-BurnStart(n) > craft.T {
				return plan, false // a main-engine burn (e.g. the escape) is still ahead of the cruise
			}
			continue
		}
		m := *n
		m.Burn = o.Cruise
		rest := Remaining(&m, craft.T)
		if rest == nil {
			continue
		}
		cruise = append(cruise, rest)
		starts = append(starts, BurnStart(rest))
		movable = append(movable, BurnStart(&m) > craft.T+60)
	}
	if len(cruise) == 0 {
		return plan, false
	}
	last := cruise[len(cruise)-1]
	horizon := jmax(2*(last.T-craft.T), 3600) * 1.5
	ns, ev := refineCruise(eph, craft, nil, cruise, starts, movable, target, alt, plane, horizon, o, 0.3, 0.02)
	if !ev.Encounter || !(ev.TargetPe > target.Radius) {
		// a small trim lost the arrival: search wider (still pulled toward the plan)
		ns, ev = refineCruise(eph, craft, nil, cruise, starts, movable, target, alt, plane, horizon, o, 1, 0.005)
	}
	plan.Nodes = ns
	plan.Refine = ev
	plan.Cruise = &CruiseInfo{}
	finishCruise(eph, craft, plan, target, horizon, o, false)
	plan.Notes = append([]string{fmt.Sprintf("Cruise trimmed: %s.", trimSummary(cruise, ns))}, plan.Notes...)
	return plan, true
}

func fmtDur(s float64) string {
	if !finite(s) {
		return "—"
	}
	s = math.Max(0, s)
	if s < 90 {
		return fmt.Sprintf("%.0f s", s)
	}
	if s < 5400 {
		return fmt.Sprintf("%.0f min", s/60)
	}
	return fmt.Sprintf("%.1f h", s/3600)
}

// trimSummary says how much a trim changed the cruise burns.
func trimSummary(before, after []*ManeuverNode) string {
	dDv, dT := 0.0, 0.0
	for i := range before {
		dDv = jmax(dDv, Len(Sub(after[i].Dv, before[i].Dv)))
		dT = jmax(dT, math.Abs(BurnStart(after[i])-BurnStart(before[i])))
	}
	return fmt.Sprintf("largest change %s m/s, start moved up to %s", toFixed(dDv, 2), fmtDur(dT))
}

// cruiseArrivalSpeed is the approach speed the cruise leaves for the main engines at the target's
// SoI: fast enough not to drift in for hours, slow enough that the capture stays cheap.
func cruiseArrivalSpeed(target *Body, alt float64) float64 {
	rp := target.Radius + alt
	return jmin(300, jmax(30, 0.75*math.Sqrt(2*target.Mu/rp)))
}
