package orbit

import (
	"fmt"
	"math"
	"sort"
)

// ---- orbit change: reshape the current orbit (same SoI) with a pair of apsis burns -------------

// OrbitGoal is the wanted orbit around the body the craft is in: periapsis and apoapsis radii
// (equal = circular), and optionally its plane.
type OrbitGoal struct {
	Rp, Ra float64
	Plane  *PlaneTarget
	// AvoidBelts: prefer a route that stays out of the body's asteroid belts on the way.
	AvoidBelts bool
	// BeltClearance is the keep-out above/below belt planes (m); nil = default from the belt's width.
	BeltClearance *float64
}

// OrbitChangeInfo summarises an orbit-change plan.
type OrbitChangeInfo struct {
	// Wanted and predicted (after the burns) periapsis / apoapsis radii.
	Rp, Ra, RpGot, RaGot float64
	// ShapeDv is the two apsis burns, PlaneDv the plane change (0 = none) (m/s).
	ShapeDv, PlaneDv float64
	// BeltTime is the time the route spends inside a belt (s), 0 when it avoids them.
	BeltTime float64
}

// shapeCand is one way to reach the goal's shape: burn at apsis "at" of the orbit (radius rx, time
// t1) setting the opposite apsis to y, then at y (time t1+tof) set the other apsis to z.
type shapeCand struct {
	at            string
	t1, rx, y, z  float64
	dv1, dv2, tof float64
}

func (s shapeCand) cost() float64 { return math.Abs(s.dv1) + math.Abs(s.dv2) }

// vis-viva speed at r on the r1-r2 ellipse
func speedOn(mu, r, r1, r2 float64) float64 { return math.Sqrt(mu * (2/r - 2/(r1+r2))) }

// shapeCands lists the two-burn ways from conic c to apsides rp/ra, the first burn starting no
// earlier than earliest.
func shapeCands(f *Body, c Conic, earliest, rp, ra float64, half func(float64) float64) []shapeCand {
	var out []shapeCand
	for _, at := range []string{"Pe", "Ap"} {
		nu, rx := 0.0, Periapsis(c)
		if at == "Ap" {
			if c.E >= 1 || (finite(f.Soi) && Apoapsis(c) >= f.Soi) {
				continue
			}
			nu, rx = math.Pi, Apoapsis(c)
		}
		if rx <= f.Radius {
			continue // hits the surface on the way there
		}
		for i, y := range []float64{rp, ra} {
			z := ra
			if i == 1 {
				z = rp
				if rp == ra {
					continue // circular goal: both orders are the same
				}
			}
			if math.Min(rx, y) <= f.Radius {
				continue
			}
			// the next pass of this apsis that leaves room for half the burn
			t, t1, dv1 := earliest, math.NaN(), 0.0
			for k := 0; k < 4; k++ {
				tt := NextTimeOfTrue(c, nu, t)
				if !finite(tt) {
					break
				}
				dv1 = speedOn(f.Mu, rx, rx, y) - Len(StateAt(c, tt).V)
				if tt-half(dv1) >= earliest {
					t1 = tt
					break
				}
				t = tt + 1
			}
			if !finite(t1) {
				continue
			}
			a := (rx + y) / 2
			out = append(out, shapeCand{at: at, t1: t1, rx: rx, y: y, z: z, dv1: dv1,
				dv2: speedOn(f.Mu, y, y, z) - speedOn(f.Mu, y, rx, y), tof: math.Pi * math.Sqrt(a*a*a/f.Mu)})
		}
	}
	return out
}

// afterImpulse is the conic after an impulsive burn of dv (orbital frame) at time t on c.
func afterImpulse(c Conic, t float64, dv V3) Conic {
	st := StateAt(c, t)
	return FromState(st.R, Add(st.V, DvToWorld(st.R, st.V, dv)), c.Mu, t)
}

// orbitRoute is a candidate plan: an optional plane change, the two shape burns, and an optional
// plane change after them. A belt detour folds a small tilt into the shape burns: the first burn
// also tilts the orbit a few degrees about the line through the burn points (so the transfer
// crosses the belt plane only at its ends, passing over the belt in between), the second turns it
// back.
type orbitRoute struct {
	s            shapeCand
	pre, post    *ManeuverNode // impulsive estimates (nil = none)
	preN, postN  V3            // the normals they turn the orbit to
	tilt         float64       // detour tilt (deg), 0 = no detour
	turn1, turn2 *V3           // detour: the normals the first / second shape burn turn the orbit to
	cost, belt   float64
}

// signedAbout is the angle from a to b about axis k (both projected onto the plane normal to k).
func signedAbout(a, b, k V3) float64 {
	ap, bp := Sub(a, Scale(k, Dot(k, a))), Sub(b, Scale(k, Dot(k, b)))
	return math.Atan2(Dot(k, Cross(ap, bp)), Dot(ap, bp))
}

// speedAndTurn is the burn at time t on cc that changes the speed by dv and turns the velocity by
// rot about the radius (tilting the orbit about the line through this point): the burn (orbital
// frame) and the orbit after it (impulsive).
func speedAndTurn(cc Conic, t, dv, rot float64) (V3, Conic) {
	st := StateAt(cc, t)
	v := Len(st.V)
	vn := rotateAbout(Scale(st.V, (v+dv)/v), Norm(st.R), rot)
	return WorldToDv(st.R, st.V, Sub(vn, st.V)), FromState(st.R, vn, cc.Mu, t)
}

// excludeBand drops radii rp..ra (plus a margin) from the belt zones: the goal orbit is meant to be
// there, so only the rest of the belt counts as crossing it.
func excludeBand(zs []BeltZone, rp, ra float64) []BeltZone {
	var out []BeltZone
	for _, z := range zs {
		if ra < z.Inner-z.Clear || rp > z.Outer+z.Clear {
			out = append(out, z)
			continue
		}
		m := 0.1 * (z.Outer - z.Inner)
		// InBelt pads [Inner, Outer] by Clear on both sides: place the cut edges with that in mind
		if lo := rp - m; lo > z.Inner-z.Clear {
			out = append(out, BeltZone{Inner: z.Inner, Outer: lo - z.Clear, Axis: z.Axis, Clear: z.Clear})
		}
		if hi := ra + m; hi < z.Outer+z.Clear {
			out = append(out, BeltZone{Inner: hi + z.Clear, Outer: z.Outer, Axis: z.Axis, Clear: z.Clear})
		}
	}
	return out
}

// rotateAbout rotates v about unit axis k by angle a (Rodrigues).
func rotateAbout(v, k V3, a float64) V3 {
	return Add(Add(Scale(v, math.Cos(a)), Scale(Cross(k, v), math.Sin(a))), Scale(k, Dot(k, v)*(1-math.Cos(a))))
}

// PlanOrbitChange plans the burns that turn the current orbit into goal: two prograde/retrograde
// burns at apsides (the cheapest of: at the next Pe or Ap, setting either target apsis first) and,
// when a plane is asked for, a plane change before or after them. With AvoidBelts, routes that stay
// out of the body's belts (other than the goal's own band) win over cheaper ones that cross them,
// tilting the orbit to pass over a belt when that's the only way. With low thrust each burn is split
// into passes, one per orbit. The burns are tuned against the finite-burn prediction.
func PlanOrbitChange(eph *Ephemeris, craft CraftState, goal OrbitGoal, opts PlanOptions) *TransferPlan {
	f := craft.Frame
	lead := leadOf(opts)
	plan := &TransferPlan{Kind: "orbit", Target: f, Via: f, Burn: opts.Burn, Lead: lead, Control: opts.Control, TargetAltitude: goal.Rp - f.Radius}
	note := func(s string) { plan.Notes = append(plan.Notes, s) }
	rp, ra := goal.Rp, goal.Ra
	if ra < rp {
		rp, ra = ra, rp
	}
	if rp <= f.Radius {
		note(fmt.Sprintf("Periapsis must be above %s's surface.", f.Name))
		return plan
	}
	if finite(f.Soi) && f.Soi > 0 && ra >= f.Soi {
		note(fmt.Sprintf("Apoapsis must be inside %s's SoI (%s km up).", f.Name, toFixed((f.Soi-f.Radius)/1000, 0)))
		return plan
	}
	c := FromState(craft.R, craft.V, f.Mu, craft.T)
	earliest := craft.T + lead
	half := func(dv float64) float64 {
		if opts.Burn != nil {
			return BurnTiming(math.Abs(dv), *opts.Burn).Half
		}
		return 0
	}
	circular := math.Abs(ra-rp) <= 1e-3*rp
	const tiny = 0.05 // m/s: a burn this small is left out
	const gap = 60.0  // s between one burn's end and the next one's start
	angle := func(a, b V3) float64 { return math.Acos(jmax(-1, jmin(1, Dot(Norm(a), Norm(b))))) }

	// the plane (two trackers / free / vector aim only)
	canTurn := opts.Control != ControlTracker1
	finalN := c.W // where the orbit's plane ends up
	needPlane := false
	if goal.Plane != nil {
		if !canTurn {
			note("One tracker can't hold a normal direction, so the plane isn't changed (use two trackers).")
		} else {
			finalN = DesiredNormal(c.W, *goal.Plane)
			needPlane = angle(c.W, finalN) > 0.1*math.Pi/180
		}
	}
	var zones []BeltZone
	if goal.AvoidBelts {
		zs := BeltZones(f, goal.BeltClearance)
		if goal.BeltClearance == nil {
			for i := range zs {
				zs[i].Clear = ThinBeltClearance(zs[i].Inner, zs[i].Outer)
			}
		}
		zones = excludeBand(zs, rp, ra)
	}
	exposure := func(cc Conic, t0, t1 float64) float64 {
		if len(zones) == 0 || !(t1 > t0) {
			return 0
		}
		return BeltExposure(cc, t0, t1, zones, 180).Time
	}
	// planeNode: the plane change on cc onto normal n, at the cheaper node whose burn starts after t0
	planeNode := func(cc Conic, n V3, t0 float64) *ManeuverNode {
		t := t0
		for k := 0; k < 4; k++ {
			pn := stablePlaneNode(cc, n, t)
			if pn == nil {
				return nil
			}
			if pn.T-half(DvMag(pn)) >= t0 {
				return pn
			}
			t = pn.T + 1
		}
		return nil
	}

	var routes []orbitRoute
	addRoutes := func(preN, postN *V3, tilt float64) {
		base, t0 := c, earliest
		var pre *ManeuverNode
		if preN != nil {
			if pre = planeNode(c, *preN, earliest); pre == nil {
				return
			}
			base, t0 = afterImpulse(c, pre.T, pre.Dv), pre.T+half(DvMag(pre))+gap
		}
		for _, s := range shapeCands(f, base, t0, rp, ra, half) {
			r := orbitRoute{s: s, pre: pre, tilt: tilt, cost: s.cost()}
			if pre != nil {
				r.preN = *preN
				r.cost += DvMag(pre)
				r.belt += exposure(base, pre.T, s.t1)
			}
			c1 := afterImpulse(base, s.t1, V3{s.dv1, 0, 0})
			t2 := s.t1 + s.tof
			c2 := afterImpulse(c1, t2, V3{s.dv2, 0, 0})
			r.belt += exposure(c1, s.t1, t2)
			if postN != nil && angle(c2.W, *postN) > 0.1*math.Pi/180 {
				post := planeNode(c2, *postN, t2+half(s.dv2)+gap)
				if post == nil {
					continue
				}
				r.post, r.postN = post, *postN
				r.cost += DvMag(post)
				r.belt += exposure(c2, t2, post.T)
			}
			routes = append(routes, r)
		}
	}
	if needPlane {
		addRoutes(nil, &finalN, 0) // plane change last
		addRoutes(&finalN, nil, 0) // plane change first
	} else {
		addRoutes(nil, nil, 0)
	}
	// belt detours: tilt about the line through the burn points (the apsides), so the transfer
	// crosses the belt plane only at its ends, and turn into the final plane at the end
	direct := len(routes)
	crosses := false
	for _, r := range routes {
		crosses = crosses || r.belt > 0
	}
	if crosses && canTurn {
		for _, s := range shapeCands(f, c, earliest, rp, ra, half) {
			for _, deg := range []float64{2, 3, 4, 5, 6, 8, 10, 12, 15, 20} {
				for _, sign := range []float64{1, -1} {
					dv1, c1 := speedAndTurn(c, s.t1, s.dv1, sign*deg*math.Pi/180)
					t2 := s.t1 + s.tof
					back := signedAbout(c1.W, finalN, Norm(StateAt(c1, t2).R))
					dv2, c2 := speedAndTurn(c1, t2, s.dv2, back)
					tilted, fin := c1.W, finalN
					r := orbitRoute{s: s, tilt: deg, turn1: &tilted, turn2: &fin, cost: Len(dv1) + Len(dv2), belt: exposure(c1, s.t1, t2)}
					if angle(c2.W, finalN) > 0.1*math.Pi/180 {
						post := planeNode(c2, finalN, t2+half(Len(dv2))+gap)
						if post == nil {
							continue
						}
						r.post, r.postN = post, finalN
						r.cost += DvMag(post)
						r.belt += exposure(c2, t2, post.T)
					}
					routes = append(routes, r)
				}
			}
		}
	}
	if len(routes) == 0 {
		if c.E >= 1 && !finite(NextTimeOfTrue(c, 0, earliest)) {
			note("Already past periapsis on an escape path: no apsis to burn at. Add a capture burn by hand first.")
		} else {
			note("No apsis to burn at (the current orbit hits the surface or leaves the SoI first).")
		}
		return plan
	}
	better := func(a, b orbitRoute) bool { // a better than b
		if (a.belt > 0) != (b.belt > 0) {
			return a.belt == 0
		}
		if a.belt > 0 && math.Abs(a.belt-b.belt) > 1 {
			return a.belt < b.belt
		}
		// cheapest; within 1 m/s, the one that's done sooner
		if math.Abs(a.cost-b.cost) > 1 {
			return a.cost < b.cost
		}
		return a.s.t1+a.s.tof < b.s.t1+b.s.tof
	}
	cheapest := routes[0]
	for _, r := range routes[:direct] {
		if r.cost < cheapest.cost {
			cheapest = r // the cheapest direct route (what avoiding the belt costs extra over)
		}
	}
	sort.SliceStable(routes, func(i, j int) bool { return better(routes[i], routes[j]) })

	// built is a route turned into burns
	type built struct {
		route               orbitRoute
		nodes               []*ManeuverNode
		g1, g2, gPre, gPost []*ManeuverNode
		k1, k2, kPre, kPost int
		d1, d2              float64
		ok                  bool
		final               Conic   // after the shape burns
		belt                float64 // time the flown chain spends in a belt
	}
	const passFrac, maxPasses = 0.2, 30
	build := func(best orbitRoute) built {
		s := best.s

		// ---- build the burns: with low thrust each burn is split into passes (one per orbit, at the
		// same point), each taking at most passFrac of an orbit, so the change happens near the apsis
		period := func(cc Conic) float64 {
			if cc.E < 1 && finite(cc.Period) {
				return cc.Period
			}
			return math.Inf(1)
		}
		passes := func(dv, per float64) int {
			if opts.Burn == nil || !finite(per) || math.Abs(dv) < tiny {
				return 1
			}
			k := int(math.Ceil(BurnTiming(math.Abs(dv), *opts.Burn).Duration / (passFrac * per)))
			return max(1, min(maxPasses, k))
		}
		c1 := afterImpulse(c, s.t1, V3{s.dv1, 0, 0})
		c2 := afterImpulse(c1, s.t1+s.tof, V3{s.dv2, 0, 0})
		k1 := passes(s.dv1, math.Min(period(c), period(c1)))
		k2 := passes(s.dv2, math.Min(period(c1), period(c2)))
		kPre, kPost := 0, 0
		if best.pre != nil {
			kPre = passes(DvMag(best.pre), period(c))
		}
		if best.post != nil {
			kPost = passes(DvMag(best.post), period(c2))
		}
		pool := func(k int) []*ManeuverNode {
			out := make([]*ManeuverNode, k)
			for i := range out {
				out[i] = Fly(opts.Burn, opts.Control, NewNode(0, V3{}))
			}
			return out
		}
		g1, g2, gPre, gPost := pool(k1), pool(k2), pool(kPre), pool(kPost)
		if circular && k2 > 0 {
			g2[k2-1].Circular = true
			Fly(opts.Burn, opts.Control, g2[k2-1])
		}

		// chain: the craft after the burns placed so far
		type chain struct {
			cc    Conic
			t     float64 // end of the last burn
			nodes []*ManeuverNode
			ok    bool
			belt  float64 // coasting time in a belt between the burns
		}
		// push: fly n (time set) from the chain's state
		push := func(ch *chain, n *ManeuverNode) {
			if !ch.ok {
				return
			}
			if len(ch.nodes) > 0 {
				ch.belt += exposure(ch.cc, ch.t, BurnStart(n))
			}
			st := StateAt(ch.cc, ch.t)
			end := 2*n.T - BurnStart(n)
			tr := Predict(eph, f, st.R, st.V, ch.t, PredictOptions{Nodes: []*ManeuverNode{n}, Horizon: end - ch.t + 60, MaxSections: 6})
			var sec *Section
			for _, x := range tr.Sections {
				if x.End == EndImpact {
					ch.ok = false
					return
				}
				if x.Node != nil {
					sec = x
				}
			}
			if sec == nil || sec.Frame != f {
				ch.ok = false
				return
			}
			ch.cc, ch.t, ch.nodes = sec.Conic, sec.T1, append(ch.nodes, n)
		}
		notBefore := func(ch *chain) float64 {
			if len(ch.nodes) == 0 {
				return earliest
			}
			return ch.t + gap
		}
		// atPoint: a tangential burn of dv at the apsis of the chain's orbit nearest radius r; with
		// turn, it also tilts the orbit 1/left of the way to that normal (about the radius there)
		atPoint := func(ch *chain, n *ManeuverNode, dv, r float64, turn *V3, left int) {
			if !ch.ok {
				return
			}
			nu := 0.0
			if ch.cc.E < 1 && math.Abs(Apoapsis(ch.cc)-r) < math.Abs(Periapsis(ch.cc)-r) {
				nu = math.Pi
			}
			n.Dv = V3{dv, 0, 0}
			t0 := notBefore(ch)
			t := t0
			for k := 0; k < 4; k++ {
				tt := NextTimeOfTrue(ch.cc, nu, t)
				if !finite(tt) {
					ch.ok = false
					return
				}
				n.T = tt
				if turn != nil {
					rot := signedAbout(ch.cc.W, *turn, Norm(StateAt(ch.cc, tt).R)) / float64(left)
					n.Dv, _ = speedAndTurn(ch.cc, tt, dv, rot)
				}
				if BurnStart(n) >= t0 {
					push(ch, n)
					return
				}
				t = tt + 1
			}
			ch.ok = false
		}
		// planeGroup: turn the orbit onto normal nrm in len(g) passes, each 1/left of what remains
		planeGroup := func(ch *chain, g []*ManeuverNode, nrm V3, extra V3) {
			for i, n := range g {
				if !ch.ok {
					return
				}
				left := len(g) - i
				t0 := notBefore(ch)
				t := t0
				placed := false
				for k := 0; k < 4 && !placed; k++ {
					q := stablePlaneNode(ch.cc, nrm, t)
					if q == nil {
						return // already in the plane
					}
					n.T, n.Dv = q.T, Add(Scale(q.Dv, 1/float64(left)), Scale(extra, 1/float64(len(g))))
					if BurnStart(n) >= t0 {
						push(ch, n)
						placed = true
					}
					t = q.T + 1
				}
				if !placed {
					ch.ok = false
				}
			}
		}
		// shapeChain: (plane change / tilt first,) then the two shape burns with totals d1, d2
		// post: extra prograde / radial on the plane change after (finite plane changes reshape the orbit)
		shapeChain := func(d1, d2 float64, post V3) chain {
			ch := chain{cc: c, t: craft.T, ok: true}
			if best.pre != nil {
				planeGroup(&ch, gPre, best.preN, V3{})
			}
			if math.Abs(d1) >= tiny {
				for i, n := range g1 {
					atPoint(&ch, n, d1/float64(k1), s.rx, best.turn1, k1-i)
				}
			}
			if math.Abs(d2) >= tiny {
				for i, n := range g2 {
					atPoint(&ch, n, d2/float64(k2), s.y, best.turn2, k2-i)
				}
			}
			// the plane change after (finite burns reshape the orbit a little: tuned with the rest)
			if best.post != nil {
				planeGroup(&ch, gPost, best.postN, post)
			}
			return ch
		}

		d1, d2 := s.dv1, s.dv2
		var post V3
		if opts.Burn != nil {
			scale := jmax(rp, 1)
			res := func(x []float64) []float64 {
				ch := shapeChain(x[0], x[1], V3{x[2], 0, x[3]})
				if !ch.ok || ch.cc.E >= 1 {
					return []float64{10, 10}
				}
				return []float64{(Periapsis(ch.cc) - rp) / scale, (Apoapsis(ch.cc) - ra) / scale}
			}
			x, _ := LeastSquares(res, []float64{d1, d2, 0, 0}, []float64{0.05, 0.05, 0.05, 0.05}, 25)
			d1, d2, post = x[0], x[1], V3{x[2], 0, x[3]}
		}
		ch := shapeChain(d1, d2, post)
		final := ch.cc
		return built{route: best, nodes: ch.nodes, g1: g1, g2: g2, gPre: gPre, gPost: gPost, k1: k1, k2: k2, kPre: kPre, kPost: kPost,
			d1: d1, d2: d2, ok: ch.ok, final: final, belt: ch.belt}
	}

	// the best route whose flown burns stay out of the belts (finite burns and passes don't follow
	// the impulsive estimate exactly); without belts to avoid, simply the best route
	b := build(routes[0])
	// a few seconds at the edge of the keep-out slab count as clear (its thickness is a guess anyway)
	const graze = 15.0
	if len(zones) > 0 && b.belt > graze {
		for _, r := range routes[1:min(len(routes), 30)] {
			if r.belt > 0 && routes[0].belt == 0 {
				break // the rest cross even on paper
			}
			if c := build(r); c.ok && c.belt < b.belt {
				b = c
				if c.belt <= graze {
					break
				}
			}
		}
	}
	best, s := b.route, b.route.s
	g1, g2, gPre, gPost := b.g1, b.g2, b.gPre, b.gPost
	k1, k2, kPre, kPost := b.k1, b.k2, b.kPre, b.kPost
	d1, d2 := b.d1, b.d2
	info := &OrbitChangeInfo{Rp: rp, Ra: ra, RpGot: math.NaN(), RaGot: math.NaN(), BeltTime: b.belt}
	if info.BeltTime <= graze {
		info.BeltTime = 0
	}
	if !b.ok {
		note("The predicted path doesn't stay in orbit: check the burns.")
	} else {
		info.RpGot, info.RaGot = Periapsis(b.final), Apoapsis(b.final)
	}
	for _, n := range b.nodes {
		if inNodes(gPre, n) || inNodes(gPost, n) {
			info.PlaneDv += DvMag(n)
		} else {
			info.ShapeDv += DvMag(n)
		}
	}
	ns := b.nodes
	ch := struct{ ok bool }{b.ok}
	if ch.ok && (math.Abs(info.RpGot-rp) > jmax(500, 0.01*rp) || math.Abs(info.RaGot-ra) > jmax(500, 0.01*ra)) {
		note(fmt.Sprintf("The burns reach %s × %s km, not exactly the wanted orbit: plan again after flying them to trim.",
			toFixed((info.RpGot-f.Radius)/1000, 1), toFixed((info.RaGot-f.Radius)/1000, 1)))
	}
	if len(ns) == 0 && ch.ok {
		note("Already in that orbit.")
	}
	if k1 >= maxPasses || k2 >= maxPasses || kPre >= maxPasses || kPost >= maxPasses {
		note(fmt.Sprintf("Burns are very long at this thrust (capped at %d passes each): the result is approximate; plan again as you go to trim.", maxPasses))
	}
	// belts
	if len(zones) > 0 {
		switch {
		case info.BeltTime > 0 && !canTurn:
			note(fmt.Sprintf("The way there crosses %s's belt for about %s (one tracker can't tilt the orbit to pass over it).", f.Name, fmtSecs(info.BeltTime)))
		case info.BeltTime > 0:
			if b.k1 > 1 || b.k2 > 1 {
				note(fmt.Sprintf("No route avoids %s's belt at this thrust: the burns take several orbits each, and the orbits in between cross it (about %s in all, kept as short as possible).", f.Name, fmtSecs(info.BeltTime)))
			} else {
				note(fmt.Sprintf("No route found that avoids %s's belt: this one spends about %s in it.", f.Name, fmtSecs(info.BeltTime)))
			}
		case cheapest.belt > 0:
			how := "a different burn order"
			switch {
			case best.tilt > 0:
				how = fmt.Sprintf("tilting the orbit %s° to pass over it", toFixed(best.tilt, 0))
			case best.pre != nil && cheapest.pre == nil:
				how = "the plane change first"
			}
			note(fmt.Sprintf("Routed around %s's belt (%s): +%s m/s over the direct route, which spends about %s in it.",
				f.Name, how, toFixed(best.cost-cheapest.cost, 0), fmtSecs(cheapest.belt)))
		}
	}

	plan.Nodes = ns
	plan.OrbitChange = info
	plan.Plane = goal.Plane
	FinalizeNodes(plan, eph, &craft) // may drop tiny burn segments: describe what's left
	// describe the burns, a group at a time
	km := func(r float64) string { return toFixed((r-f.Radius)/1000, 1) + " km" }
	other := map[string]string{"Pe": "Ap", "Ap": "Pe"}
	type group struct {
		nodes []*ManeuverNode
		what  string
	}
	at2 := "Ap"
	if s.y < s.rx {
		at2 = "Pe"
	}
	what2 := fmt.Sprintf(" at %s (%s): %s %s to %s", at2, km(s.y), raiseLower(d2), other[at2], km(s.z))
	if circular {
		what2 = fmt.Sprintf(" at %s (%s): circularize", at2, km(s.y))
	}
	toGoal := ": plane change"
	if goal.Plane != nil {
		toGoal = fmt.Sprintf(": plane change to %s (%s°)", planeName(goal.Plane), toFixed(angle(c.W, finalN)*180/math.Pi, 1))
	}
	what1 := fmt.Sprintf(" at %s (%s): %s %s to %s", s.at, km(s.rx), raiseLower(d1), other[s.at], km(s.y))
	postWhat := toGoal
	if best.tilt > 0 {
		what1 += fmt.Sprintf(", tilting the orbit %s° to pass over %s's belt", toFixed(best.tilt, 0), f.Name)
		if goal.Plane != nil {
			what2 += ", turning into " + planeName(goal.Plane)
		} else {
			what2 += ", turning back into the original plane"
		}
		if goal.Plane != nil {
			postWhat = ": finish the turn into " + planeName(goal.Plane)
		}
	}
	groups := []group{
		{gPre, toGoal},
		{g1, what1},
		{g2, what2},
		{gPost, postWhat},
	}
	for _, g := range groups {
		var idx []int
		for i, n := range plan.Nodes {
			for _, m := range g.nodes {
				if n.ID == m.ID {
					idx = append(idx, i+1)
				}
			}
		}
		switch len(idx) {
		case 0:
		case 1:
			note(fmt.Sprintf("Burn %d%s.", idx[0], g.what))
		default:
			note(fmt.Sprintf("Burns %d–%d%s (%d passes, one per orbit).", idx[0], idx[len(idx)-1], g.what, len(idx)))
		}
	}
	return plan
}

// stablePlaneNode is PlaneChangeNode, but takes the sooner of the two nodes unless the other is
// clearly cheaper: on a near-circular orbit both cost the same, and flipping between them as the
// burns are tuned would make the tuning jump around.
func stablePlaneNode(c Conic, n V3, t0 float64) *ManeuverNode {
	l := Cross(c.W, n)
	if Len(l) < 1e-9 {
		return nil
	}
	ln := Norm(l)
	nuL := math.Atan2(Dot(ln, c.Q), Dot(ln, c.P))
	var opts []*ManeuverNode
	for _, nu := range [2]float64{nuL, nuL + math.Pi} {
		t := NextTimeOfTrue(c, WrapPi(nu), t0)
		if !finite(t) {
			continue
		}
		st := StateAt(c, t)
		rh := Norm(st.R)
		vr := Dot(st.V, rh)
		vPerp := Len(Sub(st.V, Scale(rh, vr)))
		vNew := Add(Scale(rh, vr), Scale(Norm(Cross(n, rh)), vPerp))
		opts = append(opts, NewNode(t, WorldToDv(st.R, st.V, Sub(vNew, st.V))))
	}
	if len(opts) == 0 {
		return nil
	}
	sort.Slice(opts, func(i, j int) bool { return opts[i].T < opts[j].T })
	if len(opts) == 2 && DvMag(opts[1]) < 0.95*DvMag(opts[0]) {
		return opts[1]
	}
	return opts[0]
}

func inNodes(ns []*ManeuverNode, n *ManeuverNode) bool {
	for _, x := range ns {
		if x == n {
			return true
		}
	}
	return false
}

func raiseLower(dv float64) string {
	if dv >= 0 {
		return "raise"
	}
	return "lower"
}

func planeName(p *PlaneTarget) string {
	if p.Label != "" {
		return p.Label
	}
	return "the chosen plane"
}

func fmtSecs(s float64) string {
	switch {
	case s >= 5400:
		return toFixed(s/3600, 1) + " h"
	case s >= 90:
		return toFixed(s/60, 0) + " min"
	}
	return toFixed(s, 0) + " s"
}
