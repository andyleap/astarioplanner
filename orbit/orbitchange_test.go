package orbit

import (
	"math"
	"testing"
)

func TestPlanOrbitChange(t *testing.T) {
	for _, file := range fixtureFiles() {
		_, eph, craft, _ := loadSnap(t, file)
		f := craft.Frame
		c := FromState(craft.R, craft.V, f.Mu, craft.T)
		t.Logf("%s: around %s, %.1f x %.1f km", file, f.Name, (Periapsis(c)-f.Radius)/1000, (Apoapsis(c)-f.Radius)/1000)
		type tc struct {
			name   string
			pe, ap float64
			plane  *PlaneTarget
		}
		cases := []tc{
			{"circular high", 20000, 20000, nil},
			{"elliptic", 5000, 30000, nil},
			{"low circular", 3000, 3000, nil},
		}
		if len(f.Info.Rings) > 0 {
			r := f.Info.Rings[0]
			mid := (r.Inner+r.Outer)/2 - f.Radius
			cases = append(cases, tc{"belt", mid, mid, &PlaneTarget{Ref: r.Axis, Label: "belt"}})
		}
		for _, k := range cases {
			for _, control := range []string{ControlFree, ControlTracker2, ControlVector} {
				for _, burn := range []*BurnModel{nil, {Accel: 2, Ve: 3000}} {
					opts := PlanOptions{Control: control, Burn: burn}
					if control == ControlTracker2 && burn != nil {
						opts.Burn = tracker2Burn(burn)
					}
					p := PlanOrbitChange(eph, craft, OrbitGoal{Rp: f.Radius + k.pe, Ra: f.Radius + k.ap, Plane: k.plane, AvoidBelts: true}, opts)
					o := p.OrbitChange
					if o == nil || len(p.Nodes) == 0 {
						t.Fatalf("%s %s: no plan: %s", k.name, control, notesOf(p))
					}
					for _, n := range p.Nodes {
						if BurnStart(n) < craft.T+60-1e-6 {
							t.Errorf("%s: burn starts before the lead time", k.name)
						}
					}
					errPe, errAp := math.Abs(o.RpGot-o.Rp)/o.Rp, math.Abs(o.RaGot-o.Ra)/o.Ra
					t.Logf("  %-13s %-9s finite=%v: %d burns, %.0f+%.0f m/s, got %.1f x %.1f km  %s", k.name, control, burn != nil, len(p.Nodes),
						o.ShapeDv, o.PlaneDv, (o.RpGot-f.Radius)/1000, (o.RaGot-f.Radius)/1000, notesOf(p))
					if errPe > 0.01 || errAp > 0.01 {
						t.Errorf("%s %s finite=%v: off by %.2f%% / %.2f%%", k.name, control, burn != nil, 100*errPe, 100*errAp)
					}
					if k.plane != nil {
						tr := Predict(eph, f, craft.R, craft.V, craft.T, PredictOptions{Nodes: p.Nodes, Horizon: 2*p.Nodes[len(p.Nodes)-1].T - BurnStart(p.Nodes[len(p.Nodes)-1]) - craft.T + 60, MaxSections: 12})
						fin := tr.Sections[len(tr.Sections)-1].Conic
						if ang := math.Acos(jmin(1, math.Abs(Dot(fin.W, Norm(k.plane.Ref))))) * 180 / math.Pi; ang > 1 {
							t.Errorf("%s %s finite=%v: %.1f° off the plane", k.name, control, burn != nil, ang)
						}
					}
				}
			}
		}
	}
}

func TestOrbitChangeBelt(t *testing.T) {
	for _, file := range fixtureFiles() {
		_, eph, craft, _ := loadSnap(t, file)
		f := craft.Frame
		if len(f.Info.Rings) == 0 {
			continue
		}
		r := f.Info.Rings[0]
		ax := Norm(r.Axis)
		// circular in the belt plane, outside it
		r0 := r.Outer + 15000
		x := Norm(Cross(ax, V3{0, 0, 1}))
		if Len(Cross(ax, V3{0, 0, 1})) < 0.1 {
			x = Norm(Cross(ax, V3{1, 0, 0}))
		}
		y := Cross(ax, x)
		craft.R, craft.V = Scale(x, r0), Scale(y, math.Sqrt(f.Mu/r0))
		goalR := r.Inner - 3000
		clear := 1000.0
		in := PlanOrbitChange(eph, craft, OrbitGoal{Rp: goalR, Ra: goalR, AvoidBelts: true, BeltClearance: &clear}, PlanOptions{})
		t.Logf("in plane: %s (belt %.0f s)", notesOf(in), in.OrbitChange.BeltTime)
		if in.OrbitChange.BeltTime > 0 || !hasNote(in, "Routed around") {
			t.Errorf("the descent through the belt should tilt the orbit to pass over it")
		}
		off := PlanOrbitChange(eph, craft, OrbitGoal{Rp: goalR, Ra: goalR, AvoidBelts: true, BeltClearance: &clear, Plane: &PlaneTarget{Ref: ax, Inc: 30 * math.Pi / 180, Label: "belt +30°"}}, PlanOptions{})
		t.Logf("tilted: %s (belt %.0f s)", notesOf(off), off.OrbitChange.BeltTime)
		if off.OrbitChange.BeltTime > 0 {
			t.Errorf("a 30° plane change first should get around the belt")
		}
		return
	}
	t.Skip("no fixture around a body with a belt")
}

// Ion thrust: each burn takes a large part of an orbit, so it's split into passes, one per orbit.
func TestOrbitChangeLowThrust(t *testing.T) {
	for _, file := range fixtureFiles() {
		_, eph, craft, _ := loadSnap(t, file)
		f := craft.Frame
		for _, ctl := range []string{ControlFree, ControlTracker2, ControlVector} {
			burn := &BurnModel{Accel: 0.07, Ve: math.Inf(1)}
			if ctl == ControlTracker2 {
				burn = tracker2Burn(burn)
			}
			goal := f.Radius + 15000
			p := PlanOrbitChange(eph, craft, OrbitGoal{Rp: goal, Ra: goal, Plane: &PlaneTarget{Ref: V3{0, 1, 0}, Inc: 5 * math.Pi / 180}}, PlanOptions{Control: ctl, Burn: burn})
			o := p.OrbitChange
			t.Logf("%s %s: %d burns, %.0f+%.0f m/s, got %.1f x %.1f: %s", file, ctl, len(p.Nodes), o.ShapeDv, o.PlaneDv, (o.RpGot-f.Radius)/1000, (o.RaGot-f.Radius)/1000, notesOf(p))
			if len(p.Nodes) < 4 || math.Abs(o.RpGot-goal) > 0.01*goal || math.Abs(o.RaGot-goal) > 0.01*goal {
				t.Errorf("%s: no good low-thrust plan", ctl)
			}
			// passes never overlap, and each is short against the orbit
			for i, n := range p.Nodes {
				if i > 0 && BurnStart(n) < 2*p.Nodes[i-1].T-BurnStart(p.Nodes[i-1]) {
					t.Errorf("%s: burn %d starts before burn %d ends", ctl, i+1, i)
				}
			}
			// flying them ends up in the plane, not in the surface
			last := p.Nodes[len(p.Nodes)-1]
			tr := Predict(eph, f, craft.R, craft.V, craft.T, PredictOptions{Nodes: p.Nodes, Horizon: 2*last.T - BurnStart(last) - craft.T + 600, MaxSections: 80})
			for _, s := range tr.Sections {
				if s.End == EndImpact {
					t.Fatalf("%s: impact", ctl)
				}
			}
			fin := tr.Sections[len(tr.Sections)-1].Conic
			if inc := Inclination(fin) * 180 / math.Pi; math.Abs(inc-5) > 0.5 && math.Abs(inc-175) > 0.5 {
				t.Errorf("%s: inclination %.2f°, want 5°", ctl, inc)
			}
		}
	}
}

// A goal inside the belt, reached from above it in the belt plane: the direct way down passes
// through the belt's outer regions, so the plan tilts the orbit to come in over them.
func TestOrbitChangeBeltRegionDetour(t *testing.T) {
	for _, file := range fixtureFiles() {
		_, eph, craft, _ := loadSnap(t, file)
		f := craft.Frame
		if len(f.Info.Rings) == 0 {
			continue
		}
		r := f.Info.Rings[0]
		ax := Norm(r.Axis)
		x := Norm(Cross(ax, V3{0, 0, 1}))
		if Len(Cross(ax, V3{0, 0, 1})) < 0.1 {
			x = Norm(Cross(ax, V3{1, 0, 0}))
		}
		r0 := r.Outer + 25000
		craft.R, craft.V = Scale(x, r0), Scale(Cross(ax, x), math.Sqrt(f.Mu/r0))
		goalR := r.Inner + 0.5*(r.Outer-r.Inner)/5 // the innermost of five regions
		belt := &PlaneTarget{Ref: ax, Label: "belt"}
		for _, burn := range []*BurnModel{nil, {Accel: 1.6, Ve: math.Inf(1)}} {
			p := PlanOrbitChange(eph, craft, OrbitGoal{Rp: goalR, Ra: goalR, Plane: belt, AvoidBelts: true}, PlanOptions{Control: ControlVector, Burn: burn})
			o := p.OrbitChange
			t.Logf("burn %v: %d burns, %.0f+%.0f m/s, belt %.0f s, got %.1f x %.1f: %s", burn != nil, len(p.Nodes), o.ShapeDv, o.PlaneDv, o.BeltTime,
				(o.RpGot-f.Radius)/1000, (o.RaGot-f.Radius)/1000, notesOf(p))
			if o.BeltTime > 0 || !hasNote(p, "Routed around") {
				t.Errorf("want a route over the belt")
			}
			if math.Abs(o.RpGot-goalR) > 0.01*goalR || math.Abs(o.RaGot-goalR) > 0.01*goalR {
				t.Errorf("missed the goal orbit")
			}
			// flown: ends in the belt plane, and the way there stays out of the rest of the belt
			last := p.Nodes[len(p.Nodes)-1]
			tr := Predict(eph, f, craft.R, craft.V, craft.T, PredictOptions{Nodes: p.Nodes, Horizon: 2*last.T - BurnStart(last) - craft.T + 60, MaxSections: 80})
			fin := tr.Sections[len(tr.Sections)-1].Conic
			if a := math.Acos(jmin(1, math.Abs(Dot(fin.W, ax)))) * 180 / math.Pi; a > 1 {
				t.Errorf("ends %.1f° off the belt plane", a)
			}
			zs := BeltZones(f, nil)
			for i := range zs {
				zs[i].Clear = ThinBeltClearance(zs[i].Inner, zs[i].Outer)
			}
			zones := excludeBand(zs, goalR, goalR)
			for _, s := range tr.Sections {
				if s.Arc != nil {
					continue
				}
				if e := BeltExposure(s.Conic, s.T0, s.T1, zones, 360); e.Time > 30 {
					t.Errorf("section %.0f-%.0f spends %.0f s in the belt", s.T0, s.T1, e.Time)
				}
			}
		}
		return
	}
	t.Skip("no fixture around a body with a belt")
}

// Ion thrust into a belt region: the passes can't all stay out of the belt; the plan says so and
// keeps the time in it shorter than the direct way.
func TestOrbitChangeBeltRegionLowThrust(t *testing.T) {
	for _, file := range fixtureFiles() {
		_, eph, craft, _ := loadSnap(t, file)
		f := craft.Frame
		if len(f.Info.Rings) == 0 {
			continue
		}
		r := f.Info.Rings[0]
		ax := Norm(r.Axis)
		x := Norm(Cross(ax, V3{1, 0, 0}))
		r0 := r.Outer + 25000
		craft.R, craft.V = Scale(x, r0), Scale(Cross(ax, x), math.Sqrt(f.Mu/r0))
		goalR := r.Inner + 0.5*(r.Outer-r.Inner)/5
		goal := OrbitGoal{Rp: goalR, Ra: goalR, Plane: &PlaneTarget{Ref: ax}, AvoidBelts: true}
		ion := PlanOptions{Control: ControlVector, Burn: &BurnModel{Accel: 0.07, Ve: math.Inf(1)}}
		p := PlanOrbitChange(eph, craft, goal, ion)
		goal.AvoidBelts = false
		q := PlanOrbitChange(eph, craft, goal, ion)
		zs := BeltZones(f, nil)
		for i := range zs {
			zs[i].Clear = ThinBeltClearance(zs[i].Inner, zs[i].Outer)
		}
		zones := excludeBand(zs, goalR, goalR)
		inBelt := func(p *TransferPlan) float64 {
			last := p.Nodes[len(p.Nodes)-1]
			tr := Predict(eph, f, craft.R, craft.V, craft.T, PredictOptions{Nodes: p.Nodes, Horizon: 2*last.T - BurnStart(last) - craft.T + 60, MaxSections: 200})
			sum := 0.0
			for _, s := range tr.Sections[1:] {
				if s.Arc == nil {
					sum += BeltExposure(s.Conic, s.T0, s.T1, zones, 360).Time
				}
			}
			return sum
		}
		a, d := inBelt(p), inBelt(q)
		t.Logf("avoid: %.0f s in the belt (%s); direct: %.0f s", a, notesOf(p), d)
		if !(a < d) || !hasNote(p, "No route avoids") {
			t.Errorf("avoiding should cut the time in the belt and say it can't be zero")
		}
		return
	}
	t.Skip("no fixture around a body with a belt")
}
