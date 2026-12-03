package orbit

import (
	"math"
	"testing"
)

func TestKepler(t *testing.T) {
	mu := 3.986e14
	cases := []struct {
		name string
		r, v V3
	}{
		{"circular", V3{7e6, 0, 0}, V3{0, 0, math.Sqrt(mu / 7e6)}},
		{"elliptic inclined", V3{7e6, 1e6, -2e5}, V3{100, 3000, 7800}},
		{"hyperbolic", V3{7e6, 0, 0}, V3{0, 2000, 12000}},
		{"near-parabolic", V3{7e6, 0, 0}, V3{0, 0, math.Sqrt((2 * mu) / 7e6)}},
	}
	for _, c := range cases {
		t.Run("round-trips "+c.name, func(t *testing.T) {
			con := FromState(c.r, c.v, mu, 1000)
			s := StateAt(con, 1000)
			closeV(t, s.R, c.r, 1e-3)
			closeV(t, s.V, c.v, 1e-6)
		})
		t.Run("conserves energy/momentum along "+c.name, func(t *testing.T) {
			con := FromState(c.r, c.v, mu, 0)
			E0 := Len(c.v)*Len(c.v)/2 - mu/Len(c.r)
			h0 := Len(Cross(c.r, c.v))
			for _, tt := range []float64{100, 1000, 5000} {
				s := StateAt(con, tt)
				E := Len(s.V)*Len(s.V)/2 - mu/Len(s.R)
				if !(math.Abs(E-E0)/(mu/Len(c.r)) < 1e-9) {
					t.Fatalf("energy drift at %v", tt)
				}
				if !(math.Abs(Len(Cross(s.R, s.V))-h0)/h0 < 1e-9) {
					t.Fatalf("momentum drift at %v", tt)
				}
			}
		})
	}
}

func TestLambert(t *testing.T) {
	mu := 1.327e20
	r1, v1 := V3{1.5e11, 0, 0}, V3{0, 1000, 32000}
	c := FromState(r1, v1, mu, 0)
	tof := 120.0 * 86400
	r2 := StateAt(c, tof).R
	sol := Lambert(r1, r2, tof, mu, Cross(r1, v1))
	if sol == nil {
		t.Fatal("no solution")
	}
	closeV(t, sol.V1, v1, 1e-3)
}

func TestEphemeris(t *testing.T) {
	eph := NewEphemeris(testSystem())
	b := eph.Get(2)
	a, c := eph.Local(b, 100), eph.Local(b, 100.001)
	closeTo(t, Len(a.R), 2e6, 3)
	d := Scale(Sub(c.R, a.R), 1/0.001)
	closeV(t, d, a.V, 1e-2)
}

func TestPatchedConics(t *testing.T) {
	t.Run("leaves the planet SoI on an escape trajectory", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		home := eph.Get(2)
		r := V3{10e3, 0, 0}
		vEsc := math.Sqrt((2 * home.Mu) / 10e3)
		traj := Predict(eph, home, r, V3{0, 0, vEsc * 1.2}, 0, PredictOptions{Horizon: 5e6})
		if len(traj.Sections) <= 1 {
			t.Fatal("expected >1 sections")
		}
		if traj.Sections[0].End != "exit" {
			t.Fatalf("end = %s", traj.Sections[0].End)
		}
		if traj.Sections[1].Frame.Name != "Sun" {
			t.Fatal("second section not in Sun frame")
		}
	})
}

func TestThrust(t *testing.T) {
	var axes []AxisThrust
	for _, a := range []float64{100, 100, 50, 50, 1000, 10} {
		axes = append(axes, AxisThrust{Available: a, Max: a, Count: 1})
	}
	p := PlanBurn(V3{0, 0, 10}, Quat{0, 0, 0, 1}, axes, 10)
	closeTo(t, p.BurnTime, 0.1, 6)
	if p.BestAxis.Axis != "+Z" {
		t.Fatalf("best axis %s", p.BestAxis.Axis)
	}
}

func TestMultiRevolutionEncounter(t *testing.T) {
	eph := NewEphemeris(testSystem())
	home, moon := eph.Get(2), eph.Get(4)
	rp, ra := 10e3, moon.R
	a := (rp + ra) / 2
	vp := math.Sqrt(home.Mu * (2/rp - 1/a))
	P := 2 * math.Pi * math.Sqrt(a*a*a/home.Mu)
	found := false
	for k := 0; k < 40 && !found; k++ {
		t0 := float64(k) * P * 0.37
		traj := Predict(eph, home, V3{rp, 0, 0}, V3{0, 0, vp}, t0, PredictOptions{})
		for _, e := range traj.Events {
			if e.Kind == "Entry" {
				if e.T-t0 > P*1.2 {
					found = true
					if traj.Sections[1].Frame != moon {
						t.Fatal("section 1 not in moon frame")
					}
				}
				break
			}
		}
	}
	if !found {
		t.Fatal("no multi-revolution encounter found")
	}
}

func TestAvailableDv(t *testing.T) {
	t.Run("treats ion thrusters as unlimited", func(t *testing.T) {
		th := []ThrusterInfo{{Kind: "ThrusterIon", Dir: 4, Available: 50, Max: 50}}
		var axes []AxisThrust
		for k := 0; k < 6; k++ {
			a := AxisThrust{}
			if k == 4 {
				a = AxisThrust{Available: 50, Max: 50, Count: 1}
			}
			axes = append(axes, a)
		}
		craft := &CraftDetail{Mass: 5000, DryMass: 5000, Thrust: ThrustInfo{Axes: axes, Thrusters: th}}
		if !math.IsInf(AvailableDv(craft, 4).Dv, 1) {
			t.Fatal("not infinite")
		}
	})
	t.Run("uses each thruster's exhaust velocity and only the propellant in its own feeds", func(t *testing.T) {
		mk := func(dir int, nets []int) ThrusterInfo {
			return ThrusterInfo{Kind: "ThrusterCombustion", Dir: dir, Available: 1000, Max: 1000, Nets: nets, VeHint: 3000}
		}
		axes := make([]AxisThrust, 6)
		for i := range axes {
			axes[i] = AxisThrust{Available: 1000, Max: 1000, Count: 1}
		}
		craft := &CraftDetail{
			Mass: 10000, DryMass: 6000, StackMass: 10000, StackDryMass: 6000,
			FluidNets: []FluidNetInfo{{Index: 0, MassKg: 1000}, {Index: 1, MassKg: 3000}},
			Thrust:    ThrustInfo{Axes: axes, Thrusters: []ThrusterInfo{mk(4, []int{0}), mk(5, []int{1})}},
		}
		fwd, back := AvailableDv(craft, 4), AvailableDv(craft, 5)
		if fwd.Source != "networks" || fwd.Propellant != 1000 {
			t.Fatalf("fwd %+v", fwd)
		}
		closeTo(t, fwd.Dv, 3000*math.Log(10000.0/9000), 3)
		closeTo(t, back.Dv, 3000*math.Log(10000.0/7000), 3)
	})
}

func inFrame(traj *Trajectory, b *Body) bool {
	for _, s := range traj.Sections {
		if s.Frame == b {
			return true
		}
	}
	return false
}

func TestSoIEntryDetection(t *testing.T) {
	t.Run("catches a fast pass through a small SoI between scan samples", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		home, moon := eph.Get(2), eph.Get(4)
		t0, tof := 0.0, 600.0
		target := eph.Local(moon, t0+tof).R
		r0 := V3{target[2] * 0.4, 0, -target[0] * 0.4}
		sol := Lambert(r0, target, tof, home.Mu, Cross(r0, target))
		if sol == nil {
			t.Fatal("no lambert")
		}
		traj := Predict(eph, home, r0, sol.V1, t0, PredictOptions{ScanSteps: 6, Horizon: tof * 2})
		if traj.Sections[0].End == "impact" {
			t.Fatal("impact")
		}
		if !inFrame(traj, moon) {
			t.Fatal("never entered the moon SoI")
		}
	})
	t.Run("finds a dip inside the SoI within the very first sampling interval", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		home, moon := eph.Get(2), eph.Get(4)
		m := eph.Local(moon, 0)
		vm := Norm(m.V)
		side := Norm(Cross(m.R, V3{0, 1, 0}))
		r0 := Add(Add(m.R, Scale(vm, -1.5*moon.Soi)), Scale(side, 0.3*moon.Soi))
		v0 := Add(m.V, Scale(vm, 4000))
		traj := Predict(eph, home, r0, v0, 0, PredictOptions{ScanSteps: 2, Horizon: 30})
		if !inFrame(traj, moon) {
			t.Fatal("never entered the moon SoI")
		}
	})
}

func TestFiniteBurns(t *testing.T) {
	t.Run("rocket-equation timing: duration and half-dv point", func(t *testing.T) {
		b := BurnModel{Accel: 2, Ve: 3000}
		tm := BurnTiming(600, b)
		closeTo(t, tm.Duration, (3000.0/2)*(1-math.Exp(-600.0/3000)), 6)
		if !(tm.Half > tm.Duration/2) {
			t.Fatal("half")
		}
		closeTo(t, BurnTiming(600, BurnModel{Accel: 2, Ve: math.Inf(1)}).Duration, 300, 9)
	})
	home := func() (*Ephemeris, *Body, V3, V3) {
		eph := NewEphemeris(testSystem())
		h := eph.Get(2)
		return eph, h, V3{10e3, 0, 0}, V3{0, 0, math.Sqrt(h.Mu / 10e3)}
	}
	t.Run("a short, strong finite burn reproduces the impulsive result", func(t *testing.T) {
		eph, h, r, v := home()
		imp := Predict(eph, h, r, v, 0, PredictOptions{Nodes: []*ManeuverNode{NewNode(50, V3{30, 0, 0})}})
		fn := NewNode(50, V3{30, 0, 0})
		fn.Burn = &BurnModel{Accel: 300, Ve: math.Inf(1)}
		fin := Predict(eph, h, r, v, 0, PredictOptions{Nodes: []*ManeuverNode{fn}})
		ci, cf := imp.Sections[1].Conic, fin.Sections[1].Conic
		if fin.Sections[1].Arc == nil {
			t.Fatal("no arc")
		}
		if !(math.Abs(cf.A-ci.A)/ci.A < 1e-3) || !(math.Abs(cf.E-ci.E) < 1e-3) {
			t.Fatalf("a %v vs %v, e %v vs %v", cf.A, ci.A, cf.E, ci.E)
		}
	})
	t.Run("a long finite burn starts before the node and differs from impulsive", func(t *testing.T) {
		eph, h, r, v := home()
		node := NewNode(200, V3{60, 0, 0})
		node.Burn = &BurnModel{Accel: 0.3, Ve: math.Inf(1)} // 200 s burn
		fin := Predict(eph, h, r, v, 0, PredictOptions{Nodes: []*ManeuverNode{node}})
		var burn *Section
		for _, s := range fin.Sections {
			if s.Arc != nil {
				burn = s
				break
			}
		}
		closeTo(t, burn.T0, 100, 6)
		closeTo(t, burn.T1, 300, 6)
		imp := Predict(eph, h, r, v, 0, PredictOptions{Nodes: []*ManeuverNode{NewNode(200, V3{60, 0, 0})}})
		if !(burn.Conic.A < imp.Sections[1].Conic.A) {
			t.Fatal("expected gravity loss")
		}
	})
	t.Run("velocity-at-position equals the conic velocity on the orbit", func(t *testing.T) {
		c := FromState(V3{7e6, 0, 0}, V3{0, 1000, 7800}, 3.986e14, 0)
		s := StateAt(c, 1234)
		closeV(t, VelocityAtPosition(c, s.R), s.V, 1e-6)
	})
}

func TestThrusterKindFilter(t *testing.T) {
	th := func(kind string, dir int, F float64) ThrusterInfo {
		return ThrusterInfo{Kind: kind, Dir: dir, Available: F, Max: F}
	}
	f := &CraftDetail{Thrust: ThrustInfo{
		Axes:      make([]AxisThrust, 6),
		Thrusters: []ThrusterInfo{th("ThrusterCombustion", 4, 1000), th("ThrusterMonopropellant", 4, 100), th("ThrusterMonopropellant", 0, 100)},
	}}
	g := WithKinds(f, map[string]bool{"ThrusterMonopropellant": true})
	if len(g.Thrust.Thrusters) != 1 || g.Thrust.Axes[4].Available != 1000 || g.Thrust.Axes[0].Count != 0 {
		t.Fatalf("%+v", g.Thrust)
	}
	if len(f.Thrust.Thrusters) != 3 || f.Thrust.Axes[4].Available != 0 {
		t.Fatal("original modified")
	}
	if WithKinds(f, map[string]bool{}) != f {
		t.Fatal("not the same craft")
	}
}

func TestTrackedBurns(t *testing.T) {
	body := bareBody()
	r, v := V3{7e6, 0, 0}, V3{0, 0, math.Sqrt(3.986e14 / 7e6)}
	t.Run("a long prograde-tracked burn gains more energy than a fixed-direction one", func(t *testing.T) {
		run := func(track string) float64 {
			n := NewNode(600, V3{2000, 0, 0})
			n.Burn = &BurnModel{Accel: 2, Ve: math.Inf(1)}
			n.Track = track
			tr := Predict(nil, body, r, v, 0, PredictOptions{Nodes: []*ManeuverNode{n}, Horizon: 4000})
			return tr.Sections[len(tr.Sections)-1].Conic.A
		}
		if !(run(TrackVelocity) > run(TrackNone)) {
			t.Fatal("expected tracked burn to gain more")
		}
	})
	t.Run("impulsive tracked nodes match the plain orbital-frame impulse", func(t *testing.T) {
		mk := func(track string) Conic {
			n := NewNode(100, V3{150, 0, 0})
			n.Track = track
			return Predict(nil, body, r, v, 0, PredictOptions{Nodes: []*ManeuverNode{n}, Horizon: 3000}).Sections[1].Conic
		}
		a, b, c := mk(TrackNone), mk(TrackVelocity), mk(TrackOrbital)
		closeTo(t, b.A, a.A, 0)
		closeTo(t, c.A, a.A, 0)
	})
}

func TestTrackerInstructions(t *testing.T) {
	axes := make([]AxisThrust, 6)
	for k := range axes {
		axes[k] = AxisThrust{Available: 10000, Count: 1}
		if k == 5 {
			axes[k].Available = 50000
		}
	}
	trk := func(forward int) TrackerBlock { return TrackerBlock{Forward: forward, Mode: "none"} }
	// tracker faces +Z, strongest engine pushes -Z: a prograde burn needs the tracker on inverse prograde
	pro := NewNode(0, V3{100, 0, 0})
	pro.Track = TrackVelocity
	ins := TrackerInstructions(pro, []TrackerBlock{trk(4)}, axes, 1000)
	if ins.Holds[0].Axis != 5 {
		t.Fatalf("axis %d", ins.Holds[0].Axis)
	}
	if ins.Settings[0].Mode != "Prograde" || !ins.Settings[0].Invert {
		t.Fatalf("%+v", ins.Settings[0])
	}
	retro := NewNode(0, V3{-100, 0, 0})
	retro.Track = TrackVelocity
	ins = TrackerInstructions(retro, []TrackerBlock{trk(4)}, axes, 1000)
	if ins.Settings[0].Invert {
		t.Fatal("retro should not invert")
	}
	// two trackers (+Z prograde, +Y zenith): normal = radial x prograde = Y x Z = +X
	nrm := NewNode(0, V3{0, 50, 0})
	nrm.Track = TrackOrbital
	ins = TrackerInstructions(nrm, []TrackerBlock{trk(4), trk(2)}, axes, 1000)
	if len(ins.Settings) != 2 || ins.Settings[0].Mode != "Prograde" || ins.Settings[1].Mode != "Zenith" {
		t.Fatalf("%+v", ins.Settings)
	}
	if len(ins.Holds) != 1 || ins.Holds[0].Axis != 0 || ins.Holds[0].Dv != 50 || ins.Holds[0].Does != "normal" {
		t.Fatalf("%+v", ins.Holds)
	}
}

func TestTwoTrackerBurn(t *testing.T) {
	body := bareBody()
	r, v := V3{7e6, 0, 0}, V3{0, 0, math.Sqrt(3.986e14 / 7e6)}
	n := NewNode(1000, V3{300, 100, 0})
	n.Track = TrackOrbital
	n.Burn = &BurnModel{Accel: 2, Ve: math.Inf(1), Axes: &AxisAccel{Pos: V3{2, 1, 1}, Neg: V3{2, 1, 1}}}
	tr := Predict(nil, body, r, v, 0, PredictOptions{Nodes: []*ManeuverNode{n}, Horizon: 3000})
	var sec *Section
	for _, s := range tr.Sections {
		if s.Arc != nil {
			sec = s
			break
		}
	}
	// prograde 300 m/s at 2 m/s^2 = 150 s, then normal 100 m/s at 1 m/s^2 = 100 s; centred on the node
	if len(sec.Spans) != 2 || sec.Spans[0].Comp != 0 || sec.Spans[1].Comp != 1 {
		t.Fatalf("%+v", sec.Spans)
	}
	closeTo(t, sec.Spans[0].End-sec.Spans[0].Start, 150, 0)
	closeTo(t, sec.Spans[1].Start-sec.Spans[0].End, 1, 3)
	closeTo(t, sec.Spans[1].End-sec.Spans[1].Start, 100, 0)
	closeTo(t, sec.T1-sec.T0, 251, 0)
	closeTo(t, sec.T0, 1000-125.5, 0)
}

func TestOrbitLock(t *testing.T) {
	body := bareBody()
	rp := 7e6
	vp := math.Sqrt(3.986e14/rp) * 1.12
	n := NewNode(500, V3{math.Sqrt(3.986e14/rp) - vp, 0, 0})
	n.Circular = true
	n.Track = TrackCircularize
	n.Burn = &BurnModel{Accel: 3, Ve: math.Inf(1)}
	tr := Predict(nil, body, V3{rp, 0, 0}, V3{0, 0, vp}, 0, PredictOptions{Nodes: []*ManeuverNode{n}, Horizon: 4000})
	fin := tr.Sections[len(tr.Sections)-1].Conic
	if !(fin.E < 0.002) {
		t.Fatalf("e = %v", fin.E)
	}
	var lock *Section
	for _, s := range tr.Sections {
		if s.Arc != nil {
			lock = s
			break
		}
	}
	if !(lock.T1-lock.T0 > 300) {
		t.Fatalf("lock duration %v", lock.T1-lock.T0)
	}
}
