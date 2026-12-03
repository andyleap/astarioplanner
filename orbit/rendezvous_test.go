package orbit

import (
	"math"
	"testing"
)

// Rendezvous with another ship in the same SoI, with and without a belt in the way.

type rdvSetup struct {
	eph   *Ephemeris
	frame *Body
	craft CraftState
	ship  *ShipTarget
	burn  *BurnModel
}

func rendezvousSetup(t *testing.T, belt bool) rdvSetup {
	file := fixtureMatching("19-49-25")
	if file == "" {
		t.Skip("no fixture")
	}
	snap := readSnap(t, file)
	sys := snap.System
	sys.Bodies = append([]BodyInfo(nil), sys.Bodies...)
	var alterra *BodyInfo
	for i := range sys.Bodies {
		if sys.Bodies[i].Name == "Alterra" {
			alterra = &sys.Bodies[i]
		}
	}
	if belt {
		alterra.Rings = []RingInfo{{Inner: 37000, Outer: 43000, Axis: V3{0, 1, 0}}}
	} else {
		alterra.Rings = nil
	}
	eph := NewEphemeris(sys)
	eph.Variant = snap.Variant
	frame := eph.Get(alterra.UID)
	tt := snap.Craft.T
	circ := func(R, phase float64) (V3, V3) {
		v := math.Sqrt(frame.Mu / R)
		// prograde about +Y: r = (cos, 0, sin)*R, v = (sin, 0, -cos)*v
		return V3{R * math.Cos(phase), 0, R * math.Sin(phase)}, V3{v * math.Sin(phase), 0, -v * math.Cos(phase)}
	}
	meR, meV := circ(30000, 0)
	itR, itV := circ(55000, -2.2)
	return rdvSetup{
		eph: eph, frame: frame,
		craft: CraftState{Frame: frame, R: meR, V: meV, T: tt},
		ship:  &ShipTarget{UID: 999, Name: "Station", Frame: frame, Conic: FromState(itR, itV, frame.Mu, tt)},
		burn:  snap.Opts.Burn,
	}
}

func TestRendezvousMeetsShip(t *testing.T) {
	s := rendezvousSetup(t, false)
	standoff, lead := 250.0, 60.0
	plan := PlanRendezvous(s.eph, s.craft, s.ship, RendezvousOptions{PlanOptions: PlanOptions{Lead: &lead}, Standoff: &standoff})
	notes := notesOf(plan)
	if len(plan.Nodes) != 2 {
		t.Fatalf("nodes %d: %s", len(plan.Nodes), notes)
	}
	tr := Predict(s.eph, s.frame, s.craft.R, s.craft.V, s.craft.T, PredictOptions{Nodes: plan.Nodes, Horizon: 3e4, MaxSections: 8})
	// parked 250 m behind the ship, staying there
	for _, dt := range []float64{60, 600} {
		p, ok := PositionAt(s.eph, tr, plan.Rendezvous.Arrival+dt, s.frame)
		if !ok {
			t.Fatalf("no position at +%g: %s", dt, notes)
		}
		d := Len(Sub(p, ShipState(s.ship, plan.Rendezvous.Arrival+dt).R))
		if !(d > 200 && d < 300) {
			t.Fatalf("distance %g at +%g: %s", d, dt, notes)
		}
	}
}

func TestRendezvousOverUnderBelt(t *testing.T) {
	s := rendezvousSetup(t, true)
	standoff, lead := 250.0, 60.0
	for _, control := range []string{"free", "tracker2"} {
		b := s.burn
		if control == "tracker2" {
			b = tracker2Burn(s.burn)
		}
		plan := PlanRendezvous(s.eph, s.craft, s.ship, RendezvousOptions{PlanOptions: PlanOptions{Lead: &lead, Burn: b, Control: control}, Standoff: &standoff})
		notes := notesOf(plan)
		if len(plan.Nodes) < 2 {
			t.Fatalf("%s: nodes %d: %s", control, len(plan.Nodes), notes)
		}
		tr := Predict(s.eph, s.frame, s.craft.R, s.craft.V, s.craft.T, PredictOptions{Nodes: plan.Nodes, Horizon: 3e4, MaxSections: 12})
		if !hasNote(plan, "Routed") {
			t.Fatalf("%s: no Routed note: %s", control, notes)
		}
		ta := plan.Rendezvous.Arrival + 300
		p, ok := PositionAt(s.eph, tr, ta, s.frame)
		if !ok {
			t.Fatalf("%s: no position: %s", control, notes)
		}
		d := Len(Sub(p, ShipState(s.ship, ta).R))
		if !(d > 150 && d < 400) {
			t.Fatalf("%s: d %g: %s", control, d, notes)
		}
		// coasting between the first and last burn: never inside the belt (minus a small margin)
		zones := BeltZones(s.frame, nil)
		for i := range zones {
			zones[i].Clear *= 0.8
		}
		t0, t1 := plan.Nodes[0].T+120, plan.Nodes[len(plan.Nodes)-1].T-120
		for tt := t0; tt < t1; tt += (t1 - t0) / 200 {
			if p, ok := PositionAt(s.eph, tr, tt, s.frame); ok && InBelt(p, zones) {
				t.Fatalf("%s in belt at %.0f s: %s", control, tt-s.craft.T, notes)
			}
		}
	}
}
