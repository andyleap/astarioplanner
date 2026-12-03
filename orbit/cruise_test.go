package orbit

import (
	"math"
	"testing"
	"time"
)

func cruiseOpts(control string, alt float64) CruiseOptions {
	main := &BurnModel{Accel: 33105.0 / 8376, Ve: 99322}
	ion := &BurnModel{Accel: 600.0 / 8376, Ve: math.Inf(1)}
	if control == ControlTracker2 {
		main, ion = tracker2Burn(main), tracker2Burn(ion)
	}
	return CruiseOptions{PlanOptions: PlanOptions{TargetAltitude: alt, Burn: main, Control: control},
		Cruise: ion, MainKinds: []string{"ThrusterCombustion"}, CruiseKinds: []string{"ThrusterIon"}}
}

func bodyNamed(eph *Ephemeris, name string) *Body {
	for _, b := range eph.Bodies {
		if b.Name == name {
			return b
		}
	}
	return nil
}

func TestPlanCruiseToMars(t *testing.T) {
	for _, file := range fixtureFiles() {
		_, eph, craft, _ := loadSnap(t, file)
		mars := bodyNamed(eph, "Mars")
		if mars == nil || craft.Frame.Parent == nil || craft.Frame.Parent.Parent != nil {
			continue
		}
		for _, control := range []string{ControlTracker2, ControlVector} {
			t0 := time.Now()
			o := cruiseOpts(control, 30000)
			p := PlanCruise(eph, craft, mars, o)
			t.Logf("%s %s: %.1fs nodes=%d notes: %s", file, control, time.Since(t0).Seconds(), len(p.Nodes), notesOf(p))
			if len(p.Nodes) < 4 || p.Cruise == nil || p.Refine == nil || !p.Refine.Encounter {
				t.Fatalf("no cruise plan")
			}
			var ion, main int
			for _, n := range p.Nodes {
				if IsCruiseNode(n, o.CruiseKinds) {
					ion++
				} else {
					main++
				}
				t.Logf("  node kinds=%v track=%s dv=%.1f start=T+%.0f len=%.0fs", n.Kinds, n.Track, DvMag(n), BurnStart(n)-craft.T, 2*(n.T-BurnStart(n)))
			}
			if ion != 2 || main < 2 {
				t.Fatalf("want 2 cruise burns and main-engine escape + capture, got %d / %d", ion, main)
			}
			alt := p.Refine.TargetPe - mars.Radius
			t.Logf("  arrival T+%.1fh pe alt %.1f km, main dv %.0f", (p.Cruise.Arrival-craft.T)/3600, alt/1000, p.Cruise.MainDv)
			if math.Abs(alt-30000) > 15000 {
				t.Errorf("periapsis altitude %.0f m, want ~30 km", alt)
			}
			// in flight: stop half way through the acceleration burn, with a 2 m/s error, and trim
			acc := p.Nodes[1]
			tm := (BurnStart(acc) + acc.T) / 2 // half way through the burn's duration
			rem := Remaining(acc, tm)
			half := *acc
			half.Dv = Sub(acc.Dv, rem.Dv) // the part flown by tm
			half.T = 0
			half.T = BurnStart(acc) - BurnStart(&half)
			tr := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: []*ManeuverNode{p.Nodes[0], &half}, Horizon: 2 * (half.T - craft.T), MaxSections: 12})
			var end *Section
			for _, s := range tr.Sections {
				if s.Node != nil && s.Node.ID == half.ID && s.Arc != nil {
					end = s
				}
			}
			if end == nil {
				t.Fatalf("half burn not found")
			}
			st := StateAt(end.Conic, end.T1)
			mid := CraftState{Frame: end.Frame, R: st.R, V: Add(st.V, Scale(Norm(Cross(st.R, st.V)), 2)), T: end.T1 + 1}
			t1 := time.Now()
			tp, ok := TrimCruise(eph, mid, p.Nodes, mars, o)
			t.Logf("  trim mid-accel: ok=%v %.1fs notes: %s", ok, time.Since(t1).Seconds(), notesOf(tp))
			if !ok || tp.Refine == nil || !tp.Refine.Encounter {
				t.Fatalf("trim failed")
			}
			if got := tp.Refine.TargetPe - mars.Radius; math.Abs(got-30000) > 15000 {
				t.Errorf("trimmed periapsis altitude %.0f m", got)
			}
			if tp.Nodes[0].ID != acc.ID || tp.Nodes[1].ID != p.Nodes[2].ID {
				t.Errorf("trim changed node ids")
			}
			rest := DvMag(tp.Nodes[0])
			t.Logf("  rest of accel %.1f m/s (was %.1f of %.1f), brake %.1f -> %.1f m/s", rest, DvMag(rem), DvMag(acc), DvMag(p.Nodes[2]), DvMag(tp.Nodes[1]))
			if math.Abs(rest-DvMag(rem)) > 0.25*DvMag(acc) {
				t.Errorf("trim changed the accel burn a lot")
			}
		}
	}
}

// A slow (ion-only) departure burn starts long before its node: the window search must leave that
// lead room, not hand back a departure that ApplyOption then calls "too soon".
func TestSlowBurnDepartureNotTooSoon(t *testing.T) {
	for _, file := range fixtureFiles() {
		_, eph, craft, _ := loadSnap(t, file)
		if craft.Frame.Parent == nil || craft.Frame.Parent.Parent != nil {
			continue
		}
		for _, name := range []string{"Mercury", "Venus", "Mars", "Saturn"} {
			target := bodyNamed(eph, name)
			if target == nil || target == craft.Frame {
				continue
			}
			ion := &BurnModel{Accel: 600.0 / 8376, Ve: math.Inf(1)}
			p := PlanTransfer(eph, craft, target, PlanOptions{TargetAltitude: 30000, Burn: ion, Control: ControlVector})
			if hasNote(p, "That departure") {
				t.Errorf("%s -> %s: %s", file, name, notesOf(p))
			}
			// and every option offered in the table can be chosen
			bad := 0
			for _, o := range p.Options {
				q := *p
				ApplyOption(eph, craft, &q, o, false)
				if hasNote(&q, "That departure") {
					bad++
				}
			}
			if bad > 0 {
				t.Errorf("%s -> %s: %d of %d options too soon", file, name, bad, len(p.Options))
			}
		}
	}
}
