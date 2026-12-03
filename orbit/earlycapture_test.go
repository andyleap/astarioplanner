package orbit

import (
	"math"
	"testing"
)

// TestEarlyCapture: at 0.06 m/s² the capture at the moon takes longer than the fall from SoI entry
// to periapsis. Vector aim brakes against the moon from outside its SoI; the burn must start
// before entry and still end circular at the target altitude.
func TestEarlyCapture(t *testing.T) {
	snap, eph, craft, target := loadSnap(t, "testdata/aliuna-belt-plane-ion.json")
	o := snap.Opts
	o.Plane = nil
	o.Control = ControlVector
	b := *o.Burn
	b.Accel = 0.06
	o.Burn = &b
	plan := PlanTransfer(eph, craft, target, o)
	notes := notesOf(plan)
	var cap *ManeuverNode
	for _, n := range plan.Nodes {
		if n.AimRel == target {
			cap = n
		}
	}
	if cap == nil {
		t.Fatalf("no capture aimed at %s: %s", target.Name, notes)
	}
	tr := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: plan.Nodes, Horizon: 1e5, MaxSections: 20})
	if anyImpact(tr) {
		t.Fatalf("impact: %s", notes)
	}
	entry := math.Inf(1)
	for _, s := range tr.Sections {
		if s.Frame == target {
			entry = s.T0
			break
		}
	}
	if !(BurnStart(cap) < entry) {
		t.Fatalf("capture starts %.0f s after entry: not an early capture: %s", BurnStart(cap)-entry, notes)
	}
	fin := lastIn(tr, target, false)
	alt := Periapsis(fin.Conic) - target.Radius
	if fin.Conic.E > 0.03 || math.Abs(alt-o.TargetAltitude) > 0.05*o.TargetAltitude {
		t.Fatalf("final e %.3f alt %.0f (want %.0f): %s", fin.Conic.E, alt, o.TargetAltitude, notes)
	}
}

// TestChooseFastestNoBudget: without a budget (ion only: no fuel to run out of), "fastest" is the
// earliest arrival, not the cheapest.
func TestChooseFastestNoBudget(t *testing.T) {
	front := []*TransferOption{{Arrival: 1, Total: 300}, {Arrival: 2, Total: 200}, {Arrival: 3, Total: 100}}
	if got := ChooseOption(front, ObjectiveFastest, nil); got != front[0] {
		t.Fatalf("fastest without budget: got arrival %v", got.Arrival)
	}
	b := 250.0
	if got := ChooseOption(front, ObjectiveFastest, &b); got != front[1] {
		t.Fatalf("fastest within 250: got arrival %v", got.Arrival)
	}
	if got := ChooseOption(front, ObjectiveMinDv, nil); got != front[2] {
		t.Fatalf("min dv: got arrival %v", got.Arrival)
	}
}
