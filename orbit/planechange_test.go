package orbit

import (
	"math"
	"testing"
)

// TestArrivalPlaneChangeFlown: a moon transfer whose arrival is ~105° off the wanted plane (the
// moon's belt). The impulsive plane change in the low orbit is mostly retrograde; flown with a held
// [prograde, normal, radial] mix it braked the ship to a stop and into the moon. Every control mode
// must now end in a circular orbit at the target altitude, in the wanted plane, without impact.
func TestArrivalPlaneChangeFlown(t *testing.T) {
	snap, eph, craft, target := loadSnap(t, "testdata/aliuna-belt-plane.json")
	for _, ctl := range []string{ControlVector, ControlTracker2} {
		t.Run(ctl, func(t *testing.T) {
			o := snap.Opts
			o.Control = ctl
			plan := PlanTransfer(eph, craft, target, o)
			notes := notesOf(plan)
			tr := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: plan.Nodes, Horizon: 3e4, MaxSections: 16})
			if anyImpact(tr) {
				t.Fatalf("impact: %s", notes)
			}
			fin := lastIn(tr, target, false)
			if fin == nil {
				t.Fatalf("no section in target: %s", notes)
			}
			alt := Periapsis(fin.Conic) - target.Radius
			if fin.Conic.E > 0.02 || math.Abs(alt-o.TargetAltitude) > 0.05*o.TargetAltitude {
				t.Fatalf("final e %.3f alt %.0f (want %.0f): %s", fin.Conic.E, alt, o.TargetAltitude, notes)
			}
			if deg := PlaneError(fin.Conic.W, *o.Plane) * 180 / math.Pi; deg > 2 {
				t.Fatalf("final plane %.1f° off: %s", deg, notes)
			}
			t.Logf("%s", notes)
		})
	}
}

// TestArrivalPlaneIon: the same moon, ion only (0.18 m/s²). Steering the arrival plane at departure
// spent ~80 m/s out of plane and still arrived 124° off; the plan must instead arrive on the side of
// the moon that is cheap to fix, and end circular in the wanted plane.
func TestArrivalPlaneIon(t *testing.T) {
	snap, eph, craft, target := loadSnap(t, "testdata/aliuna-belt-plane-ion.json")
	o := snap.Opts
	o.Objective = ObjectiveMinDv // the snapshot asked for "fastest"; the plane handling is what's tested
	plan := PlanTransfer(eph, craft, target, o)
	notes := notesOf(plan)
	tr := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: plan.Nodes, Horizon: 6e4, MaxSections: 16})
	if anyImpact(tr) {
		t.Fatalf("impact: %s", notes)
	}
	fin := lastIn(tr, target, false)
	if fin == nil {
		t.Fatalf("no section in target: %s", notes)
	}
	total := 0.0
	for _, n := range plan.Nodes {
		total += DvMag(n)
	}
	alt := Periapsis(fin.Conic) - target.Radius
	deg := PlaneError(fin.Conic.W, *o.Plane) * 180 / math.Pi
	if fin.Conic.E > 0.03 || math.Abs(alt-o.TargetAltitude) > 0.1*o.TargetAltitude || deg > 2 || total > 180 {
		t.Fatalf("total %.0f m/s, final e %.3f alt %.0f (want %.0f), plane %.1f° off: %s", total, fin.Conic.E, alt, o.TargetAltitude, deg, notes)
	}
	t.Logf("total %.0f m/s: %s", total, notes)
}
