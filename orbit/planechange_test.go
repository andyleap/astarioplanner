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
