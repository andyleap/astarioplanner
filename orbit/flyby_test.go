package orbit

import (
	"math"
	"testing"
)

func TestFlybys(t *testing.T) {
	sun := &Body{Name: "Sun", Mu: 1e15, Radius: 1e6, Soi: math.Inf(1)}
	planet := &Body{Name: "Planet", Parent: sun, Mu: 4e12, Radius: 30000, Soi: 800000}
	moon := &Body{Name: "Moon", Parent: planet, Mu: 4e10, Radius: 8000, Soi: 60000}
	target := &Body{Name: "Target", Parent: sun, Mu: 3e12, Radius: 11000, Soi: 500000}
	// hyperbolic pass through the moon's SoI with periapsis 8000+1200 m, periapsis inside the section
	pass := func(pe float64) *Section {
		v := math.Sqrt(2*moon.Mu/pe) * 1.3
		c := FromState(V3{pe, 0, 0}, V3{0, 0, v}, moon.Mu, 100)
		return &Section{Frame: moon, Conic: c, T0: 100 - 300, T1: 100 + 300}
	}
	traj := &Trajectory{Sections: []*Section{pass(9200)}}
	fs := Flybys(traj, planet, target)
	if len(fs) != 1 || fs[0].Body != moon || math.Abs(fs[0].Alt-1200) > 1 || fs[0].Impact {
		t.Fatalf("flybys: %+v", fs)
	}
	if c := FlybyClearance(moon); c != 10000 {
		t.Fatalf("clearance %v", c)
	}
	if x := flybyShortfall(traj, planet, target); math.Abs(x-0.88) > 0.01 {
		t.Fatalf("shortfall %v", x)
	}
	clear := &Trajectory{Sections: []*Section{pass(8000 + 25000)}}
	if x := flybyShortfall(clear, planet, target); x != 0 {
		t.Fatalf("clear pass shortfall %v", x)
	}
	hit := pass(9200)
	hit.End = EndImpact
	if x := flybyShortfall(&Trajectory{Sections: []*Section{hit}}, planet, target); x != 2 {
		t.Fatalf("impact shortfall %v", x)
	}
}
