package main

import (
	"math"
	"testing"
)

func TestKeplerStepCircularAndHyperbolic(t *testing.T) {
	mu, r := 3.986e14, 7e6
	vc := math.Sqrt(mu / r)
	P := 2 * math.Pi * math.Sqrt(r*r*r/mu)
	r1, v1 := keplerStep(V3{r, 0, 0}, V3{0, vc, 0}, mu, P/4)
	if math.Abs(r1[0]) > 1 || math.Abs(r1[1]-r) > 1 || math.Abs(v1[0]+vc) > 1e-3 {
		t.Fatalf("quarter orbit: r=%v v=%v", r1, v1)
	}
	// energy conserved on a hyperbola
	rh, vh := keplerStep(V3{r, 0, 0}, V3{0, 1.5 * vc * math.Sqrt2, 0}, mu, 5000)
	e0 := 0.5*2.25*2*vc*vc - mu/r
	e1 := 0.5*dot(vh, vh) - mu/length(rh)
	if math.Abs(e1-e0)/math.Abs(e0) > 1e-9 {
		t.Fatalf("energy drift %g", (e1-e0)/e0)
	}
}
