package main

import (
	"math"
	"testing"
)

// Ion thrust per material, as measured in game.
func TestIonThrustByMaterial(t *testing.T) {
	ct, _, err := loadContent("")
	if err != nil || !ct.usable() {
		t.Skip("no content")
	}
	for mat, want := range map[string]float64{
		"material.aluminum": 300, "material.argentum": 600, "material.cuprum": 450,
		"material.titanium": 600, "material.wolframium": 600, "material.cobaltum": 375,
	} {
		got, ve, _ := ct.thrusterPerf("block.thruster_ion", mat, feed{})
		if math.Abs(got-want) > 1e-6 || !math.IsInf(ve, 1) {
			t.Errorf("%s: %g N (ve %g), want %g N", mat, got, ve, want)
		}
	}
}
