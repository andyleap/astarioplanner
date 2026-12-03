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

// Ion power draw per material: argentum 48 kW measured in game; the rest follow the same formula
// (thrust factor / efficiency).
func TestIonPowerByMaterial(t *testing.T) {
	ct, _, err := loadContent("")
	if err != nil || !ct.usable() {
		t.Skip("no content")
	}
	for mat, want := range map[string]float64{
		"material.argentum": 48000, // measured
		"material.aluminum": 30000, "material.ferrium": 40000, "material.wolframium": 60000,
	} {
		if got := ct.thrusterPower("block.thruster_ion", mat); math.Abs(got-want) > 1e-6 {
			t.Errorf("%s: %g W, want %g W", mat, got, want)
		}
	}
	if got := ct.thrusterPower("block.thruster_small", "material.aluminum"); got != 0 {
		t.Errorf("combustion thruster draws %g W", got)
	}
}
