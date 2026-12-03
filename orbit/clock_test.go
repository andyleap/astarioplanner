package orbit

import (
	"encoding/json"
	"math"
	"os"
	"path/filepath"
	"testing"
)

// Minimal system: star at origin, a planet with spin about +Y; Sun placed along the planet's local axes.
// The planet is fixed at +Z*100 from the Sun: with a 1-tick period at 1 tick/s the rails formula is
// at phi = 0 for every whole-second time (the TS test stubbed Ephemeris.local instead).
func clockSystem() System {
	one := uint64(1)
	return System{G: 1, TicksPerSecond: 1, UnitsPerMeter: 1, Bodies: []BodyInfo{
		{UID: 1, Name: "Sun", Kind: "Star", Mass: 1, Radius: 1, SoiRadius: Num(math.Inf(1)), InitialRotation: Quat{0, 0, 0, 1}},
		{UID: 2, Name: "P", Kind: "SurfaceBody", Parent: &one, Mass: 1, Radius: 1, SoiRadius: 10, OrbitalRadius: 100, OrbitalPeriodTicks: 1,
			OrbitalX: V3{1, 0, 0}, OrbitalZ: V3{0, 0, 1}, AngularSpin: V3{0, (2 * math.Pi) / 1440, 0}, InitialRotation: Quat{0, 0, 0, 1}},
	}}
}

func TestGameClock(t *testing.T) {
	eph := NewEphemeris(clockSystem())
	tick := &Tick{Bodies: []BodyState{{UID: 1, Pos: V3{0, 0, 0}, Rot: Quat{0, 0, 0, 1}}, {UID: 2, Pos: V3{0, 0, 100}, Rot: Quat{0, 0, 0, 1}}}}
	P := eph.Get(2)
	t.Run("Sun at -Z, craft at -Z (lon 0): zone 0, 12:00", func(t *testing.T) {
		c := GameClock(eph, tick, P, V3{0, 0, -5}, 0)
		if c.Zone != 0 || c.Label != "GMT+00 12:00" {
			t.Fatalf("%+v", c)
		}
	})
	t.Run("the hour field includes the zone (90 deg of longitude = 6 zones)", func(t *testing.T) {
		c := GameClock(eph, tick, P, V3{-5, 0, 0}, 0)
		if c.Zone != 6 || c.Hours != 18 {
			t.Fatalf("%+v", c)
		}
	})
	t.Run("one rotation period later the reading repeats; a quarter later it moved 6 h", func(t *testing.T) {
		a := GameClock(eph, tick, P, V3{0, 0, -5}, 0)
		b := BodyRotation(P, Quat{0, 0, 0, 1}, 0, 1440)
		closeTo(t, math.Abs(b[3]), 1, 9)
		q := GameClock(eph, tick, P, V3{0, 0, -5}, 360)
		// The TS test asserted the minute-of-day differs, which only held through float noise (zone and
		// sun term cancel to the same 12:00); assert the zone moved instead.
		if q.Zone == a.Zone {
			t.Fatal("clock did not move")
		}
	})
}

// The plan snapshots' "system" must unmarshal into System (soiRadius arrives as "Infinity").
func TestFixtureSystemParses(t *testing.T) {
	var files []string
	for _, pat := range []string{"testdata/astario-plan-*.json"} {
		m, _ := filepath.Glob(pat)
		files = append(files, m...)
	}
	if len(files) == 0 {
		t.Skip("no fixtures")
	}
	b, err := os.ReadFile(files[0])
	if err != nil {
		t.Skip(err)
	}
	var snap struct {
		System System `json:"system"`
	}
	if err := json.Unmarshal(b, &snap); err != nil {
		t.Fatal(err)
	}
	eph := NewEphemeris(snap.System)
	if len(eph.Roots) == 0 || !math.IsInf(eph.Roots[0].Soi, 1) {
		t.Fatalf("roots %v", eph.Roots)
	}
}
