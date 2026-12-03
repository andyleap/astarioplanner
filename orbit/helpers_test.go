package orbit

import (
	"math"
	"testing"
)

func closeV(t *testing.T, a, b V3, tol float64) {
	t.Helper()
	if d := Len(Sub(a, b)); !(d < tol) {
		t.Fatalf("vectors differ by %g (tol %g): %v vs %v", d, tol, a, b)
	}
}

// closeTo mirrors vitest toBeCloseTo: |a-b| < 10^-digits / 2.
func closeTo(t *testing.T, got, want float64, digits int) {
	t.Helper()
	if !(math.Abs(got-want) < math.Pow(10, -float64(digits))/2) {
		t.Fatalf("got %v, want %v (digits %d)", got, want, digits)
	}
}

// testSystem is a tiny synthetic system shaped like Astario's (circular rails, 2^24 ticks/s).
func testSystem() System {
	G := 6.674e-11
	tps := 16777216.0
	body := func(uid uint64, name string, parent uint64, mass, radius, R, soi, angle float64) BodyInfo {
		mu := 0.0
		if parent == 1 {
			mu = G * 1e24
		} else if parent == 2 {
			mu = G * 6e20
		}
		v, period := 0.0, 0.0
		if parent != 0 {
			v = math.Sqrt(mu / R)
			period = (2 * math.Pi * R) / v
		}
		bi := BodyInfo{
			UID: uid, Name: name, Kind: "SurfaceBody", Mass: mass, Radius: radius, SoiRadius: Num(soi),
			OrbitalRadius: R, OrbitalTrueSpeed: v, OrbitalPeriodTicks: math.Round(period * tps),
			OrbitalX: V3{math.Cos(angle), 0, math.Sin(angle)}, OrbitalZ: V3{-math.Sin(angle), 0, math.Cos(angle)},
			InitialRotation: Quat{0, 0, 0, 1},
		}
		if parent != 0 {
			p := parent
			bi.Parent = &p
		}
		return bi
	}
	return System{
		G: G, TicksPerSecond: tps, UnitsPerMeter: 1048576,
		Bodies: []BodyInfo{
			body(1, "Sun", 0, 1e24, 50e3, 0, 0, 0),
			body(2, "Home", 1, 6e20, 6e3, 2e6, 3.5e5, 0),
			body(3, "Red", 1, 6e20, 5e3, 3e6, 4e5, 1.0),
			body(4, "Moon", 2, 1e18, 1.5e3, 6e4, 1.2e4, 0),
		},
	}
}

// bareBody is a parentless, childless body for tests that need no ephemeris.
func bareBody() *Body {
	return &Body{UID: 9, Name: "B", Mu: 3.986e14, Radius: 6.371e6, Soi: math.Inf(1)}
}
