package orbit

import "math"

// Single-revolution Lambert solver, universal-variable formulation (Bate/Mueller/White, Curtis alg. 5.2),
// solved by bisection on z for robustness (F(z) is monotonic for the single-rev branch).

func stumpffC(z float64) float64 {
	if z > 1e-6 {
		return (1 - math.Cos(math.Sqrt(z))) / z
	}
	if z < -1e-6 {
		return (math.Cosh(math.Sqrt(-z)) - 1) / -z
	}
	return 1.0/2 - z/24 + (z*z)/720
}

func stumpffS(z float64) float64 {
	if z > 1e-6 {
		s := math.Sqrt(z)
		return (s - math.Sin(s)) / (s * s * s)
	}
	if z < -1e-6 {
		s := math.Sqrt(-z)
		return (math.Sinh(s) - s) / (s * s * s)
	}
	return 1.0/6 - z/120 + (z*z)/5040
}

// LambertSolution is the departure and arrival velocities of a transfer arc.
type LambertSolution struct{ V1, V2 V3 }

// Lambert solves the single-revolution transfer from r1 to r2 in time tof. normal is the reference
// orbit normal; the transfer goes the "short/long way" so its angular momentum is aligned with this
// vector (prograde transfer). Returns nil when there is no solution.
func Lambert(r1, r2 V3, tof, mu float64, normal V3) *LambertSolution {
	R1, R2 := Len(r1), Len(r2)
	if !(tof > 0) || R1 == 0 || R2 == 0 {
		return nil
	}
	cosT := Dot(r1, r2) / (R1 * R2)
	cosT = jmax(-1, jmin(1, cosT))
	theta := math.Acos(cosT)
	if Dot(Cross(r1, r2), normal) < 0 {
		theta = 2*math.Pi - theta
	}
	if math.Abs(1-cosT) < 1e-12 {
		return nil // degenerate (0 or 360 deg)
	}
	A := math.Sin(theta) * math.Sqrt((R1*R2)/(1-cosT))
	if math.Abs(A) < 1e-12 {
		return nil // 180 deg: plane undefined
	}

	sqmu := math.Sqrt(mu)
	y := func(z float64) float64 {
		return R1 + R2 + (A*(z*stumpffS(z)-1))/math.Sqrt(stumpffC(z))
	}
	F := func(z float64) float64 {
		yz := y(z)
		if yz < 0 {
			return math.Inf(-1)
		}
		C := stumpffC(z)
		return math.Pow(yz/C, 1.5)*stumpffS(z) + A*math.Sqrt(yz) - sqmu*tof
	}

	lo, hi := -4*math.Pi*math.Pi, 4*math.Pi*math.Pi-1e-9
	// extend lower bound for fast hyperbolic transfers
	for i := 0; i < 60 && F(lo) > 0; i++ {
		lo *= 2
	}
	if F(lo) > 0 || F(hi) < 0 {
		return nil
	}
	for i := 0; i < 200; i++ {
		mid := (lo + hi) / 2
		if F(mid) < 0 {
			lo = mid
		} else {
			hi = mid
		}
		if hi-lo < 1e-13*jmax(1, math.Abs(mid)) {
			break
		}
	}
	z := (lo + hi) / 2
	yz := y(z)
	f := 1 - yz/R1
	g := A * math.Sqrt(yz/mu)
	gdot := 1 - yz/R2
	v1 := Scale(Sub(r2, Scale(r1, f)), 1/g)
	v2 := Scale(Sub(Scale(r2, gdot), r1), 1/g)
	return &LambertSolution{v1, v2}
}
