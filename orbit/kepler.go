package orbit

import "math"

// Two-body conics: state <-> elements, propagation, anomaly/time conversions.
// Elliptic, parabolic and hyperbolic cases. Times are seconds (game seconds).

// Conic is a two-body orbit.
type Conic struct {
	Mu float64
	// Slr is the semi-latus rectum p = h^2/mu (m).
	Slr float64
	E   float64
	// A is the semi-major axis (negative for a hyperbola, Infinity for a parabola).
	A float64
	// P is the periapsis direction (unit).
	P V3
	// Q is in-plane, 90deg ahead of periapsis along the motion (unit).
	Q V3
	// W is the orbit normal = r x v (unit).
	W V3
	// Tp is the time of periapsis passage (s).
	Tp float64
	// N is the mean motion (rad/s): sqrt(mu/|a|^3); for a parabola sqrt(mu/p^3).
	N float64
	// Period is the orbital period (s), Infinity when open.
	Period float64
}

// State is a position and velocity.
type State struct{ R, V V3 }

const parabolicEps = 1e-9

// FromState builds the conic through (r, v) at time t around a body with gravitational parameter mu.
func FromState(r, v V3, mu, t float64) Conic {
	h := Cross(r, v)
	hmag := Len(h)
	rmag := Len(r)
	evec := Sub(Scale(Cross(v, h), 1/mu), Scale(r, 1/rmag))
	e := Len(evec)
	p := (hmag * hmag) / mu
	W := V3{0, 1, 0}
	if hmag > 0 {
		W = Scale(h, 1/hmag)
	}
	// Near-circular: anchor periapsis at the current position so tp is well defined.
	var P V3
	if e > 1e-10 {
		P = Scale(evec, 1/e)
	} else {
		P = Norm(r)
	}
	if e <= 1e-10 {
		e = 0
	}
	Q := Cross(W, P)
	a := math.Inf(1)
	if !(math.Abs(1-e*e) < parabolicEps) {
		a = p / (1 - e*e)
	}
	var n float64
	if finite(a) {
		n = math.Sqrt(mu / math.Abs(a*a*a))
	} else {
		n = math.Sqrt(mu / (p * p * p))
	}
	nu := math.Atan2(Dot(r, Q), Dot(r, P))
	M := MeanFromTrue(nu, e)
	period := math.Inf(1)
	if e < 1 {
		period = (2 * math.Pi) / n
	}
	return Conic{Mu: mu, Slr: p, E: e, A: a, P: P, Q: Q, W: W, Tp: t - M/n, N: n, Period: period}
}

// MeanFromTrue is the mean anomaly (generalised: ellipse M, hyperbola Mh, parabola Barker's 'M'
// with n = sqrt(mu/p^3)).
func MeanFromTrue(nu, e float64) float64 {
	if e < 1-parabolicEps {
		E := 2 * math.Atan2(math.Sqrt(1-e)*math.Sin(nu/2), math.Sqrt(1+e)*math.Cos(nu/2))
		return E - e*math.Sin(E)
	}
	if e > 1+parabolicEps {
		H := 2 * math.Atanh(math.Sqrt((e-1)/(e+1))*math.Tan(nu/2))
		return e*math.Sinh(H) - H
	}
	D := math.Tan(nu / 2)
	return (D + (D*D*D)/3) / 2
}

// jsSign is Math.sign.
func jsSign(x float64) float64 {
	switch {
	case x > 0:
		return 1
	case x < 0:
		return -1
	}
	return x // 0, -0, NaN
}

// TrueFromMean inverts MeanFromTrue.
func TrueFromMean(M, e float64) float64 {
	if e < 1-parabolicEps {
		Mw := WrapPi(M)
		var E float64
		if e < 0.8 {
			E = Mw
		} else {
			s := Mw
			if !truthy(s) {
				s = 1
			}
			E = math.Pi * jsSign(s)
		}
		for i := 0; i < 50; i++ {
			f := E - e*math.Sin(E) - Mw
			d := f / (1 - e*math.Cos(E))
			E -= d
			if math.Abs(d) < 1e-14 {
				break
			}
		}
		return 2 * math.Atan2(math.Sqrt(1+e)*math.Sin(E/2), math.Sqrt(1-e)*math.Cos(E/2))
	}
	if e > 1+parabolicEps {
		H := math.Asinh(M / e)
		for i := 0; i < 100; i++ {
			f := e*math.Sinh(H) - H - M
			d := f / (e*math.Cosh(H) - 1)
			H -= d
			if math.Abs(d) < 1e-14*jmax(1, math.Abs(H)) {
				break
			}
		}
		return 2 * math.Atan(math.Sqrt((e+1)/(e-1))*math.Tanh(H/2))
	}
	// Barker: D + D^3/3 = 2M  -> closed form
	B := 3 * M
	y := math.Cbrt(B + math.Sqrt(B*B+1))
	return 2 * math.Atan(y-1/y)
}

// RadiusAt is the distance from the focus at true anomaly nu.
func RadiusAt(c Conic, nu float64) float64 { return c.Slr / (1 + c.E*math.Cos(nu)) }

// StateAtTrue is the state at true anomaly nu (relative to the focus).
func StateAtTrue(c Conic, nu float64) State {
	cn, sn := math.Cos(nu), math.Sin(nu)
	rmag := c.Slr / (1 + c.E*cn)
	r := Add(Scale(c.P, rmag*cn), Scale(c.Q, rmag*sn))
	k := math.Sqrt(c.Mu / c.Slr)
	v := Add(Scale(c.P, -k*sn), Scale(c.Q, k*(c.E+cn)))
	return State{r, v}
}

// TrueAt is the true anomaly at time t.
func TrueAt(c Conic, t float64) float64 { return TrueFromMean(c.N*(t-c.Tp), c.E) }

// VelocityAtPosition is the "velocity to be gained" reference: the conic's velocity at the point
// whose direction matches position r (projected into the orbit plane). Independent of time, so it
// stays correct for finite burns where the craft is never exactly where the impulsive plan says.
func VelocityAtPosition(c Conic, r V3) V3 {
	nu := math.Atan2(Dot(r, c.Q), Dot(r, c.P))
	if c.E >= 1 {
		lim := TrueLimit(c) * 0.999
		nu = jmax(-lim, jmin(lim, nu))
	}
	return StateAtTrue(c, nu).V
}

// StateAt is the state at time t.
func StateAt(c Conic, t float64) State { return StateAtTrue(c, TrueAt(c, t)) }

// TimeFromPeriapsis is the seconds from tp to true anomaly nu (single revolution, nu in (-pi, pi]).
func TimeFromPeriapsis(c Conic, nu float64) float64 { return MeanFromTrue(WrapPi(nu), c.E) / c.N }

// NextTimeOfTrue is the next time >= t at which the orbit reaches true anomaly nu (NaN if none).
func NextTimeOfTrue(c Conic, nu, t float64) float64 {
	tt := c.Tp + TimeFromPeriapsis(c, nu)
	if c.E < 1 {
		k := math.Ceil((t-tt)/c.Period - 1e-12)
		tt += k * c.Period
	}
	if tt >= t-1e-9 {
		return tt
	}
	return math.NaN()
}

// Periapsis is the periapsis radius.
func Periapsis(c Conic) float64 { return c.Slr / (1 + c.E) }

// Apoapsis is the apoapsis radius (Infinity when open).
func Apoapsis(c Conic) float64 {
	if c.E < 1 {
		return c.Slr / (1 - c.E)
	}
	return math.Inf(1)
}

// Inclination is the angle between the orbit normal and up (default world Y).
func Inclination(c Conic, up ...V3) float64 {
	u := V3{0, 1, 0}
	if len(up) > 0 {
		u = up[0]
	}
	return math.Acos(jmax(-1, jmin(1, Dot(c.W, u))))
}

// TrueAtRadius is the true anomaly (>=0 branch) at which radius == r, or NaN if never reached.
func TrueAtRadius(c Conic, r float64) float64 {
	d := c.E
	if !truthy(d) {
		d = 1e-300
	}
	cosNu := (c.Slr/r - 1) / d
	if c.E == 0 {
		return math.NaN()
	}
	if cosNu < -1 || cosNu > 1 {
		return math.NaN()
	}
	return math.Acos(cosNu)
}

// TrueLimit is the max true anomaly reachable for open orbits (asymptote).
func TrueLimit(c Conic) float64 {
	if c.E >= 1 {
		return math.Acos(-1 / c.E)
	}
	return math.Pi
}

// SampleConic samples n+1 points along the conic between true anomalies (positions relative to
// the focus).
func SampleConic(c Conic, nuFrom, nuTo float64, n int) []V3 {
	pts := make([]V3, 0, n+1)
	for i := 0; i <= n; i++ {
		pts = append(pts, StateAtTrue(c, nuFrom+((nuTo-nuFrom)*float64(i))/float64(n)).R)
	}
	return pts
}

// FullRange normalises a true anomaly range for drawing the full ellipse from nu0 forward.
func FullRange(nu0 float64) (float64, float64) { return nu0, nu0 + 2*math.Pi }
