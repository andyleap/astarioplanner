// Package orbit is the orbit engine: two-body conics, a patched-conic predictor with finite
// burns, tracker burn schedules and the HUD clock. It is a mechanical port of the TypeScript
// engine that used to live in the web client (web/src/orbit).
//
// Minimal double-precision vector math on plain arrays. All orbit math runs in the game's
// world axes; cross products use the standard formula, so handedness only matters at render time.
package orbit

import "math"

// V3 is a 3-vector (metres, m/s, ... depending on use).
type V3 [3]float64

// Quat is a unit quaternion, x, y, z, w.
type Quat [4]float64

// finite reports whether x is neither infinite nor NaN (JavaScript isFinite).
func finite(x float64) bool { return !math.IsInf(x, 0) && !math.IsNaN(x) }

// truthy reports JavaScript truthiness of a number: false for 0 and NaN.
func truthy(x float64) bool { return x != 0 && !math.IsNaN(x) }

// jmax is JavaScript Math.max (NaN propagates even past +Inf).
func jmax(a, b float64) float64 {
	if math.IsNaN(a) || math.IsNaN(b) {
		return math.NaN()
	}
	return math.Max(a, b)
}

// jmin is JavaScript Math.min.
func jmin(a, b float64) float64 {
	if math.IsNaN(a) || math.IsNaN(b) {
		return math.NaN()
	}
	return math.Min(a, b)
}

// hypot3 is JavaScript Math.hypot(a, b, c) (V8's scaled, compensated summation).
func hypot3(a, b, c float64) float64 {
	a, b, c = math.Abs(a), math.Abs(b), math.Abs(c)
	if math.IsInf(a, 1) || math.IsInf(b, 1) || math.IsInf(c, 1) {
		return math.Inf(1)
	}
	if math.IsNaN(a) || math.IsNaN(b) || math.IsNaN(c) {
		return math.NaN()
	}
	m := math.Max(a, math.Max(b, c))
	if m == 0 {
		return 0
	}
	sum, comp := 0.0, 0.0
	for _, x := range [3]float64{a, b, c} {
		n := x / m
		summand := float64(n*n) - comp
		prelim := sum + summand
		comp = float64(prelim-sum) - summand
		sum = prelim
	}
	return math.Sqrt(sum) * m
}

// Add returns a + b.
func Add(a, b V3) V3 { return V3{a[0] + b[0], a[1] + b[1], a[2] + b[2]} }

// Sub returns a - b.
func Sub(a, b V3) V3 { return V3{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }

// Scale returns a * s.
func Scale(a V3, s float64) V3 { return V3{a[0] * s, a[1] * s, a[2] * s} }

// AddScaled returns a + b*s.
func AddScaled(a, b V3, s float64) V3 {
	return V3{a[0] + b[0]*s, a[1] + b[1]*s, a[2] + b[2]*s}
}

// Dot is the dot product.
func Dot(a, b V3) float64 { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }

// Cross is the cross product a x b.
func Cross(a, b V3) V3 {
	return V3{
		a[1]*b[2] - a[2]*b[1],
		a[2]*b[0] - a[0]*b[2],
		a[0]*b[1] - a[1]*b[0],
	}
}

// Len is the Euclidean length.
func Len(a V3) float64 { return hypot3(a[0], a[1], a[2]) }

// Len2 is the squared length.
func Len2(a V3) float64 { return Dot(a, a) }

// Norm returns the unit vector along a (the zero vector for a zero-length input).
func Norm(a V3) V3 {
	l := Len(a)
	if l > 0 {
		return Scale(a, 1/l)
	}
	return V3{0, 0, 0}
}

// Dist is |a - b|.
func Dist(a, b V3) float64 { return Len(Sub(a, b)) }

// Neg returns -a.
func Neg(a V3) V3 { return V3{-a[0], -a[1], -a[2]} }

// Lerp interpolates a + (b-a)*t.
func Lerp(a, b V3, t float64) V3 { return AddScaled(a, Sub(b, a), t) }

// AngleBetween is the unsigned angle between a and b (rad).
func AngleBetween(a, b V3) float64 { return math.Atan2(Len(Cross(a, b)), Dot(a, b)) }

// QRotate rotates v by the unit quaternion q (Unity convention: v' = q v q^-1).
func QRotate(q Quat, v V3) V3 {
	x, y, z, w := q[0], q[1], q[2], q[3]
	tx := 2 * (y*v[2] - z*v[1])
	ty := 2 * (z*v[0] - x*v[2])
	tz := 2 * (x*v[1] - y*v[0])
	return V3{
		v[0] + w*tx + (y*tz - z*ty),
		v[1] + w*ty + (z*tx - x*tz),
		v[2] + w*tz + (x*ty - y*tx),
	}
}

// QConj is the quaternion conjugate.
func QConj(q Quat) Quat { return Quat{-q[0], -q[1], -q[2], q[3]} }

// QInvRotate rotates v by the inverse of q.
func QInvRotate(q Quat, v V3) V3 { return QRotate(QConj(q), v) }

// RotateAbout rotates v about the unit axis k by angle (Rodrigues).
func RotateAbout(v, k V3, angle float64) V3 {
	c, s := math.Cos(angle), math.Sin(angle)
	return Add(Add(Scale(v, c), Scale(Cross(k, v), s)), Scale(k, Dot(k, v)*(1-c)))
}

// Wrap2Pi wraps an angle into [0, 2 pi).
func Wrap2Pi(a float64) float64 {
	t := math.Mod(a, 2*math.Pi)
	if t < 0 {
		return t + 2*math.Pi
	}
	return t
}

// WrapPi wraps an angle into [-pi, pi).
func WrapPi(a float64) float64 { return Wrap2Pi(a+math.Pi) - math.Pi }
