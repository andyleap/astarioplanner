package orbit

import (
	"fmt"
	"math"
)

// The game's clock ("GMT-11 / 14:23" at the top of the HUD), reproduced from observed behaviour:
//   point and Sun direction are taken into the body's rotating frame (UnApply(body rotation));
//   longitude = atan2(-x, -z) (deg, wrapped to 0..360); zone = trunc(lon / 15), minus 24 above 12,
//   0 within 10 deg of a pole;  hours = zone - atan2(sun.x, sun.z) * 12/pi, wrapped to 0..24.
// So the hour field already includes the zone, and it jumps by an hour per 15 deg of longitude.
// Body rotation at time t: spin(w*dt) (x) rotation(t0) (verified against saved/live rotations).

func qmul(a, b Quat) Quat {
	ax, ay, az, aw := a[0], a[1], a[2], a[3]
	bx, by, bz, bw := b[0], b[1], b[2], b[3]
	return Quat{
		aw*bx + ax*bw + ay*bz - az*by,
		aw*by - ax*bz + ay*bw + az*bx,
		aw*bz + ax*by - ay*bx + az*bw,
		aw*bw - ax*bx - ay*by - az*bz,
	}
}

// BodyRotation is the body orientation at time t, from a known orientation at t0 and the spin
// vector (rad/s).
func BodyRotation(b *Body, rot0 Quat, t0, t float64) Quat {
	w := b.Info.AngularSpin
	m := Len(w)
	if !(m > 0) {
		return rot0
	}
	half := (m * (t - t0)) / 2
	s := math.Sin(half) / m
	return qmul(Quat{w[0] * s, w[1] * s, w[2] * s, math.Cos(half)}, rot0)
}

// ClockReading is the HUD clock / compass at a point.
type ClockReading struct {
	Zone    int
	Hours   int
	Minutes int
	// Label is as the HUD shows it, e.g. "GMT-11 14:23".
	Label string
	// Lat / Lon (deg) as the compass readout shows them ("-026.1°N", "035.7°E").
	Lat      float64
	Lon      float64
	LatLabel string
	LonLabel string
}

func rootOf(b *Body) *Body {
	x := b
	for x.Parent != nil {
		x = x.Parent
	}
	return x
}

// GameClock is the clock reading for a craft at position rel (relative to body, world axes) at
// game time t. tick supplies the bodies' orientation at its own time. Nil when the tick has no
// state for the body.
func GameClock(eph *Ephemeris, tick *Tick, body *Body, rel V3, t float64) *ClockReading {
	var st *BodyState
	for i := range tick.Bodies {
		if tick.Bodies[i].UID == body.UID {
			st = &tick.Bodies[i]
			break
		}
	}
	if st == nil {
		return nil
	}
	rot := BodyRotation(body, st.Rot, tick.Seconds, t)
	p := Norm(QInvRotate(rot, rel))
	star := rootOf(body)
	sunW := Sub(eph.World(star, t).R, eph.World(body, t).R)
	sun := QInvRotate(rot, sunW)
	lat := (math.Asin(jmax(-1, jmin(1, p[1]))) * 180) / math.Pi
	lon := (math.Atan2(-p[0], -p[2]) * 180) / math.Pi
	if lon < 0 {
		lon += 360
	}
	zone := 0.0
	if !(math.Abs(lat) > 80) {
		zone = math.Trunc(lon / 15)
	}
	if zone > 12 {
		zone -= 24
	}
	zone += 0 // no "-0"
	h := zone - (math.Atan2(sun[0], sun[2])*12)/math.Pi
	if h >= 24 {
		h -= 24
	}
	if h < 0 {
		h += 24
	}
	hours := math.Trunc(h)
	minutes := math.Trunc((h - hours) * 60)
	sign := "+"
	if zone < 0 {
		sign = "-"
	}
	z := fmt.Sprintf("%s%02d", sign, int(math.Abs(zone)))
	fmt3 := func(x float64) string {
		s := ""
		if x < 0 {
			s = "-"
		}
		return s + fmt.Sprintf("%05.1f", math.Abs(x))
	}
	return &ClockReading{
		Zone: int(zone), Hours: int(hours), Minutes: int(minutes),
		Label: fmt.Sprintf("GMT%s %02d:%02d", z, int(hours), int(minutes)),
		Lat:   lat, Lon: lon, LatLabel: fmt3(lat) + "°N", LonLabel: fmt3(lon) + "°E",
	}
}

// ClockAt is the clock reading along a predicted trajectory (position from the section covering t).
func ClockAt(eph *Ephemeris, tick *Tick, traj *Trajectory, t float64) *ClockReading {
	if traj == nil || len(traj.Sections) == 0 {
		return nil
	}
	var s *Section
	for _, x := range traj.Sections {
		if t >= x.T0 && t <= x.T1 {
			s = x
			break
		}
	}
	if s == nil {
		s = traj.Sections[len(traj.Sections)-1]
	}
	var r V3
	if len(s.Arc) > 1 { // inside a finite burn: interpolate along the integrated arc
		f := jmax(0, jmin(1, (t-s.T0)/jmax(1e-9, s.T1-s.T0))) * float64(len(s.Arc)-1)
		i := int(jmin(float64(len(s.Arc)-2), math.Floor(f)))
		r = Add(s.Arc[i], Scale(Sub(s.Arc[i+1], s.Arc[i]), f-float64(i)))
	} else {
		r = StateAt(s.Conic, t).R
	}
	return GameClock(eph, tick, s.Frame, r, t)
}

// HudReading is what the HUD shows at a point: compass/clock, speed (relative to the body) and
// apsides (km).
type HudReading struct {
	ClockReading
	Speed float64
	PeKm  float64
	ApKm  float64
}

// HudAt is the HUD reading for state (r, v) relative to body at time t.
func HudAt(eph *Ephemeris, tick *Tick, body *Body, r, v V3, t float64) *HudReading {
	c := GameClock(eph, tick, body, r, t)
	if c == nil {
		return nil
	}
	mu, rm, v2 := body.Mu, Len(r), v[0]*v[0]+v[1]*v[1]+v[2]*v[2]
	h := V3{r[1]*v[2] - r[2]*v[1], r[2]*v[0] - r[0]*v[2], r[0]*v[1] - r[1]*v[0]}
	p := (h[0]*h[0] + h[1]*h[1] + h[2]*h[2]) / mu
	energy := v2/2 - mu/rm
	e := math.Sqrt(jmax(0, 1+(2*energy*p)/mu))
	pe := p / (1 + e)
	ap := math.Inf(1)
	if e < 1 {
		ap = p / (1 - e)
	}
	return &HudReading{ClockReading: *c, Speed: math.Sqrt(v2), PeKm: (pe - body.Radius) / 1000, ApKm: (ap - body.Radius) / 1000}
}
