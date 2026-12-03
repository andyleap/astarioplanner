package main

// Advancing a save to "now": the game autosaves while it runs, so between saves we assume time
// passes at 1× and move everything along its orbit. Each new autosave re-syncs (and corrects any
// time warp or pause since the last one).

import (
	"math"
	"time"
)

// keplerStep propagates a two-body state (r, v relative to a body of gravitational parameter mu)
// by dt seconds — universal-variable formulation (elliptic, parabolic and hyperbolic alike).
func keplerStep(r0, v0 V3, mu, dt float64) (V3, V3) {
	if dt == 0 || mu <= 0 {
		return r0, v0
	}
	rm := length(r0)
	vr := dot(r0, v0) / rm
	alpha := 2/rm - dot(v0, v0)/mu // 1/a
	sq := math.Sqrt(mu)
	// Stumpff functions
	C := func(z float64) float64 {
		switch {
		case z > 1e-8:
			return (1 - math.Cos(math.Sqrt(z))) / z
		case z < -1e-8:
			return (math.Cosh(math.Sqrt(-z)) - 1) / -z
		}
		return 0.5 - z/24
	}
	S := func(z float64) float64 {
		switch {
		case z > 1e-8:
			s := math.Sqrt(z)
			return (s - math.Sin(s)) / (s * s * s)
		case z < -1e-8:
			s := math.Sqrt(-z)
			return (math.Sinh(s) - s) / (s * s * s)
		}
		return 1.0/6 - z/120
	}
	x := sq * math.Abs(alpha) * dt // initial guess
	if alpha <= 1e-12 {
		x = sq * dt / rm
	}
	for i := 0; i < 60; i++ {
		z := alpha * x * x
		c, s := C(z), S(z)
		f := rm*vr/sq*x*x*c + (1-alpha*rm)*x*x*x*s + rm*x - sq*dt
		df := rm*vr/sq*x*(1-alpha*x*x*s) + (1-alpha*rm)*x*x*c + rm
		step := f / df
		x -= step
		if math.Abs(step) < 1e-9*math.Max(1, math.Abs(x)) {
			break
		}
	}
	z := alpha * x * x
	c, s := C(z), S(z)
	f := 1 - x*x/rm*c
	g := dt - x*x*x/sq*s
	r := add(scale(r0, f), scale(v0, g))
	rn := length(r)
	fd := sq / (rn * rm) * (alpha*x*x*x*s - x)
	gd := 1 - x*x/rn*c
	v := add(scale(r0, fd), scale(v0, gd))
	return r, v
}

// body motion: rails offset relative to the parent at time t (same formula/phase as the client)
func (st *state) railLocal(uid uint64, t float64) (V3, V3) {
	b, ok := st.bodies[uid]
	if !ok || b.Parent == nil || b.OrbitalPeriodTicks <= 0 {
		return V3{}, V3{}
	}
	P := b.OrbitalPeriodTicks
	ticks := t * tps
	m := math.Mod(math.Mod(ticks, P)+P, P)
	phi := 2 * math.Pi * m / P
	sn, cs := math.Sin(phi), math.Cos(phi)
	r := add(scale(b.OrbitalX, b.OrbitalRadius*sn), scale(b.OrbitalZ, b.OrbitalRadius*cs))
	v := add(scale(b.OrbitalX, b.OrbitalTrueSpeed*cs), scale(b.OrbitalZ, -b.OrbitalTrueSpeed*sn))
	return r, v
}

func (st *state) bodyWorld(uid uint64, t float64) (V3, V3) {
	b, ok := st.bodies[uid]
	if !ok {
		return V3{}, V3{}
	}
	if b.Parent == nil {
		return st.rootPos[uid], V3{}
	}
	pr, pv := st.bodyWorld(*b.Parent, t)
	lr, lv := st.railLocal(uid, t)
	return add(pr, lr), add(pv, lv)
}

// spin a saved body orientation forward: rotation(t) = spin(ω·dt) ⊗ rotation(t0)
func spinQuat(rot [4]float64, w V3, dt float64) [4]float64 {
	m := length(w)
	if m == 0 || dt == 0 {
		return rot
	}
	h := m * dt / 2
	s := math.Sin(h) / m
	return qmul([4]float64{w[0] * s, w[1] * s, w[2] * s, math.Cos(h)}, rot)
}

// tickAt: the save advanced to wall-clock time now (1× since the autosave was written).
func (st *state) tickAt(now time.Time) tickMsg {
	dt := now.Sub(st.savedAt).Seconds()
	if dt < 0 || st.savedAt.IsZero() {
		dt = 0
	}
	t := st.tick.Seconds + dt
	out := st.tick
	out.Seconds = t
	out.Ticks = st.tick.Ticks + int64(dt*tps)
	out.Bodies = make([]bodyState, len(st.tick.Bodies))
	for i, b := range st.tick.Bodies {
		p, _ := st.bodyWorld(b.UID, t)
		info := st.bodies[b.UID]
		out.Bodies[i] = bodyState{UID: b.UID, Pos: p, Rot: spinQuat(b.Rot, info.AngularSpin, dt)}
	}
	move := func(ref uint64, rel, vel V3) (V3, V3, V3, V3) {
		mu := gConst * st.bodies[ref].Mass
		r, v := keplerStep(rel, vel, mu, dt)
		bp, bv := st.bodyWorld(ref, t)
		return r, v, add(bp, r), add(bv, v)
	}
	out.Crafts = make([]craftSummary, len(st.tick.Crafts))
	for i, c := range st.tick.Crafts {
		cc := c
		if rel, ok := st.craftRel[c.UID]; ok {
			cc.RelPos, cc.RelVel, cc.Pos, cc.Vel = move(c.Ref, rel[0], rel[1])
		}
		out.Crafts[i] = cc
	}
	if st.tick.Focus != nil {
		f := *st.tick.Focus
		f.RelPos, f.Vel, f.Pos, f.absVel = move(f.Ref, st.tick.Focus.RelPos, st.tick.Focus.Vel)
		out.Focus = &f
	}
	return out
}
