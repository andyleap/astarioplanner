package orbit

import "math"

// Celestial bodies on rails (circular orbits around their parent):
//   phi = 2*pi * (t_ticks mod P_ticks) / P_ticks
//   offset   = R  * (sin(phi) * X + cos(phi) * Z)
//   velocity = vT * (cos(phi) * X - sin(phi) * Z)
// X/Z are normalised here. The exact convention is auto-calibrated against live positions
// (see Calibrate) so a misread sign/axis cannot silently skew predictions.

// Body is a celestial body on rails.
type Body struct {
	Info        BodyInfo
	UID         uint64
	Name        string
	Parent      *Body
	Children    []*Body
	Mu          float64
	Radius      float64
	Soi         float64
	R           float64
	VT          float64
	PeriodTicks float64
	X, Z        V3
	Depth       int
}

type variant struct {
	name string
	// f returns [cx, cz, dcx, dcz]: offset = R(cx X + cz Z), vel = vT(dcx X + dcz Z)
	f func(phi float64) [4]float64
}

var variants = []variant{
	{"sinX+cosZ", func(p float64) [4]float64 { return [4]float64{math.Sin(p), math.Cos(p), math.Cos(p), -math.Sin(p)} }},
	{"cosX+sinZ", func(p float64) [4]float64 { return [4]float64{math.Cos(p), math.Sin(p), -math.Sin(p), math.Cos(p)} }},
	{"-sinX+cosZ", func(p float64) [4]float64 { return [4]float64{-math.Sin(p), math.Cos(p), -math.Cos(p), -math.Sin(p)} }},
	{"cosX-sinZ", func(p float64) [4]float64 { return [4]float64{math.Cos(p), -math.Sin(p), -math.Sin(p), -math.Cos(p)} }},
}

// Ephemeris is the solar system on rails.
type Ephemeris struct {
	// Bodies by uid; List holds them in System.Bodies order (use it wherever order matters).
	Bodies map[uint64]*Body
	List   []*Body
	Roots  []*Body
	G, Tps float64
	// Variant is the formula variant that matches the game (index into the variants).
	Variant int
	// CalibrationError is the RMS error (m) of the last calibration, per variant.
	CalibrationError []float64
	// rootPos holds world positions of root bodies (taken live).
	rootPos map[uint64]V3
}

// NewEphemeris builds the body tree of a system.
func NewEphemeris(sys System) *Ephemeris {
	e := &Ephemeris{
		Bodies:  map[uint64]*Body{},
		G:       sys.G,
		Tps:     sys.TicksPerSecond,
		rootPos: map[uint64]V3{},
	}
	for _, info := range sys.Bodies {
		soi := float64(info.SoiRadius)
		if !(soi > 0) {
			soi = math.Inf(1)
		}
		b := &Body{
			Info:        info,
			UID:         info.UID,
			Name:        info.Name,
			Mu:          sys.G * info.Mass,
			Radius:      info.Radius,
			Soi:         soi,
			R:           info.OrbitalRadius,
			VT:          info.OrbitalTrueSpeed,
			PeriodTicks: info.OrbitalPeriodTicks,
			X:           Norm(info.OrbitalX),
			Z:           Norm(info.OrbitalZ),
		}
		if old, ok := e.Bodies[info.UID]; ok { // Map.set keeps the original position
			for i, x := range e.List {
				if x == old {
					e.List[i] = b
				}
			}
		} else {
			e.List = append(e.List, b)
		}
		e.Bodies[info.UID] = b
	}
	for _, b := range e.List {
		var p *Body
		if b.Info.Parent != nil {
			p = e.Bodies[*b.Info.Parent]
		}
		if p != nil && p != b {
			b.Parent = p
			p.Children = append(p.Children, b)
		} else {
			e.Roots = append(e.Roots, b)
		}
	}
	var setDepth func(b *Body, d int)
	setDepth = func(b *Body, d int) {
		b.Depth = d
		for _, c := range b.Children {
			setDepth(c, d+1)
		}
	}
	for _, r := range e.Roots {
		setDepth(r, 0)
	}
	return e
}

// Get returns the body with this uid, or nil.
func (e *Ephemeris) Get(uid uint64) *Body { return e.Bodies[uid] }

// Local is the offset & velocity of body relative to its parent at game time t (s).
func (e *Ephemeris) Local(b *Body, t float64) State { return e.LocalVariant(b, t, e.Variant) }

// LocalVariant is Local with an explicit formula variant.
func (e *Ephemeris) LocalVariant(b *Body, t float64, vi int) State {
	if b.Parent == nil || !truthy(b.PeriodTicks) {
		return State{}
	}
	ticks := t * e.Tps
	P := b.PeriodTicks
	m := math.Mod(math.Mod(ticks, P)+P, P)
	phi := (2 * math.Pi * m) / P
	c := variants[vi].f(phi)
	return State{
		R: Add(Scale(b.X, b.R*c[0]), Scale(b.Z, b.R*c[1])),
		V: Add(Scale(b.X, b.VT*c[2]), Scale(b.Z, b.VT*c[3])),
	}
}

// World is the body's world position/velocity at time t (roots anchored at their live position).
func (e *Ephemeris) World(b *Body, t float64) State {
	if b.Parent == nil {
		return State{R: e.rootPos[b.UID]}
	}
	p := e.World(b.Parent, t)
	l := e.Local(b, t)
	return State{Add(p.R, l.R), Add(p.V, l.V)}
}

// Relative is the position/velocity of body a relative to body frame at time t.
func (e *Ephemeris) Relative(a, frame *Body, t float64) State {
	if a == frame {
		return State{}
	}
	if a.Parent == frame {
		return e.Local(a, t)
	}
	wa, wf := e.World(a, t), e.World(frame, t)
	return State{Sub(wa.R, wf.R), Sub(wa.V, wf.V)}
}

// IsDescendant reports whether b is anc or inside it.
func (e *Ephemeris) IsDescendant(b, anc *Body) bool {
	for x := b; x != nil; x = x.Parent {
		if x == anc {
			return true
		}
	}
	return false
}

// Calibrate picks the formula variant that best reproduces live body positions.
func (e *Ephemeris) Calibrate(tick *Tick) {
	live := map[uint64]V3{}
	for _, s := range tick.Bodies {
		live[s.UID] = s.Pos
	}
	for _, r := range e.Roots {
		if p, ok := live[r.UID]; ok {
			e.rootPos[r.UID] = p
		}
	}
	e.CalibrationError = make([]float64, len(variants))
	for vi := range variants {
		se, n := 0.0, 0
		for _, b := range e.List {
			if b.Parent == nil {
				continue
			}
			pb, ok1 := live[b.UID]
			pp, ok2 := live[b.Parent.UID]
			if !ok1 || !ok2 {
				continue
			}
			l := e.LocalVariant(b, tick.Seconds, vi).R
			d := Len(Sub(Sub(pb, pp), l))
			se += d * d
			n++
		}
		if n > 0 {
			e.CalibrationError[vi] = math.Sqrt(se / float64(n))
		}
	}
	best := 0
	for i, er := range e.CalibrationError {
		if er < e.CalibrationError[best] {
			best = i
		}
	}
	e.Variant = best
}

// VariantName names the active formula variant.
func (e *Ephemeris) VariantName() string { return variants[e.Variant].name }

// FrameAt is the deepest body whose SoI contains world point p at time t.
func (e *Ephemeris) FrameAt(p V3, t float64) *Body {
	var best *Body
	for _, b := range e.List {
		d := Len(Sub(p, e.World(b, t).R))
		if d < b.Soi && (best == nil || b.Depth > best.Depth) {
			best = b
		}
	}
	if best == nil && len(e.Roots) > 0 {
		return e.Roots[0]
	}
	return best
}
