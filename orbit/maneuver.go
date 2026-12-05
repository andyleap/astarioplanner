package orbit

import (
	"math"
	"sync/atomic"
)

// Maneuver nodes in the orbital frame: prograde (v), normal (r x v), radial-out (v x n).

// Track kinds: how a node is flown with the game's tracker blocks, so the thrust direction follows
// the orbit during the burn instead of staying fixed in space.
const (
	// TrackNone is an untracked (hand-flown / fixed direction) node.
	TrackNone = ""
	// TrackVelocity: one tracker on (inverse) prograde; thrust +-velocity, magnitude dv[0] (+ = prograde).
	TrackVelocity = "velocity"
	// TrackRadial: one tracker on (inverse) zenith; thrust +-position, magnitude dv[2] (+ = zenith).
	TrackRadial = "radial"
	// TrackOrbital: two perpendicular trackers (one on (inverse) prograde, one on (inverse) zenith)
	// lock the attitude to the orbital frame; any [prograde, normal, radial] mix, held in that
	// frame. Which trackers / inversions is picked per burn for the strongest engines (BestAttitude).
	TrackOrbital = "orbital"
	// TrackCircularize: flown with the game's orbit-lock assist; it thrusts (all axes) toward
	// circular velocity at the current radius until the orbit is circular. dv[0] is the planned
	// estimate. The trackers still set the attitude: they point the strongest engine along it.
	TrackCircularize = "circularize"
	// TrackHold: vector aim holds the attitude so the thrust stays at a fixed [prograde, normal,
	// radial] direction (the true orbital frame, re-aimed continuously); magnitude |dv|.
	TrackHold = "hold"
)

// ManeuverNode is a planned burn.
type ManeuverNode struct {
	ID int
	// T is the game time of the burn centre (impulsive equivalent), seconds.
	T float64
	// Dv is [prograde, normal, radial] m/s.
	Dv V3
	// Burn is the finite-burn model; when non-nil the predictor integrates the burn instead of an impulse.
	Burn *BurnModel
	// Track is one of the Track* constants ("" = none).
	Track string
	// Circular: this node circularizes the orbit (capture / final circularize / Circularize buttons).
	Circular bool
	// Kinds are the thruster kinds this burn fires (nil = the plan's default set). Mixed-propulsion
	// plans use the main engines near planets and the low-thrust kinds for the cruise.
	Kinds []string
	// FixedDir, when set, is the world thrust direction of an untracked finite burn (a burn carried
	// over an SoI boundary keeps the direction it started with).
	FixedDir *V3
	// StopAtEntry: the burn ends when the craft enters another body's SoI (an ion cruise burn is cut
	// there rather than carried on in the new frame, where the trackers would follow that body).
	StopAtEntry bool
	// AimRel, when set, is the body a tracked burn is aimed relative to while flown in its parent's
	// SoI: a capture burn that starts before entering the target's SoI brakes against the velocity
	// relative to the target, not the parent. Inside AimRel's own SoI it changes nothing.
	AimRel *Body
}

// BurnModel is a finite-burn model.
type BurnModel struct {
	// Accel is the thrust acceleration at burn start, F / m0 (m/s^2).
	Accel float64
	// Ve is the effective exhaust velocity (m/s); Infinity = no mass loss (ion), NaN = unknown (treated as infinite).
	Ve float64
	// Axes (two-tracker flight): full-throttle acceleration (at burn start) available along +/- of
	// each orbital-frame component [prograde, normal, radial]. The axes are flown one after another
	// (largest component first), each held at 100 % until it has delivered its share of the delta-v.
	// With Attitudes set, Axes is the envelope (best per direction over all attitudes).
	Axes *AxisAccel
	// Attitudes (two-tracker flight, optional): the accelerations of every tracker attitude the
	// craft can hold. Each node flies the one BestAttitude picks for its delta-v (see NodeAxes).
	Attitudes []AxisAccel
}

// NodeAxes is the per-component acceleration node n is flown with (two-tracker flight): the
// attitude BestAttitude picks for its delta-v when the model lists attitudes, else Burn.Axes.
func NodeAxes(n *ManeuverNode) *AxisAccel {
	if n.Burn == nil {
		return nil
	}
	if len(n.Burn.Attitudes) > 0 {
		if i := BestAttitude(n.Dv, n.Burn.Attitudes); i >= 0 {
			a := n.Burn.Attitudes[i]
			return &a
		}
	}
	return n.Burn.Axes
}

// lockModel is the burn model an orbit-lock (circularize) node is flown with: with tracker
// attitudes, the trackers hold the attitude LockAttitude picks for need (the change at the lock's
// start; nil when unknown: then the one for its pro/retrograde delta-v), so the thrust is that
// attitude's, not the envelope's. ax (nil without attitudes) is that attitude's per-component
// thrust: the lock fires those axes, it doesn't turn the ship.
func lockModel(n *ManeuverNode, need *V3) (m BurnModel, ax *AxisAccel) {
	m = *n.Burn
	if len(m.Attitudes) > 0 {
		if need != nil {
			if i := LockAttitude(*need, m.Attitudes); i >= 0 {
				a := m.Attitudes[i]
				ax = &a
			}
		}
		if ax == nil {
			ax = NodeAxes(n)
		}
		if ax != nil {
			a := ax.Pos[0]
			if n.Dv[0] < 0 {
				a = ax.Neg[0]
			}
			if a > 0 {
				m.Accel = a
			}
		}
	}
	return m, ax
}

// AxisAccel is the acceleration along +/- each orbital-frame component.
type AxisAccel struct{ Pos, Neg V3 }

// CircularVelocity is the circular-orbit velocity at r, in the plane of (r, v), along the motion.
func CircularVelocity(r, v V3, mu float64) V3 {
	h := Cross(r, v)
	return Scale(Norm(Cross(h, r)), math.Sqrt(mu/Len(r)))
}

// TrackerFrame is the attitude frame two trackers (one on Prograde, one on Zenith) settle into.
// Each tracker asks for LookRotation(its direction, its block's current up) and CommandSystem sums
// the providers' Z and Y axes, so on a non-circular orbit (flight-path angle gamma) the ship sits
// halfway: the "prograde" axis bisects prograde and the local horizontal, the "zenith" axis
// bisects zenith and the radial direction square to velocity (both gamma/2 off). The normal axis is
// exact. Returns [prograde-ish, normal, zenith-ish] unit vectors.
func TrackerFrame(r, v V3) [3]V3 {
	zen, pro, nrm := Norm(r), Norm(v), Norm(Cross(r, v))
	rad := Cross(pro, nrm)         // in-plane, square to velocity
	horiz := Norm(Cross(nrm, zen)) // local horizontal, along the motion
	return [3]V3{Norm(Add(pro, horiz)), nrm, Norm(Add(zen, rad))}
}

// FlightPathAngle is how far velocity is tilted above the local horizontal (rad).
func FlightPathAngle(r, v V3) float64 {
	return math.Asin(jmax(-1, jmin(1, (r[0]*v[0]+r[1]*v[1]+r[2]*v[2])/(Len(r)*Len(v)))))
}

// TrackedDv is the signed delta-v of a tracked node along its tracked direction (magnitude for
// "orbital" and "circularize").
func TrackedDv(n *ManeuverNode) float64 {
	switch n.Track {
	case TrackRadial:
		return n.Dv[2]
	case TrackOrbital, TrackCircularize, TrackHold:
		return Len(n.Dv)
	}
	return n.Dv[0]
}

// TrackDir is the unit thrust direction of a tracked burn at state (r, v), including the node's sign.
func TrackDir(n *ManeuverNode, r, v V3) V3 {
	if n.Track == TrackHold {
		return Norm(DvToWorld(r, v, n.Dv))
	}
	if n.Track == TrackOrbital {
		f := TrackerFrame(r, v)
		return Norm(Add(Add(Scale(f[0], n.Dv[0]), Scale(f[1], n.Dv[1])), Scale(f[2], n.Dv[2])))
	}
	var base V3
	if n.Track == TrackRadial {
		base = Norm(r)
	} else {
		base = Norm(v)
	}
	s := 1.0
	if TrackedDv(n) < 0 {
		s = -1
	}
	return Scale(base, s)
}

// AxisGap is the pause between the axes of a two-tracker burn (s): release one key, wait, press the next.
const AxisGap = 1

// AxisTimes is the per-component full-throttle burn time for a two-tracker node (s), ignoring
// cross mass loss. ok is false when the node has no two-tracker model.
func AxisTimes(n *ManeuverNode) (V3, bool) {
	if n.Burn == nil || n.Burn.Axes == nil || n.Track != TrackOrbital {
		return V3{}, false
	}
	ax := NodeAxes(n)
	var out V3
	for k := 0; k < 3; k++ {
		d := n.Dv[k]
		if math.Abs(d) < 1e-9 {
			out[k] = 0
			continue
		}
		a := ax.Neg[k]
		if d >= 0 {
			a = ax.Pos[k]
		}
		out[k] = BurnTiming(math.Abs(d), BurnModel{Accel: a, Ve: n.Burn.Ve}).Duration
	}
	return out, true
}

// Timing is a rocket-equation burn duration and the time at which half the delta-v is delivered.
type Timing struct{ Duration, Half float64 }

// BurnTiming is the rocket-equation burn timing: total duration and the time at which half the
// delta-v is delivered (so the burn is centred on the node in delta-v, not in time).
func BurnTiming(dv float64, b BurnModel) Timing {
	a := b.Accel
	if !(a > 0) {
		return Timing{math.Inf(1), math.Inf(1)}
	}
	ve := math.Inf(1)
	if finite(b.Ve) && b.Ve > 0 {
		ve = b.Ve
	}
	if !finite(ve) {
		return Timing{dv / a, dv / (2 * a)}
	}
	k := ve / a // m0*ve/F
	return Timing{k * (1 - math.Exp(-dv/ve)), k * (1 - math.Exp(-dv/(2*ve)))}
}

// BurnStart is when the (finite) burn for a node starts.
func BurnStart(n *ManeuverNode) float64 {
	if n.Burn == nil {
		return n.T
	}
	if at, ok := AxisTimes(n); ok {
		used := 0
		for _, x := range at {
			if x > 0 {
				used++
			}
		}
		// one axis after another, centred
		return n.T - (at[0]+at[1]+at[2]+jmax(0, float64(used-1))*AxisGap)/2
	}
	if n.Track == TrackCircularize {
		m, _ := lockModel(n, nil)
		return n.T - BurnTiming(Len(n.Dv), m).Half
	}
	return n.T - BurnTiming(Len(n.Dv), *n.Burn).Half
}

// Frame is an orbital frame: prograde, normal, radial-out unit vectors.
type Frame struct{ Pro, Nrm, Rad V3 }

// OrbitalFrame is the orbital frame at state (r, v).
func OrbitalFrame(r, v V3) Frame {
	pro := Norm(v)
	nrm := Norm(Cross(r, v))
	rad := Norm(Cross(pro, nrm))
	return Frame{pro, nrm, rad}
}

// DvToWorld converts a [prograde, normal, radial] delta-v into world axes.
func DvToWorld(r, v, dv V3) V3 {
	f := OrbitalFrame(r, v)
	return Add(Add(Scale(f.Pro, dv[0]), Scale(f.Nrm, dv[1])), Scale(f.Rad, dv[2]))
}

// WorldToDv converts a world-axes delta-v into [prograde, normal, radial].
func WorldToDv(r, v, w V3) V3 {
	f := OrbitalFrame(r, v)
	return V3{Dot(w, f.Pro), Dot(w, f.Nrm), Dot(w, f.Rad)}
}

// ApplyNode is the velocity after an impulsive node.
func ApplyNode(r, v, dv V3) V3 { return Add(v, DvToWorld(r, v, dv)) }

var nextID atomic.Int64

func init() { nextID.Store(1) }

// NewNode makes an impulsive node with a fresh id.
func NewNode(t float64, dv V3) *ManeuverNode {
	return &ManeuverNode{ID: int(nextID.Add(1) - 1), T: t, Dv: dv}
}

// DvMag is |dv| of a node.
func DvMag(n *ManeuverNode) float64 { return Len(n.Dv) }
