package orbit

import (
	"fmt"
	"math"
	"strconv"
	"strings"
)

// How to fly a planned node with the game's tracker blocks.
//
// A tracker turns the ship so its facing points along Prograde / Zenith (or their inverse) relative
// to the SoI body. One tracker fixes one axis (roll is free), so only thrust along that axis is
// predictable: +-prograde ("velocity" nodes). Two perpendicular trackers, one on Prograde and one on
// Zenith, lock the whole attitude to the orbital frame, so every thrust axis maps to +-prograde,
// +-radial or +-normal and any mix can be flown ("orbital" nodes).

func opp(k int) int { return k ^ 1 }

func axisVec(k int) V3 {
	var v V3
	if k&1 == 1 {
		v[k>>1] = -1
	} else {
		v[k>>1] = 1
	}
	return v
}

// TrackerSetting is one tracker block's setting.
type TrackerSetting struct {
	Tracker TrackerBlock
	// Mode is "Prograde" or "Zenith".
	Mode   string
	Invert bool
}

// TrackerHold is a key to hold at 100 %.
type TrackerHold struct {
	// Axis is the craft axis (-1 = orbit lock).
	Axis int
	// Does is what it does in orbit.
	Does string
	// Dv is the delta-v it delivers.
	Dv        float64
	Component int
}

// Instructions says how to fly a node with the trackers.
type Instructions struct {
	Settings []TrackerSetting
	// Holds are the keys to hold, all at 100 %.
	Holds []TrackerHold
	// BurnTime is the estimated burn time (s) when no simulated burn is available.
	BurnTime float64
	Problem  string
}

// SingleTracker is a tracker plus an engine axis parallel to its facing.
type SingleTracker struct {
	T    TrackerBlock
	Axis int
	F    float64
}

// BestSingle is the best single tracker + engine axis (parallel to the tracker's facing) for
// +-prograde burns; nil when there are no trackers.
func BestSingle(trackers []TrackerBlock, axes []AxisThrust) *SingleTracker {
	var best *SingleTracker
	for _, t := range trackers {
		for _, a := range [2]int{t.Forward, opp(t.Forward)} {
			F := thrustAt(axes, a)
			if best == nil || F > best.F {
				best = &SingleTracker{T: t, Axis: a, F: F}
			}
		}
	}
	return best
}

// TrackerPair is a perpendicular tracker pair: Pro on Prograde, Zen on Zenith.
type TrackerPair struct{ Pro, Zen TrackerBlock }

// BestPair finds a perpendicular tracker pair; nil when there is none.
func BestPair(trackers []TrackerBlock) *TrackerPair {
	for i, a := range trackers {
		for j, b := range trackers {
			if i != j && a.Forward>>1 != b.Forward>>1 {
				return &TrackerPair{Pro: a, Zen: b}
			}
		}
	}
	return nil
}

var component = [3][2]string{{"prograde", "retrograde"}, {"normal", "anti-normal"}, {"radial out", "radial in"}}

// TrackerInstructions works out the tracker settings and keys for a tracker-flown node.
func TrackerInstructions(n *ManeuverNode, trackers []TrackerBlock, axes []AxisThrust, mass float64) Instructions {
	none := func(problem string) Instructions {
		return Instructions{BurnTime: math.Inf(1), Problem: problem}
	}
	switch n.Track {
	case TrackCircularize:
		// the game's orbit lock: no trackers or keys; it thrusts on every axis until circular
		dv := math.Abs(n.Dv[0])
		F := 0.0
		for _, a := range axes {
			F = jmax(F, jmaxTruthy(availOrMax(a)))
		}
		bt := math.Inf(1)
		if F > 0 {
			bt = (dv * mass) / F
		}
		return Instructions{Holds: []TrackerHold{{Axis: -1, Does: "circularize", Dv: dv, Component: 0}}, BurnTime: bt}
	case TrackVelocity:
		b := BestSingle(trackers, axes)
		if b == nil {
			return none("No tracker block on this craft.")
		}
		retro, alongFacing := n.Dv[0] < 0, b.Axis == b.T.Forward
		// thrust along the facing -> tracker points the way we push; opposite -> it points away
		invert := retro == alongFacing
		dv := math.Abs(n.Dv[0])
		does := "prograde"
		if retro {
			does = "retrograde"
		}
		bt := math.Inf(1)
		if b.F > 0 {
			bt = (dv * mass) / b.F
		}
		return Instructions{
			Settings: []TrackerSetting{{Tracker: b.T, Mode: "Prograde", Invert: invert}},
			Holds:    []TrackerHold{{Axis: b.Axis, Does: does, Dv: dv, Component: 0}},
			BurnTime: bt,
		}
	case TrackOrbital:
		p := BestPair(trackers)
		if p == nil {
			return none("Needs two trackers facing perpendicular directions.")
		}
		e := OrbitalAxes(*p)
		holds := []TrackerHold{}
		burnTime := 0.0
		for k := 0; k < 3; k++ {
			d := n.Dv[k]
			if math.Abs(d) < 0.05 {
				continue
			}
			v := e[k]
			if d < 0 {
				v = V3{-v[0], -v[1], -v[2]}
			}
			axis := VecAxis(v)
			F := thrustAt(axes, axis)
			ci := 1
			if d >= 0 {
				ci = 0
			}
			if !(F > 0) {
				return none(fmt.Sprintf("No thrust on %s for the %s part.", AxisNames[axis], component[k][ci]))
			}
			holds = append(holds, TrackerHold{Axis: axis, Does: component[k][ci], Dv: math.Abs(d), Component: k})
			burnTime = jmax(burnTime, (math.Abs(d)*mass)/F)
		}
		return Instructions{
			Settings: []TrackerSetting{
				{Tracker: p.Pro, Mode: "Prograde", Invert: false},
				{Tracker: p.Zen, Mode: "Zenith", Invert: false},
			},
			Holds:    holds,
			BurnTime: burnTime,
		}
	}
	return none("Not a tracker-flown node.")
}

// jmaxTruthy is JavaScript `x || 0`.
func jmaxTruthy(x float64) float64 {
	if truthy(x) {
		return x
	}
	return 0
}

// VecAxis is the axis index whose unit vector equals v (v must be +-a craft axis).
func VecAxis(v V3) int {
	k := 0
	for i := 0; i < 3; i++ {
		if math.Abs(v[i]) > math.Abs(v[k]) {
			k = i
		}
	}
	if v[k] < 0 {
		return k*2 + 1
	}
	return k * 2
}

// OrbitalAxes are the craft axes pinned to [prograde, normal, radial] by a prograde + zenith
// tracker pair.
func OrbitalAxes(pair TrackerPair) [3]V3 {
	ePro, eRad := axisVec(pair.Pro.Forward), axisVec(pair.Zen.Forward)
	return [3]V3{ePro, Cross(eRad, ePro), eRad}
}

// OrbitalAxisAccel is the full-throttle acceleration along +- each orbital component for a
// two-tracker craft; nil when there is no tracker pair or no mass.
func OrbitalAxisAccel(trackers []TrackerBlock, axes []AxisThrust, mass float64) *AxisAccel {
	pair := BestPair(trackers)
	if pair == nil || !(mass > 0) {
		return nil
	}
	e := OrbitalAxes(*pair)
	var out AxisAccel
	for k, v := range e {
		out.Pos[k] = thrustAt(axes, VecAxis(v)) / mass
		out.Neg[k] = thrustAt(axes, VecAxis(Neg(v))) / mass
	}
	return &out
}

// AxisWords are cockpit-frame names for the six axes (AxisNames order: +X -X +Y -Y +Z -Z).
var AxisWords = [6]string{"right", "left", "up", "down", "forward", "back"}

// TrackerName is "forward tracker", "up tracker" ... (position added when two trackers face the same way).
func TrackerName(t TrackerBlock, all []TrackerBlock) string {
	name := AxisWords[t.Forward] + " tracker"
	same := 0
	for _, x := range all {
		if x.Forward == t.Forward {
			same++
		}
	}
	if same > 1 {
		parts := make([]string, 3)
		for i, p := range t.Pos {
			parts[i] = strconv.FormatFloat(p, 'f', -1, 64)
		}
		return fmt.Sprintf("%s at (%s)", name, strings.Join(parts, ", "))
	}
	return name
}

// ThrustName is "forward thrust (+Z)": the key that pushes the craft along that axis (-1: the orbit lock).
func ThrustName(axis int) string {
	if axis < 0 {
		return "Orbit lock (circularize assist)"
	}
	return fmt.Sprintf("%s thrust (%s)", AxisWords[axis], AxisNames[axis])
}

// KeyWord is the short upper-case label for a timeline block: FORWARD, UP... or ORBIT LOCK.
func KeyWord(axis int) string {
	if axis < 0 {
		return "ORBIT LOCK"
	}
	return strings.ToUpper(AxisWords[axis])
}
