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
// predictable: +-prograde ("velocity" nodes). Two perpendicular trackers, one on (inverse) Prograde
// and one on (inverse) Zenith, lock the whole attitude to the orbital frame, so every thrust axis
// maps to +-prograde, +-radial or +-normal and any mix can be flown ("orbital" nodes). Which pair
// and which inversions is chosen per burn so the strongest engines face where the burn pushes.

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

// TrackerAttitude is one way to lock the attitude with two perpendicular trackers: Pro on
// Prograde, Zen on Zenith, each possibly inverted. Inverting or swapping trackers only relabels /
// negates the craft axes; the settled world frame (TrackerFrame) is the same.
type TrackerAttitude struct {
	Pro, Zen       TrackerBlock
	ProInv, ZenInv bool
}

// Axes are the craft axes pinned to [prograde, normal, radial] by this attitude.
func (a TrackerAttitude) Axes() [3]V3 {
	ePro, eRad := axisVec(a.Pro.Forward), axisVec(a.Zen.Forward)
	if a.ProInv {
		ePro = Neg(ePro)
	}
	if a.ZenInv {
		eRad = Neg(eRad)
	}
	return [3]V3{ePro, Cross(eRad, ePro), eRad}
}

// TrackerAttitudes lists every distinct attitude the trackers can hold (ordered perpendicular
// pairs x inversions), the plain first pair (no inversion) first; nil when there is no pair.
func TrackerAttitudes(trackers []TrackerBlock) []TrackerAttitude {
	var out []TrackerAttitude
	seen := map[[3]V3]bool{}
	for i, a := range trackers {
		for j, b := range trackers {
			if i == j || a.Forward>>1 == b.Forward>>1 {
				continue
			}
			for _, inv := range [4][2]bool{{false, false}, {true, false}, {false, true}, {true, true}} {
				att := TrackerAttitude{Pro: a, Zen: b, ProInv: inv[0], ZenInv: inv[1]}
				if e := att.Axes(); !seen[e] {
					seen[e] = true
					out = append(out, att)
				}
			}
		}
	}
	return out
}

// AttitudeAccel is the full-throttle acceleration along +- each orbital component in attitude att.
func AttitudeAccel(att TrackerAttitude, axes []AxisThrust, mass float64) AxisAccel {
	var out AxisAccel
	for k, v := range att.Axes() {
		out.Pos[k] = thrustAt(axes, VecAxis(v)) / mass
		out.Neg[k] = thrustAt(axes, VecAxis(Neg(v))) / mass
	}
	return out
}

// AttitudeAccels is AttitudeAccel for every attitude of TrackerAttitudes (same order).
func AttitudeAccels(trackers []TrackerBlock, axes []AxisThrust, mass float64) []AxisAccel {
	atts := TrackerAttitudes(trackers)
	out := make([]AxisAccel, len(atts))
	for i, a := range atts {
		out[i] = AttitudeAccel(a, axes, mass)
	}
	return out
}

// BestAttitude picks the attitude that flies dv ([prograde, normal, radial]) in the least
// full-throttle time (axes one after another); the first wins ties. -1 when none has thrust on
// every needed direction. Used both by the burn model and by the instructions, so they agree.
func BestAttitude(dv V3, opts []AxisAccel) int {
	best, bestT := -1, math.Inf(1)
	for i, o := range opts {
		T, ok := 0.0, true
		for k := 0; k < 3; k++ {
			d := dv[k]
			if math.Abs(d) <= 1e-9 {
				continue
			}
			a := o.Neg[k]
			if d >= 0 {
				a = o.Pos[k]
			}
			if !(a > 0) {
				ok = false
				break
			}
			T += math.Abs(d) / a
		}
		if ok && T < bestT*(1-1e-9) {
			best, bestT = i, T
		}
	}
	return best
}

var component = [3][2]string{{"prograde", "retrograde"}, {"normal", "anti-normal"}, {"radial out", "radial in"}}

// TrackerInstructions works out the tracker settings and keys for a tracker-flown node.
func TrackerInstructions(n *ManeuverNode, trackers []TrackerBlock, axes []AxisThrust, mass float64) Instructions {
	return trackerInstructions(n, nil, trackers, axes, mass)
}

// trackerInstructions is TrackerInstructions; need (optional) is, for an orbit lock, the change it
// must make at its start (Section.LockNeed), which picks the attitude.
func trackerInstructions(n *ManeuverNode, need *V3, trackers []TrackerBlock, axes []AxisThrust, mass float64) Instructions {
	none := func(problem string) Instructions {
		return Instructions{BurnTime: math.Inf(1), Problem: problem}
	}
	switch n.Track {
	case TrackCircularize:
		// the game's orbit lock: no keys; it fires the thrusters (never turns the ship) until
		// circular. The trackers set the attitude: the one where the slowest axis is quickest.
		dv := math.Abs(n.Dv[0])
		F := 0.0
		var settings []TrackerSetting
		if att, ok := lockAttitudeFor(n, need, trackers, axes); ok {
			acc := AttitudeAccel(att, axes, 1)
			F = acc.Pos[0]
			if n.Dv[0] < 0 {
				F = acc.Neg[0]
			}
			settings = attitudeSettings(att, trackers)
			if need != nil {
				// time of the slowest axis, as an equivalent thrust on dv
				T := 0.0
				for k := 0; k < 3; k++ {
					a := acc.Neg[k]
					if need[k] >= 0 {
						a = acc.Pos[k]
					}
					if math.Abs(need[k]) >= 0.1 && a > 0 {
						T = math.Max(T, math.Abs(need[k])/a)
					}
				}
				if T > 0 {
					F = dv / T
				}
			}
		} else if b := BestSingle(trackers, axes); b != nil && b.F > 0 {
			F = b.F
			settings = singleSettings(b, n.Dv[0] < 0, trackers)
		} else {
			for _, a := range axes {
				F = jmax(F, jmaxTruthy(availOrMax(a)))
			}
		}
		bt := math.Inf(1)
		if F > 0 {
			bt = (dv * mass) / F
		}
		return Instructions{Settings: settings, Holds: []TrackerHold{{Axis: -1, Does: "circularize", Dv: dv, Component: 0}}, BurnTime: bt}
	case TrackVelocity:
		b := BestSingle(trackers, axes)
		if b == nil {
			return none("No tracker block on this craft.")
		}
		retro := n.Dv[0] < 0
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
			Settings: singleSettings(b, retro, trackers),
			Holds:    []TrackerHold{{Axis: b.Axis, Does: does, Dv: dv, Component: 0}},
			BurnTime: bt,
		}
	case TrackOrbital:
		atts := TrackerAttitudes(trackers)
		if len(atts) == 0 {
			return none("Needs two trackers facing perpendicular directions.")
		}
		// no attitude has thrust everywhere: report the problem for the plain one
		p, ok := bestAttitudeFor(n.Dv, trackers, axes)
		if !ok {
			p = atts[0]
		}
		e := p.Axes()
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
			Settings: attitudeSettings(p, trackers),
			Holds:    holds,
			BurnTime: burnTime,
		}
	}
	return none("Not a tracker-flown node.")
}

// LockNeed is the change the orbit lock has to make at state (r, v): circular velocity minus
// velocity, in the [prograde, normal, radial] axes two trackers hold (TrackerFrame).
func LockNeed(r, v V3, mu float64) V3 {
	w, e := Sub(CircularVelocity(r, v, mu), v), TrackerFrame(r, v)
	return V3{Dot(w, e[0]), Dot(w, e[1]), Dot(w, e[2])}
}

// LockAttitude picks the attitude for an orbit lock that must make change need (LockNeed): the
// lock fires every axis at once and never turns the ship, so it takes as long as the slowest axis;
// the quickest wins (the first on ties). Components under 0.1 m/s (the lock's tolerance) don't
// count. -1 when no attitude has thrust on every needed direction.
func LockAttitude(need V3, opts []AxisAccel) int {
	best, bestT := -1, math.Inf(1)
	for i, o := range opts {
		T, ok := 0.0, true
		for k := 0; k < 3; k++ {
			d := need[k]
			if math.Abs(d) < 0.1 {
				continue
			}
			a := o.Neg[k]
			if d >= 0 {
				a = o.Pos[k]
			}
			if !(a > 0) {
				ok = false
				break
			}
			T = math.Max(T, math.Abs(d)/a)
		}
		if ok && T < bestT*(1-1e-9) {
			best, bestT = i, T
		}
	}
	return best
}

// lockAttitudeFor is the tracker attitude for an orbit lock: from the change it must make at its
// start (need, when the predicted state is known), else from its pro/retrograde delta-v.
func lockAttitudeFor(n *ManeuverNode, need *V3, trackers []TrackerBlock, axes []AxisThrust) (TrackerAttitude, bool) {
	if need != nil {
		atts := TrackerAttitudes(trackers)
		accs := make([]AxisAccel, len(atts))
		for i, a := range atts {
			accs[i] = AttitudeAccel(a, axes, 1)
		}
		if i := LockAttitude(*need, accs); i >= 0 {
			return atts[i], true
		}
	}
	return bestAttitudeFor(V3{n.Dv[0], 0, 0}, trackers, axes)
}

// bestAttitudeFor is the tracker attitude BestAttitude picks for dv; ok is false when there is no
// tracker pair or no attitude has thrust on every needed direction.
func bestAttitudeFor(dv V3, trackers []TrackerBlock, axes []AxisThrust) (TrackerAttitude, bool) {
	atts := TrackerAttitudes(trackers)
	accs := make([]AxisAccel, len(atts))
	for i, a := range atts {
		accs[i] = AttitudeAccel(a, axes, 1)
	}
	if i := BestAttitude(dv, accs); i >= 0 {
		return atts[i], true
	}
	return TrackerAttitude{}, false
}

// attitudeSettings are the tracker settings for attitude att; every other tracker is switched off
// (it may still be on from an earlier burn).
func attitudeSettings(att TrackerAttitude, trackers []TrackerBlock) []TrackerSetting {
	settings := []TrackerSetting{
		{Tracker: att.Pro, Mode: "Prograde", Invert: att.ProInv},
		{Tracker: att.Zen, Mode: "Zenith", Invert: att.ZenInv},
	}
	return appendOff(settings, trackers, att.Pro, att.Zen)
}

// singleSettings puts one tracker on (inverse) prograde so engine axis b.Axis pushes
// prograde (retro false) or retrograde; every other tracker is switched off.
func singleSettings(b *SingleTracker, retro bool, trackers []TrackerBlock) []TrackerSetting {
	// thrust along the facing -> tracker points the way we push; opposite -> it points away
	invert := retro == (b.Axis == b.T.Forward)
	return appendOff([]TrackerSetting{{Tracker: b.T, Mode: "Prograde", Invert: invert}}, trackers, b.T)
}

func appendOff(settings []TrackerSetting, trackers []TrackerBlock, used ...TrackerBlock) []TrackerSetting {
	for _, t := range trackers {
		on := false
		for _, u := range used {
			on = on || t == u
		}
		if !on {
			settings = append(settings, TrackerSetting{Tracker: t, Mode: "Off"})
		}
	}
	return settings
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

// OrbitalAxisAccel is, for a two-tracker craft, the best full-throttle acceleration along +- each
// orbital component over all tracker attitudes (an envelope: one burn flies one attitude, see
// BestAttitude); nil when there is no tracker pair or no mass.
func OrbitalAxisAccel(trackers []TrackerBlock, axes []AxisThrust, mass float64) *AxisAccel {
	if !(mass > 0) {
		return nil
	}
	accs := AttitudeAccels(trackers, axes, mass)
	if len(accs) == 0 {
		return nil
	}
	var out AxisAccel
	for _, a := range accs {
		for k := 0; k < 3; k++ {
			out.Pos[k] = math.Max(out.Pos[k], a.Pos[k])
			out.Neg[k] = math.Max(out.Neg[k], a.Neg[k])
		}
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
