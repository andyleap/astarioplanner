package orbit

import (
	"math"
	"sort"
)

// The flyable schedule of a tracked burn: tracker settings, the keys to hold (each at 100 %) and
// when each is released - taken from the predictor's simulation of exactly that key sequence -
// plus the HUD readings (longitude, v, Pe/Ap) at its start and end.

// BurnHold is one key to hold.
type BurnHold struct {
	Axis int
	Does string
	Dv   float64
	// Begin / Release are the game times this key is pressed / released (keys are flown one after another).
	Begin   float64
	Release float64
}

// Schedule is the flyable schedule of a tracked burn.
type Schedule struct {
	Node     *ManeuverNode
	Settings []TrackerSetting
	Start    float64
	End      float64
	// Holds are sorted by begin, then release time.
	Holds    []BurnHold
	Section  *Section
	HudStart *HudReading
	HudEnd   *HudReading
	Problem  string
}

// BurnSchedule works out the schedule of node n from the predicted trajectory (which may be nil).
// eph and tick (both optional) add the HUD readings.
func BurnSchedule(n *ManeuverNode, traj *Trajectory, f *CraftDetail, eph *Ephemeris, tick *Tick) *Schedule {
	var sec *Section
	if traj != nil {
		for _, s := range traj.Sections {
			if s.Node != nil && s.Node.ID == n.ID && s.Arc != nil {
				sec = s
				break
			}
		}
	}
	var need *V3 // orbit lock: the change it makes from its predicted start picks the attitude
	if sec != nil {
		need = sec.LockNeed
	}
	ins := trackerInstructions(n, need, f.Trackers, f.Thrust.Axes, MassOf(f))
	var start float64
	if sec != nil {
		start = sec.T0
	} else {
		d := 0.0
		if finite(ins.BurnTime) {
			d = ins.BurnTime / 2
		}
		start = n.T - d
	}
	releaseOf := func(h TrackerHold) float64 {
		if sec != nil && sec.Cutoffs != nil && h.Component >= 0 && h.Component < 3 && finite(sec.Cutoffs[h.Component]) {
			return sec.Cutoffs[h.Component]
		}
		if sec != nil && len(ins.Holds) == 1 {
			return sec.T1
		}
		F := thrustAt(f.Thrust.Axes, h.Axis)
		d := 0.0
		if F > 0 {
			d = (h.Dv * MassOf(f)) / F
		}
		return start + d
	}
	beginOf := func(h TrackerHold) float64 {
		if sec != nil {
			for _, s := range sec.Spans {
				if s.Comp == h.Component {
					return s.Start
				}
			}
		}
		return start
	}
	holds := make([]BurnHold, 0, len(ins.Holds))
	for _, h := range ins.Holds {
		holds = append(holds, BurnHold{Axis: h.Axis, Does: h.Does, Dv: h.Dv, Begin: beginOf(h), Release: releaseOf(h)})
	}
	sort.SliceStable(holds, func(i, j int) bool {
		d := holds[i].Begin - holds[j].Begin
		if !truthy(d) {
			d = holds[i].Release - holds[j].Release
		}
		return d < 0
	})
	var end float64
	switch {
	case len(holds) > 0:
		end = holds[len(holds)-1].Release
	case sec != nil:
		end = sec.T1
	default:
		end = start
	}
	out := &Schedule{Node: n, Settings: ins.Settings, Start: start, End: end, Holds: holds, Section: sec, Problem: ins.Problem}
	if sec != nil && traj != nil && eph != nil && tick != nil {
		i := -1
		for k, s := range traj.Sections {
			if s == sec {
				i = k
				break
			}
		}
		if i > 0 {
			before := traj.Sections[i-1]
			if before.Frame == sec.Frame {
				s0 := StateAt(before.Conic, sec.T0)
				out.HudStart = HudAt(eph, tick, sec.Frame, s0.R, s0.V, sec.T0)
			}
		}
		s1 := StateAt(sec.Conic, sec.T1)
		out.HudEnd = HudAt(eph, tick, sec.Frame, s1.R, s1.V, sec.T1)
	}
	return out
}

var _ = math.Inf
