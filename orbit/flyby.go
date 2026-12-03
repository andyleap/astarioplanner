package orbit

import (
	"fmt"
	"math"
)

// Fly-bys: a planned path may pass through the SoI of a body it isn't going to (a moon on the way
// out, say). That can be a useful gravity assist, but the optimizers only scored the target, so they
// happily skimmed a moon's surface (or hit it). Each pass now has to keep FlybyClearance.

// FlybyClearance is the lowest altitude a path may pass a body it only flies by: 10 km or a quarter
// of the radius, but at most 30% of the way out to the SoI edge (small moons).
func FlybyClearance(b *Body) float64 {
	c := jmax(10000, 0.25*b.Radius)
	if b.Soi > b.Radius {
		c = jmin(c, 0.3*(b.Soi-b.Radius))
	}
	return c
}

// Flyby is the closest pass of a trajectory through one fly-by body's SoI.
type Flyby struct {
	Body   *Body
	T      float64 // game time at closest approach (section start/end when the periapsis isn't in it)
	Alt    float64 // altitude above the surface at closest approach (m); negative = impact
	Impact bool
}

// sectionLow is the lowest radius on a section, and when.
func sectionLow(s *Section) (float64, float64) {
	if len(s.Arc) > 0 {
		lo, t := math.Inf(1), s.T0
		for i, p := range s.Arc {
			if r := Len(p); r < lo {
				lo, t = r, s.T0+(s.T1-s.T0)*float64(i)/math.Max(1, float64(len(s.Arc)-1))
			}
		}
		return lo, t
	}
	c := s.Conic
	r0, r1 := Len(StateAt(c, s.T0).R), Len(StateAt(c, s.T1).R)
	lo, t := r0, s.T0
	if r1 < lo {
		lo, t = r1, s.T1
	}
	tp := c.Tp // a periapsis time
	if c.E < 1 && c.N > 0 {
		P := 2 * math.Pi / c.N
		tp = c.Tp + math.Ceil((s.T0-c.Tp)/P)*P // first periapsis at or after T0
	}
	if tp >= s.T0 && tp <= s.T1 {
		if pe := Periapsis(c); pe < lo {
			lo, t = pe, tp
		}
	}
	return lo, t
}

// isAncestorOrSelf: is a on b's parent chain (or b itself)?
func isAncestorOrSelf(a, b *Body) bool {
	for x := b; x != nil; x = x.Parent {
		if x == a {
			return true
		}
	}
	return false
}

// Flybys lists the closest pass on each body the trajectory flies by before reaching the target: every
// SoI it enters that is not the target, not the departure frame, and not a parent of either.
func Flybys(traj *Trajectory, from, target *Body) []Flyby {
	if traj == nil {
		return nil
	}
	var out []Flyby
	idx := map[*Body]int{}
	for _, s := range traj.Sections {
		b := s.Frame
		if b != nil && b == target {
			break // only what happens on the way there
		}
		if b == nil || b == target || isAncestorOrSelf(b, from) || (target != nil && isAncestorOrSelf(b, target)) {
			continue
		}
		r, t := sectionLow(s)
		f := Flyby{Body: b, T: t, Alt: r - b.Radius, Impact: s.End == EndImpact || r < b.Radius}
		if i, ok := idx[b]; ok {
			if f.Alt < out[i].Alt || f.Impact {
				out[i] = f
			}
			continue
		}
		idx[b] = len(out)
		out = append(out, f)
	}
	return out
}

// flybyShortfall is the worst fly-by's shortfall below its clearance, as a fraction of the clearance:
// 0 = every pass clear, 1 = grazing the surface, 2 = impact (capped).
func flybyShortfall(traj *Trajectory, from, target *Body) float64 {
	worst := 0.0
	for _, f := range Flybys(traj, from, target) {
		c := FlybyClearance(f.Body)
		x := (c - f.Alt) / c
		if f.Impact {
			x = 2
		}
		worst = jmax(worst, jmin(x, 2))
	}
	return worst
}

// flybyNotes describes the fly-bys on the final path.
func flybyNotes(plan *TransferPlan, traj *Trajectory, from, target *Body) {
	for _, f := range Flybys(traj, from, target) {
		c := FlybyClearance(f.Body)
		switch {
		case f.Impact:
			plan.Notes = append(plan.Notes, fmt.Sprintf("Warning: the path hits %s on the way (couldn't find one that clears it).", f.Body.Name))
		case f.Alt < c:
			plan.Notes = append(plan.Notes, fmt.Sprintf("Warning: flies by %s only %s km up (wanted ≥ %s km): small errors change this a lot.", f.Body.Name, toFixed(f.Alt/1000, 1), toFixed(c/1000, 0)))
		default:
			plan.Notes = append(plan.Notes, fmt.Sprintf("Flies by %s at %s km (gravity assist).", f.Body.Name, toFixed(f.Alt/1000, 0)))
		}
	}
}
