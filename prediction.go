package main

// The prediction message: the patched-conic path as polylines the page can draw (the old
// scene.buildTrajectory / buildShipApproach / buildClosestApproach, minus the drawing).

import (
	"math"

	"github.com/andyleap/astarioplanner/orbit"
)

const (
	conicPoints   = 256  // samples per conic section
	maxArcPoints  = 1024 // finite-burn arcs are thinned beyond this
	shipOrbitPts  = 256
	sectionTolEps = 1e-6
)

func polyline(pts []orbit.V3) []P3 {
	if len(pts) > maxArcPoints {
		thin := make([]orbit.V3, 0, maxArcPoints+1)
		for i := 0; i < maxArcPoints; i++ {
			thin = append(thin, pts[i*(len(pts)-1)/(maxArcPoints-1)])
		}
		pts = thin
	}
	out := make([]P3, len(pts))
	for i, p := range pts {
		out[i] = p3r(p)
	}
	return out
}

// sectionPoints is the polyline of one section, relative to its frame.
func sectionPoints(sec *orbit.Section) []P3 {
	if sec.Arc != nil {
		return polyline(sec.Arc)
	}
	c := sec.Conic
	nu0, nu1 := orbit.TrueAt(c, sec.T0), orbit.TrueAt(c, sec.T1)
	if c.E < 1 {
		if sec.T1-sec.T0 >= c.Period*0.999 {
			nu1 = nu0 + 2*math.Pi
		} else {
			for nu1 <= nu0 {
				nu1 += 2 * math.Pi
			}
		}
	} else {
		lim := orbit.TrueLimit(c) - 1e-3
		nu1 = math.Min(nu1, lim)
		nu0 = math.Max(nu0, -lim)
	}
	return polyline(orbit.SampleConic(c, nu0, nu1, conicPoints))
}

func (s *session) buildPrediction() predictionMsg {
	m := predictionMsg{Type: "prediction", Anchors: []anchorMsg{}, Sections: []sectionMsg{}, Events: []eventMsg{},
		Arrows: []arrowMsg{}, Links: []linkMsg{}}
	traj, eph := s.pred, s.eph
	if traj == nil || eph == nil || len(traj.Sections) == 0 {
		return m
	}
	m.T0 = F(s.predT0)
	secs := traj.Sections

	// consecutive sections in one frame are one visit: they share an anchor (the first one's start)
	runStart := make([]int, len(secs))
	for i, sec := range secs {
		if i > 0 && secs[i-1].Frame == sec.Frame {
			runStart[i] = runStart[i-1]
		} else {
			runStart[i] = i
		}
	}
	anchorIdx := map[float64]int{}
	anchorOf := func(i int) int {
		t := secs[runStart[i]].T0
		if k, ok := anchorIdx[t]; ok {
			return k
		}
		a := anchorMsg{T: F(t), Bodies: map[uint64]P3{}}
		for _, b := range eph.List {
			a.Bodies[b.UID] = p3r(eph.World(b, t).R)
		}
		m.Anchors = append(m.Anchors, a)
		anchorIdx[t] = len(m.Anchors) - 1
		return len(m.Anchors) - 1
	}

	planned := false
	for i, sec := range secs {
		if sec.Node != nil {
			planned = true
		}
		sm := sectionMsg{Frame: sec.Frame.UID, Anchor: anchorOf(i), T0: F(sec.T0), T1: F(sec.T1), Points: sectionPoints(sec),
			Burn: sec.Arc != nil, Planned: planned, FirstInFrame: runStart[i] == i}
		if sec.Node != nil {
			id := sec.Node.ID
			sm.Node = &id
		}
		m.Sections = append(m.Sections, sm)
	}

	sectionOf := func(frame *orbit.Body, t float64) int {
		for i := len(secs) - 1; i >= 0; i-- {
			if secs[i].Frame == frame && secs[i].T0 <= t+sectionTolEps {
				return i
			}
		}
		return 0
	}
	for _, ev := range traj.Events {
		i := sectionOf(ev.Frame, ev.T)
		em := eventMsg{Kind: ev.Kind, T: F(ev.T), Frame: ev.Frame.UID, Anchor: anchorOf(i), Section: i, R: p3r(ev.R), Alt: F(ev.Alt)}
		if ev.Body != nil {
			uid := ev.Body.UID
			em.Body = &uid
		}
		m.Events = append(m.Events, em)
	}

	for i := 1; i < len(secs); i++ {
		sec := secs[i]
		if sec.Node != nil {
			ps := orbit.StateAt(secs[i-1].Conic, sec.Node.T)
			dvW := orbit.DvToWorld(ps.R, ps.V, sec.Node.Dv)
			if orbit.Len(dvW) > 0 {
				m.Arrows = append(m.Arrows, arrowMsg{Frame: sec.Frame.UID, Anchor: anchorOf(i - 1), R: p3r(ps.R), Dir: p3(orbit.Norm(dvW))})
			}
		}
		if p := secs[i-1]; p.Frame != sec.Frame {
			var rEnd, rPrev orbit.V3
			if sec.Arc != nil {
				rEnd = sec.Arc[0]
			} else {
				rEnd = orbit.StateAt(sec.Conic, sec.T0).R
			}
			if p.Arc != nil {
				rPrev = p.Arc[len(p.Arc)-1]
			} else {
				rPrev = orbit.StateAt(p.Conic, p.T1).R
			}
			m.Links = append(m.Links, linkMsg{
				A: anchoredPoint{Frame: p.Frame.UID, Anchor: anchorOf(i - 1), R: p3r(rPrev)},
				B: anchoredPoint{Frame: sec.Frame.UID, Anchor: anchorOf(i), R: p3r(rEnd)},
			})
		}
	}

	now := s.otick.Seconds
	if ship := s.shipTarget(); ship != nil {
		s.shipApproach(&m, ship, now, anchorOf)
	} else if target := s.targetBodyObj(); target != nil {
		if ca := orbit.ClosestApproach(eph, traj, target); ca != nil && ca.Section.Frame != target {
			i := indexOfSection(secs, ca.Section)
			if i >= 0 {
				r := orbit.StateAt(ca.Section.Conic, ca.T).R
				rel := eph.Relative(target, ca.Section.Frame, ca.T).R
				m.Approach = &approachMsg{Kind: "body", Name: target.Name, Frame: ca.Section.Frame.UID, Anchor: anchorOf(i), T: F(ca.T),
					A: p3r(r), B: p3r(rel), D: F(ca.D), Radius: fptr(target.Radius)}
			}
		}
	}
	return m
}

func indexOfSection(secs []*orbit.Section, sec *orbit.Section) int {
	for i, x := range secs {
		if x == sec {
			return i
		}
	}
	return -1
}

// shipApproach adds the rendezvous target's orbit and where the path passes closest to it.
func (s *session) shipApproach(m *predictionMsg, ship *orbit.ShipTarget, now float64, anchorOf func(int) int) {
	secs := s.pred.Sections
	i0 := -1
	for i, sec := range secs {
		if sec.Frame == ship.Frame {
			i0 = i
			break
		}
	}
	if i0 < 0 {
		return
	}
	if c := ship.Conic; c.E < 1 {
		nu0 := orbit.TrueAt(c, now)
		m.ShipOrbit = &shipOrbitMsg{Frame: ship.Frame.UID, Anchor: anchorOf(i0), Points: polyline(orbit.SampleConic(c, nu0, nu0+2*math.Pi, shipOrbitPts))}
	}
	ca, ok := orbit.ShipApproach(s.eph, s.pred, ship, now, 0)
	if !ok {
		return
	}
	for i, sec := range secs {
		if ca.T >= sec.T0 && ca.T <= sec.T1 && sec.Frame == ship.Frame {
			a := orbit.StateAt(sec.Conic, ca.T).R
			b := orbit.ShipState(ship, ca.T).R
			m.Approach = &approachMsg{Kind: "ship", Name: ship.Name, Frame: ship.Frame.UID, Anchor: anchorOf(i), T: F(ca.T),
				A: p3r(a), B: p3r(b), D: F(ca.D), Vrel: fptrFinite(ca.Vrel)}
			return
		}
	}
}
