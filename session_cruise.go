package main

import (
	"sort"
	"strings"
	"time"

	"github.com/andyleap/astarioplanner/orbit"
)

// Mixed propulsion (ion cruise) and the live craft feed.
//
// A cruise plan's nodes carry the thruster kinds they fire: the main engines (every enabled
// non-ion kind) for the escape / capture / plane change, the ion drive for the long cruise burns.
// While the cruise is flown the plan is trimmed (small re-tunes of the cruise burns still ahead,
// same node ids) after each autosave, or every few minutes when a client streams the live craft
// state ("live" messages).

// liveState is the focus craft's state as last reported on the live feed.
type liveState struct {
	UID      uint64
	Ref      uint64
	Pos, Vel V3
	Seconds  float64 // game time of the report
	at       time.Time
}

// liveStale: a live report older than this (wall clock) is ignored (back to autosaves).
const liveStale = 15 * time.Second

// trimEvery is the game time between cruise trims while live data comes in (s).
const trimEvery = 300.0

func (s *session) liveFresh(now time.Time) *liveState {
	if s.live == nil || now.Sub(s.live.at) > liveStale {
		return nil
	}
	return s.live
}

// currentTick is the tick for wall time now: the autosave coasted forward, or, with a fresh live
// report, everything at the game's own clock and the focus craft where the live feed says it is.
func (s *session) currentTick(now time.Time) tickMsg {
	l := s.liveFresh(now)
	if l == nil {
		return s.st.tickAt(now)
	}
	dt := now.Sub(l.at).Seconds()
	g := l.Seconds + dt
	m := s.st.tickAt(s.st.savedAt.Add(time.Duration((g - s.st.tick.Seconds) * float64(time.Second))))
	m.Seconds = g
	if m.Focus != nil && (l.UID == 0 || l.UID == m.Focus.UID) {
		if b := s.st.bodies[l.Ref]; b != nil {
			r, v := keplerStep(l.Pos, l.Vel, gConst*b.Mass, dt)
			f := *m.Focus
			bp, bv := s.st.bodyWorld(l.Ref, g)
			f.Ref, f.RelPos, f.Vel, f.Pos, f.absVel = l.Ref, r, v, add(bp, r), add(bv, v)
			m.Focus = &f
		}
	}
	return m
}

// craftFor is the focus ship as planning sees it for a burn firing only kinds (nil = all enabled).
func (s *session) craftFor(kinds []string) *orbit.CraftDetail {
	if len(kinds) == 0 || s.focus == nil {
		return s.planCraft()
	}
	want := map[string]bool{}
	for _, k := range kinds {
		want[k] = true
	}
	off := map[string]bool{}
	for k, v := range s.disabled {
		off[k] = v
	}
	for _, t := range s.focus.Thrust.Thrusters {
		if !want[t.Kind] {
			off[t.Kind] = true
		}
	}
	return orbit.WithKinds(s.focus, off)
}

func (s *session) burnModelFor(kinds []string) *orbit.BurnModel {
	if len(kinds) == 0 {
		return s.burnModel()
	}
	return s.modelOf(s.craftFor(kinds))
}

// cruiseKinds splits the enabled thruster kinds into main engines and the ion drive.
func (s *session) cruiseKinds() (main, cruise []string) {
	f := s.planCraft()
	if f == nil {
		return nil, nil
	}
	seen := map[string]bool{}
	for _, t := range f.Thrust.Thrusters {
		if seen[t.Kind] || !(t.Max > 0 || t.Available > 0) {
			continue
		}
		seen[t.Kind] = true
		if orbit.IsIon(t.Kind) {
			cruise = append(cruise, t.Kind)
		} else {
			main = append(main, t.Kind)
		}
	}
	sort.Strings(main)
	sort.Strings(cruise)
	return main, cruise
}

func (s *session) cruiseOptions() orbit.CruiseOptions {
	main, cruise := s.cruiseKinds()
	o := orbit.CruiseOptions{PlanOptions: s.options().PlanOptions, MainKinds: main, CruiseKinds: cruise}
	o.Burn = s.burnModelFor(main)
	o.Cruise = s.burnModelFor(cruise)
	o.Budget = nil
	return o
}

// isCruisePlan: does the plan have cruise burns (ion kinds) still to fly?
func (s *session) isCruisePlan() bool {
	_, cruise := s.cruiseKinds()
	for _, n := range s.nodes {
		if orbit.IsCruiseNode(n, cruise) {
			return true
		}
	}
	return false
}

// savedCraftState is the focus craft at the autosave itself (a real state, burns included).
func (s *session) savedCraftState() (orbit.CraftState, bool) {
	f := s.st.tick.Focus
	if f == nil || s.eph == nil {
		return orbit.CraftState{}, false
	}
	frame := s.eph.Get(f.Ref)
	if frame == nil {
		return orbit.CraftState{}, false
	}
	return orbit.CraftState{Frame: frame, R: orbit.V3(f.RelPos), V: orbit.V3(f.Vel), T: s.st.tick.Seconds}, true
}

// trimState is the best real craft state for a trim: live, else the autosave.
func (s *session) trimState() (orbit.CraftState, bool) {
	if s.liveFresh(time.Now()) != nil {
		return s.craftState()
	}
	return s.savedCraftState()
}

func cloneNodes(ns []*orbit.ManeuverNode) []*orbit.ManeuverNode {
	out := make([]*orbit.ManeuverNode, len(ns))
	for i, n := range ns {
		c := *n
		out[i] = &c
	}
	return out
}

// planCruise plans an ion-cruise transfer (or, with correction and a cruise under way, trims it).
func (s *session) planCruise(target *orbit.Body, correction bool) {
	o := s.cruiseOptions()
	eph := s.eph
	cur := cloneNodes(s.nodes)
	trimming := correction && s.isCruisePlan()
	var craft orbit.CraftState
	var ok bool
	if trimming {
		craft, ok = s.trimState()
	} else {
		craft, ok = s.craftState()
	}
	if !ok {
		s.status = statusMsg{Text: "No craft."}
		return
	}
	fallback := s.options().PlanOptions
	snap := s.snapInput(craft, target.UID, s.options())
	gen, ok := s.beginJob("Planning ion cruise… (window search + refinement against patched conics)")
	if !ok {
		return
	}
	s.runJob(gen, func() *jobResult {
		if trimming {
			if p, ok := orbit.TrimCruise(eph, craft, cur, target, o); ok {
				return &jobResult{plan: p, status: "Planned", snapshot: snap.build("cruise-trim", p, nil), useNodes: true}
			}
		}
		p := orbit.PlanCruise(eph, craft, target, o)
		if len(p.Nodes) == 0 {
			// no cruise: plan a normal (coast) transfer instead, saying why
			q := orbit.PlanTransfer(eph, craft, target, fallback)
			q.Notes = append(append([]string{}, p.Notes...), q.Notes...)
			return &jobResult{plan: q, status: "Planned", snapshot: snap.build("transfer", q, nil), useNodes: true}
		}
		return &jobResult{plan: p, status: "Planned", snapshot: snap.build("cruise", p, nil), useNodes: true}
	})
}

// trimCruise re-tunes the cruise still ahead from the latest real state (after an autosave, or
// periodically from the live feed). Quiet when there is nothing to trim.
func (s *session) trimCruise(why string) {
	if s.busy {
		return
	}
	target := s.targetBodyObj()
	if target == nil {
		return
	}
	craft, ok := s.trimState()
	if !ok {
		return
	}
	o := s.cruiseOptions()
	eph := s.eph
	cur := cloneNodes(s.nodes)
	var prevCruise *orbit.CruiseInfo
	if s.plan != nil {
		prevCruise = s.plan.Cruise
	}
	s.lastTrim = craft.T
	gen, ok := s.beginJob("Trimming the cruise (" + why + ")…")
	if !ok {
		return
	}
	s.runJob(gen, func() *jobResult {
		p, ok := orbit.TrimCruise(eph, craft, cur, target, o)
		if !ok {
			return &jobResult{status: ""}
		}
		if p.Refine == nil || !p.Refine.Encounter {
			// a trim that loses the target is worse than the plan we have: keep it, say so
			return &jobResult{status: "Cruise trim (" + why + ") found no better course: " + strings.Join(p.Notes, " ")}
		}
		if prevCruise != nil {
			c := *prevCruise // keep the plan's cruise summary
			p.Cruise = &c
		}
		first := ""
		if len(p.Notes) > 0 {
			first = p.Notes[0]
		}
		return &jobResult{plan: p, status: "Cruise trimmed (" + why + ").", note: "trimmed (" + why + "): " + first, useNodes: true}
	})
}

// maybeLiveTrim trims the cruise every trimEvery seconds of game time while live data comes in.
func (s *session) maybeLiveTrim() {
	if s.busy || s.liveFresh(time.Now()) == nil || s.otick == nil || !s.isCruisePlan() {
		return
	}
	if s.otick.Seconds-s.lastTrim < trimEvery {
		return
	}
	s.trimCruise("live")
}
