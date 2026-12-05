package main

// planState: the shared plan as pages see it (nodes with their burn guidance, the planner's result),
// plus the plan snapshot for bug reports.

import (
	"encoding/json"
	"math"
	"sort"
	"time"

	"github.com/andyleap/astarioplanner/orbit"
)

func (s *session) clockLabel(t float64) string {
	if c := orbit.ClockAt(s.eph, s.otick, s.pred, t); c != nil {
		return c.Label
	}
	return ""
}

func (s *session) hudReadingOf(h *orbit.HudReading) *hudReading {
	if h == nil {
		return nil
	}
	return &hudReading{hudClock: *hudClockOf(&h.ClockReading), Speed: rf(h.Speed), PeKm: rf(h.PeKm), ApKm: rf(h.ApKm)}
}

// clockTick is the real seconds per HUD clock minute on the body the ship is at around time t.
func (s *session) clockTick(t float64) float64 {
	if s.pred == nil {
		return 0
	}
	for _, x := range s.pred.Sections {
		if t >= x.T0 && t <= x.T1 {
			w := x.Frame.Info.AngularSpin
			if m := orbit.Len(w); m > 0 {
				return 2 * math.Pi / m / 1440
			}
			return 0
		}
	}
	return 0
}

// scheduleMsg describes how to fly a tracked node with the ship's trackers.
func (s *session) scheduleMsg(n *orbit.ManeuverNode, f *orbit.CraftDetail) burnScheduleMsg {
	sch := orbit.BurnSchedule(n, s.pred, f, s.eph, s.otick)
	m := burnScheduleMsg{NodeID: n.ID, Start: rf(sch.Start), End: rf(sch.End), Problem: sch.Problem,
		Settings: []trackerSettingMsg{}, Holds: []burnHoldMsg{}}
	for _, st := range sch.Settings {
		m.Settings = append(m.Settings, trackerSettingMsg{Tracker: orbit.TrackerName(st.Tracker, f.Trackers), Mode: st.Mode, Invert: st.Invert})
	}
	for _, h := range sch.Holds {
		word := "orbit lock"
		if h.Axis >= 0 {
			word = orbit.AxisWords[h.Axis]
		}
		m.Holds = append(m.Holds, burnHoldMsg{Axis: h.Axis, Key: orbit.KeyWord(h.Axis), Name: orbit.ThrustName(h.Axis), Word: word,
			Does: h.Does, Dv: rf(h.Dv), Begin: rf(h.Begin), Release: rf(h.Release), ReleaseClock: s.clockLabel(h.Release)})
	}
	m.HudStart, m.HudEnd = s.hudReadingOf(sch.HudStart), s.hudReadingOf(sch.HudEnd)
	m.StartClock = s.clockLabel(sch.Start)
	if sch.Problem == "" {
		if n.Track == orbit.TrackOrbital && sch.Section != nil {
			sec := sch.Section
			st := orbit.StateAt(sec.Conic, sec.T1)
			r0 := st.R
			if len(sec.Arc) > 0 {
				r0 = sec.Arc[0]
			}
			m.FpaDeg = fptrFinite(float64(rf(math.Abs(orbit.FlightPathAngle(r0, st.V)) * 180 / math.Pi)))
		}
		if ct := s.clockTick(sch.Start); ct > 0 {
			m.ClockTick = fptr(ct)
		}
	}
	return m
}

// burnTableOf is the hand-flown burn split over the thrust axes. It is recomputed every tick from the
// re-predicted path, so it is rounded: unrounded, float noise changed the planState bytes each tick
// and every connected page got the whole plan re-sent twice a second.
func burnTableOf(bp orbit.BurnPlan) *burnTable {
	t := &burnTable{Axes: []burnTableAxis{}, BurnTime: rf(bp.BurnTime), Efficiency: r4(bp.Efficiency),
		BestAxis: bp.BestAxis.Axis, BestBurnTime: rf(bp.BestAxis.BurnTime)}
	for _, a := range bp.Axes {
		t.Axes = append(t.Axes, burnTableAxis{Axis: a.Axis, Dv: rf(a.Dv), Throttle: r4(a.Throttle), Time: rf(a.Time)})
	}
	return t
}

// sectionOfNode is the predicted section that starts with node n, and the one before it.
func (s *session) sectionOfNode(n *orbit.ManeuverNode) (sec, prev *orbit.Section) {
	if s.pred == nil {
		return nil, nil
	}
	for i, x := range s.pred.Sections {
		if x.Node != nil && x.Node.ID == n.ID {
			if i > 0 {
				prev = s.pred.Sections[i-1]
			}
			return x, prev
		}
	}
	return nil, nil
}

func (s *session) buildPlanState() planStateMsg {
	m := planStateMsg{
		Type: "planState", Control: s.control, ControlChosen: s.controlChosen, FiniteBurns: s.finite,
		DisabledKinds: s.disabledKinds(), TargetBody: s.targetBody, TargetShip: s.targetShip, Settings: s.settings,
		Note: s.note, Status: s.status, Nodes: []nodeMsg{}, Schedules: []burnScheduleMsg{},
	}
	if s.targetShip != nil {
		m.TargetBody = nil
	}
	m.MainKinds, m.CruiseKinds = s.cruiseKinds()
	if m.MainKinds == nil {
		m.MainKinds = []string{}
	}
	if m.CruiseKinds == nil {
		m.CruiseKinds = []string{}
	}
	m.Live = s.liveFresh(time.Now()) != nil
	for _, n := range s.nodes {
		f := s.craftFor(n.Kinds)
		start := orbit.BurnStart(n)
		nm := nodeMsg{ID: n.ID, T: F(n.T), Dv: p3(n.Dv), Track: n.Track, Circular: n.Circular, DvMag: F(orbit.DvMag(n)),
			Start: rf(start), End: rf(2*n.T - start), Kinds: n.Kinds, StopAtEntry: n.StopAtEntry}
		if f != nil {
			if n.Track == orbit.TrackHold {
				// vector aim: point this ship axis along the direction, held relative to the orbit
				if len(f.Thrust.Axes) > 0 && orbit.DvMag(n) > 0 {
					ax := orbit.BestAxis(f)
					d := orbit.Scale(n.Dv, 1/orbit.DvMag(n))
					nm.Hold = &holdMsg{Dir: P3{r4(d[0]), r4(d[1]), r4(d[2])}, Axis: ax, AxisName: orbit.AxisNames[ax]}
					if n.AimRel != nil {
						nm.Hold.RelTo = n.AimRel.Name
					}
					nm.StartClock, nm.EndClock = s.clockLabel(start), s.clockLabel(2*n.T-start)
				}
			} else if n.Track != "" {
				if len(f.Trackers) == 0 {
					nm.NoTrackers = true
				} else {
					sm := s.scheduleMsg(n, f)
					nm.Schedule = &sm
					if sm.Problem == "" {
						nm.Start, nm.End = sm.Start, sm.End
					}
					if sm.Problem != "" || len(sm.Holds) > 0 {
						m.Schedules = append(m.Schedules, sm)
					}
				}
			} else if _, prev := s.sectionOfNode(n); prev != nil && len(f.Thrust.Axes) > 0 {
				ps := orbit.StateAt(prev.Conic, n.T)
				bp := orbit.PlanBurn(orbit.DvToWorld(ps.R, ps.V, n.Dv), f.Rot, f.Thrust.Axes, orbit.MassOf(f))
				nm.Table = burnTableOf(bp)
				if T := bp.BestAxis.BurnTime; !math.IsNaN(T) && !math.IsInf(T, 0) {
					nm.StartClock, nm.EndClock = s.clockLabel(n.T-T/2), s.clockLabel(n.T+T/2)
				}
			}
		}
		if f != nil {
			nm.Energy = F(s.burnEnergy(n, f, nm))
			m.Energy += nm.Energy
		}
		m.Nodes = append(m.Nodes, nm)
	}
	sort.SliceStable(m.Schedules, func(i, j int) bool { return m.Schedules[i].Start < m.Schedules[j].Start })
	if s.plan != nil {
		m.Plan = s.planSummary(s.plan)
	}
	return m
}

func optionOf(o *orbit.TransferOption) optionMsg {
	m := optionMsg{Dep: F(o.Dep), Tof: F(o.Tof), Arrival: F(o.Arrival), DepDv: F(o.DepDv), CapDv: F(o.CapDv), Total: F(o.Total)}
	if o.MidDv != 0 {
		m.MidDv = fptr(o.MidDv)
	}
	return m
}

// planSummary is the planner's result as pages show it.
func (s *session) planSummary(p *orbit.TransferPlan) *planSummary {
	sum := &planSummary{Kind: p.Kind, IncludeCapture: p.IncludeCapture, ChosenIndex: -1, Options: []optionMsg{}, Notes: append([]string{}, p.Notes...)}
	if p.Target != nil {
		sum.TargetName = p.Target.Name
	}
	if p.Via != nil {
		sum.ViaName, sum.ViaRadius = p.Via.Name, F(p.Via.Radius)
	}
	if p.Ship != nil {
		sum.Ship = &shipRefMsg{UID: p.Ship.UID, Name: p.Ship.Name}
	}
	for i, o := range p.Options {
		sum.Options = append(sum.Options, optionOf(o))
		if o == p.Chosen {
			sum.ChosenIndex = i
		}
	}
	if p.Chosen != nil {
		c := optionOf(p.Chosen)
		sum.Chosen = &c
	}
	if p.Budget != nil {
		sum.Budget = fptr(*p.Budget)
	}
	if h := p.Hohmann; h != nil {
		sum.Hohmann = &hohmannMsg{F(h.Dv1), F(h.Dv2), F(h.Tof)}
	}
	if ph := p.Phase; ph != nil {
		sum.Phase = &phaseMsg{F(ph.Current), F(ph.Required), F(ph.WaitTime)}
	}
	if e := p.Ejection; e != nil {
		sum.Ejection = &ejectionMsg{F(e.NuInf), F(e.OutOfPlaneDeg)}
	}
	if r := p.Refine; r != nil {
		sum.Refine = &refineMsg{r.Encounter, F(r.TargetPe), F(r.Closest)}
	}
	if p.CaptureDv != nil {
		sum.CaptureDv = fptr(*p.CaptureDv)
	}
	if p.Plane != nil {
		l := p.Plane.Label
		sum.PlaneLabel = &l
	}
	if p.PlaneDv != nil {
		sum.PlaneDv = fptr(*p.PlaneDv)
	}
	if p.MidcourseDv != nil {
		sum.MidcourseDv = fptr(*p.MidcourseDv)
	}
	if r := p.Rendezvous; r != nil {
		sum.Rendezvous = &rendezvousMsg{Arrival: F(r.Arrival), Miss: F(r.Miss), Standoff: F(r.Standoff)}
		if r.Drift != nil {
			sum.Rendezvous.Drift = fptr(*r.Drift)
		}
	}
	if c := p.Cruise; c != nil {
		sum.Cruise = &cruiseMsg{F(c.AccelDv), F(c.BrakeDv), F(c.AccelTime), F(c.BrakeTime), F(c.Coast), F(c.MainDv), F(c.Arrival)}
	}
	if o := p.OrbitChange; o != nil {
		sum.Orbit = &orbitChangeMsg{F(o.Rp), F(o.Ra), F(o.RpGot), F(o.RaGot), F(o.ShapeDv), F(o.PlaneDv), F(o.BeltTime)}
	}
	if pc := p.Porkchop; pc != nil {
		out := &porkchopMsg{}
		for _, x := range pc.Deps {
			out.Deps = append(out.Deps, F(x))
		}
		for _, x := range pc.Tofs {
			out.Tofs = append(out.Tofs, F(x))
		}
		for _, x := range pc.Dv {
			out.Dv = append(out.Dv, F(x))
		}
		sum.Porkchop = out
	}
	return sum
}

// ---- plan snapshot (bug reports / replay tests) ------------------------------------------------------------------------

// snapInput is what the planner saw, captured when planning starts.
type snapInput struct {
	system   []byte
	craft    orbit.CraftState
	target   uint64
	opts     orbit.RendezvousOptions
	variant  int
	live     []orbit.BodyState
	liveT    float64
	uiConfig planSettings
}

func (s *session) snapInput(craft orbit.CraftState, target uint64, opts orbit.RendezvousOptions) *snapInput {
	return &snapInput{system: marshal(s.sys), craft: craft, target: target, opts: opts, variant: s.eph.Variant,
		live: s.otick.Bodies, liveT: s.otick.Seconds, uiConfig: s.settings}
}

// build assembles the snapshot JSON once the plan is made (ship: the rendezvous target).
func (in *snapInput) build(mode string, plan *orbit.TransferPlan, ship *orbit.ShipTarget) []byte {
	o := in.opts
	opts := map[string]any{
		"targetAltitude": F(o.TargetAltitude), "objective": o.Objective, "control": o.Control,
		"standoff": F(deref(o.Standoff, 0)), "avoidBelts": o.AvoidBelts != nil && *o.AvoidBelts,
		"includeCapture": o.IncludeCapture == nil || *o.IncludeCapture, "lead": F(deref(o.Lead, 60)),
		"ui": in.uiConfig,
	}
	if o.Budget != nil {
		opts["budget"] = F(*o.Budget)
	}
	if o.BeltClearance != nil {
		opts["beltClearance"] = F(*o.BeltClearance)
	}
	if o.Plane != nil {
		opts["plane"] = map[string]any{"ref": p3(o.Plane.Ref), "inc": F(o.Plane.Inc), "label": o.Plane.Label}
	}
	if o.Burn != nil {
		b := map[string]any{"accel": F(o.Burn.Accel), "ve": F(o.Burn.Ve)}
		if o.Burn.Axes != nil {
			b["axes"] = map[string]any{"pos": p3(o.Burn.Axes.Pos), "neg": p3(o.Burn.Axes.Neg)}
		}
		if len(o.Burn.Attitudes) > 0 {
			atts := make([]any, 0, len(o.Burn.Attitudes))
			for _, a := range o.Burn.Attitudes {
				atts = append(atts, map[string]any{"pos": p3(a.Pos), "neg": p3(a.Neg)})
			}
			b["attitudes"] = atts
		}
		opts["burn"] = b
	}
	live := make([]map[string]any, 0, len(in.live))
	for _, b := range in.live {
		live = append(live, map[string]any{"uid": b.UID, "pos": p3(b.Pos)})
	}
	nodes := make([]map[string]any, 0, len(plan.Nodes))
	for _, n := range plan.Nodes {
		nodes = append(nodes, map[string]any{"t": F(n.T), "dv": p3(n.Dv)})
	}
	result := map[string]any{"notes": plan.Notes, "nodes": nodes}
	if plan.Refine != nil {
		result["encounter"], result["targetPe"], result["closest"] = plan.Refine.Encounter, F(plan.Refine.TargetPe), F(plan.Refine.Closest)
	} else if mode != "rendezvous" {
		result["encounter"], result["targetPe"], result["closest"] = false, F(math.NaN()), F(math.NaN())
	}
	snap := map[string]any{
		"version": 1, "system": json.RawMessage(in.system), "target": in.target, "opts": opts, "variant": in.variant,
		"craft":      map[string]any{"frame": in.craft.Frame.UID, "r": p3(in.craft.R), "v": p3(in.craft.V), "t": F(in.craft.T)},
		"bodiesLive": live, "bodiesT": F(in.liveT), "mode": mode, "result": result,
	}
	if mode == "rendezvous" && ship != nil {
		st := orbit.ShipState(ship, in.craft.T)
		snap["ship"] = map[string]any{"uid": ship.UID, "frame": ship.Frame.UID, "r": p3(st.R), "v": p3(st.V)}
		result["closest"] = F(math.NaN())
		if plan.Rendezvous != nil {
			result["closest"] = F(plan.Rendezvous.Miss)
		}
	}
	b, err := json.MarshalIndent(snap, "", " ")
	if err != nil {
		return nil
	}
	return b
}

func deref(p *float64, def float64) float64 {
	if p == nil {
		return def
	}
	return *p
}

// rf rounds to 1e-3: the craft state coasts with float noise, and planState is only re-sent when it changes.
// r4 rounds to 1e-4 (fractions: throttle, efficiency).
func r4(x float64) F {
	if math.IsNaN(x) || math.IsInf(x, 0) {
		return F(x)
	}
	return F(math.Round(x*1e4) / 1e4)
}

func rf(x float64) F {
	if math.IsNaN(x) || math.IsInf(x, 0) {
		return F(x)
	}
	return F(math.Round(x*1000) / 1000)
}

// burnEnergy is the electric energy (J) a burn's ion thrusters use: the draw on each craft axis
// that fires x how long it fires. Tracker burns fire the axes of their key holds (an orbit-lock
// hold counts as the best axis); every other burn fires the best axis for its whole duration.
func (s *session) burnEnergy(n *orbit.ManeuverNode, f *orbit.CraftDetail, nm nodeMsg) float64 {
	best := orbit.BestAxis(f)
	if nm.Schedule != nil && nm.Schedule.Problem == "" && len(nm.Schedule.Holds) > 0 {
		e := 0.0
		for _, h := range nm.Schedule.Holds {
			ax := h.Axis
			if ax < 0 {
				ax = best
			}
			e += math.Max(0, float64(h.Release-h.Begin)) * orbit.AxisPower(f, ax)
		}
		return e
	}
	w := orbit.AxisPower(f, best)
	if w == 0 {
		return 0
	}
	dur := float64(nm.End - nm.Start)
	if !(dur > 0) {
		if m := s.modelOf(f); m != nil {
			dur = orbit.BurnTiming(orbit.DvMag(n), *m).Duration
		}
	}
	if !(dur > 0) || math.IsInf(dur, 0) {
		return 0
	}
	return dur * w
}
