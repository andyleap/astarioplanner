package main

// The focus ship's readouts for the Flight tab and the gizmo (tick.flight).

import (
	"math"
	"sort"

	"github.com/andyleap/astarioplanner/orbit"
)

// hudClockOf is the HUD clock / compass reading, as the pages show it.
func hudClockOf(c *orbit.ClockReading) *hudClock {
	if c == nil {
		return nil
	}
	return &hudClock{Label: c.Label, LonLabel: c.LonLabel, LatLabel: c.LatLabel}
}

func (s *session) flight() *flightInfo {
	f := s.focus
	craft, ok := s.craftState()
	if f == nil || !ok {
		return nil
	}
	frame := craft.Frame
	c := orbit.FromState(craft.R, craft.V, frame.Mu, craft.T)
	r, v := orbit.Len(craft.R), orbit.Len(craft.V)
	grav := frame.Mu / (r * r)
	maxAvail := 0.0
	for _, a := range f.Thrust.Axes {
		maxAvail = math.Max(maxAvail, a.Available)
	}
	twr := 0.0
	if m := orbit.MassOf(f); m > 0 {
		twr = maxAvail / m / grav
	}
	of := orbit.OrbitalFrame(craft.R, craft.V)
	out := &flightInfo{
		Ref: frame.UID, Altitude: F(r - frame.Radius), Speed: F(v),
		Pe: F(orbit.Periapsis(c) - frame.Radius), Ap: F(orbit.Apoapsis(c) - frame.Radius),
		E: F(c.E), Inc: F(orbit.Inclination(c)), Period: F(c.Period), Gravity: F(grav), Twr: F(twr),
		Pro: p3(of.Pro), Nrm: p3(of.Nrm), Rad: p3(of.Rad),
		Hud:      hudClockOf(orbit.GameClock(s.eph, s.otick, frame, craft.R, craft.T)),
		DvByAxis: make([]*F, 6),
		Kinds:    []thrusterKindInfo{},
	}
	if pc := s.planCraft(); pc != nil && len(pc.Thrust.Axes) > 0 {
		axis := orbit.BestAxis(pc)
		e := orbit.AvailableDv(pc, axis)
		unknown := e.Unknown
		if unknown == nil {
			unknown = []string{}
		}
		out.Dv = dvInfo{Axis: axis, Dv: F(e.Dv), Ve: F(e.Ve), Unknown: unknown, Propellant: F(e.Propellant), Source: e.Source}
		for k := 0; k < 6 && k < len(pc.Thrust.Axes); k++ {
			if pc.Thrust.Axes[k].Count > 0 {
				out.DvByAxis[k] = fptr(orbit.AvailableDv(pc, k).Dv)
			}
		}
	} else {
		out.Dv = dvInfo{Dv: F(math.NaN()), Unknown: []string{}, Source: orbit.SourceNone}
	}
	// thruster kinds on the ship (all of them, enabled or not), for "Plan with"
	byKind := map[string]*thrusterKindInfo{}
	for _, t := range f.Thrust.Thrusters {
		k := byKind[t.Kind]
		if k == nil {
			k = &thrusterKindInfo{Kind: t.Kind, Label: orbit.KindLabel(t.Kind), Enabled: !s.disabled[t.Kind]}
			byKind[t.Kind] = k
		}
		k.Count++
		force := t.Available
		if force == 0 || math.IsNaN(force) {
			force = t.Max
		}
		k.Force += F(force)
	}
	for _, k := range byKind {
		out.Kinds = append(out.Kinds, *k)
	}
	sort.Slice(out.Kinds, func(i, j int) bool { return out.Kinds[i].Kind < out.Kinds[j].Kind })
	return out
}
