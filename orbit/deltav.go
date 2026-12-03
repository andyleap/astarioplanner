package orbit

import (
	"math"
	"strings"
)

// Delta-v available per craft axis, from the exhaust velocity computed for each thruster (the
// server derives it from the propellant mix it can reach) and the propellant in its feeds.

// Delta-v sources.
const (
	SourceNetworks = "networks" // summed from the thrusters' own fluid networks
	SourceMassDiff = "massDiff" // wet - dry fallback
	SourceNone     = "none"
)

// DvEstimate is the delta-v along one axis.
type DvEstimate struct {
	// Dv is m/s; Infinity for propellant-free thrust; NaN if unknown (e.g. no propellant data).
	Dv float64
	Ve float64
	// Unknown lists thruster kinds on this axis without a known exhaust velocity.
	Unknown []string
	Kinds   []string
	// Propellant is the mass (kg) the axis's thrusters can actually reach.
	Propellant float64
	// Source is one of the Source* constants.
	Source string
}

// IsIon: ion thrusters run on power, treated as unlimited delta-v (by design choice, not measured).
func IsIon(kind string) bool { return strings.HasPrefix(kind, "ThrusterIon") }

// AvailableDv is the delta-v available along craft axis k (0..5) using that axis's thrusters:
//
//	ve_eff = sum F / sum (F/ve)  (ion contributes thrust but no flow)
//	dv     = ve_eff * ln(m / (m - m_prop)),  m = docked-stack mass,
//	m_prop = fluid mass in the networks those thrusters are plumbed to (each network once).
func AvailableDv(f *CraftDetail, k int) DvEstimate {
	var ts []ThrusterInfo
	for _, x := range f.Thrust.Thrusters {
		if x.Dir == k && (x.Available > 0 || x.Max > 0) {
			ts = append(ts, x)
		}
	}
	var kinds []string
	seen := map[string]bool{}
	for _, x := range ts {
		if !seen[x.Kind] {
			seen[x.Kind] = true
			kinds = append(kinds, x.Kind)
		}
	}
	veOf := func(t ThrusterInfo) (float64, bool) {
		if t.VeHint > 0 {
			return t.VeHint, true
		}
		return 0, false
	}
	var unknown []string
	for _, kd := range kinds {
		if IsIon(kd) {
			continue
		}
		has := false
		for _, x := range ts {
			if _, ok := veOf(x); ok && x.Kind == kd {
				has = true
				break
			}
		}
		if !has {
			unknown = append(unknown, kd)
		}
	}

	// propellant reachable by the non-ion thrusters on this axis
	var nets []int
	inNets := map[int]bool{}
	haveNetData := false
	for _, x := range ts {
		if IsIon(x.Kind) {
			continue
		}
		if x.Nets != nil {
			haveNetData = true
			for _, n := range x.Nets {
				if !inNets[n] {
					inNets[n] = true
					nets = append(nets, n)
				}
			}
		}
	}
	propellant := 0.0
	source := SourceNone
	if haveNetData && f.FluidNets != nil {
		for _, n := range nets {
			if n >= 0 && n < len(f.FluidNets) {
				propellant += f.FluidNets[n].MassKg
			}
		}
		source = SourceNetworks
	} else if DryMassOf(f) > 0 {
		propellant = MassOf(f) - DryMassOf(f)
		source = SourceMassDiff
	}

	F, flow := 0.0, 0.0
	for _, x := range ts {
		Fi := availOrMax(AxisThrust{Available: x.Available, Max: x.Max})
		if IsIon(x.Kind) {
			F += Fi
			continue
		}
		e, ok := veOf(x)
		if !ok {
			continue
		}
		F += Fi
		if finite(e) {
			flow += Fi / e
		}
	}
	if F == 0 {
		return DvEstimate{math.NaN(), math.NaN(), unknown, kinds, propellant, source}
	}
	veEff := math.Inf(1)
	if flow > 0 {
		veEff = F / flow
	}
	if !finite(veEff) {
		return DvEstimate{math.Inf(1), veEff, unknown, kinds, propellant, source}
	}
	m := MassOf(f)
	mEnd := jmax(1e-9, m-jmin(propellant, m*0.999999))
	return DvEstimate{veEff * math.Log(m/mEnd), veEff, unknown, kinds, propellant, source}
}

// BestAxis is the thrust-weighted best axis (most available thrust).
func BestAxis(f *CraftDetail) int {
	b := 0
	for k, a := range f.Thrust.Axes {
		if k == 0 {
			continue
		}
		if a.Available > f.Thrust.Axes[b].Available {
			b = k
		}
	}
	return b
}

// AxisPower is the electric power (W) the thrusters on craft axis k draw at full thrust.
func AxisPower(f *CraftDetail, k int) float64 {
	w := 0.0
	for _, t := range f.Thrust.Thrusters {
		if t.Dir == k && t.Available > 0 {
			w += t.Power
		}
	}
	return w
}

// KindLabels are friendly names for thruster component kinds.
var KindLabels = map[string]string{
	"ThrusterCombustion":     "Combustion",
	"ThrusterMonopropellant": "Monopropellant (RCS)",
	"ThrusterIon":            "Ion",
	"ThrusterPlasma":         "Plasma",
}

// KindLabel is a friendly name for a thruster kind.
func KindLabel(k string) string {
	if l, ok := KindLabels[k]; ok {
		return l
	}
	return strings.TrimPrefix(k, "Thruster")
}

// WithKinds is the craft as planning sees it: thrusters of disabled kinds removed, per-axis totals
// recomputed. Returns f itself when nothing changes; otherwise a copy (f is not modified).
func WithKinds(f *CraftDetail, disabled map[string]bool) *CraftDetail {
	any := false
	for _, t := range f.Thrust.Thrusters {
		if disabled[t.Kind] {
			any = true
			break
		}
	}
	if len(disabled) == 0 || !any {
		return f
	}
	thrusters := make([]ThrusterInfo, 0, len(f.Thrust.Thrusters))
	for _, t := range f.Thrust.Thrusters {
		if !disabled[t.Kind] {
			thrusters = append(thrusters, t)
		}
	}
	axes := make([]AxisThrust, len(f.Thrust.Axes))
	for _, t := range thrusters {
		if t.Dir < 0 || t.Dir >= len(axes) {
			continue
		}
		a := &axes[t.Dir]
		a.Available += t.Available
		a.Max += t.Max
		a.Count++
	}
	g := *f
	g.Thrust.Axes = axes
	g.Thrust.Thrusters = thrusters
	return &g
}
