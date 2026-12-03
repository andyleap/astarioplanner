package main

// Thruster model (fitted to in-game figures), fed by the content table (thruster parameters,
// material bonuses, reactions, propellant properties).
//
// Material bonuses: thrust ×= bonus("thrust"); efficiency = multiplyEfficiency(e, bonus("efficiency")).
//
// Combustion (parameters: fluid consumption fc, efficiency e):
//   thrust = fc · 472933.65625 · e · thrustBonus          (exact: 16 552.678 N for the small one)
//   Each batch's reaction energy · efficiency buys thrust-seconds, so the mix only changes how fast
//   fuel is used:  ve = efficiency · E(mix) / mass(mix). Non-reacting and excess fluid in the network
//   is drawn in proportion and wasted as dead mass.
// Ion (parameters: power a (W), thrust per watt b): thrust = a · b · (electricPower + thrust - 1),
// the two material bonuses adding up, propellant-free (electric). Checked in game: argentum 600 N,
// cuprum 450 N, titanium 600 N (1.5 + 1.5 - 1 = 2, not 1.5 · 1.5), wolframium 600 N, cobaltum
// 375 N (base 300 N).
// Monopropellant (parameters: thrust, efficiency e): energy drawn = 0.01 · thrust / efficiency per
//   second, from monopropellant fluids:  ve = 100 · efficiency · E/unit / mass/unit.
// Plasma (parameter: thrust): efficiency = efficiencyBonus; units drawn = thrust / (efficiency ·
//   E/unit), from plasma fluids:  ve = efficiency · E/unit / mass/unit.
// Mono and plasma are not yet checked against a live thruster.

import "math"

const combustionRefEnergy = 472933.65625 // J per 1000 units of reference mix

func multiplyEfficiency(e, m float64) float64 {
	if m <= 1 {
		return e * m
	}
	return math.Min(e*m, 1-(1-e)/m)
}

func (c *content) bonus(material, kind string) float64 {
	if m, ok := c.Materials[material]; ok {
		if v, ok := m.Bonuses[kind]; ok && v > 0 {
			return v
		}
	}
	return 1
}

// mixEnergy: energy (J) released by reacting the given units (fluid id -> units), mirroring
// ReactionDirector.CalculateReactionIterations: each reaction runs as many iterations as its
// limiting constituent allows, most energetic per kilogram first.
func (c *content) mixEnergy(units map[string]float64) float64 {
	e, _ := c.react(units)
	return e
}

// react: energy released and units of each fluid consumed by the reactions the mix supports.
func (c *content) react(units map[string]float64) (float64, map[string]float64) {
	used := map[string]float64{}
	left := map[string]float64{}
	for k, v := range units {
		left[k] = v
	}
	type cand struct {
		r     contentReaction
		perKg float64
	}
	var cs []cand
	for _, r := range c.Reactions {
		if r.LowerQty <= 0 || r.UpperQty <= 0 || r.FormationEnergy >= 0 {
			continue
		}
		m := float64(r.LowerQty)*c.unitMass(r.Lower) + float64(r.UpperQty)*c.unitMass(r.Upper)
		if m <= 0 {
			continue
		}
		cs = append(cs, cand{r, -r.FormationEnergy / m})
	}
	for i := 0; i < len(cs); i++ {
		for j := i + 1; j < len(cs); j++ {
			if cs[j].perKg > cs[i].perKg {
				cs[i], cs[j] = cs[j], cs[i]
			}
		}
	}
	var e float64
	for _, k := range cs {
		it := math.Min(left[k.r.Lower]/float64(k.r.LowerQty), left[k.r.Upper]/float64(k.r.UpperQty))
		if it <= 0 {
			continue
		}
		left[k.r.Lower] -= it * float64(k.r.LowerQty)
		left[k.r.Upper] -= it * float64(k.r.UpperQty)
		used[k.r.Lower] += it * float64(k.r.LowerQty)
		used[k.r.Upper] += it * float64(k.r.UpperQty)
		e += -k.r.FormationEnergy * it
	}
	return e, used
}

// feed describes what a thruster can actually burn from its networks.
type feed struct {
	usableKg float64            // propellant mass that will be drawn until the fuel runs out
	energy   float64            // J released by that propellant (combustion) or carried (mono/plasma)
	fluids   map[string]float64 // kg drawn per fluid
}

// feedFor: usable propellant for a thruster kind from its networks (each: fluid -> units).
// Combustion: reactants on separate single-fluid networks are drawn in reaction ratio (excess stays
// in the tank); a premixed network is drawn in proportion, so its inert / excess fluid is dead mass.
func (c *content) feedFor(kind string, nets []map[string]float64) feed {
	f := feed{fluids: map[string]float64{}}
	all := map[string]float64{}
	for _, n := range nets {
		for id, u := range n {
			if c.usesFluid(kind, id) {
				all[id] += u
			}
		}
	}
	switch kind {
	case "ThrusterCombustion":
		e, used := c.react(all)
		f.energy = e
		for _, n := range nets {
			distinct := 0
			for id, u := range n {
				if u > 0 && c.usesFluid(kind, id) {
					distinct++
				}
			}
			if distinct > 1 { // premixed: proportional draw until its limiting reactant is gone
				frac := 0.0
				for id, u := range n {
					if u > 0 && all[id] > 0 {
						frac = math.Max(frac, used[id]/all[id])
					}
				}
				for id, u := range n {
					if c.usesFluid(kind, id) {
						kg := u * frac * c.unitMass(id)
						f.usableKg += kg
						f.fluids[id] += kg
					}
				}
			} else {
				for id, u := range n {
					if u > 0 && all[id] > 0 {
						kg := used[id] * (u / all[id]) * c.unitMass(id)
						f.usableKg += kg
						f.fluids[id] += kg
					}
				}
			}
		}
	case "ThrusterMonopropellant", "ThrusterPlasma":
		for id, u := range all {
			kg := u * c.unitMass(id)
			f.usableKg += kg
			f.fluids[id] += kg
			if kind == "ThrusterMonopropellant" {
				f.energy += u * c.monoEPU(id)
			} else {
				f.energy += u * c.plasmaEPU(id)
			}
		}
	}
	return f
}

// fuel classes a thruster kind can draw from its network
func (c *content) isReactant(id string) bool {
	for _, r := range c.Reactions {
		if r.Lower == id || r.Upper == id {
			return true
		}
	}
	return false
}
func (c *content) monoEPU(id string) float64 {
	if m, ok := c.Matter[id]; ok && m.Propulsion != nil && m.Propulsion.Mono != nil {
		return m.Propulsion.Mono.EnergyPerUnit
	}
	return 0
}
func (c *content) plasmaEPU(id string) float64 {
	if m, ok := c.Matter[id]; ok && m.Propulsion != nil && m.Propulsion.Plasma != nil {
		return m.Propulsion.Plasma.EnergyPerUnit
	}
	return 0
}

// usesFluid: whether a thruster kind burns this fluid (decides what counts as its propellant)
func (c *content) usesFluid(kind, id string) bool {
	switch kind {
	case "ThrusterCombustion":
		return true // draws everything in its networks; non-reactants are dead mass
	case "ThrusterMonopropellant":
		return c.monoEPU(id) > 0
	case "ThrusterPlasma":
		return c.plasmaEPU(id) > 0
	}
	return false
}

func ctorFloat(cb contentBlock, i int) float64 {
	if i < len(cb.CtorArgs) {
		if f, ok := cb.CtorArgs[i].(float64); ok {
			return f
		}
	}
	return 0
}

// thrusterPower is the electric power (W) a thruster draws at full thrust: ion thrusters only
// (0 otherwise). The draw scales with the material like the thrust, and efficiency divides it:
// ctor[0] x (electricPower + thrust - 1) / efficiency (argentum: 30 kW x 2 / 1.25 = 48 kW, checked
// in game).
func (c *content) thrusterPower(id, material string) float64 {
	cb := c.Blocks[id]
	if componentKind(cb.Component) != "ThrusterIon" {
		return 0
	}
	eb := c.bonus(material, "efficiency")
	if !(eb > 0) {
		eb = 1
	}
	return ctorFloat(cb, 0) * (c.bonus(material, "electricPower") + c.bonus(material, "thrust") - 1) / eb
}

// thrusterPerf: max thrust (N) and exhaust velocity (m/s; +Inf = propellant-free, 0 = nothing to burn)
// of a thruster block in a material, given what it can burn.
func (c *content) thrusterPerf(id, material string, fd feed) (thrust, ve float64, model string) {
	cb := c.Blocks[id]
	tb, eb := c.bonus(material, "thrust"), c.bonus(material, "efficiency")
	perKg := 0.0
	if fd.usableKg > 0 {
		perKg = fd.energy / fd.usableKg
	}
	switch kind := componentKind(cb.Component); kind {
	case "ThrusterCombustion":
		fc, e0 := ctorFloat(cb, 0), ctorFloat(cb, 1)
		return fc * combustionRefEnergy * e0 * tb, multiplyEfficiency(e0, eb) * perKg, "combustion"
	case "ThrusterIon":
		return ctorFloat(cb, 0) * ctorFloat(cb, 1) * (c.bonus(material, "electricPower") + tb - 1), math.Inf(1), "ion"
	case "ThrusterMonopropellant":
		return ctorFloat(cb, 0) * tb, 100 * multiplyEfficiency(ctorFloat(cb, 1), eb) * perKg, "monopropellant (unverified)"
	case "ThrusterPlasma":
		return ctorFloat(cb, 0) * tb, eb * perKg, "plasma (unverified)"
	default:
		return 0, 0, "unknown thruster"
	}
}
