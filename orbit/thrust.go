package orbit

import "math"

// Six-axis thrust model. Constructs have grid-aligned thrusters on +/-X, +/-Y, +/-Z, so a burn
// can be flown in any direction without rotating, by mixing axes.

// AxisPlan is one axis' share of a burn.
type AxisPlan struct {
	Axis string
	// Dv is the required delta-v along this axis (m/s, >= 0).
	Dv float64
	// Accel is the acceleration capability (m/s^2).
	Accel float64
	// Throttle is 0..1 when all axes finish together.
	Throttle float64
	// Time is the seconds this axis would need alone at full thrust.
	Time float64
}

// BestAxisPlan is the best single-axis alternative.
type BestAxisPlan struct {
	Axis     string
	Accel    float64
	BurnTime float64
	WorldDir V3
}

// BurnPlan splits a delta-v across the craft's thrust axes.
type BurnPlan struct {
	// Local is the delta-v in craft frame.
	Local V3
	Axes  []AxisPlan
	// BurnTime is the burn duration with the mixed-axis plan at current attitude (s). Infinity if
	// an axis has no thrust.
	BurnTime float64
	// BestAxis: rotate so the strongest axis points along dv.
	BestAxis BestAxisPlan
	// Efficiency is the fraction of thrust doing useful work in the mixed plan.
	Efficiency float64
}

// PlanBurn plans a world-frame delta-v on the craft's axes. Component i of the craft frame maps
// to axis 2i (positive) or 2i+1 (negative).
func PlanBurn(dvWorld V3, rot Quat, axes []AxisThrust, mass float64) BurnPlan {
	local := QInvRotate(rot, dvWorld)
	plans := []AxisPlan{}
	tMax, sumAbs := 0.0, 0.0
	for i := 0; i < 3; i++ {
		comp := local[i]
		if math.Abs(comp) < 1e-9 {
			continue
		}
		k := 2*i + 1
		if comp >= 0 {
			k = 2 * i
		}
		accel := thrustAt(axes, k) / mass
		time := math.Inf(1)
		if accel > 0 {
			time = math.Abs(comp) / accel
		}
		plans = append(plans, AxisPlan{Axis: AxisNames[k], Dv: math.Abs(comp), Accel: accel, Time: time})
		tMax = jmax(tMax, time)
		sumAbs += math.Abs(comp)
	}
	for i := range plans {
		if finite(tMax) && tMax > 0 {
			plans[i].Throttle = plans[i].Time / tMax
		} else {
			plans[i].Throttle = 0
		}
	}

	bk := 0
	for k, a := range axes {
		cur := 0.0
		if bk < len(axes) {
			cur = availOrMax(axes[bk])
		}
		if availOrMax(a) > cur {
			bk = k
		}
	}
	bestAccel := thrustAt(axes, bk) / mass
	dvm := Len(dvWorld)
	var axisVec V3
	if bk>>1 < 3 {
		if bk&1 == 1 {
			axisVec[bk>>1] = -1
		} else {
			axisVec[bk>>1] = 1
		}
	}
	bestName := ""
	if bk < len(AxisNames) {
		bestName = AxisNames[bk]
	}
	bt := math.Inf(1)
	if bestAccel > 0 {
		bt = dvm / bestAccel
	}
	eff := 1.0
	if sumAbs > 0 {
		eff = dvm / sumAbs
	}
	return BurnPlan{
		Local:      local,
		Axes:       plans,
		BurnTime:   tMax,
		BestAxis:   BestAxisPlan{Axis: bestName, Accel: bestAccel, BurnTime: bt, WorldDir: QRotate(rot, axisVec)},
		Efficiency: eff,
	}
}

// AccelAlong is the max acceleration achievable along a craft-frame unit direction using all axes
// at once.
func AccelAlong(dirLocal V3, axes []AxisThrust, mass float64) float64 {
	// Each component limited independently: a * |d_i| <= A_i  ->  a = min_i A_i/|d_i|
	a := math.Inf(1)
	for i := 0; i < 3; i++ {
		d := dirLocal[i]
		if math.Abs(d) < 1e-9 {
			continue
		}
		k := 2*i + 1
		if d >= 0 {
			k = 2 * i
		}
		Ai := thrustAt(axes, k) / mass
		a = jmin(a, Ai/math.Abs(d))
	}
	if finite(a) {
		return a
	}
	return 0
}

// LocalDir is the unit direction of a world vector in the craft frame.
func LocalDir(rot Quat, world V3) V3 {
	l := QInvRotate(rot, world)
	m := Len(l)
	if m > 0 {
		return Scale(l, 1/m)
	}
	return V3{}
}
