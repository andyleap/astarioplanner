package main

// Outgoing message shapes for the planning session (see web/src/protocol.ts). Go's encoding/json
// rejects NaN and ±Inf, so every float that can be non-finite is an F, which writes them as the
// strings "Infinity", "-Infinity" and "NaN" (the client turns them back into numbers).

import (
	"math"
	"strconv"

	"github.com/andyleap/astarioplanner/orbit"
)

// F is a float64 that marshals non-finite values as strings.
type F float64

// MarshalJSON writes the number, or "Infinity" / "-Infinity" / "NaN".
func (f F) MarshalJSON() ([]byte, error) {
	x := float64(f)
	switch {
	case math.IsNaN(x):
		return []byte(`"NaN"`), nil
	case math.IsInf(x, 1):
		return []byte(`"Infinity"`), nil
	case math.IsInf(x, -1):
		return []byte(`"-Infinity"`), nil
	}
	return strconv.AppendFloat(nil, x, 'g', -1, 64), nil
}

// UnmarshalJSON reads a number or one of the non-finite strings.
func (f *F) UnmarshalJSON(b []byte) error {
	var n orbit.Num
	if err := n.UnmarshalJSON(b); err != nil {
		return err
	}
	*f = F(n)
	return nil
}

// P3 is a vector on the wire.
type P3 [3]F

func p3(v orbit.V3) P3 { return P3{F(v[0]), F(v[1]), F(v[2])} }

// r1 rounds to 0.1 m (polylines and anchors: keeps messages small).
func r1(x float64) F { return F(math.Round(x*10) / 10) }

func p3r(v orbit.V3) P3 { return P3{r1(v[0]), r1(v[1]), r1(v[2])} }

func fptr(x float64) *F { f := F(x); return &f }

// fptrFinite is nil when x isn't finite.
func fptrFinite(x float64) *F {
	if math.IsNaN(x) || math.IsInf(x, 0) {
		return nil
	}
	return fptr(x)
}

// ---- tick additions ------------------------------------------------------------------------------

type dvInfo struct {
	Axis       int      `json:"axis"`
	Dv         F        `json:"dv"`
	Ve         F        `json:"ve"`
	Unknown    []string `json:"unknown"`
	Propellant F        `json:"propellant"`
	Source     string   `json:"source"`
}

type hudClock struct {
	Label    string `json:"label"`
	LonLabel string `json:"lonLabel"`
	LatLabel string `json:"latLabel"`
}

type hudReading struct {
	hudClock
	Speed F `json:"speed"`
	PeKm  F `json:"peKm"`
	ApKm  F `json:"apKm"`
}

type thrusterKindInfo struct {
	Kind    string `json:"kind"`
	Label   string `json:"label"`
	Count   int    `json:"count"`
	Force   F      `json:"force"`
	Enabled bool   `json:"enabled"`
}

type flightInfo struct {
	Ref      uint64             `json:"ref"`
	Altitude F                  `json:"altitude"`
	Speed    F                  `json:"speed"`
	Pe       F                  `json:"pe"`
	Ap       F                  `json:"ap"`
	E        F                  `json:"e"`
	Inc      F                  `json:"inc"`
	Period   F                  `json:"period"`
	Gravity  F                  `json:"gravity"`
	Twr      F                  `json:"twr"`
	Pro      P3                 `json:"pro"`
	Nrm      P3                 `json:"nrm"`
	Rad      P3                 `json:"rad"`
	Hud      *hudClock          `json:"hud,omitempty"`
	Dv       dvInfo             `json:"dv"`
	DvByAxis []*F               `json:"dvByAxis"`
	Kinds    []thrusterKindInfo `json:"kinds"`
}

// ---- the shared plan -----------------------------------------------------------------------------------

// planSettings are the planner inputs as typed (strings for number fields).
type planSettings struct {
	Alt       string `json:"alt"`
	Plane     string `json:"plane"`
	Inc       string `json:"inc"`
	Lead      string `json:"lead"`
	Objective string `json:"objective"`
	Budget    string `json:"budget"`
	Capture   bool   `json:"capture"`
	Standoff  string `json:"standoff"`
	Avoid     bool   `json:"avoid"`
	Clear     string `json:"clear"`
	// Cruise: plan transfers with the main engines near planets and the ion drive for the cruise.
	Cruise bool `json:"cruise"`
	// Orbit change around the current body: Pe / Ap altitudes (m; blank Pe = keep the current Pe,
	// blank Ap = circular), plane ("keep", "y", "belt:i") and inclination from it (deg).
	OrbitPe    string `json:"orbitPe"`
	OrbitAp    string `json:"orbitAp"`
	OrbitPlane string `json:"orbitPlane"`
	OrbitInc   string `json:"orbitInc"`
}

// settingsPatch is a partial planSettings (the "settings" command).
type settingsPatch struct {
	Alt        *string `json:"alt"`
	Plane      *string `json:"plane"`
	Inc        *string `json:"inc"`
	Lead       *string `json:"lead"`
	Objective  *string `json:"objective"`
	Budget     *string `json:"budget"`
	Capture    *bool   `json:"capture"`
	Standoff   *string `json:"standoff"`
	Avoid      *bool   `json:"avoid"`
	Clear      *string `json:"clear"`
	Cruise     *bool   `json:"cruise"`
	OrbitPe    *string `json:"orbitPe"`
	OrbitAp    *string `json:"orbitAp"`
	OrbitPlane *string `json:"orbitPlane"`
	OrbitInc   *string `json:"orbitInc"`
}

func (s *planSettings) merge(p settingsPatch) {
	set := func(dst *string, v *string) {
		if v != nil {
			*dst = *v
		}
	}
	set(&s.Alt, p.Alt)
	set(&s.Plane, p.Plane)
	set(&s.Inc, p.Inc)
	set(&s.Lead, p.Lead)
	if p.Objective != nil && (*p.Objective == "minDv" || *p.Objective == "fastest") {
		s.Objective = *p.Objective
	}
	set(&s.Budget, p.Budget)
	if p.Capture != nil {
		s.Capture = *p.Capture
	}
	set(&s.Standoff, p.Standoff)
	if p.Avoid != nil {
		s.Avoid = *p.Avoid
	}
	set(&s.Clear, p.Clear)
	if p.Cruise != nil {
		s.Cruise = *p.Cruise
	}
	set(&s.OrbitPe, p.OrbitPe)
	set(&s.OrbitAp, p.OrbitAp)
	set(&s.OrbitPlane, p.OrbitPlane)
	set(&s.OrbitInc, p.OrbitInc)
}

type statusMsg struct {
	Busy bool   `json:"busy"`
	Text string `json:"text"`
}

type burnTableAxis struct {
	Axis     string `json:"axis"`
	Dv       F      `json:"dv"`
	Throttle F      `json:"throttle"`
	Time     F      `json:"time"`
}

type burnTable struct {
	Axes         []burnTableAxis `json:"axes"`
	BurnTime     F               `json:"burnTime"`
	Efficiency   F               `json:"efficiency"`
	BestAxis     string          `json:"bestAxis"`
	BestBurnTime F               `json:"bestBurnTime"`
}

type burnHoldMsg struct {
	Axis         int    `json:"axis"`
	Key          string `json:"key"`
	Name         string `json:"name"`
	Word         string `json:"word"`
	Does         string `json:"does"`
	Dv           F      `json:"dv"`
	Begin        F      `json:"begin"`
	Release      F      `json:"release"`
	ReleaseClock string `json:"releaseClock,omitempty"`
}

type trackerSettingMsg struct {
	Tracker string `json:"tracker"`
	Mode    string `json:"mode"`
	Invert  bool   `json:"invert"`
}

type burnScheduleMsg struct {
	NodeID     int                 `json:"nodeId"`
	Start      F                   `json:"start"`
	End        F                   `json:"end"`
	Problem    string              `json:"problem,omitempty"`
	Settings   []trackerSettingMsg `json:"settings"`
	Holds      []burnHoldMsg       `json:"holds"`
	HudStart   *hudReading         `json:"hudStart,omitempty"`
	HudEnd     *hudReading         `json:"hudEnd,omitempty"`
	StartClock string              `json:"startClock,omitempty"`
	FpaDeg     *F                  `json:"fpaDeg,omitempty"`
	ClockTick  *F                  `json:"clockTick,omitempty"`
}

type nodeMsg struct {
	ID         int              `json:"id"`
	T          F                `json:"t"`
	Dv         P3               `json:"dv"`
	Track      string           `json:"track,omitempty"`
	Circular   bool             `json:"circular,omitempty"`
	DvMag      F                `json:"dvMag"`
	Start      F                `json:"start"`
	End        F                `json:"end"`
	StartClock string           `json:"startClock,omitempty"`
	EndClock   string           `json:"endClock,omitempty"`
	Table      *burnTable       `json:"table,omitempty"`
	Schedule   *burnScheduleMsg `json:"schedule,omitempty"`
	NoTrackers bool             `json:"noTrackers,omitempty"`
	// Kinds are the thruster kinds this burn fires (absent = every kind enabled for planning).
	Kinds []string `json:"kinds,omitempty"`
	// StopAtEntry: stop this burn early if the ship enters another body's SoI (ion cruise).
	StopAtEntry bool `json:"stopAtEntry,omitempty"`
	// Hold (vector free-aim): the attitude to hold during the burn.
	Hold *holdMsg `json:"hold,omitempty"`
	// Energy is the electric energy (J) the burn's ion thrusters use; 0 = none.
	Energy F `json:"energy,omitempty"`
}

// holdMsg is a vector free-aim burn: keep ship axis Axis pointing along Dir, a unit vector in the
// orbital frame [prograde, normal, radial-out] of the body whose SoI the ship is in (re-aim as
// the orbit turns), at full thrust from start to end.
type holdMsg struct {
	Dir      P3     `json:"dir"`
	Axis     int    `json:"axis"`
	AxisName string `json:"axisName"`
	// RelTo names the body the frame is taken relative to (the target of a capture burn that starts
	// before entering its SoI); empty = the body whose SoI the ship is in.
	RelTo string `json:"relTo,omitempty"`
}

type optionMsg struct {
	Dep     F  `json:"dep"`
	Tof     F  `json:"tof"`
	Arrival F  `json:"arrival"`
	DepDv   F  `json:"depDv"`
	CapDv   F  `json:"capDv"`
	Total   F  `json:"total"`
	MidDv   *F `json:"midDv,omitempty"`
}

type shipRefMsg struct {
	UID  uint64 `json:"uid"`
	Name string `json:"name"`
}

type hohmannMsg struct {
	Dv1 F `json:"dv1"`
	Dv2 F `json:"dv2"`
	Tof F `json:"tof"`
}

type phaseMsg struct {
	Current  F `json:"current"`
	Required F `json:"required"`
	WaitTime F `json:"waitTime"`
}

type ejectionMsg struct {
	NuInf         F `json:"nuInf"`
	OutOfPlaneDeg F `json:"outOfPlaneDeg"`
}

type refineMsg struct {
	Encounter bool `json:"encounter"`
	TargetPe  F    `json:"targetPe"`
	Closest   F    `json:"closest"`
}

type rendezvousMsg struct {
	Arrival  F  `json:"arrival"`
	Miss     F  `json:"miss"`
	Standoff F  `json:"standoff"`
	Drift    *F `json:"drift,omitempty"`
}

type porkchopMsg struct {
	Deps []F `json:"deps"`
	Tofs []F `json:"tofs"`
	Dv   []F `json:"dv"`
}

type planSummary struct {
	Kind           string          `json:"kind"`
	TargetName     string          `json:"targetName"`
	ViaName        string          `json:"viaName"`
	ViaRadius      F               `json:"viaRadius"`
	Ship           *shipRefMsg     `json:"ship,omitempty"`
	Options        []optionMsg     `json:"options"`
	ChosenIndex    int             `json:"chosenIndex"`
	Chosen         *optionMsg      `json:"chosen,omitempty"`
	Budget         *F              `json:"budget,omitempty"`
	IncludeCapture bool            `json:"includeCapture"`
	Hohmann        *hohmannMsg     `json:"hohmann,omitempty"`
	Phase          *phaseMsg       `json:"phase,omitempty"`
	Ejection       *ejectionMsg    `json:"ejection,omitempty"`
	Refine         *refineMsg      `json:"refine,omitempty"`
	CaptureDv      *F              `json:"captureDv,omitempty"`
	PlaneLabel     *string         `json:"planeLabel,omitempty"`
	PlaneDv        *F              `json:"planeDv,omitempty"`
	MidcourseDv    *F              `json:"midcourseDv,omitempty"`
	Rendezvous     *rendezvousMsg  `json:"rendezvous,omitempty"`
	Porkchop       *porkchopMsg    `json:"porkchop,omitempty"`
	Cruise         *cruiseMsg      `json:"cruise,omitempty"`
	Orbit          *orbitChangeMsg `json:"orbit,omitempty"`
	Notes          []string        `json:"notes"`
}

// cruiseMsg summarises a mixed-propulsion (ion cruise) plan.
type cruiseMsg struct {
	AccelDv   F `json:"accelDv"`
	BrakeDv   F `json:"brakeDv"`
	AccelTime F `json:"accelTime"`
	BrakeTime F `json:"brakeTime"`
	Coast     F `json:"coast"`
	MainDv    F `json:"mainDv"`
	Arrival   F `json:"arrival"`
}

type planStateMsg struct {
	Type          string            `json:"type"`
	Rev           int               `json:"rev"`
	Control       string            `json:"control"`
	ControlChosen bool              `json:"controlChosen"`
	FiniteBurns   bool              `json:"finiteBurns"`
	DisabledKinds []string          `json:"disabledKinds"`
	TargetBody    *uint64           `json:"targetBody,omitempty"`
	TargetShip    *uint64           `json:"targetShip,omitempty"`
	Settings      planSettings      `json:"settings"`
	Note          string            `json:"note,omitempty"`
	Status        statusMsg         `json:"status"`
	Nodes         []nodeMsg         `json:"nodes"`
	Schedules     []burnScheduleMsg `json:"schedules"`
	// Energy is the electric energy (J) the whole plan's ion burns use; 0 = none.
	Energy F            `json:"energy,omitempty"`
	Plan   *planSummary `json:"plan,omitempty"`
	// CruiseKinds / MainKinds: what an ion cruise plan would use (both non-empty = available).
	CruiseKinds []string `json:"cruiseKinds"`
	MainKinds   []string `json:"mainKinds"`
	// Live: a live craft state is coming in (live feed) instead of autosaves only.
	Live bool `json:"live"`
}

// ---- the predicted path -----------------------------------------------------------------------------------

type anchorMsg struct {
	T      F             `json:"t"`
	Bodies map[uint64]P3 `json:"bodies"`
}

type anchoredPoint struct {
	Frame  uint64 `json:"frame"`
	Anchor int    `json:"anchor"`
	R      P3     `json:"r"`
}

type sectionMsg struct {
	Frame        uint64 `json:"frame"`
	Anchor       int    `json:"anchor"`
	T0           F      `json:"t0"`
	T1           F      `json:"t1"`
	Points       []P3   `json:"points"`
	Burn         bool   `json:"burn"`
	Planned      bool   `json:"planned"`
	Node         *int   `json:"node,omitempty"`
	FirstInFrame bool   `json:"firstInFrame"`
}

type eventMsg struct {
	Kind    string  `json:"kind"`
	T       F       `json:"t"`
	Frame   uint64  `json:"frame"`
	Anchor  int     `json:"anchor"`
	Section int     `json:"section"`
	R       P3      `json:"r"`
	Alt     F       `json:"alt"`
	Body    *uint64 `json:"body,omitempty"`
}

type arrowMsg struct {
	Frame  uint64 `json:"frame"`
	Anchor int    `json:"anchor"`
	R      P3     `json:"r"`
	Dir    P3     `json:"dir"`
}

type linkMsg struct {
	A anchoredPoint `json:"a"`
	B anchoredPoint `json:"b"`
}

type approachMsg struct {
	Kind   string `json:"kind"`
	Name   string `json:"name"`
	Frame  uint64 `json:"frame"`
	Anchor int    `json:"anchor"`
	T      F      `json:"t"`
	A      P3     `json:"a"`
	B      P3     `json:"b"`
	D      F      `json:"d"`
	Vrel   *F     `json:"vrel,omitempty"`
	Radius *F     `json:"radius,omitempty"`
}

type shipOrbitMsg struct {
	Frame  uint64 `json:"frame"`
	Anchor int    `json:"anchor"`
	Points []P3   `json:"points"`
}

type predictionMsg struct {
	Type      string        `json:"type"`
	T0        F             `json:"t0"`
	Anchors   []anchorMsg   `json:"anchors"`
	Sections  []sectionMsg  `json:"sections"`
	Events    []eventMsg    `json:"events"`
	Arrows    []arrowMsg    `json:"arrows"`
	Links     []linkMsg     `json:"links"`
	Approach  *approachMsg  `json:"approach,omitempty"`
	ShipOrbit *shipOrbitMsg `json:"shipOrbit,omitempty"`
}

// orbitChangeMsg summarises an orbit change (radii in m from the body centre, dv in m/s).
type orbitChangeMsg struct {
	Rp       F `json:"rp"`
	Ra       F `json:"ra"`
	RpGot    F `json:"rpGot"`
	RaGot    F `json:"raGot"`
	ShapeDv  F `json:"shapeDv"`
	PlaneDv  F `json:"planeDv"`
	BeltTime F `json:"beltTime"`
}
