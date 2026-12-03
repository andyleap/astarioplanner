package orbit

import (
	"bytes"
	"encoding/json"
	"math"
	"strconv"
)

// Input data types mirroring web/src/protocol.ts (only what the engine needs). JSON tags match the
// TypeScript field names so the wire messages and fixtures unmarshal directly.

// Num is a number that may also arrive as the string "Infinity", "-Infinity" or "NaN".
type Num float64

// UnmarshalJSON accepts numbers and the strings "Infinity", "-Infinity", "NaN".
func (n *Num) UnmarshalJSON(b []byte) error {
	b = bytes.TrimSpace(b)
	if len(b) == 0 || string(b) == "null" {
		return nil
	}
	if b[0] == '"' {
		var s string
		if err := json.Unmarshal(b, &s); err != nil {
			return err
		}
		switch s {
		case "Infinity", "+Infinity":
			*n = Num(math.Inf(1))
		case "-Infinity":
			*n = Num(math.Inf(-1))
		case "NaN":
			*n = Num(math.NaN())
		default:
			f, err := strconv.ParseFloat(s, 64)
			if err != nil {
				return err
			}
			*n = Num(f)
		}
		return nil
	}
	var f float64
	if err := json.Unmarshal(b, &f); err != nil {
		return err
	}
	*n = Num(f)
	return nil
}

// MarshalJSON writes non-finite values as the strings the wire format uses.
func (n Num) MarshalJSON() ([]byte, error) {
	f := float64(n)
	switch {
	case math.IsInf(f, 1):
		return []byte(`"Infinity"`), nil
	case math.IsInf(f, -1):
		return []byte(`"-Infinity"`), nil
	case math.IsNaN(f):
		return []byte(`"NaN"`), nil
	}
	return json.Marshal(f)
}

// AxisNames is the axes order: +X, -X, +Y, -Y, +Z, -Z (direction of the push on the ship, cockpit frame).
var AxisNames = [6]string{"+X", "-X", "+Y", "-Y", "+Z", "-Z"}

// System is the solar system.
type System struct {
	G              float64    `json:"g"`
	TicksPerSecond float64    `json:"ticksPerSecond"`
	UnitsPerMeter  float64    `json:"unitsPerMeter"`
	Bodies         []BodyInfo `json:"bodies"`
}

// BodyInfo is a star, planet or moon. Bodies move on circular rails around their parent.
type BodyInfo struct {
	UID                uint64     `json:"uid"`
	Name               string     `json:"name"`
	Kind               string     `json:"kind"`
	Parent             *uint64    `json:"parent,omitempty"`
	Mass               float64    `json:"mass"`
	Radius             float64    `json:"radius"`
	SoiRadius          Num        `json:"soiRadius"`
	OrbitalRadius      float64    `json:"orbitalRadius"`
	OrbitalTrueSpeed   float64    `json:"orbitalTrueSpeed"`
	OrbitalPeriodTicks float64    `json:"orbitalPeriodTicks"`
	OrbitalX           V3         `json:"orbitalX"`
	OrbitalZ           V3         `json:"orbitalZ"`
	AngularSpin        V3         `json:"angularSpin"`
	InitialRotation    Quat       `json:"initialRotation"`
	Rings              []RingInfo `json:"rings,omitempty"`
	OrbitPath          []V3       `json:"orbitPath,omitempty"`
}

// RingInfo is an asteroid belt around a body.
type RingInfo struct {
	Inner        float64 `json:"inner"`
	Outer        float64 `json:"outer"`
	Axis         V3      `json:"axis"`
	MotionNormal *V3     `json:"motionNormal,omitempty"`
}

// BodyState is a body's live position and orientation.
type BodyState struct {
	UID uint64 `json:"uid"`
	Pos V3     `json:"pos"`
	Rot Quat   `json:"rot"`
}

// Tick is the save advanced to "now" (only what the engine needs).
type Tick struct {
	Ticks   float64        `json:"ticks"`
	Seconds float64        `json:"seconds"`
	Bodies  []BodyState    `json:"bodies"`
	Focus   *CraftDetail   `json:"focus,omitempty"`
	Crafts  []CraftSummary `json:"crafts"`
}

// CraftSummary is a construct in the save, for drawing.
type CraftSummary struct {
	UID      uint64  `json:"uid"`
	Name     string  `json:"name"`
	Ref      *uint64 `json:"ref,omitempty"`
	Pos      V3      `json:"pos"`
	Vel      V3      `json:"vel"`
	RelPos   *V3     `json:"relPos,omitempty"`
	RelVel   *V3     `json:"relVel,omitempty"`
	Anchored bool    `json:"anchored"`
}

// DockedCraft is something docked to the focus ship.
type DockedCraft struct {
	UID  uint64  `json:"uid"`
	Name string  `json:"name"`
	Mass float64 `json:"mass"`
}

// CraftDetail is the ship being planned for.
type CraftDetail struct {
	UID  uint64  `json:"uid"`
	Name string  `json:"name"`
	Ref  *uint64 `json:"ref,omitempty"`
	Pos  V3      `json:"pos"`
	// RelPos / Vel: position relative to Ref, and world velocity.
	RelPos V3 `json:"relPos"`
	Vel    V3 `json:"vel"`
	// Rot is the orientation of the active cabin (the frame the thrust axes are given in).
	Rot          Quat           `json:"rot"`
	Mass         float64        `json:"mass"`
	DryMass      float64        `json:"dryMass"`
	StackMass    float64        `json:"stackMass"`
	StackDryMass float64        `json:"stackDryMass"`
	Docked       []DockedCraft  `json:"docked"`
	FluidNets    []FluidNetInfo `json:"fluidNets,omitempty"`
	Trackers     []TrackerBlock `json:"trackers,omitempty"`
	Thrust       ThrustInfo     `json:"thrust"`
}

// ThrustInfo is the per-axis and per-thruster thrust of a craft.
type ThrustInfo struct {
	Axes      []AxisThrust   `json:"axes"`
	Thrusters []ThrusterInfo `json:"thrusters"`
}

// AxisThrust is the thrust on one craft axis (index = AxisNames).
type AxisThrust struct {
	// Available is the thrust available on this axis now (N).
	Available float64 `json:"available"`
	Max       float64 `json:"max"`
	Count     int     `json:"count"`
}

// ThrusterInfo is one thruster kind/direction group.
type ThrusterInfo struct {
	Kind string `json:"kind"`
	// Dir is an index into AxisNames.
	Dir       int     `json:"dir"`
	Available float64 `json:"available"`
	Max       float64 `json:"max"`
	// Nets indexes CraftDetail.FluidNets this thruster draws from (nil = no data).
	Nets []int `json:"nets,omitempty"`
	// VeHint is the exhaust velocity (m/s) for the propellant it can reach; 0 = propellant-free/unknown.
	VeHint float64 `json:"veHint,omitempty"`
	// Power is the electric power (W) it draws at full thrust (ion); 0 = none, or switched off.
	Power float64 `json:"power,omitempty"`
}

// FluidInfo is one fluid in a propellant network.
type FluidInfo struct {
	ID     string  `json:"id"`
	Name   string  `json:"name"`
	MassKg float64 `json:"massKg"`
}

// FluidNetInfo is a propellant feed.
type FluidNetInfo struct {
	Index  int         `json:"index"`
	MassKg float64     `json:"massKg"`
	Fluids []FluidInfo `json:"fluids"`
}

// TrackerBlock is an attitude tracker block.
type TrackerBlock struct {
	Pos [3]float64 `json:"pos"`
	// Forward is the axis index (AxisNames) in the cockpit frame that the tracker points.
	Forward int    `json:"forward"`
	On      bool   `json:"on"`
	Mode    string `json:"mode"`
	Invert  bool   `json:"invert"`
}

// MassOf is the mass including everything docked to the craft.
func MassOf(f *CraftDetail) float64 {
	if f.StackMass > 0 {
		return f.StackMass
	}
	return f.Mass
}

// DryMassOf is the dry mass including everything docked to the craft.
func DryMassOf(f *CraftDetail) float64 {
	if f.StackDryMass > 0 {
		return f.StackDryMass
	}
	return f.DryMass
}

// availOrMax is JavaScript `a.available || a.max`.
func availOrMax(a AxisThrust) float64 {
	if truthy(a.Available) {
		return a.Available
	}
	return a.Max
}

// thrustAt is JavaScript `axes[k]?.available || axes[k]?.max || 0`.
func thrustAt(axes []AxisThrust, k int) float64 {
	if k < 0 || k >= len(axes) {
		return 0
	}
	if v := availOrMax(axes[k]); truthy(v) {
		return v
	}
	return 0
}
