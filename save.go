package main

// Save files → the messages the page reads (see web/src/protocol.ts).

import (
	"encoding/json"
	"math"
	"os"
	"path/filepath"
	"sort"
	"strings"
	"time"
)

const (
	tps    = 16777216.0 // ticks per second (2^24)
	upm    = 1048576.0  // fixed-point units per metre (2^20)
	cLight = 262144.0   // speed of light implied by the game's lorentzFactor values (2^18 m/s)
)

// gravitational constant in game units (float32 precision)
var gConst = float64(float32(2.5e-5))

var kinds = map[int]string{0: "SurfaceBody", 1: "GasBody", 2: "Star"}

type vec struct{ X, Y, Z float64 }
type quat struct{ X, Y, Z, W float64 }

func (v vec) a() V3          { return V3{v.X, v.Y, v.Z} }
func (q quat) a() [4]float64 { return [4]float64{q.X, q.Y, q.Z, q.W} }

// ---- save file shapes --------------------------------------------------------------------------

type saveHeader struct {
	Time int64 `json:"time"`
}

type saveRing struct {
	InnerRadius float64      `json:"innerRadius"`
	OuterRadius float64      `json:"outerRadius"`
	Axis        vec          `json:"axis"`
	Regions     []saveRegion `json:"regions"`
}

// saveRegion is one band of a belt (the regions split the belt into equal-width rings, inner first).
type saveRegion struct {
	Density float64        `json:"density"`
	Basis   []saveMaterial `json:"basis"`
	Core    []saveMaterial `json:"core"`
	Mantle  []saveMaterial `json:"mantle"`
	Crust   []saveMaterial `json:"crust"`
}

type saveMaterial struct {
	ID    string  `json:"id"`
	Count float64 `json:"count"`
}

type saveBody struct {
	UID         uint64     `json:"uid"`
	Name        string     `json:"name"`
	Type        int        `json:"type"`
	Position    vec        `json:"position"`
	Rotation    quat       `json:"rotation"`
	Mass        float64    `json:"mass"`
	Radius      float64    `json:"radius"`
	AngularSpin vec        `json:"angularSpin"`
	Orbits      uint64     `json:"orbits"`
	OrbitalX    vec        `json:"orbitalX"`
	OrbitalZ    vec        `json:"orbitalZ"`
	Rings       []saveRing `json:"rings"`
}

type saveConstruct struct {
	UID             uint64            `json:"uid"`
	Name            string            `json:"name"`
	Position        vec               `json:"position"`
	Rotation        quat              `json:"rotation"`
	Velocity        vec               `json:"velocity"`
	AngularVelocity vec               `json:"angularVelocity"`
	Anchor          uint64            `json:"anchor"`
	LockOn          uint64            `json:"lockOn"`
	Blocks          []json.RawMessage `json:"blocks"`
}

type savePlayer struct {
	OccupyingC uint64                `json:"occupyingC"`
	OccupyingP struct{ X, Y, Z int } `json:"occupyingP"`
}

// ---- protocol messages -------------------------------------------------------------------------

type V3 [3]float64

type ringInfo struct {
	Inner        float64      `json:"inner"`
	Outer        float64      `json:"outer"`
	Axis         V3           `json:"axis"`
	MotionNormal V3           `json:"motionNormal"`
	Asteroids    int          `json:"asteroids"`
	Regions      []ringRegion `json:"regions"`
}

// ringRegion is one equal-width band of a belt and what its asteroids are made of.
type ringRegion struct {
	Inner   float64 `json:"inner"`
	Outer   float64 `json:"outer"`
	Density float64 `json:"density"`
	// Ores are the materials other than plain rock, most abundant first (by share of each layer).
	Ores []string `json:"ores"`
}

type bodyInfo struct {
	UID                uint64     `json:"uid"`
	Name               string     `json:"name"`
	Kind               string     `json:"kind"`
	Parent             *uint64    `json:"parent,omitempty"`
	Mass               float64    `json:"mass"`
	Radius             float64    `json:"radius"`
	SoiRadius          any        `json:"soiRadius"` // number, or "Infinity" for the root
	OrbitalRadius      float64    `json:"orbitalRadius"`
	OrbitalTrueSpeed   float64    `json:"orbitalTrueSpeed"`
	OrbitalPeriodTicks float64    `json:"orbitalPeriodTicks"`
	OrbitalX           V3         `json:"orbitalX"`
	OrbitalZ           V3         `json:"orbitalZ"`
	AngularSpin        V3         `json:"angularSpin"`
	InitialRotation    [4]float64 `json:"initialRotation"`
	Rings              []ringInfo `json:"rings"`
	// OrbitPath is one full orbit around the parent as a closed polyline (m, relative to the parent), for drawing.
	OrbitPath []V3 `json:"orbitPath,omitempty"`

	soi float64
}

type systemMsg struct {
	Type          string     `json:"type"`
	G             float64    `json:"g"`
	TicksPerSec   float64    `json:"ticksPerSecond"`
	UnitsPerMeter float64    `json:"unitsPerMeter"`
	Bodies        []bodyInfo `json:"bodies"`
}

type bodyState struct {
	UID uint64     `json:"uid"`
	Pos V3         `json:"pos"`
	Rot [4]float64 `json:"rot"`
}

type craftSummary struct {
	UID      uint64 `json:"uid"`
	Name     string `json:"name"`
	Ref      uint64 `json:"ref"`
	Pos      V3     `json:"pos"`
	Vel      V3     `json:"vel"`
	RelPos   V3     `json:"relPos"` // relative to Ref
	RelVel   V3     `json:"relVel"`
	Anchored bool   `json:"anchored"`
}

type axisThrust struct {
	Available float64 `json:"available"`
	Max       float64 `json:"max"`
	Count     int     `json:"count"`
}

type craftDetail struct {
	UID          uint64 `json:"uid"`
	Name         string `json:"name"`
	Ref          uint64 `json:"ref"`
	Pos          V3     `json:"pos"`
	RelPos       V3     `json:"relPos"`
	Vel          V3     `json:"vel"`
	absVel       V3
	Rot          [4]float64     `json:"rot"`
	Mass         float64        `json:"mass"`
	DryMass      float64        `json:"dryMass"`
	StackMass    float64        `json:"stackMass"`
	StackDryMass float64        `json:"stackDryMass"`
	Docked       []any          `json:"docked"`
	FluidNets    []any          `json:"fluidNets"`
	Trackers     []any          `json:"trackers,omitempty"`
	Thrust       map[string]any `json:"thrust"`
}

type tickMsg struct {
	Type    string       `json:"type"`
	Ticks   int64        `json:"ticks"`
	Seconds float64      `json:"seconds"`
	Bodies  []bodyState  `json:"bodies"`
	Focus   *craftDetail `json:"focus,omitempty"`
	// Flight: the focus ship's readouts, worked out by the planning session (see flight.go).
	Flight *flightInfo    `json:"flight,omitempty"`
	Crafts []craftSummary `json:"crafts"`
}

type state struct {
	system systemMsg
	tick   tickMsg // at the save's own time
	names  map[uint64]string
	notes  []string
	// for advancing to "now" (see propagate.go)
	bodies   map[uint64]*bodyInfo
	rootPos  map[uint64]V3
	craftRel map[uint64][2]V3 // construct -> position, velocity relative to its reference body
	savedAt  time.Time        // wall-clock time the autosave was written
}

func (s *state) bodyName(uid uint64) string { return s.names[uid] }

// ---- vector helpers ----------------------------------------------------------------------------

func add(a, b V3) V3           { return V3{a[0] + b[0], a[1] + b[1], a[2] + b[2]} }
func sub(a, b V3) V3           { return V3{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }
func scale(a V3, k float64) V3 { return V3{a[0] * k, a[1] * k, a[2] * k} }
func dot(a, b V3) float64      { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }
func length(a V3) float64      { return math.Sqrt(dot(a, a)) }

func readJSON(dir, name string, v any) error {
	b, err := os.ReadFile(filepath.Join(dir, name))
	if err != nil {
		return err
	}
	return json.Unmarshal(b, v)
}

// ---- conversion ----------------------------------------------------------------------------------

type rail struct {
	R, vT, phi float64
	X, Z       V3
	parent     uint64
}

func loadSave(dir string, focusUID uint64, ct *content) (*state, error) {
	var header saveHeader
	var astro struct {
		Bodies []saveBody `json:"bodies"`
	}
	var constructs struct {
		E []saveConstruct `json:"e"`
	}
	var players struct {
		E []savePlayer `json:"e"`
	}
	if err := readJSON(dir, "header.json", &header); err != nil {
		return nil, err
	}
	if err := readJSON(dir, "astronomy.json", &astro); err != nil {
		return nil, err
	}
	if err := readJSON(dir, "constructs.json", &constructs); err != nil {
		return nil, err
	}
	_ = readJSON(dir, "players.json", &players) // optional

	ticks := header.Time
	seconds := float64(ticks) / tps
	raw := map[uint64]saveBody{}
	pos := map[uint64]V3{}
	for _, b := range astro.Bodies {
		raw[b.UID] = b
		pos[b.UID] = scale(b.Position.a(), 1/upm)
	}

	st := &state{names: map[uint64]string{}}
	rails := map[uint64]rail{}
	for _, b := range astro.Bodies {
		info := bodyInfo{
			UID: b.UID, Name: b.Name, Kind: kinds[b.Type], Mass: b.Mass, Radius: b.Radius,
			SoiRadius: "Infinity", AngularSpin: b.AngularSpin.a(), InitialRotation: b.Rotation.a(),
			Rings: []ringInfo{}, soi: math.Inf(1),
		}
		if info.Kind == "" {
			info.Kind = "SurfaceBody"
		}
		st.names[b.UID] = b.Name
		for _, r := range b.Rings {
			ax := r.Axis.a()
			// motion direction isn't in the save (it comes from the asteroids); assume the axis sign
			info.Rings = append(info.Rings, ringInfo{Inner: r.InnerRadius, Outer: r.OuterRadius, Axis: ax, MotionNormal: ax,
				Regions: ringRegions(r)})
		}
		if p, ok := raw[b.Orbits]; ok && b.Orbits != 0 {
			parent := p.UID
			info.Parent = &parent
			Xs, Zs := b.OrbitalX.a(), b.OrbitalZ.a()
			R := length(Xs)
			X, Z := scale(Xs, 1/R), scale(Zs, 1/length(Zs))
			vT := math.Sqrt(gConst * p.Mass / R)
			gamma := float64(float32(1 / math.Sqrt(1-vT*vT/(cLight*cLight))))
			P0 := 2 * math.Pi * R / vT * gamma * tps
			// phase at save time from the saved position: offset = R(sinφ X + cosφ Z)
			off := sub(pos[b.UID], pos[p.UID])
			phi := math.Atan2(dot(off, X), dot(off, Z))
			if phi < 0 {
				phi += 2 * math.Pi
			}
			// nearest period to P0 with (ticks mod P)/P == φ/2π: the client's rails then reproduce the
			// saved position exactly at save time (removes the tiny period error accumulated since t=0)
			P := P0
			if k := math.Round(float64(ticks)/P0 - phi/(2*math.Pi)); k > 0 {
				P = float64(ticks) / (k + phi/(2*math.Pi))
			}
			info.soi = R * math.Pow(b.Mass/p.Mass, 0.4)
			info.SoiRadius = info.soi
			info.OrbitalRadius, info.OrbitalTrueSpeed, info.OrbitalPeriodTicks = R, vT, P
			info.OrbitalX, info.OrbitalZ = X, Z
			rails[b.UID] = rail{R: R, vT: vT, phi: phi, X: X, Z: Z, parent: parent}
		}
		st.system.Bodies = append(st.system.Bodies, info)
	}
	st.system.Type, st.system.G, st.system.TicksPerSec, st.system.UnitsPerMeter = "system", gConst, tps, upm

	// absolute body velocity at save time (rails, variant "sinX+cosZ")
	var bodyVel func(uid uint64) V3
	bodyVel = func(uid uint64) V3 {
		r, ok := rails[uid]
		if !ok {
			return V3{}
		}
		local := add(scale(r.X, r.vT*math.Cos(r.phi)), scale(r.Z, -r.vT*math.Sin(r.phi)))
		return add(bodyVel(r.parent), local)
	}
	infos := map[uint64]*bodyInfo{}
	var root *bodyInfo
	for i := range st.system.Bodies {
		b := &st.system.Bodies[i]
		infos[b.UID] = b
		if b.Parent == nil && root == nil {
			root = b
		}
	}
	depth := func(uid uint64) int {
		d := 0
		for b := infos[uid]; b != nil && b.Parent != nil; b = infos[*b.Parent] {
			d++
		}
		return d
	}
	refFor := func(p V3) uint64 { // deepest body whose SoI contains p
		best := root
		for _, b := range infos {
			if b.Parent == nil {
				continue
			}
			if length(sub(p, pos[b.UID])) < b.soi && depth(b.UID) > depth(best.UID) {
				best = b
			}
		}
		return best.UID
	}

	for _, b := range st.system.Bodies {
		st.tick.Bodies = append(st.tick.Bodies, bodyState{UID: b.UID, Pos: pos[b.UID], Rot: b.InitialRotation})
	}
	var occupying uint64
	if len(players.E) > 0 {
		occupying = players.E[0].OccupyingC
	}
	type built struct {
		c      saveConstruct
		detail *craftDetail
	}
	var all []built
	for _, c := range constructs.E {
		p := scale(c.Position.a(), 1/upm)
		abs := c.Velocity.a()
		ref := refFor(p)
		st.tick.Crafts = append(st.tick.Crafts, craftSummary{UID: c.UID, Name: c.Name, Ref: ref, Pos: p, Vel: abs, Anchored: c.Anchor != 0})
		zeroAxes := make([]axisThrust, 6)
		all = append(all, built{c, &craftDetail{
			UID: c.UID, Name: c.Name, Ref: ref, Pos: p, RelPos: sub(p, pos[ref]),
			Vel: sub(abs, bodyVel(ref)), absVel: abs, Rot: c.Rotation.a(),
			Docked: []any{}, FluidNets: []any{},
			Thrust: map[string]any{"axes": zeroAxes, "thrusters": []any{}},
		}})
	}
	// focus: requested uid, else the construct the player occupies, else the biggest
	pick := func(uid uint64) *craftDetail {
		for _, b := range all {
			if uid != 0 && b.c.UID == uid {
				return b.detail
			}
		}
		return nil
	}
	st.tick.Focus = pick(focusUID)
	if st.tick.Focus == nil {
		st.tick.Focus = pick(occupying)
	}
	if st.tick.Focus == nil && len(all) > 0 {
		sort.Slice(all, func(i, j int) bool { return len(all[i].c.Blocks) > len(all[j].c.Blocks) })
		st.tick.Focus = all[0].detail
	}
	if f := st.tick.Focus; f != nil {
		applyShip(st, f, constructs.E, players.E, ct)
	}
	st.bodies, st.rootPos, st.craftRel = map[uint64]*bodyInfo{}, map[uint64]V3{}, map[uint64][2]V3{}
	for i := range st.system.Bodies {
		b := &st.system.Bodies[i]
		st.bodies[b.UID] = b
		if b.Parent == nil {
			st.rootPos[b.UID] = pos[b.UID]
		}
	}
	for _, c := range st.tick.Crafts {
		st.craftRel[c.UID] = [2]V3{sub(c.Pos, pos[c.Ref]), sub(c.Vel, bodyVel(c.Ref))}
	}
	st.fillOrbitPaths()
	if fi, err := os.Stat(filepath.Join(dir, "header.json")); err == nil {
		st.savedAt = fi.ModTime()
	}
	st.tick.Type, st.tick.Ticks, st.tick.Seconds = "tick", ticks, seconds
	if st.tick.Crafts == nil {
		st.tick.Crafts = []craftSummary{}
	}
	return st, nil
}

// applyShip fills mass / thrust / propellant for the focus construct from the content definitions,
// with axes in the active cabin's frame, plus everything docked to it (lockOn).
func applyShip(st *state, f *craftDetail, all []saveConstruct, players []savePlayer, ct *content) {
	var self *saveConstruct
	for i := range all {
		if all[i].UID == f.UID {
			self = &all[i]
		}
	}
	if self == nil {
		return
	}
	var seat *[3]int
	for _, p := range players {
		if p.OccupyingC == f.UID {
			seat = &[3]int{p.OccupyingP.X, p.OccupyingP.Y, p.OccupyingP.Z}
		}
	}
	// docked set: everything reachable through docking clamps and couplers/contacts (lockOn is only
	// the selected target, never a dock)
	byUID := map[uint64]*saveConstruct{}
	for i := range all {
		byUID[all[i].UID] = &all[i]
	}
	linked := func(c *saveConstruct) []uint64 {
		var out []uint64
		for _, r := range c.Blocks {
			var b saveBlock
			if json.Unmarshal(r, &b) != nil || !(strings.Contains(b.ID, "clamp") || strings.Contains(b.ID, "coupler") || strings.Contains(b.ID, "contact")) {
				continue
			}
			var cs couplerState
			if json.Unmarshal([]byte(b.State), &cs) == nil && cs.IsOn && cs.Connected != 0 && cs.Connected != c.UID {
				out = append(out, cs.Connected)
			}
		}
		return out
	}
	seen := map[uint64]bool{self.UID: true}
	queue := []uint64{self.UID}
	ships := []shipRaw{{self.UID, self.Blocks}}
	for len(queue) > 0 {
		cur := byUID[queue[0]]
		queue = queue[1:]
		if cur == nil {
			continue
		}
		for _, id := range linked(cur) {
			if o := byUID[id]; o != nil && !seen[id] {
				seen[id] = true
				queue = append(queue, id)
				ships = append(ships, shipRaw{o.UID, o.Blocks})
			}
		}
	}
	si := describeStack(ct, ships, seat)
	f.Mass, f.DryMass = si.mass, si.dry
	f.StackMass, f.StackDryMass = si.mass, si.dry
	for _, sh := range ships[1:] { // docked ships: mass counts, engines don't
		o := byUID[sh.uid]
		d := describeShip(ct, o.UID, o.Blocks, nil)
		f.StackMass += d.mass
		f.StackDryMass += d.dry
		f.Docked = append(f.Docked, map[string]any{"uid": o.UID, "name": o.Name, "mass": d.mass})
	}
	f.Thrust = map[string]any{"axes": si.axes, "thrusters": si.thrusters}
	for _, t := range si.trackers {
		f.Trackers = append(f.Trackers, t)
	}
	f.FluidNets = []any{}
	for _, n := range si.nets {
		f.FluidNets = append(f.FluidNets, n)
	}
	if si.hasSeat { // the craft frame the page uses for axes = the cabin's frame
		f.Rot = qmul(f.Rot, si.seatQ)
	}
	st.notes = append(st.notes, si.notes...)
}

// fillOrbitPaths gives every body its orbit as a closed polyline relative to its parent (257 points
// over one period, the first repeated at the end).
func (st *state) fillOrbitPaths() {
	for i := range st.system.Bodies {
		b := &st.system.Bodies[i]
		if b.Parent == nil || b.OrbitalPeriodTicks <= 0 {
			continue
		}
		period := b.OrbitalPeriodTicks / tps
		path := make([]V3, 0, 257)
		for k := 0; k < 256; k++ {
			r, _ := st.railLocal(b.UID, period*float64(k)/256)
			path = append(path, V3{math.Round(r[0]), math.Round(r[1]), math.Round(r[2])})
		}
		b.OrbitPath = append(path, path[0])
	}
}

// ringRegions splits a belt into its regions: equal-width bands from the inner edge out.
func ringRegions(r saveRing) []ringRegion {
	out := []ringRegion{}
	n := len(r.Regions)
	w := (r.OuterRadius - r.InnerRadius) / float64(max(n, 1))
	for i, g := range r.Regions {
		share := map[string]float64{}
		for _, layer := range [][]saveMaterial{g.Basis, g.Core, g.Mantle, g.Crust} {
			tot := 0.0
			for _, m := range layer {
				tot += m.Count
			}
			for _, m := range layer {
				if tot > 0 {
					share[m.ID] += m.Count / tot
				}
			}
		}
		var ores []string
		for id := range share {
			if id != "voxel.rock" {
				ores = append(ores, id)
			}
		}
		sort.Slice(ores, func(a, b int) bool {
			if share[ores[a]] != share[ores[b]] {
				return share[ores[a]] > share[ores[b]]
			}
			return ores[a] < ores[b]
		})
		for k, id := range ores {
			ores[k] = strings.ReplaceAll(strings.TrimPrefix(id, "voxel."), "_", " ")
		}
		if ores == nil {
			ores = []string{}
		}
		out = append(out, ringRegion{Inner: r.InnerRadius + float64(i)*w, Outer: r.InnerRadius + float64(i+1)*w, Density: g.Density, Ores: ores})
	}
	return out
}
