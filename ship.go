package main

// Ship physics from save data + embedded content definitions: mass, per-axis thrust, propellant.
// Works for any construct. Axes are expressed in the frame of the active cabin (the block the
// player occupies), so "+Z" is the pilot's forward, matching the in-game translation controls.

import (
	"encoding/json"
	"fmt"
	"math"
	"sort"
	"strings"
)

type saveStack struct {
	ID    string `json:"id"`
	Count int64  `json:"count"`
}

type saveSlot struct {
	Tag     string      `json:"tag"`
	Content []saveStack `json:"content"`
}

type saveBlock struct {
	ID          string                `json:"id"`
	Material    string                `json:"material"`
	Position    struct{ X, Y, Z int } `json:"position"`
	Orientation int                   `json:"orientation"`
	Items       []saveSlot            `json:"items"`
	Fluids      []saveSlot            `json:"fluids"`
	State       string                `json:"state"`
}

type shipInfo struct {
	mass, dry float64
	axes      []axisThrust
	thrusters []map[string]any
	nets      []map[string]any
	seatQ     [4]float64 // cabin orientation in the construct frame
	trackers  []map[string]any
	hasSeat   bool
	notes     []string
}

func (c *content) orientation(b int) (x, y, z V3, q [4]float64, ok bool) {
	for _, o := range c.Orientations {
		if o.B == b && len(o.X) == 3 {
			return V3{o.X[0], o.X[1], o.X[2]}, V3{o.Y[0], o.Y[1], o.Y[2]}, V3{o.Z[0], o.Z[1], o.Z[2]},
				[4]float64{o.Q[0], o.Q[1], o.Q[2], o.Q[3]}, true
		}
	}
	return
}

// blockMass: the per-material variant's mass, else the block's base mass (kg).
func (c *content) blockMass(id, material string) float64 {
	cb, ok := c.Blocks[id]
	if !ok {
		return 0
	}
	for _, m := range cb.PerMaterial {
		if m.Material == material && m.MassGrams > 0 {
			return float64(m.MassGrams) / 1000
		}
	}
	return float64(cb.BaseMassGrams) / 1000
}

// unitMass of a fluid/item unit (kg).
func (c *content) unitMass(id string) float64 {
	m, ok := c.Matter[id]
	if !ok {
		return 0
	}
	ng := m.MassPerUnitNg
	if ng == 0 {
		ng = m.MassNg
	}
	return float64(ng) / 1e12
}

func componentKind(full string) string {
	if i := strings.LastIndexByte(full, '.'); i >= 0 {
		return full[i+1:]
	}
	return full
}

func isSeat(id, component string) bool {
	s := strings.ToLower(id + " " + component)
	return strings.Contains(s, "cabin") || strings.Contains(s, "cockpit") || strings.Contains(s, "seat") || strings.Contains(s, "crew")
}

// describeShip computes mass/thrust for one construct. seatPos (block position) picks the active
// cabin; nil = the first cabin-like block, else the construct frame.
func describeShip(c *content, selfUID uint64, raw []json.RawMessage, seatPos *[3]int) shipInfo {
	return describeStack(c, []shipRaw{{selfUID, raw}}, seatPos)
}

type shipRaw struct {
	uid    uint64
	blocks []json.RawMessage
}

// describeStack: mass / thrust / propellant of ships[0], with ships[1:] docked to it. Docked ships
// contribute their tanks through coupled fluid networks but not their engines (as in the game).
func describeStack(c *content, ships []shipRaw, seatPos *[3]int) shipInfo {
	raw := ships[0].blocks
	si := shipInfo{axes: make([]axisThrust, 6), thrusters: []map[string]any{}, nets: []map[string]any{}, seatQ: [4]float64{0, 0, 0, 1}}
	if !c.usable() {
		si.notes = append(si.notes, "no content definitions embedded")
		return si
	}
	blocks := make([]saveBlock, 0, len(raw))
	for _, r := range raw {
		var b saveBlock
		if json.Unmarshal(r, &b) == nil {
			blocks = append(blocks, b)
		}
	}

	// active cabin → frame for the axes
	cabX, cabY, cabZ := V3{1, 0, 0}, V3{0, 1, 0}, V3{0, 0, 1}
	for _, b := range blocks {
		match := false
		if seatPos != nil {
			match = b.Position.X == seatPos[0] && b.Position.Y == seatPos[1] && b.Position.Z == seatPos[2]
		} else {
			match = isSeat(b.ID, c.Blocks[b.ID].Component)
		}
		if match {
			if x, y, z, q, ok := c.orientation(b.Orientation); ok {
				cabX, cabY, cabZ, si.seatQ, si.hasSeat = x, y, z, q, true
			}
			break
		}
	}

	// fluid networks: rebuilt from pipes + sockets when the content has socket data, else one pool
	parts := []graphPart{{ships[0].uid, blocks}}
	var dockedBlocks []saveBlock // global index = len(blocks) + i
	for _, sh := range ships[1:] {
		var bs []saveBlock
		for _, r := range sh.blocks {
			var b saveBlock
			if json.Unmarshal(r, &b) == nil {
				bs = append(bs, b)
			}
		}
		parts = append(parts, graphPart{sh.uid, bs})
		dockedBlocks = append(dockedBlocks, bs...)
	}
	g := c.buildFluidGraphParts(parts)
	netOfBlock := func(bi int) int { // where a block's stored fluid lives
		if !g.ok {
			return 0
		}
		if ns := g.netsOf(bi); len(ns) > 0 {
			return ns[0]
		}
		return -1
	}
	netUnits := map[int]map[string]float64{} // network root -> fluid -> units (tank contents)
	type pending struct {
		bi   int
		b    saveBlock
		kind string
		idx  int
		off  bool
	}
	var thr []pending
	for bi, b := range blocks {
		bm := c.blockMass(b.ID, b.Material)
		var itemKg, fl float64
		for _, s := range b.Items {
			for _, st := range s.Content {
				if st.ID != "" {
					itemKg += float64(st.Count) * c.unitMass(st.ID)
				}
			}
		}
		for _, s := range b.Fluids {
			for _, st := range s.Content {
				if st.ID == "" {
					continue
				}
				fl += float64(st.Count) * c.unitMass(st.ID)
				if s.Tag == "contents" { // tank contents: what the network can supply
					if n := netOfBlock(bi); n >= 0 {
						if netUnits[n] == nil {
							netUnits[n] = map[string]float64{}
						}
						netUnits[n][st.ID] += float64(st.Count)
					}
				}
			}
		}
		si.dry += bm // the game's DryMass is blocks only (cargo and fluids are wet)
		si.mass += bm + itemKg + fl

		comp := c.Blocks[b.ID].Component
		if componentKind(comp) == "Tracker" { // attitude tracker: which cabin axis it points
			if _, _, z, _, ok := c.orientation(b.Orientation); ok {
				var ts struct {
					IsOn   bool   `json:"isOn"`
					Mode   string `json:"mode"`
					Invert bool   `json:"invert"`
				}
				_ = json.Unmarshal([]byte(b.State), &ts)
				si.trackers = append(si.trackers, map[string]any{
					"pos": []int{b.Position.X, b.Position.Y, b.Position.Z}, "forward": axisIndex(V3{dot(z, cabX), dot(z, cabY), dot(z, cabZ)}),
					"on": ts.IsOn, "mode": ts.Mode, "invert": ts.Invert,
				})
			}
			continue
		}
		if !strings.Contains(comp, "Thruster") {
			continue
		}
		_, _, z, _, ok := c.orientation(b.Orientation)
		if !ok {
			continue
		}
		f := z // force direction in the construct frame (see GameReader: dir = Axis*2 + IsNegative)
		if c.FlipThrust {
			f = scale(f, -1)
		}
		local := V3{dot(f, cabX), dot(f, cabY), dot(f, cabZ)} // into the cabin frame
		dir := 0
		for k := 1; k < 3; k++ {
			if math.Abs(local[k]) > math.Abs(local[dir]) {
				dir = k
			}
		}
		idx := dir * 2
		if local[dir] < 0 {
			idx++
		}
		var st struct {
			IsOff bool `json:"isOff"`
		}
		_ = json.Unmarshal([]byte(b.State), &st)
		thr = append(thr, pending{bi, b, componentKind(comp), idx, st.IsOff})
	}

	// docked ships' tanks join our networks through couplers (their mass is counted by the caller)
	if g.ok {
		for i, b := range dockedBlocks {
			bi := len(blocks) + i
			for _, s := range b.Fluids {
				if s.Tag != "contents" {
					continue
				}
				for _, st := range s.Content {
					if st.ID == "" {
						continue
					}
					if n := netOfBlock(bi); n >= 0 {
						if netUnits[n] == nil {
							netUnits[n] = map[string]float64{}
						}
						netUnits[n][st.ID] += float64(st.Count)
					}
				}
			}
		}
	}

	// one "feed" per distinct (thruster kind, network set): the propellant those thrusters can burn
	feeds := map[string]int{}
	for _, p := range thr {
		var roots []int
		if g.ok {
			roots = g.netsOf(p.bi)
		} else {
			roots = []int{0}
		}
		sort.Ints(roots)
		var nets []map[string]float64
		for _, r := range roots {
			nets = append(nets, netUnits[r])
		}
		fd := c.feedFor(p.kind, nets)
		max, ve, model := c.thrusterPerf(p.b.ID, p.b.Material, fd)
		avail := max
		if p.off || (ve == 0 && !math.IsInf(ve, 1)) {
			avail = 0 // switched off, or nothing to burn
		}
		ax := &si.axes[p.idx]
		ax.Max += max
		ax.Available += avail
		ax.Count++
		t := map[string]any{
			"kind": p.kind, "dir": p.idx, "available": avail, "max": max, "on": !p.off, "model": model,
		}
		if w := c.thrusterPower(p.b.ID, p.b.Material); w > 0 && avail > 0 {
			t["power"] = w
		}
		if !math.IsInf(ve, 1) {
			key := fmt.Sprint(p.kind, roots)
			fi, ok := feeds[key]
			if !ok && fd.usableKg > 0 {
				fl := []map[string]any{}
				for id, kg := range fd.fluids {
					fl = append(fl, map[string]any{"id": id, "name": strings.TrimPrefix(id, "fluid."), "massKg": kg})
				}
				fi = len(si.nets)
				si.nets = append(si.nets, map[string]any{"index": fi, "massKg": fd.usableKg, "fluids": fl, "feed": componentKind(p.kind)})
				feeds[key], ok = fi, true
			}
			if ok {
				t["nets"] = []int{fi}
			} else {
				t["nets"] = []int{}
			}
			if ve > 0 {
				t["veHint"] = ve
			}
		}
		si.thrusters = append(si.thrusters, t)
	}
	if !g.ok {
		si.notes = append(si.notes, "content has no socket data: all tanks pooled into one network (the content table is out of date)")
	}
	if !si.hasSeat {
		si.notes = append(si.notes, "no cabin found: axes in the construct frame")
	}
	return si
}

// axisIndex: +X,-X,+Y,-Y,+Z,-Z index of the dominant component of v.
func axisIndex(v V3) int {
	dir := 0
	for k := 1; k < 3; k++ {
		if math.Abs(v[k]) > math.Abs(v[dir]) {
			dir = k
		}
	}
	if v[dir] < 0 {
		return dir*2 + 1
	}
	return dir * 2
}

// qmul: Hamilton product a⊗b (apply b, then a).
func qmul(a, b [4]float64) [4]float64 {
	ax, ay, az, aw := a[0], a[1], a[2], a[3]
	bx, by, bz, bw := b[0], b[1], b[2], b[3]
	return [4]float64{
		aw*bx + ax*bw + ay*bz - az*by,
		aw*by - ax*bz + ay*bw + az*bx,
		aw*bz + ax*by - ay*bx + az*bw,
		aw*bw - ax*bx - ay*by - az*bz,
	}
}
