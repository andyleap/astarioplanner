package main

// Fluid network rebuild from save data: the save stores blocks, pipe connection sides (pipe state
// "XxY…": uppercase = + side, lowercase = − side) and, via the content table, each block type's
// conduit sockets (block-local tile + facing). Networks are the connected components of
//   pipe ↔ pipe      (both list the shared side)
//   pipe ↔ socket    (pipe lists the side, the socket on the neighbouring cell faces back)
//   socket ↔ socket  (two sockets on adjacent cells facing each other)
// A block with several fluid interfaces (pump in/out, thruster A/B) keeps them as separate nodes.

import (
	"encoding/json"
	"strings"
)

type ivec [3]int

func (a ivec) add(b ivec) ivec { return ivec{a[0] + b[0], a[1] + b[1], a[2] + b[2]} }
func (a ivec) neg() ivec       { return ivec{-a[0], -a[1], -a[2]} }

// rotate a block-local integer vector by an orientation (columns x, y, z in the construct frame)
func (c *content) rot(o int, v []int) ivec {
	x, y, z, _, ok := c.orientation(o)
	if !ok || len(v) < 3 {
		return ivec{}
	}
	r := add(add(scale(x, float64(v[0])), scale(y, float64(v[1]))), scale(z, float64(v[2])))
	return ivec{int(r[0]), int(r[1]), int(r[2])}
}

// footprintMin: min corner (relative to the rotated origin tile) of a size-s block in orientation o.
func (c *content) footprintMin(o int, s []int) ivec {
	if len(s) < 3 {
		return ivec{}
	}
	far := c.rot(o, []int{s[0] - 1, s[1] - 1, s[2] - 1})
	var m ivec
	for k := 0; k < 3; k++ {
		if far[k] < 0 {
			m[k] = far[k]
		}
	}
	return m
}

var sideVec = map[byte]ivec{'X': {1, 0, 0}, 'x': {-1, 0, 0}, 'Y': {0, 1, 0}, 'y': {0, -1, 0}, 'Z': {0, 0, 1}, 'z': {0, 0, -1}}

type unionFind []int

func (u unionFind) find(i int) int {
	for u[i] != i {
		u[i] = u[u[i]]
		i = u[i]
	}
	return i
}
func (u unionFind) union(a, b int) { u[u.find(a)] = u.find(b) }

// fluidNode identifies one fluid interface of a block (or a pipe cell).
type fluidNode struct {
	block   int // index into blocks
	binding int
}

type fluidGraph struct {
	nodes   []fluidNode
	ifaceOf map[fluidNode]int // node index
	uf      unionFind
	ok      bool // socket data available
}

func isFluidType(t string) bool { return strings.Contains(strings.ToLower(t), "fluid") }

func isFluidPipe(id string) bool { return strings.HasPrefix(id, "block.pipe.fluid") }

// couplerState: a fluid coupler's saved link (partner construct uid + the partner's cell).
type couplerState struct {
	IsOn       bool                  `json:"isOn"`
	Connected  uint64                `json:"connected"`
	Coordinate struct{ X, Y, Z int } `json:"coordinate"`
}

func parseCoupler(b saveBlock) (couplerState, bool) {
	var cs couplerState
	if !strings.Contains(b.ID, "coupler") || json.Unmarshal([]byte(b.State), &cs) != nil || !cs.IsOn || cs.Connected == 0 {
		return cs, false
	}
	return cs, true
}

// graphPart: one construct's blocks. Several parts (a ship and everything docked to it) form one
// graph; node block indices are global (parts concatenated in order).
type graphPart struct {
	uid    uint64
	blocks []saveBlock
}

// buildFluidGraph rebuilds one construct's fluid networks; self = its uid.
func (c *content) buildFluidGraph(blocks []saveBlock, self uint64) *fluidGraph {
	return c.buildFluidGraphParts([]graphPart{{self, blocks}})
}

// buildFluidGraphParts rebuilds the fluid networks of docked constructs together: pipes and
// sockets per construct, plus fluid couplers joined to their partner (same or other construct).
func (c *content) buildFluidGraphParts(parts []graphPart) *fluidGraph {
	g := &fluidGraph{ifaceOf: map[fluidNode]int{}}
	node := func(n fluidNode) int {
		if i, ok := g.ifaceOf[n]; ok {
			return i
		}
		g.nodes = append(g.nodes, n)
		g.ifaceOf[n] = len(g.nodes) - 1
		return len(g.nodes) - 1
	}
	type socketAt struct {
		node   int
		facing ivec
	}
	type partMaps struct {
		pipes   map[ivec]int // cell -> global block index
		sockets map[ivec][]socketAt
		at      map[ivec]int // block position -> global block index
	}
	maps := make([]partMaps, len(parts))
	var all []saveBlock
	for pi, part := range parts {
		m := partMaps{pipes: map[ivec]int{}, sockets: map[ivec][]socketAt{}, at: map[ivec]int{}}
		for _, b := range part.blocks {
			bi := len(all)
			all = append(all, b)
			pos := ivec{b.Position.X, b.Position.Y, b.Position.Z}
			m.at[pos] = bi
			if isFluidPipe(b.ID) {
				m.pipes[pos] = bi
				node(fluidNode{bi, 0})
				continue
			}
			cb, ok := c.Blocks[b.ID]
			if !ok {
				continue
			}
			// the saved position is the min corner of the rotated footprint, not the rotated tile origin
			base := pos.add(c.footprintMin(b.Orientation, cb.Size).neg())
			for _, sg := range cb.Sockets {
				if !isFluidType(sg.Type) {
					continue
				}
				g.ok = true
				n := node(fluidNode{bi, sg.Binding})
				for _, p := range sg.Poses {
					cell := base.add(c.rot(b.Orientation, p.Tile))
					m.sockets[cell] = append(m.sockets[cell], socketAt{n, c.rot(b.Orientation, p.Facing)})
				}
			}
		}
		maps[pi] = m
	}
	g.uf = make(unionFind, len(g.nodes))
	for i := range g.uf {
		g.uf[i] = i
	}
	partOf := map[uint64]int{}
	for pi, p := range parts {
		partOf[p.uid] = pi
	}
	for _, m := range maps {
		// pipes
		for cell, bi := range m.pipes {
			me := g.ifaceOf[fluidNode{bi, 0}]
			st := all[bi].State
			for i := 0; i < len(st); i++ {
				s, ok := sideVec[st[i]]
				if !ok {
					continue
				}
				nb := cell.add(s)
				if oj, ok := m.pipes[nb]; ok && strings.IndexByte(all[oj].State, opposite(st[i])) >= 0 {
					g.uf.union(me, g.ifaceOf[fluidNode{oj, 0}])
				}
				for _, sk := range m.sockets[nb] {
					if sk.facing == s.neg() {
						g.uf.union(me, sk.node)
					}
				}
			}
		}
		// sockets facing each other on adjacent cells
		for cell, list := range m.sockets {
			for _, a := range list {
				for _, b := range m.sockets[cell.add(a.facing)] {
					if b.facing == a.facing.neg() {
						g.uf.union(a.node, b.node)
					}
				}
			}
		}
	}
	// fluid couplers joined to their partner coupler (same construct, or a docked one in the graph)
	for _, m := range maps {
		for _, bi := range m.at {
			cs, ok := parseCoupler(all[bi])
			if !ok {
				continue
			}
			pj, ok := partOf[cs.Connected]
			if !ok {
				continue
			}
			oj, ok := maps[pj].at[ivec{cs.Coordinate.X, cs.Coordinate.Y, cs.Coordinate.Z}]
			if !ok {
				continue
			}
			a, aok := g.ifaceOf[fluidNode{bi, 0}]
			o, ook := g.ifaceOf[fluidNode{oj, 0}]
			if aok && ook {
				g.uf.union(a, o)
			}
		}
	}
	return g
}

func opposite(b byte) byte {
	if b >= 'a' {
		return b - 'a' + 'A'
	}
	return b - 'A' + 'a'
}

// netOf: network root for a block's fluid interfaces (all bindings), -1 if none.
func (g *fluidGraph) netsOf(block int) []int {
	var out []int
	seen := map[int]bool{}
	for n, i := range g.ifaceOf {
		if n.block != block {
			continue
		}
		r := g.uf.find(i)
		if !seen[r] {
			seen[r] = true
			out = append(out, r)
		}
	}
	return out
}
