package main

// The planning session: the one shared plan every page sees. It owns the orbit engine state (the
// ephemeris built from the loaded save, the focus ship, thruster / control choices, the target,
// maneuver nodes, the last transfer plan and the predicted path), runs the planner, and turns it all
// into the planState / prediction messages of web/src/protocol.ts. Pages only send commands.

import (
	"bytes"
	"encoding/json"
	"fmt"
	"log"
	"math"
	"runtime/debug"
	"sort"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/andyleap/astarioplanner/orbit"
)

type session struct {
	mu  sync.Mutex
	hub *hub

	// what is loaded
	st      *state
	dir     string
	saveT   float64 // game time of the loaded autosave
	sys     orbit.System
	sysJSON []byte // the system message (with orbit paths) as sent to pages
	eph     *orbit.Ephemeris
	tm      tickMsg // latest tick (main form)
	otick   *orbit.Tick
	focus   *orbit.CraftDetail

	planCSrc *orbit.CraftDetail
	planCKey string
	planC    *orbit.CraftDetail

	// the plan
	control       string
	controlChosen bool
	finite        bool
	disabled      map[string]bool
	targetBody    *uint64
	targetShip    *uint64
	settings      planSettings
	note          string
	status        statusMsg
	nodes         []*orbit.ManeuverNode
	plan          *orbit.TransferPlan
	savedArrival  *float64 // rendezvous arrival restored from disk (no plan object)
	snapshot      []byte
	pred          *orbit.Trajectory
	predT0        float64
	hasPred       bool
	rev           int
	gen           int // bumped when the plan is replaced wholesale (save switched): drops running jobs
	busy          bool

	// live craft state from a "live" feed (nil = autosaves only), and when the cruise was last trimmed
	live     *liveState
	lastTrim float64

	// last messages sent (for new connections, and to send only what changed)
	lastTick    []byte
	lastPlanKey []byte
	lastPlan    []byte
	lastPred    []byte
	lastPersist []byte

	// storage (replaceable in tests)
	save     func(dir string, b []byte)
	loadFile func(dir string) []byte

	// ordered output to the pages
	qmu   sync.Mutex
	queue [][]byte
	wake  chan struct{}
}

func newSession(h *hub) *session {
	s := &session{hub: h, wake: make(chan struct{}, 1), save: savePlanFile, loadFile: loadPlanFile}
	s.resetPlan(nil)
	go s.pump()
	return s
}

// ---- output ---------------------------------------------------------------------------------------------

func (s *session) enqueue(b []byte) {
	s.qmu.Lock()
	s.queue = append(s.queue, b)
	s.qmu.Unlock()
	select {
	case s.wake <- struct{}{}:
	default:
	}
}

func (s *session) pump() {
	for range s.wake {
		s.qmu.Lock()
		q := s.queue
		s.queue = nil
		s.qmu.Unlock()
		for _, b := range q {
			if s.hub != nil {
				s.hub.broadcastRaw(b)
			}
		}
	}
}

func marshal(v any) []byte {
	b, err := json.Marshal(v)
	if err != nil {
		log.Printf("marshal: %v", err)
		return nil
	}
	return b
}

// initial sends a new connection what it needs: the system, the latest tick and the shared plan.
func (s *session) initial(c *wsConn) {
	s.mu.Lock()
	sys, tick, plan, pred := s.sysJSON, s.lastTick, s.lastPlan, s.lastPred
	s.mu.Unlock()
	for _, b := range [][]byte{sys, tick, plan, pred} {
		if b != nil {
			_ = c.writeFrame(0x1, b)
		}
	}
}

// ---- plan defaults ------------------------------------------------------------------------------------

func defaultSettings(target *orbit.Body) planSettings {
	s := planSettings{Alt: "0", Plane: "any", Inc: "0", Lead: "60", Objective: "minDv", Capture: true, Standoff: "250", Avoid: true,
		OrbitPlane: "keep", OrbitInc: "0"}
	if target != nil {
		s.Alt = fmtNum(orbit.DefaultAltitude(target))
		if len(target.Info.Rings) > 0 {
			s.Plane = "belt:0"
		}
	}
	return s
}

func fmtNum(x float64) string { return strconv.FormatFloat(x, 'f', -1, 64) }

// resetPlan returns every plan input to its default.
func (s *session) resetPlan(target *orbit.Body) {
	s.control, s.controlChosen, s.finite = "free", false, true
	s.disabled = map[string]bool{}
	s.targetBody, s.targetShip = nil, nil
	s.settings = defaultSettings(target)
	s.note, s.status = "", statusMsg{}
	s.nodes, s.plan, s.savedArrival, s.snapshot = nil, nil, nil, nil
	s.gen++
	s.busy = false
}

// jsNumber is JavaScript's Number(string): blank is 0, junk is NaN.
func jsNumber(v string) float64 {
	v = strings.TrimSpace(v)
	if v == "" {
		return 0
	}
	f, err := strconv.ParseFloat(v, 64)
	if err != nil {
		return math.NaN()
	}
	return f
}

// orZero is JavaScript's `x || 0`.
func orZero(x float64) float64 {
	if x == 0 || math.IsNaN(x) {
		return 0
	}
	return x
}

// ---- loading a save -----------------------------------------------------------------------------------

func toOrbitTick(m *tickMsg) *orbit.Tick {
	t := &orbit.Tick{Ticks: float64(m.Ticks), Seconds: m.Seconds}
	for _, b := range m.Bodies {
		t.Bodies = append(t.Bodies, orbit.BodyState{UID: b.UID, Pos: orbit.V3(b.Pos), Rot: orbit.Quat(b.Rot)})
	}
	for _, c := range m.Crafts {
		ref, rp, rv := c.Ref, orbit.V3(c.RelPos), orbit.V3(c.RelVel)
		t.Crafts = append(t.Crafts, orbit.CraftSummary{UID: c.UID, Name: c.Name, Ref: &ref, Pos: orbit.V3(c.Pos), Vel: orbit.V3(c.Vel),
			RelPos: &rp, RelVel: &rv, Anchored: c.Anchored})
	}
	if m.Focus != nil {
		var f orbit.CraftDetail
		if b, err := json.Marshal(m.Focus); err == nil && json.Unmarshal(b, &f) == nil {
			t.Focus = &f
		} else {
			log.Printf("focus craft: %v", err)
		}
	}
	return t
}

// setTick takes a new tick (main form) as the current one.
func (s *session) setTick(m tickMsg) {
	s.tm = m
	s.otick = toOrbitTick(&m)
	s.focus = s.otick.Focus
}

// planCraft is the focus ship as planning sees it (disabled thruster kinds removed).
func (s *session) planCraft() *orbit.CraftDetail {
	f := s.focus
	if f == nil {
		return nil
	}
	kinds := make([]string, 0, len(s.disabled))
	for k, on := range s.disabled {
		if on {
			kinds = append(kinds, k)
		}
	}
	sort.Strings(kinds)
	key := strings.Join(kinds, ",")
	if s.planCSrc != f || s.planCKey != key {
		s.planCSrc, s.planCKey, s.planC = f, key, orbit.WithKinds(f, s.disabled)
	}
	return s.planC
}

// load takes a freshly read save: rebuild the ephemeris, restore the save's plan when the save
// changed, re-predict, tell every page, and re-aim a plan whose burn has been flown.
func (s *session) load(st *state, dir, reason string) {
	s.mu.Lock()
	defer s.mu.Unlock()
	hadSave := s.st != nil
	prevSaveT := s.saveT
	dirChanged := !hadSave || dir != s.dir
	s.st, s.dir, s.saveT = st, dir, st.tick.Seconds

	// the system as the engine reads it (a JSON round trip of the message pages get)
	s.sysJSON = marshal(st.system)
	var sys orbit.System
	if err := json.Unmarshal(s.sysJSON, &sys); err != nil {
		log.Printf("system: %v", err)
	}
	for i := range sys.Bodies {
		sys.Bodies[i].OrbitPath = nil
	}
	s.sys = sys
	s.eph = orbit.NewEphemeris(sys)
	s.setTick(s.currentTick(time.Now()))
	s.eph.Calibrate(s.otick)

	if dirChanged {
		s.restore(dir, hadSave)
	}
	s.defaultControl()
	s.repredict("system")

	hello := marshal(helloMsg(st, dir))
	s.enqueue(hello)
	s.enqueue(s.sysJSON)
	s.sendTick()
	s.publish()

	if !dirChanged && s.saveT != prevSaveT {
		s.maybeAutoCorrect()
	}
}

// restore loads the plan stored for this save (or the defaults).
func (s *session) restore(dir string, switched bool) {
	pf := parsePlanFile(s.loadFile(dir))
	s.resetPlan(nil)
	s.lastPersist = nil
	if pf == nil {
		if switched {
			s.note = "cleared: switched save"
		}
		return
	}
	switch pf.Control {
	case "tracker1", "tracker2", "vector":
		s.control = pf.Control
	}
	s.controlChosen, s.finite = pf.ControlChosen, pf.FiniteBurns
	for _, k := range pf.DisabledKinds {
		s.disabled[k] = true
	}
	var target *orbit.Body
	if pf.TargetShip != nil {
		v := *pf.TargetShip
		s.targetShip = &v
	} else if pf.TargetBody != nil && s.eph.Get(*pf.TargetBody) != nil {
		v := *pf.TargetBody
		s.targetBody = &v
		target = s.eph.Get(v)
	}
	s.settings = defaultSettings(target)
	if pf.Settings != nil {
		s.settings = *pf.Settings
	}
	s.note = pf.Note
	maxID := 0
	for _, n := range pf.Nodes {
		node := &orbit.ManeuverNode{ID: n.ID, T: n.T, Dv: orbit.V3(n.Dv), Track: n.Track, Circular: n.Circular, Kinds: n.Kinds, StopAtEntry: n.StopAtEntry}
		if n.AimRel != 0 {
			node.AimRel = s.eph.Get(n.AimRel)
		}
		s.nodes = append(s.nodes, node)
		if n.ID > maxID {
			maxID = n.ID
		}
	}
	sort.SliceStable(s.nodes, func(i, j int) bool { return s.nodes[i].T < s.nodes[j].T })
	bumpNodeIDs(maxID)
	s.savedArrival = pf.Arrival
	log.Printf("restored the last plan for %s", dir)
}

// bumpNodeIDs moves the engine's node id counter past id (the engine has no setter).
func bumpNodeIDs(id int) {
	for i := 0; i < 1<<22; i++ {
		if orbit.NewNode(0, orbit.V3{}).ID > id {
			return
		}
	}
}

// ---- the tick --------------------------------------------------------------------------------------------

// onTick advances the session to wall-clock time now (every 500 ms): new craft state, re-predict, the
// flight readouts, and whatever of the plan changed.
func (s *session) onTick(now time.Time) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.st == nil {
		return
	}
	s.setTick(s.currentTick(now))
	s.defaultControl()
	s.repredict("tick")
	s.sendTick()
	s.maybeLiveTrim()
	s.publish()
}

// sendTick works out the flight readouts and queues the tick message.
func (s *session) sendTick() {
	m := s.tm
	m.Flight = s.flight()
	b := marshal(m)
	if b == nil {
		return
	}
	s.lastTick = b
	s.enqueue(b)
}

// defaultControl picks the easiest flight control the ship supports, until the user chooses one.
func (s *session) defaultControl() {
	if s.controlChosen || len(s.nodes) > 0 || s.focus == nil {
		return
	}
	tr := s.focus.Trackers
	pair := false
	for i, a := range tr {
		for j, b := range tr {
			if i != j && a.Forward>>1 != b.Forward>>1 {
				pair = true
			}
		}
	}
	want := "free"
	if pair {
		want = "tracker2"
	} else if len(tr) > 0 {
		want = "tracker1"
	}
	s.control = want
}

// ---- prediction ---------------------------------------------------------------------------------------------

// craftState is where planning starts: the focus ship at the latest tick.
func (s *session) craftState() (orbit.CraftState, bool) {
	f := s.focus
	if f == nil || f.Ref == nil || s.eph == nil || s.otick == nil {
		return orbit.CraftState{}, false
	}
	frame := s.eph.Get(*f.Ref)
	if frame == nil {
		return orbit.CraftState{}, false
	}
	return orbit.CraftState{Frame: frame, R: f.RelPos, V: f.Vel, T: s.otick.Seconds}, true
}

// burnModel is the finite-burn model for the planning ship and the chosen flight control.
func (s *session) burnModel() *orbit.BurnModel { return s.modelOf(s.planCraft()) }

// modelOf is the finite-burn model for craft f (a planning view of the focus ship).
func (s *session) modelOf(f *orbit.CraftDetail) *orbit.BurnModel {
	if f == nil || !s.finite || len(f.Thrust.Axes) == 0 {
		return nil
	}
	m := orbit.MassOf(f)
	veOf := func(axis int) float64 {
		ve := orbit.AvailableDv(f, axis).Ve
		if math.IsNaN(ve) || math.IsInf(ve, -1) {
			return math.Inf(1)
		}
		return ve
	}
	if len(f.Trackers) > 0 && s.control == "tracker1" {
		if b := orbit.BestSingle(f.Trackers, f.Thrust.Axes); b != nil && b.F > 0 {
			return &orbit.BurnModel{Accel: b.F / m, Ve: veOf(b.Axis)}
		}
	} else if len(f.Trackers) > 0 && s.control == "tracker2" {
		if axes := orbit.OrbitalAxisAccel(f.Trackers, f.Thrust.Axes, m); axes != nil {
			acc := 0.0
			for _, x := range append(axes.Pos[:], axes.Neg[:]...) {
				acc = math.Max(acc, x)
			}
			return &orbit.BurnModel{Accel: acc, Ve: veOf(orbit.BestAxis(f)), Axes: axes,
				Attitudes: orbit.AttitudeAccels(f.Trackers, f.Thrust.Axes, m)}
		}
	}
	axis := orbit.BestAxis(f)
	accel := f.Thrust.Axes[axis].Available / m
	if accel > 0 {
		return &orbit.BurnModel{Accel: accel, Ve: veOf(axis)}
	}
	return nil
}

// repredict recomputes the predicted path. "tick": the periodic refresh; "system": a new autosave
// was loaded; "user": the plan changed. Between autosaves the craft state is the saved one coasted
// forward, which knows nothing of burns flown since: so once a planned burn has begun, the periodic
// refresh keeps the prediction made before it (which already assumes the burn is flown) instead of
// restarting the burn at "now"; a new autosave mid-burn waits for the burn to end.
func (s *session) repredict(reason string) {
	craft, ok := s.craftState()
	if !ok {
		s.pred, s.hasPred = nil, false
		return
	}
	liveNow := s.liveFresh(time.Now()) != nil
	if s.pred != nil && s.hasPred && reason != "user" && !liveNow {
		t0 := s.predT0
		flownSince, underway := false, false
		for _, n := range s.nodes {
			st := orbit.BurnStart(n)
			end := 2*n.T - st
			if st > t0 && st <= craft.T {
				flownSince = true
			}
			if st <= craft.T && craft.T < end {
				underway = true
			}
		}
		if (reason == "tick" && flownSince) || (reason == "system" && underway) {
			return
		}
	}
	s.predT0, s.hasPred = craft.T, true
	models := map[string]*orbit.BurnModel{}
	kept := s.nodes[:0:0]
	for _, n := range s.nodes {
		key := strings.Join(n.Kinds, ",")
		m, ok := models[key]
		if !ok {
			m = s.burnModelFor(n.Kinds)
			models[key] = m
		}
		n.Burn = m
		if 2*n.T-orbit.BurnStart(n) > craft.T-600 { // drop stale nodes (a long burn stays while it runs)
			kept = append(kept, n)
		}
	}
	s.nodes = kept
	var live []*orbit.ManeuverNode
	for _, n := range s.nodes {
		if liveNow {
			// the live state includes whatever of a burn has been flown: predict the rest of it
			if r := orbit.Remaining(n, craft.T); r != nil && r.T >= craft.T {
				live = append(live, r)
			}
		} else if n.T >= craft.T {
			live = append(live, n)
		}
	}
	func() {
		defer func() {
			if r := recover(); r != nil {
				log.Printf("predict failed: %v\n%s", r, debug.Stack())
			}
		}()
		s.pred = orbit.Predict(s.eph, craft.Frame, craft.R, craft.V, craft.T, orbit.PredictOptions{Nodes: live})
	}()
}

func (s *session) sortNodes() {
	sort.SliceStable(s.nodes, func(i, j int) bool { return s.nodes[i].T < s.nodes[j].T })
}

// ---- targets ------------------------------------------------------------------------------------------------

func (s *session) targetBodyObj() *orbit.Body {
	if s.targetShip != nil || s.targetBody == nil || s.eph == nil {
		return nil
	}
	return s.eph.Get(*s.targetBody)
}

// shipTarget is the rendezvous target ship's orbit at the latest tick (nil when it isn't in the save).
func (s *session) shipTarget() *orbit.ShipTarget {
	if s.targetShip == nil || s.otick == nil || s.eph == nil {
		return nil
	}
	for _, c := range s.otick.Crafts {
		if c.UID == *s.targetShip {
			return orbit.NewShipTarget(s.eph, c, s.otick.Seconds)
		}
	}
	return nil
}

// ---- settings -> planner options ----------------------------------------------------------------------

// planeTarget is the wanted final plane from the settings (nil = any).
func (s *session) planeTarget() *orbit.PlaneTarget {
	return planeFor(s.targetBodyObj(), s.settings.Plane, s.settings.Inc)
}

// planeFor is plane choice v ("y", "belt:i", else none) with inclination inc (deg, as typed) around b.
func planeFor(b *orbit.Body, v, incText string) *orbit.PlaneTarget {
	inc := orZero(jsNumber(incText)) * math.Pi / 180
	switch {
	case v == "y":
		return &orbit.PlaneTarget{Ref: orbit.V3{0, 1, 0}, Inc: inc, Label: incText + "° from world Y"}
	case strings.HasPrefix(v, "belt:"):
		i, err := strconv.Atoi(v[5:])
		if b == nil || err != nil || i < 0 || i >= len(b.Info.Rings) {
			return nil
		}
		r := b.Info.Rings[i]
		ref := r.Axis
		if r.MotionNormal != nil {
			ref = *r.MotionNormal
		}
		label := b.Name + "'s belt"
		if len(b.Info.Rings) > 1 {
			label = fmt.Sprintf("%s's belt %d", b.Name, i+1)
		}
		if inc != 0 {
			label += " +" + incText + "°"
		}
		return &orbit.PlaneTarget{Ref: ref, Inc: inc, Label: label}
	}
	return nil
}

// budget is the typed Δv budget, else the ship's Δv on its best axis when finite.
func (s *session) budget() *float64 {
	if v := strings.TrimSpace(s.settings.Budget); v != "" {
		if b := jsNumber(v); !math.IsNaN(b) {
			return &b
		}
		return nil
	}
	if f := s.planCraft(); f != nil && len(f.Thrust.Axes) > 0 {
		if dv := orbit.AvailableDv(f, orbit.BestAxis(f)).Dv; !math.IsNaN(dv) && !math.IsInf(dv, 0) {
			return &dv
		}
	}
	return nil
}

// options turns the settings into planner options.
func (s *session) options() orbit.RendezvousOptions {
	alt := jsNumber(s.settings.Alt)
	if math.IsNaN(alt) {
		alt = 0
	}
	capture := s.settings.Capture
	lead := math.Max(0, orZero(jsNumber(s.settings.Lead)))
	standoff := math.Max(0, orZero(jsNumber(s.settings.Standoff)))
	avoid := s.settings.Avoid
	o := orbit.RendezvousOptions{
		PlanOptions: orbit.PlanOptions{
			TargetAltitude: alt, Objective: s.settings.Objective, Budget: s.budget(), IncludeCapture: &capture,
			Burn: s.burnModel(), Plane: s.planeTarget(), Lead: &lead, Control: s.control,
		},
		Standoff: &standoff, AvoidBelts: &avoid,
	}
	if c := strings.TrimSpace(s.settings.Clear); c != "" {
		if x := jsNumber(c); !math.IsNaN(x) && !math.IsInf(x, 0) {
			o.BeltClearance = &x
		}
	}
	return o
}

// ---- commands -------------------------------------------------------------------------------------------------

type command struct {
	Op         string         `json:"op"`
	Body       *uint64        `json:"body"`
	Ship       *uint64        `json:"ship"`
	Settings   *settingsPatch `json:"settings"`
	Control    string         `json:"control"`
	Kind       string         `json:"kind"`
	Enabled    *bool          `json:"enabled"`
	On         *bool          `json:"on"`
	Correction bool           `json:"correction"`
	Index      *int           `json:"index"`
	Dep        *float64       `json:"dep"`
	Tof        *float64       `json:"tof"`
	ID         *int           `json:"id"`
	T          *float64       `json:"t"`
	Dv         *[3]float64    `json:"dv"`
}

// handleMessage is called with each text message a page sends.
func (s *session) handleMessage(b []byte) {
	var m struct {
		Type string   `json:"type"`
		Cmd  *command `json:"cmd"`
		// "live": the focus craft state from an external client
		UID     uint64     `json:"uid"`
		Ref     uint64     `json:"ref"`
		Pos     [3]float64 `json:"pos"`
		Vel     [3]float64 `json:"vel"`
		Seconds float64    `json:"seconds"`
	}
	if json.Unmarshal(b, &m) != nil {
		return
	}
	if m.Type == "live" {
		if !finite3(m.Pos) || !finite3(m.Vel) || math.IsNaN(m.Seconds) || math.IsInf(m.Seconds, 0) {
			return
		}
		s.mu.Lock()
		defer s.mu.Unlock()
		if s.st != nil && s.st.bodies[m.Ref] != nil {
			s.live = &liveState{UID: m.UID, Ref: m.Ref, Pos: V3(m.Pos), Vel: V3(m.Vel), Seconds: m.Seconds, at: time.Now()}
		}
		return
	}
	if m.Type != "cmd" || m.Cmd == nil {
		return
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.st == nil {
		return
	}
	s.exec(*m.Cmd)
	s.publish()
}

func finite3(v [3]float64) bool {
	for _, x := range v {
		if math.IsNaN(x) || math.IsInf(x, 0) {
			return false
		}
	}
	return true
}

func (s *session) node(id int) *orbit.ManeuverNode {
	for _, n := range s.nodes {
		if n.ID == id {
			return n
		}
	}
	return nil
}

// exec runs one command (s.mu held).
func (s *session) exec(c command) {
	if s.busy && (c.Op == "plan" || c.Op == "choose" || c.Op == "orbit") {
		return
	}
	s.note = ""
	switch c.Op {
	case "target":
		s.targetBody, s.targetShip = nil, nil
		var body *orbit.Body
		if c.Ship != nil {
			v := *c.Ship
			s.targetShip = &v
		} else if c.Body != nil {
			if body = s.eph.Get(*c.Body); body != nil {
				v := *c.Body
				s.targetBody = &v
			}
		}
		// a new target resets the altitude and the final-plane choice (the plane list depends on it)
		d := defaultSettings(body)
		if body != nil {
			s.settings.Alt = d.Alt
		}
		s.settings.Plane, s.settings.Inc = d.Plane, d.Inc
	case "settings":
		if c.Settings != nil {
			s.settings.merge(*c.Settings)
		}
	case "control":
		if c.Control == "free" || c.Control == "tracker1" || c.Control == "tracker2" || c.Control == "vector" {
			s.control, s.controlChosen = c.Control, true
			s.repredict("user")
		}
	case "kind":
		if c.Kind != "" && c.Enabled != nil {
			if *c.Enabled {
				delete(s.disabled, c.Kind)
			} else {
				s.disabled[c.Kind] = true
			}
			s.repredict("user")
		}
	case "finite":
		if c.On != nil {
			s.finite = *c.On
			s.repredict("user")
		}
	case "plan":
		s.cmdPlan(c.Correction)
	case "choose":
		s.cmdChoose(c)
	case "simple":
		s.cmdSimple(c.Kind)
	case "orbit":
		s.cmdOrbit()
	case "editNode":
		n := (*orbit.ManeuverNode)(nil)
		if c.ID != nil {
			n = s.node(*c.ID)
		}
		if n == nil {
			return
		}
		if c.T != nil && !math.IsNaN(*c.T) && !math.IsInf(*c.T, 0) {
			n.T = *c.T
		}
		if c.Dv != nil && finite3(*c.Dv) {
			n.Dv = orbit.V3(*c.Dv)
		}
		s.sortNodes()
		s.repredict("user")
	case "deleteNode":
		if c.ID == nil {
			return
		}
		kept := s.nodes[:0:0]
		for _, n := range s.nodes {
			if n.ID != *c.ID {
				kept = append(kept, n)
			}
		}
		s.nodes = kept
		s.repredict("user")
	case "clear":
		s.nodes, s.plan, s.savedArrival = nil, nil, nil
		s.repredict("user")
	}
}

// cmdSimple adds a circularize / apsis / blank node.
func (s *session) cmdSimple(kind string) {
	craft, ok := s.craftState()
	if !ok {
		return
	}
	c := orbit.FromState(craft.R, craft.V, craft.Frame.Mu, craft.T)
	var n *orbit.ManeuverNode
	switch kind {
	case "cAp":
		n = orbit.CircularizeNode(c, craft.Frame, craft.T, "Ap")
	case "cPe":
		n = orbit.CircularizeNode(c, craft.Frame, craft.T, "Pe")
	case "apAt":
		n = orbit.SetApsisNode(c, craft.Frame, craft.T, "Pe", craft.Frame.Radius+jsNumber(s.settings.Alt))
	case "add":
		n = orbit.NewNode(craft.T+60, orbit.V3{})
	}
	if n == nil {
		return
	}
	if s.control != "free" {
		orbit.Fly(s.burnModel(), s.control, n)
	}
	s.nodes = append(s.nodes, n)
	s.sortNodes()
	s.repredict("user")
}

// cmdOrbit plans an orbit change around the body the craft is in (Pe / Ap / plane from the settings).
func (s *session) cmdOrbit() {
	if why := s.noThrustReason(); why != "" {
		s.status = statusMsg{Text: why}
		return
	}
	craft, ok := s.craftState()
	if !ok {
		s.status = statusMsg{Text: "No craft."}
		return
	}
	f := craft.Frame
	cur := orbit.FromState(craft.R, craft.V, f.Mu, craft.T)
	pe := jsNumber(strings.TrimSpace(s.settings.OrbitPe))
	if strings.TrimSpace(s.settings.OrbitPe) == "" {
		pe = orbit.Periapsis(cur) - f.Radius // keep the current Pe
	}
	ap := pe // blank Ap: circular
	if t := strings.TrimSpace(s.settings.OrbitAp); t != "" {
		ap = jsNumber(t)
	}
	if math.IsNaN(pe) || math.IsNaN(ap) || math.IsInf(pe, 0) || math.IsInf(ap, 0) {
		s.status = statusMsg{Text: "Enter the Pe / Ap altitudes (m)."}
		return
	}
	opts := s.options()
	goal := orbit.OrbitGoal{Rp: f.Radius + pe, Ra: f.Radius + ap, Plane: planeFor(f, s.settings.OrbitPlane, s.settings.OrbitInc),
		AvoidBelts: s.settings.Avoid, BeltClearance: opts.BeltClearance}
	eph := s.eph
	snap := s.snapInput(craft, f.UID, opts)
	gen, ok := s.beginJob("Planning orbit change…")
	if !ok {
		return
	}
	s.runJob(gen, func() *jobResult {
		p := orbit.PlanOrbitChange(eph, craft, goal, opts.PlanOptions)
		if len(p.Nodes) == 0 && p.OrbitChange == nil {
			return &jobResult{status: "Orbit change: " + strings.Join(p.Notes, " ")} // keep the nodes there are
		}
		return &jobResult{plan: p, status: "Planned", snapshot: snap.build("orbit", p, nil), useNodes: true}
	})
}

// ---- planning jobs ----------------------------------------------------------------------------------------------

// jobResult is what a planning goroutine hands back.
type jobResult struct {
	plan     *orbit.TransferPlan
	status   string
	snapshot []byte
	note     string // set as the plan note (auto-correction)
	// useNodes: replace the nodes with the plan's (false: keep the nodes, e.g. option unusable)
	useNodes bool
}

// beginJob marks the session busy (s.mu held); false when a job is already running.
func (s *session) beginJob(text string) (int, bool) {
	if s.busy {
		return 0, false
	}
	s.busy = true
	s.status = statusMsg{Busy: true, Text: text}
	return s.gen, true
}

// runJob computes in the background and applies the result unless the plan was replaced meanwhile.
func (s *session) runJob(gen int, work func() *jobResult) {
	go func() {
		t0 := time.Now()
		var res *jobResult
		var failure string
		func() {
			defer func() {
				if r := recover(); r != nil {
					failure = fmt.Sprintf("Planning failed: %v", r)
					log.Printf("planning failed: %v\n%s", r, debug.Stack())
				}
			}()
			res = work()
		}()
		s.mu.Lock()
		defer s.mu.Unlock()
		if gen != s.gen {
			return
		}
		s.busy = false
		switch {
		case failure != "":
			s.status = statusMsg{Text: failure}
		case res == nil:
			s.status = statusMsg{}
		default:
			s.status = statusMsg{Text: res.status}
			if strings.HasPrefix(res.status, "Planned") {
				s.status.Text = fmt.Sprintf("Planned in %.1f s.", time.Since(t0).Seconds())
			}
			if res.plan != nil {
				s.plan = res.plan
				s.savedArrival = nil
				if res.useNodes {
					s.nodes = append([]*orbit.ManeuverNode(nil), res.plan.Nodes...)
					s.sortNodes()
				}
			}
			if res.snapshot != nil {
				s.snapshot = res.snapshot
			}
			if res.note != "" {
				s.note = res.note
			}
			s.repredict("user")
		}
		s.publish()
	}()
}

// noThrustReason explains why planning can't run when every thruster kind on the ship is switched
// off for planning (the switches are kept per save, so they can carry over from another ship).
func (s *session) noThrustReason() string {
	f, pf := s.focus, s.planCraft()
	if f == nil || pf == nil || len(f.Thrust.Thrusters) == 0 || len(pf.Thrust.Thrusters) > 0 {
		return ""
	}
	seen := map[string]bool{}
	var labels []string
	for _, t := range f.Thrust.Thrusters {
		if !seen[t.Kind] {
			seen[t.Kind] = true
			labels = append(labels, orbit.KindLabel(t.Kind))
		}
	}
	return "Every thruster on this ship is switched off for planning (" + strings.Join(labels, ", ") + "). Turn a thruster kind back on to plan."
}

// cmdPlan plans a transfer / rendezvous (or, with correction, re-aims from the current path).
func (s *session) cmdPlan(correction bool) {
	if why := s.noThrustReason(); why != "" {
		s.status = statusMsg{Text: why}
		return
	}
	craft, ok := s.craftState()
	if s.targetShip != nil {
		ship := s.shipTarget()
		if !ok || ship == nil {
			if ship == nil {
				s.status = statusMsg{Text: "That ship isn't in this save any more."}
			} else {
				s.status = statusMsg{Text: "No craft."}
			}
			return
		}
		s.planShip(craft, ship, correction)
		return
	}
	target := s.targetBodyObj()
	if !ok || target == nil {
		if target == nil {
			s.status = statusMsg{Text: "Pick a target first."}
		} else {
			s.status = statusMsg{Text: "No craft."}
		}
		return
	}
	if s.settings.Cruise {
		if main, cruise := s.cruiseKinds(); len(main) > 0 && len(cruise) > 0 {
			s.planCruise(target, correction)
			return
		}
	}
	opts := s.options()
	eph := s.eph
	snap := s.snapInput(craft, target.UID, opts)
	hadNodes := len(s.nodes) > 0
	gen, ok := s.beginJob("Planning… (Lambert grid + refinement against patched conics)")
	if !ok {
		return
	}
	s.runJob(gen, func() *jobResult {
		var plan *orbit.TransferPlan
		mode := "transfer"
		if correction {
			plan = orbit.PlanCorrection(eph, craft, target, opts.PlanOptions)
			mode = "correction"
		} else {
			plan = orbit.PlanTransfer(eph, craft, target, opts.PlanOptions)
		}
		if correction && len(plan.Nodes) == 0 && hadNodes {
			// nothing to correct (e.g. the departure burn isn't flown yet): keep the plan as it is
			return &jobResult{status: "Course not corrected: " + strings.Join(plan.Notes, " "), snapshot: snap.build(mode, plan, nil)}
		}
		return &jobResult{plan: plan, status: "Planned", snapshot: snap.build(mode, plan, nil), useNodes: true}
	})
}

func (s *session) planShip(craft orbit.CraftState, ship *orbit.ShipTarget, correction bool) {
	opts := s.options()
	eph := s.eph
	var arrive *float64
	if correction {
		arrive = s.plannedArrival(ship.UID)
	}
	snap := s.snapInput(craft, ship.Frame.UID, opts)
	gen, ok := s.beginJob("Planning rendezvous…")
	if !ok {
		return
	}
	s.runJob(gen, func() *jobResult {
		plan := rendezvousPlan(eph, craft, ship, opts, arrive)
		return &jobResult{plan: plan, status: "Planned", snapshot: snap.build("rendezvous", plan, ship), useNodes: true}
	})
}

// rendezvousPlan plans a rendezvous. With arriveAt (course correction), first try to keep that
// arrival time; if that can't work any more (too soon, or no intercept), plan afresh.
func rendezvousPlan(eph *orbit.Ephemeris, craft orbit.CraftState, ship *orbit.ShipTarget, opts orbit.RendezvousOptions, arriveAt *float64) *orbit.TransferPlan {
	lead := 60.0
	if opts.Lead != nil {
		lead = *opts.Lead
	}
	if arriveAt != nil && *arriveAt > craft.T+lead+180 {
		o := opts
		o.ArriveAt = arriveAt
		p := orbit.PlanRendezvous(eph, craft, ship, o)
		if len(p.Nodes) > 0 {
			p.Notes = append([]string{"Course correction: same arrival time as planned."}, p.Notes...)
			return p
		}
	}
	p := orbit.PlanRendezvous(eph, craft, ship, opts)
	if arriveAt != nil {
		p.Notes = append([]string{"Couldn't keep the planned arrival: planned a fresh rendezvous."}, p.Notes...)
	}
	return p
}

// plannedArrival is the arrival (match burn) of the current rendezvous with this ship: from the
// plan, else its last node.
func (s *session) plannedArrival(shipUID uint64) *float64 {
	if p := s.plan; p != nil && p.Kind == "rendezvous" && p.Ship != nil && p.Ship.UID == shipUID && p.Rendezvous != nil {
		a := p.Rendezvous.Arrival
		return &a
	}
	if s.plan == nil && s.savedArrival != nil {
		return s.savedArrival
	}
	if len(s.nodes) >= 2 {
		t := s.nodes[len(s.nodes)-1].T
		return &t
	}
	return nil
}

// cmdChoose uses another option of the current plan (a table row, or a porkchop cell).
func (s *session) cmdChoose(c command) {
	p := s.plan
	craft, ok := s.craftState()
	if p == nil || !ok {
		return
	}
	var opt *orbit.TransferOption
	switch {
	case c.Index != nil:
		if *c.Index < 0 || *c.Index >= len(p.Options) {
			return
		}
		opt = p.Options[*c.Index]
	case c.Dep != nil && c.Tof != nil && p.Porkchop != nil:
		pc := p.Porkchop
		i, j := nearest(pc.Deps, *c.Dep), nearest(pc.Tofs, *c.Tof)
		if i < 0 || j < 0 {
			return
		}
		dv := pc.Dv[i*len(pc.Tofs)+j]
		if math.IsNaN(dv) || math.IsInf(dv, 0) {
			return
		}
		dep, tof := pc.Deps[i], pc.Tofs[j]
		opt = &orbit.TransferOption{Dep: dep, Tof: tof, Arrival: dep + tof, DepDv: math.NaN(), CapDv: math.NaN(), Total: dv}
	default:
		return
	}
	gen, ok := s.beginJob("Refining chosen option…")
	if !ok {
		return
	}
	eph, ship := s.eph, s.shipTarget()
	p2 := *p // work on a copy: the original is read by every tick
	p2.Notes = append([]string(nil), p.Notes...)
	p2.Nodes = append([]*orbit.ManeuverNode(nil), p.Nodes...)
	before := p2.Nodes
	standoff := 250.0
	if p.Rendezvous != nil {
		standoff = p.Rendezvous.Standoff
	}
	s.runJob(gen, func() *jobResult {
		if p2.Kind == "rendezvous" {
			if ship != nil {
				orbit.ApplyRendezvous(eph, craft, ship, &p2, opt, standoff)
			}
		} else {
			orbit.ApplyOption(eph, craft, &p2, opt, true)
			orbit.FinalizeNodes(&p2, eph, &craft)
		}
		if p2.Chosen != opt {
			p2.Nodes = before
			return &jobResult{plan: &p2, status: "Option not usable — see notes."}
		}
		return &jobResult{plan: &p2, status: "Option selected.", useNodes: true}
	})
}

// nearest is the index of the value closest to x (-1 when empty).
func nearest(vs []float64, x float64) int {
	best, bd := -1, math.Inf(1)
	for i, v := range vs {
		if d := math.Abs(v - x); d < bd {
			best, bd = i, d
		}
	}
	return best
}

// maybeAutoCorrect: a new autosave after a planned burn was flown (and not in the middle of one):
// re-plan from the actual state with the plan's own settings (Correct course).
func (s *session) maybeAutoCorrect() {
	orbitPlan := s.plan != nil && s.plan.Kind == "orbit"
	if s.busy || len(s.nodes) == 0 || (s.targetBody == nil && s.targetShip == nil && !orbitPlan) {
		return
	}
	if s.isCruisePlan() {
		s.trimCruise("autosave")
		return
	}
	craft, ok := s.craftState()
	if !ok {
		return
	}
	saveT := s.saveT
	flown := false
	for _, n := range s.nodes {
		start := orbit.BurnStart(n)
		end := 2*n.T - start
		if start <= saveT && saveT < end {
			return // mid-burn: wait for the next save
		}
		if end <= saveT {
			flown = true
		}
	}
	if !flown {
		return // nothing flown since the plan was made
	}
	if orbitPlan {
		// re-plan the rest of the orbit change from where the burn actually put us
		s.cmdOrbit()
		s.note = "re-planned after autosave"
		return
	}
	target := s.targetBodyObj()
	ship := s.shipTarget()
	if (s.targetShip != nil && ship == nil) || (s.targetShip == nil && target == nil) {
		return
	}
	opts := s.options()
	eph := s.eph
	var arrive *float64
	if ship != nil {
		arrive = s.plannedArrival(ship.UID)
	}
	gen, ok := s.beginJob("New autosave after a burn — correcting course…")
	if !ok {
		return
	}
	s.publish()
	s.runJob(gen, func() *jobResult {
		var plan *orbit.TransferPlan
		if ship != nil {
			plan = rendezvousPlan(eph, craft, ship, opts, arrive)
		} else {
			plan = orbit.PlanCorrection(eph, craft, target, opts.PlanOptions)
		}
		if len(plan.Nodes) == 0 {
			// nothing usable: keep the burns still ahead rather than dropping them
			return &jobResult{status: "Autosave after a burn: course not corrected. " + strings.Join(plan.Notes, " ")}
		}
		first := ""
		if len(plan.Notes) > 0 {
			first = plan.Notes[0]
		}
		return &jobResult{plan: plan, status: strings.TrimSpace("Auto-corrected after the autosave. " + strings.Join(plan.Notes, " ")),
			note: "auto-corrected after autosave: " + first, useNodes: true}
	})
}

// ---- publishing ---------------------------------------------------------------------------------------------------

// publish sends the planState and prediction messages if they changed, and remembers the plan.
func (s *session) publish() {
	if s.st == nil {
		return
	}
	pm := s.buildPlanState()
	key := marshal(pm)
	if key != nil && !bytes.Equal(key, s.lastPlanKey) {
		s.rev++
		pm.Rev = s.rev
		if b := marshal(pm); b != nil {
			s.lastPlanKey, s.lastPlan = key, b
			s.enqueue(b)
		}
	}
	if b := marshal(s.buildPrediction()); b != nil && !bytes.Equal(b, s.lastPred) {
		s.lastPred = b
		s.enqueue(b)
	}
	s.persist()
}

// persistBytes is the plan as stored on disk.
func (s *session) persistBytes() []byte {
	pf := planFile{
		Version: planFileVersion, Control: s.control, ControlChosen: s.controlChosen, FiniteBurns: s.finite,
		DisabledKinds: s.disabledKinds(), TargetBody: s.targetBody, TargetShip: s.targetShip, Settings: &s.settings,
		Note: s.note, Nodes: []planFileNode{},
	}
	for _, n := range s.nodes {
		fn := planFileNode{ID: n.ID, T: n.T, Dv: [3]float64(n.Dv), Track: n.Track, Circular: n.Circular, Kinds: n.Kinds, StopAtEntry: n.StopAtEntry}
		if n.AimRel != nil {
			fn.AimRel = n.AimRel.UID
		}
		pf.Nodes = append(pf.Nodes, fn)
	}
	if s.plan != nil && s.plan.Kind == "rendezvous" && s.plan.Rendezvous != nil {
		a := s.plan.Rendezvous.Arrival
		pf.Arrival = &a
	} else if s.plan == nil && s.savedArrival != nil {
		pf.Arrival = s.savedArrival
	}
	return marshal(pf)
}

func (s *session) persist() {
	if s.dir == "" || s.save == nil {
		return
	}
	b := s.persistBytes()
	if b == nil || bytes.Equal(b, s.lastPersist) {
		return
	}
	first := s.lastPersist == nil // the state just loaded (restored, or the defaults): nothing new to remember
	s.lastPersist = b
	if !first {
		s.save(s.dir, b)
	}
}

func (s *session) disabledKinds() []string {
	out := []string{}
	for k, on := range s.disabled {
		if on {
			out = append(out, k)
		}
	}
	sort.Strings(out)
	return out
}

// snapshotJSON is the last plan's inputs and result (GET /plan-snapshot.json).
func (s *session) snapshotJSON() []byte {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.snapshot
}
