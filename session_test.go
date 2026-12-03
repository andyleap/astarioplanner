package main

import (
	"encoding/json"
	"math"
	"os"
	"path/filepath"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/andyleap/astarioplanner/orbit"
)

func TestFEncoding(t *testing.T) {
	type m struct {
		A F  `json:"a"`
		B F  `json:"b"`
		C F  `json:"c"`
		D F  `json:"d"`
		V P3 `json:"v"`
	}
	b, err := json.Marshal(m{F(math.Inf(1)), F(math.Inf(-1)), F(math.NaN()), 1.5, P3{1, F(math.NaN()), 3}})
	if err != nil {
		t.Fatal(err)
	}
	want := `{"a":"Infinity","b":"-Infinity","c":"NaN","d":1.5,"v":[1,"NaN",3]}`
	if string(b) != want {
		t.Fatalf("got %s want %s", b, want)
	}
	var back m
	if err := json.Unmarshal(b, &back); err != nil {
		t.Fatal(err)
	}
	if !math.IsInf(float64(back.A), 1) || !math.IsInf(float64(back.B), -1) || !math.IsNaN(float64(back.C)) || back.D != 1.5 {
		t.Fatalf("round trip: %+v", back)
	}
}

func TestSettingsParsing(t *testing.T) {
	if jsNumber("") != 0 || jsNumber(" 12.5 ") != 12.5 || !math.IsNaN(jsNumber("abc")) {
		t.Fatal("jsNumber")
	}
	s := defaultSettings(nil)
	if s.Alt != "0" || s.Plane != "any" || s.Lead != "60" || s.Objective != "minDv" || !s.Capture || s.Standoff != "250" || !s.Avoid {
		t.Fatalf("defaults: %+v", s)
	}
	alt, obj, cap := "123", "fastest", false
	s.merge(settingsPatch{Alt: &alt, Objective: &obj, Capture: &cap})
	if s.Alt != "123" || s.Objective != "fastest" || s.Capture {
		t.Fatalf("merge: %+v", s)
	}
}

func TestPlanFileRoundTripAndOldFormat(t *testing.T) {
	body := uint64(5)
	st := defaultSettings(nil)
	st.Alt = "777"
	pf := planFile{Version: planFileVersion, Control: "tracker1", ControlChosen: true, FiniteBurns: false, DisabledKinds: []string{"ThrusterIon"},
		TargetBody: &body, Settings: &st, Nodes: []planFileNode{{ID: 4, T: 100, Dv: [3]float64{1, 2, 3}, Track: "orbital", Circular: true}}}
	b, _ := json.Marshal(pf)
	got := parsePlanFile(b)
	if got == nil || got.Control != "tracker1" || got.TargetBody == nil || *got.TargetBody != 5 || got.Settings.Alt != "777" || len(got.Nodes) != 1 || got.Nodes[0].Track != "orbital" || got.FiniteBurns {
		t.Fatalf("v2: %+v", got)
	}
	old := `{"type":"plan","from":"abc","rev":3,"control":"tracker2","targetUid":6,"kinds":["X"],"opts":{"ui":{"alt":"5000","plane":"y","inc":"10","avoid":false}},
		"nodes":[{"id":9,"t":50,"dv":[1,0,0],"track":"velocity"}]}`
	got = parsePlanFile([]byte(old))
	if got == nil || got.Control != "tracker2" || *got.TargetBody != 6 || got.Settings.Alt != "5000" || got.Settings.Plane != "y" || got.Settings.Inc != "10" || got.Settings.Avoid ||
		got.DisabledKinds[0] != "X" || got.Nodes[0].ID != 9 || !got.FiniteBurns {
		t.Fatalf("old: %+v", got)
	}
	if parsePlanFile([]byte(`{"hello":1}`)) != nil || parsePlanFile(nil) != nil {
		t.Fatal("junk accepted")
	}
}

// ---- a session over the engine fixture --------------------------------------------------------------

type fixture struct {
	System json.RawMessage `json:"system"`
	Target uint64          `json:"target"`
	Craft  struct {
		Frame uint64     `json:"frame"`
		R     [3]float64 `json:"r"`
		V     [3]float64 `json:"v"`
		T     float64    `json:"t"`
	} `json:"craft"`
	BodiesLive []struct {
		UID uint64     `json:"uid"`
		Pos [3]float64 `json:"pos"`
		Rot [4]float64 `json:"rot"`
	} `json:"bodiesLive"`
}

// fixtureState builds a save state from an engine plan fixture (skips when there is none); belt gives the
// target body an asteroid belt with that normal.
func fixtureState(t *testing.T, belt *V3) (*state, uint64) {
	files, _ := filepath.Glob("orbit/testdata/astario-plan-*.json")
	if len(files) == 0 {
		t.Skip("no plan fixture")
	}
	raw, err := os.ReadFile(files[0])
	if err != nil {
		t.Skip(err)
	}
	var fx fixture
	if err := json.Unmarshal(raw, &fx); err != nil {
		t.Fatal(err)
	}
	st := &state{names: map[uint64]string{}, bodies: map[uint64]*bodyInfo{}, rootPos: map[uint64]V3{}, craftRel: map[uint64][2]V3{}, savedAt: time.Now()}
	if err := json.Unmarshal(fx.System, &st.system); err != nil {
		t.Fatal(err)
	}
	st.system.Type = "system"
	for i := range st.system.Bodies {
		b := &st.system.Bodies[i]
		st.names[b.UID] = b.Name
		st.bodies[b.UID] = b
		if b.UID == fx.Target && belt != nil {
			b.Rings = []ringInfo{{Inner: 20000, Outer: 30000, Axis: *belt, MotionNormal: *belt}}
		}
	}
	for _, b := range fx.BodiesLive {
		st.tick.Bodies = append(st.tick.Bodies, bodyState{UID: b.UID, Pos: b.Pos, Rot: b.Rot})
		if st.bodies[b.UID].Parent == nil {
			st.rootPos[b.UID] = b.Pos
		}
	}
	axes := make([]axisThrust, 6)
	var thr []any
	for k := range axes {
		axes[k] = axisThrust{Available: 200000, Max: 200000, Count: 1}
		thr = append(thr, map[string]any{"kind": "ThrusterCombustion", "dir": k, "available": 200000.0, "max": 200000.0, "nets": []int{0}, "veHint": 3000.0})
	}
	f := &craftDetail{UID: 77, Name: "Test", Ref: fx.Craft.Frame, RelPos: fx.Craft.R, Vel: fx.Craft.V, Rot: [4]float64{0, 0, 0, 1},
		Mass: 20000, DryMass: 10000, StackMass: 20000, StackDryMass: 10000, Docked: []any{},
		FluidNets: []any{map[string]any{"index": 0, "massKg": 10000.0, "fluids": []any{}}},
		Thrust:    map[string]any{"axes": axes, "thrusters": thr}}
	st.tick.Focus = f
	st.tick.Type, st.tick.Seconds, st.tick.Ticks = "tick", fx.Craft.T, int64(fx.Craft.T*tps)
	st.tick.Crafts = []craftSummary{}
	st.craftRel[77] = [2]V3{fx.Craft.R, fx.Craft.V}
	st.tick.Crafts = append(st.tick.Crafts, craftSummary{UID: 77, Name: "Test", Ref: fx.Craft.Frame})
	st.savedAt = time.Now()
	st.fillOrbitPaths()
	return st, fx.Target
}

func newTestSession() (*session, *map[string][]byte) {
	s := newSession(nil)
	saved := map[string][]byte{}
	var mu sync.Mutex
	s.save = func(dir string, b []byte) { mu.Lock(); saved[dir] = b; mu.Unlock() }
	s.loadFile = func(dir string) []byte { mu.Lock(); defer mu.Unlock(); return saved[dir] }
	return s, &saved
}

func send(s *session, cmd string) { s.handleMessage([]byte(`{"type":"cmd","cmd":` + cmd + `}`)) }

func waitIdle(t *testing.T, s *session, d time.Duration) {
	t.Helper()
	end := time.Now().Add(d)
	for time.Now().Before(end) {
		s.mu.Lock()
		busy := s.busy
		s.mu.Unlock()
		if !busy {
			return
		}
		time.Sleep(50 * time.Millisecond)
	}
	t.Fatal("planner still busy")
}

func TestSessionSimpleBurn(t *testing.T) {
	st, _ := fixtureState(t, nil)
	s, saved := newTestSession()
	s.load(st, "save1", "test")
	s.onTick(time.Now())
	if s.lastTick == nil || !strings.Contains(string(s.lastTick), `"flight"`) {
		t.Fatalf("tick has no flight: %s", s.lastTick)
	}
	var tick tickMsg
	if err := json.Unmarshal(s.lastTick, &tick); err != nil || tick.Flight == nil || len(tick.Flight.Kinds) != 1 || tick.Flight.Hud == nil {
		t.Fatalf("flight: %v %+v", err, tick.Flight)
	}
	send(s, `{"op":"simple","kind":"cPe"}`)
	var ps planStateMsg
	if err := json.Unmarshal(s.lastPlan, &ps); err != nil {
		t.Fatal(err)
	}
	if len(ps.Nodes) != 1 || ps.Rev < 2 || ps.Control == "" {
		t.Fatalf("planState: %s", s.lastPlan)
	}
	var pr predictionMsg
	if err := json.Unmarshal(s.lastPred, &pr); err != nil {
		t.Fatal(err)
	}
	if len(pr.Sections) < 2 || len(pr.Anchors) == 0 || len(pr.Arrows) != 1 {
		t.Fatalf("prediction: %d sections, %d anchors, %d arrows", len(pr.Sections), len(pr.Anchors), len(pr.Arrows))
	}
	if d := math.Abs(math.Sqrt(float64(pr.Arrows[0].Dir[0]*pr.Arrows[0].Dir[0]+pr.Arrows[0].Dir[1]*pr.Arrows[0].Dir[1]+pr.Arrows[0].Dir[2]*pr.Arrows[0].Dir[2])) - 1); d > 1e-9 {
		t.Fatalf("arrow not unit: %v", d)
	}
	// persistence: the node was saved, and a second session restores it
	if (*saved)["save1"] == nil {
		t.Fatal("plan not persisted")
	}
	s2, saved2 := newTestSession()
	(*saved2)["save1"] = (*saved)["save1"]
	s2.load(st, "save1", "test")
	if len(s2.nodes) != 1 || s2.nodes[0].ID != s.nodes[0].ID {
		t.Fatalf("restored nodes: %+v", s2.nodes)
	}
	if n := orbit.NewNode(0, orbit.V3{}); n.ID <= s2.nodes[0].ID {
		t.Fatalf("node ids not bumped: %d", n.ID)
	}
	// switching to a save with no plan clears it
	s2.load(st, "other", "test")
	if len(s2.nodes) != 0 {
		t.Fatal("plan not cleared on switching saves")
	}
	send(s, `{"op":"deleteNode","id":`+itoa(ps.Nodes[0].ID)+`}`)
	if len(s.nodes) != 0 {
		t.Fatal("deleteNode")
	}
}

func itoa(i int) string { b, _ := json.Marshal(i); return string(b) }

func TestSessionPlaneTarget(t *testing.T) {
	if testing.Short() {
		t.Skip("slow")
	}
	belt := V3{0.7, 0.4, -0.6}
	n := math.Sqrt(0.49 + 0.16 + 0.36)
	belt = V3{belt[0] / n, belt[1] / n, belt[2] / n}
	st, target := fixtureState(t, &belt)
	s, _ := newTestSession()
	s.load(st, "save1", "test")
	send(s, `{"op":"target","body":`+itoa(int(target))+`}`)
	s.mu.Lock()
	if s.settings.Plane != "belt:0" {
		t.Fatalf("plane default: %s", s.settings.Plane)
	}
	pt := s.planeTarget()
	s.mu.Unlock()
	if pt == nil || pt.Ref != orbit.V3(belt) || !strings.HasSuffix(pt.Label, "'s belt") {
		t.Fatalf("plane target: %+v", pt)
	}
	send(s, `{"op":"plan"}`)
	waitIdle(t, s, 170*time.Second)
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.plan == nil || len(s.nodes) == 0 {
		t.Fatalf("no plan: %s", s.status.Text)
	}
	var ps planStateMsg
	if err := json.Unmarshal(s.lastPlan, &ps); err != nil || ps.Plan == nil || ps.Plan.PlaneLabel == nil {
		t.Fatalf("plan summary: %v %s", err, s.lastPlan)
	}
	if s.plan.Refine == nil || !s.plan.Refine.Encounter {
		t.Skipf("no encounter in this fixture: %v", s.plan.Notes)
	}
	// the final orbit around the target lies in the belt's plane
	var final *orbit.Section
	last := s.nodes[len(s.nodes)-1]
	for _, sec := range s.pred.Sections {
		if sec.Frame.UID == target && sec.Arc == nil && sec.T0 >= last.T-1e-6 {
			final = sec
			break
		}
	}
	if final == nil {
		t.Skipf("final orbit not in the prediction: %v", s.plan.Notes)
	}
	cos := orbit.Dot(final.Conic.W, orbit.V3(belt))
	if ang := math.Acos(math.Max(-1, math.Min(1, cos))) * 180 / math.Pi; ang > 5 {
		t.Fatalf("final plane %.2f° from the belt normal: %v", ang, s.plan.Notes)
	}
}

func TestSessionLiveFeed(t *testing.T) {
	st, _ := fixtureState(t, nil)
	s, _ := newTestSession()
	s.load(st, "save1", "test")
	s.mu.Lock()
	f := s.focus
	ref, r, v, t0 := *f.Ref, f.RelPos, f.Vel, s.otick.Seconds
	s.mu.Unlock()
	// the live feed reports the ship 1 km further out and the game clock 100 s ahead of the estimate
	r2 := orbit.Add(r, orbit.Scale(orbit.Norm(r), 1000))
	msg, _ := json.Marshal(map[string]any{"type": "live", "uid": 0, "ref": ref, "pos": r2, "vel": v, "seconds": t0 + 100})
	s.handleMessage(msg)
	s.onTick(time.Now())
	s.mu.Lock()
	got, secs := s.focus.RelPos, s.otick.Seconds
	var ps planStateMsg
	_ = json.Unmarshal(s.lastPlan, &ps)
	s.mu.Unlock()
	if d := orbit.Len(orbit.Sub(got, r2)); d > 50 {
		t.Fatalf("focus not from the live report: %.0f m off", d)
	}
	if secs < t0+99 || secs > t0+110 {
		t.Fatalf("clock not from the live report: %.1f vs %.1f", secs, t0+100)
	}
	if !ps.Live {
		t.Fatalf("planState doesn't say live")
	}
	// junk is ignored
	s.handleMessage([]byte(`{"type":"live","ref":999999,"pos":[1,2,3],"vel":[0,0,0],"seconds":5}`))
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.live.Ref != ref {
		t.Fatalf("accepted a live report for an unknown body")
	}
}

func TestSessionOrbitChange(t *testing.T) {
	st, _ := fixtureState(t, nil)
	s, _ := newTestSession()
	s.load(st, "save1", "test")
	s.onTick(time.Now())
	// a bad goal leaves the nodes alone
	send(s, `{"op":"simple","kind":"cPe"}`)
	send(s, `{"op":"settings","settings":{"orbitPe":"-5"}}`)
	send(s, `{"op":"orbit"}`)
	waitIdle(t, s, 20*time.Second)
	if len(s.nodes) != 1 || !strings.Contains(s.status.Text, "surface") {
		t.Fatalf("bad goal: %d nodes, status %q", len(s.nodes), s.status.Text)
	}
	send(s, `{"op":"settings","settings":{"orbitPe":"20000","orbitAp":"","orbitPlane":"keep"}}`)
	send(s, `{"op":"orbit"}`)
	waitIdle(t, s, 20*time.Second)
	s.publish()
	var ps planStateMsg
	if err := json.Unmarshal(s.lastPlan, &ps); err != nil {
		t.Fatal(err)
	}
	if ps.Plan == nil || ps.Plan.Kind != "orbit" || ps.Plan.Orbit == nil || len(ps.Nodes) != 2 || ps.Settings.OrbitPe != "20000" {
		t.Fatalf("planState: %s", s.lastPlan)
	}
	if got := float64(ps.Plan.Orbit.RaGot) - float64(ps.Plan.Orbit.Ra); math.Abs(got) > 200 {
		t.Fatalf("Ap off by %.0f m", got)
	}
}
