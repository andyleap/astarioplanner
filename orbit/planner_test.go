package orbit

import (
	"encoding/json"
	"math"
	"os"
	"path/filepath"
	"sort"
	"strings"
	"testing"
)

const deg = math.Pi / 180

// ---- fixture helpers (planner snapshots saved from the Debug tab) ------------------------------

type planSnapshot struct {
	Version int    `json:"version"`
	System  System `json:"system"`
	Craft   struct {
		Frame uint64  `json:"frame"`
		R     V3      `json:"r"`
		V     V3      `json:"v"`
		T     float64 `json:"t"`
	} `json:"craft"`
	Target     uint64      `json:"target"`
	Opts       PlanOptions `json:"opts"`
	Variant    int         `json:"variant"`
	BodiesLive []struct {
		UID uint64 `json:"uid"`
		Pos V3     `json:"pos"`
	} `json:"bodiesLive"`
	Mode    string   `json:"mode"`
	BodiesT *float64 `json:"bodiesT"`
}

func fixtureFiles() []string {
	m, _ := filepath.Glob("testdata/astario-plan-*.json")
	sort.Strings(m)
	return m
}

// fixtureMatching returns the first fixture whose name contains sub ("" = none found).
func fixtureMatching(sub string) string {
	for _, f := range fixtureFiles() {
		if strings.Contains(f, sub) {
			return f
		}
	}
	return ""
}

func readSnap(t *testing.T, file string) *planSnapshot {
	t.Helper()
	b, err := os.ReadFile(file)
	if err != nil {
		t.Skip(err)
	}
	snap := &planSnapshot{}
	if err := json.Unmarshal(b, snap); err != nil {
		t.Fatal(err)
	}
	return snap
}

func (s *planSnapshot) ephemeris(sys System) *Ephemeris {
	eph := NewEphemeris(sys)
	secs := s.Craft.T
	if s.BodiesT != nil {
		secs = *s.BodiesT
	}
	tick := &Tick{Seconds: secs}
	for _, b := range s.BodiesLive {
		tick.Bodies = append(tick.Bodies, BodyState{UID: b.UID, Pos: b.Pos, Rot: Quat{0, 0, 0, 1}})
	}
	eph.Calibrate(tick)
	eph.Variant = s.Variant
	return eph
}

// loadSnap loads a fixture, builds its calibrated ephemeris and the craft/target.
func loadSnap(t *testing.T, file string) (*planSnapshot, *Ephemeris, CraftState, *Body) {
	t.Helper()
	snap := readSnap(t, file)
	eph := snap.ephemeris(snap.System)
	frame, target := eph.Get(snap.Craft.Frame), eph.Get(snap.Target)
	return snap, eph, CraftState{Frame: frame, R: snap.Craft.R, V: snap.Craft.V, T: snap.Craft.T}, target
}

func notesOf(p *TransferPlan) string { return strings.Join(p.Notes, " | ") }

func bptr(b bool) *bool { return &b }

func tracker2Burn(base *BurnModel) *BurnModel {
	a := base.Accel
	return &BurnModel{Accel: base.Accel, Ve: base.Ve, Axes: &AxisAccel{Pos: V3{a, a, a}, Neg: V3{a, a, a}}}
}

func sectionAt(traj *Trajectory, t float64) *Section {
	for _, s := range traj.Sections {
		if s.T0 <= t && s.T1 >= t && s.Arc == nil {
			return s
		}
	}
	return nil
}

func lastIn(traj *Trajectory, b *Body, noArc bool) *Section {
	var out *Section
	for _, s := range traj.Sections {
		if s.Frame == b && (!noArc || s.Arc == nil) {
			out = s
		}
	}
	return out
}

func anyImpact(traj *Trajectory) bool {
	for _, s := range traj.Sections {
		if s.End == EndImpact {
			return true
		}
	}
	return false
}

// ---- orbit.test.ts: hohmann / planner on the synthetic system ----------------------------------

func TestHohmann(t *testing.T) {
	h := HohmannTransfer(3.986004418e14, 6678e3, 42164e3)
	closeTo(t, h.Dv1, 2425, -1)
	closeTo(t, h.Dv2, 1468, -1)
	closeTo(t, h.Tof/3600, 5.26, 1)
}

func homeCraft(eph *Ephemeris) (*Body, CraftState) {
	home := eph.Get(2)
	return home, CraftState{Frame: home, R: V3{10e3, 0, 0}, V: V3{0, 0, math.Sqrt(home.Mu / 10e3)}, T: 0}
}

func TestPlannerPatchedConics(t *testing.T) {
	t.Run("finds a moon encounter", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		home, moon := eph.Get(2), eph.Get(4)
		craft := CraftState{Frame: home, R: V3{10e3, 0, 0}, V: V3{0, 0, math.Sqrt(home.Mu / 10e3)}}
		plan := PlanTransfer(eph, craft, moon, PlanOptions{TargetAltitude: 1000})
		if plan.Kind != "local" {
			t.Fatalf("kind %s", plan.Kind)
		}
		if len(plan.Nodes) != 2 {
			t.Fatalf("nodes %d (departure + capture)", len(plan.Nodes))
		}
		if plan.Refine == nil || !plan.Refine.Encounter {
			t.Fatal("no encounter")
		}
		if !(math.Abs(plan.Refine.TargetPe-(moon.Radius+1000)) < moon.Soi*0.05) {
			t.Fatalf("pe %g", plan.Refine.TargetPe)
		}
	})

	t.Run("plans an interplanetary ejection that escapes towards the target", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		home, red := eph.Get(2), eph.Get(3)
		craft := CraftState{Frame: home, R: V3{10e3, 0, 0}, V: V3{0, 0, math.Sqrt(home.Mu / 10e3)}}
		plan := PlanTransfer(eph, craft, red, PlanOptions{TargetAltitude: 2000})
		if plan.Kind != "interplanetary" {
			t.Fatalf("kind %s", plan.Kind)
		}
		if plan.Porkchop == nil || plan.Porkchop.Best == nil {
			t.Fatal("no porkchop best")
		}
		if len(plan.Nodes) < 1 {
			t.Fatal("no nodes")
		}
		if !(plan.Refine.Closest < red.Soi) {
			t.Fatalf("closest %g", plan.Refine.Closest)
		}
	})

	t.Run("porkchop minimum is close to hohmann for coplanar circles", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		sun, home, red := eph.Get(1), eph.Get(2), eph.Get(3)
		h := HohmannTransfer(sun.Mu, 2e6, 3e6)
		pc := Porkchop(eph, home, red, sun, 0, 4*h.Tof*5, h.Tof*0.5, h.Tof*1.5, 120, 60, false)
		if pc.Best == nil || !(pc.Best.Dv < h.Dv1*1.1) {
			t.Fatalf("best %+v vs %g", pc.Best, h.Dv1)
		}
	})
}

func TestTransferOptions(t *testing.T) {
	t.Run("pareto front is earliest-first and strictly cheaper", func(t *testing.T) {
		opts := []*TransferOption{
			{Dep: 0, Tof: 10, Arrival: 10, DepDv: 900, Total: 900},
			{Dep: 0, Tof: 20, Arrival: 20, DepDv: 500, Total: 500},
			{Dep: 5, Tof: 20, Arrival: 25, DepDv: 700, Total: 700}, // dominated
			{Dep: 10, Tof: 30, Arrival: 40, DepDv: 300, Total: 300},
		}
		f := ParetoFront(opts, 0)
		var totals []float64
		for _, o := range f {
			totals = append(totals, o.Total)
		}
		if len(totals) != 3 || totals[0] != 900 || totals[1] != 500 || totals[2] != 300 {
			t.Fatalf("front %v", totals)
		}
		b600, b100 := 600.0, 100.0
		if ChooseOption(f, "fastest", &b600).Total != 500 {
			t.Fatal("fastest 600")
		}
		if ChooseOption(f, "minDv", nil).Total != 300 {
			t.Fatal("minDv")
		}
		if ChooseOption(f, "fastest", &b100).Total != 300 { // nothing fits: cheapest
			t.Fatal("fastest 100")
		}
	})

	t.Run("fastest-within-budget arrives earlier than min-dv for a moon transfer", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		_, craft := homeCraft(eph)
		moon := eph.Get(4)
		cheap := PlanTransfer(eph, craft, moon, PlanOptions{TargetAltitude: 1000, Refine: bptr(false)})
		budget := cheap.Chosen.Total * 1.5
		fast := PlanTransfer(eph, craft, moon, PlanOptions{TargetAltitude: 1000, Refine: bptr(false), Objective: "fastest", Budget: &budget})
		if !(fast.Chosen.Arrival < cheap.Chosen.Arrival) {
			t.Fatalf("fast %g cheap %g", fast.Chosen.Arrival, cheap.Chosen.Arrival)
		}
		if !(fast.Chosen.Total <= cheap.Chosen.Total*1.5) {
			t.Fatalf("fast total %g", fast.Chosen.Total)
		}
	})
}

func TestTransferPeriapsisTargeting(t *testing.T) {
	t.Run("interplanetary plan reaches the requested periapsis altitude (no impact)", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		_, craft := homeCraft(eph)
		red := eph.Get(3)
		alt := 2000.0
		plan := PlanTransfer(eph, craft, red, PlanOptions{TargetAltitude: alt})
		if plan.Refine == nil || !plan.Refine.Encounter {
			t.Fatal("no encounter")
		}
		pe := plan.Refine.TargetPe
		if !(pe > red.Radius) {
			t.Fatalf("pe %g", pe)
		}
		if !(math.Abs(pe-(red.Radius+alt)) < alt*0.25) {
			t.Fatalf("pe %g wanted %g", pe, red.Radius+alt)
		}
	})

	t.Run("moon plan reaches the requested periapsis altitude (no impact)", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		_, craft := homeCraft(eph)
		moon := eph.Get(4)
		plan := PlanTransfer(eph, craft, moon, PlanOptions{TargetAltitude: 500})
		pe := plan.Refine.TargetPe
		if !(pe > moon.Radius) {
			t.Fatalf("pe %g", pe)
		}
		if !(math.Abs(pe-(moon.Radius+500)) < 500*0.25) {
			t.Fatalf("pe %g", pe)
		}
	})
}

func TestTransferPeriapsisTargetingHard(t *testing.T) {
	hardSystem := func() System {
		s := testSystem()
		inc := (6 * math.Pi) / 180
		for i := range s.Bodies {
			if s.Bodies[i].UID == 3 {
				red := &s.Bodies[i]
				// inclined orbit, small planet with a big SoI (ratio ~250)
				red.OrbitalZ = V3{-math.Sin(1.0) * math.Cos(inc), math.Sin(inc), math.Cos(1.0) * math.Cos(inc)}
				red.Radius = 2000
				red.SoiRadius = 5e5
			}
		}
		return s
	}
	for _, c := range []struct {
		name string
		burn *BurnModel
	}{{"impulsive", nil}, {"finite", &BurnModel{Accel: 400, Ve: 3000}}} {
		t.Run("reaches requested Pe at an inclined small planet ("+c.name+" burn)", func(t *testing.T) {
			eph := NewEphemeris(hardSystem())
			_, craft := homeCraft(eph)
			red := eph.Get(3)
			alt := 1000.0
			plan := PlanTransfer(eph, craft, red, PlanOptions{TargetAltitude: alt, Burn: c.burn})
			if plan.Refine == nil || !plan.Refine.Encounter {
				t.Fatalf("no encounter: %s", notesOf(plan))
			}
			if !(plan.Refine.TargetPe > red.Radius) {
				t.Fatalf("pe %g", plan.Refine.TargetPe)
			}
			if !(math.Abs(plan.Refine.TargetPe-(red.Radius+alt)) < alt*0.25) {
				t.Fatalf("pe %g", plan.Refine.TargetPe)
			}
		})
	}
}

func TestCaptureNode(t *testing.T) {
	t.Run("plan includes a capture node that leaves the craft in a near-circular orbit at the target", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		home, craft := homeCraft(eph)
		moon := eph.Get(4)
		plan := PlanTransfer(eph, craft, moon, PlanOptions{TargetAltitude: 500, IncludeCapture: bptr(true)})
		if len(plan.Nodes) != 2 {
			t.Fatalf("nodes %d", len(plan.Nodes))
		}
		if !(plan.Nodes[1].Dv[0] < 0) { // retrograde
			t.Fatalf("capture dv %v", plan.Nodes[1].Dv)
		}
		traj := Predict(eph, home, craft.R, craft.V, 0, PredictOptions{Nodes: plan.Nodes})
		last := traj.Sections[len(traj.Sections)-1]
		if last.Frame != moon {
			t.Fatalf("last frame %s", last.Frame.Name)
		}
		if !(last.Conic.E < 0.02) {
			t.Fatalf("e %g", last.Conic.E)
		}
	})

	t.Run("no capture node when capture is excluded", func(t *testing.T) {
		eph := NewEphemeris(testSystem())
		_, craft := homeCraft(eph)
		moon := eph.Get(4)
		if n := len(PlanTransfer(eph, craft, moon, PlanOptions{TargetAltitude: 500, IncludeCapture: bptr(false)}).Nodes); n != 1 {
			t.Fatalf("nodes %d", n)
		}
	})
}

// ---- tracker.test.ts: planner parts ------------------------------------------------------------

func TestTransferFlownWithTrackers(t *testing.T) {
	file := fixtureMatching("19-49-25")
	if file == "" {
		t.Skip("no fixture")
	}
	for _, control := range []string{"tracker1", "tracker2"} {
		t.Run(control, func(t *testing.T) {
			snap, eph, craft, target := loadSnap(t, file)
			base := snap.Opts.Burn
			burn := base
			if control == "tracker2" {
				burn = tracker2Burn(base)
			}
			opts := snap.Opts
			opts.Objective, opts.Control, opts.Burn = "minDv", control, burn
			plan := PlanTransfer(eph, craft, target, opts)
			notes := notesOf(plan)
			if len(plan.Nodes) < 2 {
				t.Fatalf("nodes %d: %s", len(plan.Nodes), notes)
			}
			for _, n := range plan.Nodes {
				// circularizing nodes are flown with the game's orbit lock; the rest with the trackers
				want := "orbital"
				if control == "tracker1" {
					want = "velocity"
				}
				if n.Circular {
					want = "circularize"
				}
				if n.Track != want {
					t.Fatalf("track %q want %q: %s", n.Track, want, notes)
				}
				if control == "tracker1" && (n.Dv[1] != 0 || n.Dv[2] != 0) {
					t.Fatalf("dv %v", n.Dv)
				}
			}
			tr := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: plan.Nodes, Horizon: 3e4, MaxSections: 12})
			fin := lastIn(tr, target, false)
			if fin == nil {
				t.Fatalf("no section in target: %s", notes)
			}
			if !(fin.Conic.E < 0.15) {
				t.Fatalf("e %g: %s", fin.Conic.E, notes)
			}
			if !(fin.Conic.Slr/(1+fin.Conic.E) > target.Radius*1.5) {
				t.Fatalf("pe too low: %s", notes)
			}
			if anyImpact(tr) {
				t.Fatalf("impact: %s", notes)
			}
		})
	}
}

func TestPruneShortBurns(t *testing.T) {
	burn := &BurnModel{Accel: 4, Ve: math.Inf(1), Axes: &AxisAccel{Pos: V3{4, 4, 4}, Neg: V3{4, 4, 4}}}
	tiny := NewNode(10, V3{2, 0, 0}) // 0.5 s -> dropped
	tiny.Track, tiny.Burn = TrackVelocity, burn
	fine := NewNode(20, V3{40, 0, 0}) // 10 s -> kept
	fine.Track, fine.Burn = TrackVelocity, burn
	mixed := NewNode(30, V3{100, 2, 0}) // normal part 0.5 s -> zeroed
	mixed.Track, mixed.Burn = TrackOrbital, burn
	r := PruneShortBurns("tracker1", []*ManeuverNode{tiny, fine})
	if len(r.Nodes) != 1 || r.Nodes[0].T != 20 {
		t.Fatalf("nodes %+v", r.Nodes)
	}
	if r.Dropped != 1 {
		t.Fatalf("dropped %d", r.Dropped)
	}
	r = PruneShortBurns("tracker2", []*ManeuverNode{mixed})
	if r.Nodes[0].Dv != (V3{100, 0, 0}) {
		t.Fatalf("dv %v", r.Nodes[0].Dv)
	}
	if n := len(PruneShortBurns("free", []*ManeuverNode{tiny}).Nodes); n != 1 { // free aim can fly anything
		t.Fatalf("free: %d", n)
	}
}

func TestFly(t *testing.T) {
	mk := func() *ManeuverNode {
		n := NewNode(1, V3{-40, 0, 0})
		n.Circular = true
		return n
	}
	if Fly(nil, "tracker2", mk()).Track != "circularize" {
		t.Fatal("tracker2")
	}
	if Fly(nil, "tracker1", mk()).Track != "circularize" {
		t.Fatal("tracker1")
	}
	if Fly(nil, "free", mk()).Track != "" {
		t.Fatal("free")
	}
}

func TestDefaultAltitude(t *testing.T) {
	t.Run("clears the outermost asteroid belt", func(t *testing.T) {
		b := &Body{Radius: 100000, Info: BodyInfo{Rings: []RingInfo{{Outer: 150000}, {Outer: 250000}}}}
		if got := DefaultAltitude(b); got != 250000+25000-100000 {
			t.Fatalf("got %g", got)
		}
	})
	t.Run("falls back to a quarter radius without belts", func(t *testing.T) {
		if got := DefaultAltitude(&Body{Radius: 100000}); got != 25000 {
			t.Fatalf("got %g", got)
		}
		if got := DefaultAltitude(&Body{Radius: 2000, Info: BodyInfo{Rings: []RingInfo{}}}); got != 1000 {
			t.Fatalf("got %g", got)
		}
	})
}

// ---- replay.test.ts ----------------------------------------------------------------------------

func TestPlannerSnapshotReplay(t *testing.T) {
	files := fixtureFiles()
	if len(files) == 0 {
		t.Skip("no fixtures")
	}
	for _, file := range files {
		t.Run(filepath.Base(file)+": reaches an encounter without impact", func(t *testing.T) {
			snap, eph, craft, target := loadSnap(t, file)
			var plan *TransferPlan
			if snap.Mode == "correction" {
				plan = PlanCorrection(eph, craft, target, snap.Opts)
			} else {
				plan = PlanTransfer(eph, craft, target, snap.Opts)
			}
			if plan.Refine == nil || !plan.Refine.Encounter {
				t.Fatalf("no encounter: %s", notesOf(plan))
			}
			if !(plan.Refine.TargetPe > target.Radius) {
				t.Fatalf("pe %g: %s", plan.Refine.TargetPe, notesOf(plan))
			}
			if snap.Opts.IncludeCapture != nil && *snap.Opts.IncludeCapture && len(plan.Nodes) < 2 {
				t.Fatal("capture node missing")
			}
		})
	}
}

// ---- correction.test.ts ------------------------------------------------------------------------

func TestCourseCorrectionAfterSloppyDeparture(t *testing.T) {
	file := fixtureMatching("")
	if file == "" {
		t.Skip("no fixture")
	}
	snap, eph, craft, target := loadSnap(t, file)
	frame := craft.Frame
	opts := snap.Opts
	opts.IncludeCapture = bptr(true)
	plan := PlanTransfer(eph, craft, target, opts)
	// fly the departure 3% hot and slightly off-axis
	dep := *plan.Nodes[0]
	dep.Dv = V3{plan.Nodes[0].Dv[0] * 1.03, plan.Nodes[0].Dv[1] + 4, plan.Nodes[0].Dv[2] - 3}
	tAfter := dep.T + 200
	traj := Predict(eph, frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: []*ManeuverNode{&dep}, Horizon: tAfter - craft.T + 10})
	sec := sectionAt(traj, tAfter)
	if sec.Frame != frame {
		t.Fatal("not in the departure frame")
	}
	st := StateAt(sec.Conic, tAfter)
	now := CraftState{Frame: frame, R: st.R, V: st.V, T: tAfter}
	corr := PlanCorrection(eph, now, target, opts)
	notes := notesOf(corr)
	if corr.Refine == nil || !corr.Refine.Encounter {
		t.Fatalf("no encounter: %s", notes)
	}
	pe := corr.Refine.TargetPe
	rpW := target.Radius + corr.TargetAltitude
	if !(math.Abs(pe-rpW)/rpW < 0.05) {
		t.Fatalf("pe %g wanted %g: %s", pe, rpW, notes)
	}
	if !(corr.Nodes[0].T-tAfter >= 60-1) {
		t.Fatalf("lead %g", corr.Nodes[0].T-tAfter)
	}
	if !(DvMag(corr.Nodes[0]) < 40) {
		t.Fatalf("dv %g: %s", DvMag(corr.Nodes[0]), notes)
	}
	if len(corr.Nodes) != 2 {
		t.Fatalf("correction + capture: %d nodes", len(corr.Nodes))
	}
}

// Replanning mid-flight (in transit, inside the SoI before Pe, and outbound past Pe) must never
// hand back an impact or an escape.
func TestMidFlightReplansNeverImpact(t *testing.T) {
	file := fixtureMatching("19-49-25")
	if file == "" {
		t.Skip("no fixture")
	}
	snap, eph, craft, target := loadSnap(t, file)
	frame := craft.Frame
	plan := PlanTransfer(eph, craft, target, snap.Opts)
	d := plan.Nodes[0]
	for _, after := range []float64{100, 800, 1000} {
		dep := *d
		dep.ID = 9999
		dep.Dv = V3{d.Dv[0] * 1.02, d.Dv[1] + 2, d.Dv[2] - 2}
		tA := dep.T + after
		tr := Predict(eph, frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: []*ManeuverNode{&dep}, Horizon: tA - craft.T + 10})
		sec := sectionAt(tr, tA)
		st := StateAt(sec.Conic, tA)
		now := CraftState{Frame: sec.Frame, R: st.R, V: st.V, T: tA}
		re := PlanTransfer(eph, now, target, snap.Opts)
		tr2 := Predict(eph, now.Frame, now.R, now.V, now.T, PredictOptions{Nodes: re.Nodes, Horizon: 2e4, MaxSections: 12})
		fin := lastIn(tr2, target, false)
		notes := strings.Join(append([]string{}, re.Notes...), " | ")
		if fin == nil {
			t.Fatalf("%gs: no final section: %s", after, notes)
		}
		if !(fin.Conic.E < 1) {
			t.Fatalf("%gs: e %g: %s", after, fin.Conic.E, notes)
		}
		if !(fin.Conic.Slr/(1+fin.Conic.E) > target.Radius*1.5) {
			t.Fatalf("%gs: pe too low: %s", after, notes)
		}
		if anyImpact(tr2) {
			t.Fatalf("%gs: impact: %s", after, notes)
		}
	}
}

// Picking a row from the options list after the system message was re-sent (new Body objects).
func TestChoosingOptionSurvivesEphemerisRebuild(t *testing.T) {
	file := fixtureMatching("19-49-25")
	if file == "" {
		t.Skip("no fixture")
	}
	snap := readSnap(t, file)
	eph1 := snap.ephemeris(snap.System)
	plan := PlanTransfer(eph1, CraftState{Frame: eph1.Get(snap.Craft.Frame), R: snap.Craft.R, V: snap.Craft.V, T: snap.Craft.T},
		eph1.Get(snap.Target), snap.Opts)
	eph2 := snap.ephemeris(snap.System) // system re-sent
	craft2 := CraftState{Frame: eph2.Get(snap.Craft.Frame), R: snap.Craft.R, V: snap.Craft.V, T: snap.Craft.T}
	lo, hi := 2, 6
	if hi > len(plan.Options) {
		hi = len(plan.Options)
	}
	if lo > hi {
		lo = hi
	}
	for _, o := range plan.Options[lo:hi] {
		ApplyOption(eph2, craft2, plan, o, true)
		if plan.Chosen != o {
			t.Fatal("chosen is not the applied option")
		}
		if plan.Refine == nil || !plan.Refine.Encounter {
			t.Fatalf("no encounter: %s", notesOf(plan))
		}
		if !(plan.Refine.TargetPe > plan.Via.Radius*1.5) {
			t.Fatalf("pe %g", plan.Refine.TargetPe)
		}
		n := 0
		for _, s := range plan.Notes {
			if strings.HasPrefix(s, "Arrival plane") {
				n++
			}
		}
		if n > 1 {
			t.Fatalf("%d arrival plane notes", n)
		}
	}
}

// "Fastest within a huge budget": the chosen arrival must still be capturable with finite thrust.
func TestFastestOptionBigBudgetFlyableCapture(t *testing.T) {
	file := fixtureMatching("19-49-25")
	if file == "" {
		t.Skip("no fixture")
	}
	snap, eph, craft, target := loadSnap(t, file)
	frame := craft.Frame
	c0 := FromState(snap.Craft.R, snap.Craft.V, frame.Mu, snap.Craft.T)
	tt := snap.Craft.T + 4*211
	st := StateAt(c0, tt)
	now := CraftState{Frame: frame, R: st.R, V: st.V, T: tt}
	opts := snap.Opts
	opts.Budget = fptr(6417)
	plan := PlanTransfer(eph, now, target, opts)
	notes := notesOf(plan)
	if hasNote(plan, "Capture burn") {
		t.Fatalf("capture burn note: %s", notes)
	}
	tr := Predict(eph, frame, now.R, now.V, now.T, PredictOptions{Nodes: plan.Nodes, Horizon: 3e4, MaxSections: 12})
	fin := lastIn(tr, target, false)
	if fin == nil || !(fin.Conic.E < 0.2) {
		t.Fatalf("final orbit: %s", notes)
	}
}

// ---- parent.test.ts ----------------------------------------------------------------------------

// Moon -> the planet it orbits: leave the moon backwards, fall to the wanted periapsis, capture there.
func TestMoonToItsPlanet(t *testing.T) {
	file := fixtureMatching("19-49-25")
	if file == "" {
		t.Skip("no fixture")
	}
	for _, control := range []string{"free", "tracker2"} {
		t.Run(control, func(t *testing.T) {
			snap, eph, _, _ := loadSnap(t, file)
			var moon *Body
			for _, b := range eph.List {
				if b.Name == "Aliuna" {
					moon = b
					break
				}
			}
			planet := moon.Parent
			R := moon.Radius + 8000
			v := math.Sqrt(moon.Mu / R)
			craft := CraftState{Frame: moon, R: V3{R, 0, 0}, V: V3{0, 0, -v}, T: snap.Craft.T}
			base := snap.Opts.Burn
			burn := base
			if control == "tracker2" {
				burn = tracker2Burn(base)
			}
			plan := PlanTransfer(eph, craft, planet, PlanOptions{TargetAltitude: 10000, Control: control, Burn: burn})
			notes := notesOf(plan)
			if plan.Kind != "parent" {
				t.Fatalf("kind %s: %s", plan.Kind, notes)
			}
			if len(plan.Nodes) < 2 {
				t.Fatalf("nodes %d: %s", len(plan.Nodes), notes)
			}
			tr := Predict(eph, moon, craft.R, craft.V, craft.T, PredictOptions{Nodes: plan.Nodes, Horizon: 4e5, MaxSections: 12})
			if anyImpact(tr) {
				t.Fatalf("impact: %s", notes)
			}
			fin := lastIn(tr, planet, true)
			if fin == nil {
				t.Fatalf("no final section: %s", notes)
			}
			if !(fin.Conic.E < 0.1) {
				t.Fatalf("e %g: %s", fin.Conic.E, notes)
			}
			alt := Periapsis(fin.Conic) - planet.Radius
			if !(alt > 5000 && alt < 15000) {
				t.Fatalf("alt %g: %s", alt, notes)
			}
		})
	}
}

// ---- plane.test.ts -----------------------------------------------------------------------------

func TestPlaneTargeting(t *testing.T) {
	t.Run("desiredNormal picks the closest normal on the inclination cone", func(t *testing.T) {
		W := Norm(V3{0.3, 1, 0})
		pt := PlaneTarget{Ref: V3{0, 1, 0}, Inc: 30 * deg}
		n := DesiredNormal(W, pt)
		closeTo(t, math.Acos(n[1])/deg, 30, 6)
		closeTo(t, n[2], 0, 9) // same node longitude as W
		if !(PlaneError(n, pt) < 1e-7) {
			t.Fatalf("err %g", PlaneError(n, pt))
		}
	})

	t.Run("planeChangeNode rotates a circular orbit onto the wanted plane", func(t *testing.T) {
		mu, r := 1e10, 1e5
		vc := math.Sqrt(mu / r)
		c := FromState(V3{r, 0, 0}, V3{0, 0, vc}, mu, 0) // normal +-Y
		want := Norm(V3{0.2, jsign(c.W[1]), 0.5})
		node := PlaneChangeNode(c, want, 1)
		s := StateAt(c, node.T)
		after := FromState(s.R, ApplyNode(s.R, s.V, node.Dv), mu, node.T)
		closeTo(t, Dot(after.W, want), 1, 8)
		if !(after.E < 1e-6) {
			t.Fatalf("e %g", after.E)
		}
		ang := math.Acos(Dot(c.W, want))
		closeTo(t, Len(node.Dv), 2*vc*math.Sin(ang/2), 3)
	})
}

func TestSnapshotReplayWithPlaneTarget(t *testing.T) {
	files := fixtureFiles()
	if len(files) == 0 {
		t.Skip("no fixtures")
	}
	file := files[0]
	planes := []struct {
		plane PlaneTarget
		label string
	}{
		{PlaneTarget{Ref: V3{0, 1, 0}, Inc: 60 * deg, Label: "60° from Y"}, "60° from Y"},
		{PlaneTarget{Ref: Norm(V3{0.7, 0.4, -0.6}), Inc: 0, Label: "exact belt-like normal"}, "exact belt-like normal"},
	}
	for _, p := range planes {
		t.Run(filepath.Base(file)+": final orbit lands in plane ("+p.label+")", func(t *testing.T) {
			snap, eph, craft, target := loadSnap(t, file)
			plane := p.plane
			opts := snap.Opts
			opts.IncludeCapture, opts.Plane = bptr(true), &plane
			plan := PlanTransfer(eph, craft, target, opts)
			if plan.Refine == nil || !plan.Refine.Encounter {
				t.Fatalf("no encounter: %s", notesOf(plan))
			}
			traj := Predict(eph, craft.Frame, craft.R, craft.V, craft.T, PredictOptions{Nodes: plan.Nodes, Horizon: 3e4, MaxSections: 10})
			last := plan.Nodes[len(plan.Nodes)-1]
			var fin *Section
			for _, s := range traj.Sections {
				if s.Frame == target && s.Arc == nil && s.T0 >= last.T-1e-6 {
					fin = s
					break
				}
			}
			if fin == nil {
				t.Fatalf("no final section: %s", notesOf(plan))
			}
			err := PlaneError(fin.Conic.W, plane) / deg
			if !(err < 1.5) {
				t.Fatalf("plane error %g deg: %s", err, notesOf(plan))
			}
			if !(fin.Conic.Slr/(1+fin.Conic.E) > target.Radius) {
				t.Fatal("pe below the surface")
			}
		})
	}
}
