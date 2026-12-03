package main

// Remembering the last plan per save, so a restart (or switching back to a save) picks up where you
// left off. Stored in the user's config folder — never in the game's save folder.

import (
	"encoding/json"
	"log"
	"os"
	"path/filepath"
	"regexp"
)

var unsafeName = regexp.MustCompile(`[^A-Za-z0-9 ._-]+`)

// planPath: %APPDATA%\AstarioPlanner\plans\<save>.json (or the OS equivalent).
func planPath(saveDir string) string {
	base, err := os.UserConfigDir()
	if err != nil {
		return ""
	}
	name := unsafeName.ReplaceAllString(filepath.Base(saveDir), "_")
	return filepath.Join(base, "AstarioPlanner", "plans", name+".json")
}

func loadPlanFile(saveDir string) []byte {
	p := planPath(saveDir)
	if p == "" {
		return nil
	}
	b, err := os.ReadFile(p)
	if err != nil || !json.Valid(b) {
		return nil
	}
	return b
}

func savePlanFile(saveDir string, plan []byte) {
	p := planPath(saveDir)
	if p == "" {
		return
	}
	if err := os.MkdirAll(filepath.Dir(p), 0o755); err != nil {
		log.Printf("cannot save plan: %v", err)
		return
	}
	tmp := p + ".tmp"
	if err := os.WriteFile(tmp, plan, 0o644); err == nil {
		_ = os.Rename(tmp, p)
	}
}

// ---- what is remembered ------------------------------------------------------------------------------

const planFileVersion = 2

type planFileNode struct {
	ID       int        `json:"id"`
	T        float64    `json:"t"`
	Dv       [3]float64 `json:"dv"`
	Track    string     `json:"track,omitempty"`
	Circular bool       `json:"circular,omitempty"`
	Kinds    []string   `json:"kinds,omitempty"`
	// StopAtEntry: the burn ends on entering another body's SoI (ion cruise).
	StopAtEntry bool `json:"stopAtEntry,omitempty"`
	// AimRel: the body (uid) the burn is aimed relative to, when not the one whose SoI it starts in.
	AimRel uint64 `json:"aimRel,omitempty"`
}

// planFile is the session's plan state as stored per save (format version 2).
type planFile struct {
	Version       int            `json:"version"`
	Control       string         `json:"control"`
	ControlChosen bool           `json:"controlChosen"`
	FiniteBurns   bool           `json:"finiteBurns"`
	DisabledKinds []string       `json:"disabledKinds"`
	TargetBody    *uint64        `json:"targetBody,omitempty"`
	TargetShip    *uint64        `json:"targetShip,omitempty"`
	Settings      *planSettings  `json:"settings,omitempty"`
	Note          string         `json:"note,omitempty"`
	Nodes         []planFileNode `json:"nodes"`
	// Arrival is the planned rendezvous arrival time, so "correct course" keeps it after a restart.
	Arrival *float64 `json:"arrival,omitempty"`
}

// oldPlanFile is the version-1 format: the plan message pages used to share through the server.
type oldPlanFile struct {
	Type       string         `json:"type"`
	Control    string         `json:"control"`
	TargetUID  *uint64        `json:"targetUid"`
	TargetShip *uint64        `json:"targetShip"`
	Kinds      []string       `json:"kinds"`
	Note       string         `json:"note"`
	Nodes      []planFileNode `json:"nodes"`
	Opts       *struct {
		UI map[string]any `json:"ui"`
	} `json:"opts"`
}

// parsePlanFile reads either format; nil when b is empty or not a plan.
func parsePlanFile(b []byte) *planFile {
	if len(b) == 0 {
		return nil
	}
	var head struct {
		Version int    `json:"version"`
		Type    string `json:"type"`
	}
	if json.Unmarshal(b, &head) != nil {
		return nil
	}
	if head.Version >= 2 {
		var pf planFile
		if json.Unmarshal(b, &pf) != nil {
			return nil
		}
		return &pf
	}
	if head.Type != "plan" {
		return nil
	}
	var old oldPlanFile
	if json.Unmarshal(b, &old) != nil {
		return nil
	}
	pf := &planFile{
		Version: planFileVersion, Control: old.Control, FiniteBurns: true, DisabledKinds: old.Kinds,
		TargetShip: old.TargetShip, Note: old.Note, Nodes: old.Nodes,
	}
	if old.TargetShip == nil {
		pf.TargetBody = old.TargetUID
	}
	if old.Opts != nil && old.Opts.UI != nil {
		s := defaultSettings(nil)
		str := func(k string, dst *string) {
			if v, ok := old.Opts.UI[k].(string); ok {
				*dst = v
			}
		}
		flag := func(k string, dst *bool) {
			if v, ok := old.Opts.UI[k].(bool); ok {
				*dst = v
			}
		}
		str("alt", &s.Alt)
		str("plane", &s.Plane)
		str("inc", &s.Inc)
		str("lead", &s.Lead)
		str("objective", &s.Objective)
		str("budget", &s.Budget)
		flag("capture", &s.Capture)
		str("standoff", &s.Standoff)
		flag("avoid", &s.Avoid)
		str("clear", &s.Clear)
		pf.Settings = &s
	}
	return pf
}
