package main

// Content figures the viewer needs (block masses, sizes and fluid ports, materials, fluid/item unit
// masses, thruster parameters, orientation table), embedded in the binary. -content overrides the
// embedded copy (gzipped). Updated by the maintainer after game updates.

import (
	"bytes"
	"compress/gzip"
	_ "embed"
	"encoding/json"
	"io"
	"os"
)

//go:embed content.json.gz
var embeddedContent []byte

type contentBlock struct {
	BaseMassGrams int64  `json:"baseMassGrams"`
	Component     string `json:"component"` // bare kind, e.g. "ThrusterIon"
	PerMaterial   []struct {
		Material  string `json:"material"`
		MassGrams int64  `json:"massGrams"`
	} `json:"perMaterial"`
	Size     []int                `json:"size"`
	Sockets  []contentSocketGroup `json:"sockets"` // values may be "Infinity"
	CtorArgs []any                `json:"ctorArgs"`
}

type contentSocketGroup struct {
	Type    string `json:"type"`
	Binding int    `json:"binding"`
	Poses   []struct {
		Tile   []int `json:"tile"`
		Facing []int `json:"facing"`
	} `json:"poses"`
}

type contentMatter struct {
	MassPerUnitNg int64 `json:"massPerUnitNg"`
	MassNg        int64 `json:"massNg"`
	Propulsion    *struct {
		Mono *struct {
			EnergyPerUnit float64 `json:"energyPerUnit"`
		} `json:"mono"`
		Plasma *struct {
			EnergyPerUnit float64 `json:"energyPerUnit"`
		} `json:"plasma"`
	} `json:"propulsion"`
}

type contentMaterial struct {
	Bonuses map[string]float64 `json:"bonuses"`
}

type content struct {
	Version      int    `json:"version"`
	Game         string `json:"game"`
	FlipThrust   bool   `json:"flipThrust"`
	Orientations []struct {
		B        int       `json:"b"`
		Axis     int       `json:"axis"`
		Negative bool      `json:"negative"`
		X        []float64 `json:"x"`
		Y        []float64 `json:"y"`
		Z        []float64 `json:"z"`
		Q        []float64 `json:"q"`
	} `json:"orientations"`
	Blocks    map[string]contentBlock    `json:"blocks"`
	Matter    map[string]contentMatter   `json:"matter"`
	Materials map[string]contentMaterial `json:"materials"`
	Reactions []contentReaction          `json:"reactions"`
}

type contentReaction struct {
	Lower           string  `json:"lower"`
	LowerQty        int64   `json:"lowerQty"`
	Upper           string  `json:"upper"`
	UpperQty        int64   `json:"upperQty"`
	FormationEnergy float64 `json:"formationEnergy"` // per iteration (negative = released)
}

func loadContent(path string) (*content, string, error) {
	data, src := embeddedContent, "embedded"
	if path != "" {
		b, err := os.ReadFile(path)
		if err != nil {
			return nil, path, err
		}
		data, src = b, path
	}
	if bytes.HasPrefix(data, []byte{0x1f, 0x8b}) { // gzip
		zr, err := gzip.NewReader(bytes.NewReader(data))
		if err != nil {
			return nil, src, err
		}
		if data, err = io.ReadAll(zr); err != nil {
			return nil, src, err
		}
	}
	var c content
	if err := json.Unmarshal(data, &c); err != nil {
		return nil, src, err
	}
	return &c, src, nil
}

// usable reports whether the definitions are present (an empty placeholder means "no content table yet").
func (c *content) usable() bool { return c != nil && c.Version > 0 && len(c.Blocks) > 0 }
