package main

import (
	"bytes"
	"encoding/json"
	"errors"
	"fmt"
	"math"
	"net/http"
	"sync"
	"time"
)

type routeState struct {
	Status     string  `json:"status"`
	RouteID    int64   `json:"route_id,omitempty"`
	Start      int     `json:"start"`
	Goal       int     `json:"goal"`
	PointCount int     `json:"point_count"`
	LengthM    float64 `json:"length_m"`
	Error      string  `json:"error,omitempty"`
}

type routeControl struct {
	mu     sync.Mutex // serializes start/reset, prevents old requests from resuming after reset
	nextID int64
	state  routeState
}

type routeRequestBody struct {
	Start int `json:"start"`
	Goal  int `json:"goal"`
}
type xy struct {
	X float64 `json:"x"`
	Y float64 `json:"y"`
}

func makeRoutePoints(edgesByID map[int]Edge, ids []int, resolution float64) ([]xy, error) {
	points := make([]xy, 0)
	for _, id := range ids {
		e, ok := edgesByID[id]
		if !ok {
			return nil, fmt.Errorf("edge %d missing in topology", id)
		}
		if len(e.Points) < 2 {
			return nil, fmt.Errorf("edge %d without geometry", id)
		}
		start := len(points)
		for i, p := range e.Points {
			if math.IsNaN(p.X) || math.IsNaN(p.Y) || math.IsInf(p.X, 0) || math.IsInf(p.Y, 0) {
				return nil, fmt.Errorf("edge %d contains invalid point", id)
			}
			if len(points) > 0 && math.Hypot(points[len(points)-1].X-p.X, points[len(points)-1].Y-p.Y) < 1e-5 {
				if i == 0 {
					start-- // Include the shared endpoint in this edge's spacing.
				}
				continue
			}
			points = append(points, xy{p.X, p.Y})
		}
		if resolution > 0 && len(points) > 1 {
			// Keep the first two route points for the teleport heading.
			points = thinRouteEdge(points, max(start, 1), resolution)
		}
	}
	if len(points) < 2 {
		return nil, errors.New("route needs at least two distinct points")
	}
	return points, nil
}

func thinRouteEdge(points []xy, start int, resolution float64) []xy {
	if len(points)-start <= 2 {
		return points
	}
	kept := start + 1
	distance := 0.0
	for i := start + 1; i < len(points)-1; i++ {
		distance += math.Hypot(points[i].X-points[i-1].X, points[i].Y-points[i-1].Y)
		if distance >= resolution {
			points[kept] = points[i]
			kept++
			distance = 0
		}
	}
	points[kept] = points[len(points)-1]
	return points[:kept+1]
}

func (s *Server) postAdapter(path string, payload any) error {
	data, err := json.Marshal(payload)
	if err != nil {
		return err
	}
	req, err := http.NewRequest(http.MethodPost, s.adapter+path, bytes.NewReader(data))
	if err != nil {
		return err
	}
	req.Header.Set("Content-Type", "application/json")
	res, err := s.client.Do(req)
	if err != nil {
		return fmt.Errorf("%s: %w", path, err)
	}
	defer res.Body.Close()
	if res.StatusCode < 200 || res.StatusCode >= 300 {
		var buf [1024]byte
		n, _ := res.Body.Read(buf[:])
		return fmt.Errorf("%s: HTTP %d: %s", path, res.StatusCode, string(buf[:n]))
	}
	// A 2xx status is treated as accepted by Simulink; confirm adapter contract before using on moving hardware.
	return nil
}

func (s *Server) ensureGraph() error {
	s.mu.Lock()
	ready := s.graph != nil && time.Since(s.topologyAt) <= time.Minute
	s.mu.Unlock()
	if ready {
		return nil
	}
	// Avoid treating handler errors as successful graph loads.
	recorder := &discardResponse{header: make(http.Header)}
	req, _ := http.NewRequest(http.MethodGet, "/api/map/topology", nil)
	s.topologyHandler(recorder, req)
	if recorder.code >= 400 {
		return errors.New(recorder.body.String())
	}
	return nil
}

func (s *Server) routeStartHandler(w http.ResponseWriter, r *http.Request) {
	var input routeRequestBody
	r.Body = http.MaxBytesReader(w, r.Body, 4096)
	dec := json.NewDecoder(r.Body)
	dec.DisallowUnknownFields()
	if err := dec.Decode(&input); err != nil {
		http.Error(w, "invalid JSON: "+err.Error(), 400)
		return
	}
	s.control.mu.Lock()
	defer s.control.mu.Unlock()
	if s.control.state.Status == "RUNNING" {
		http.Error(w, "reset current route before starting another", 409)
		return
	}
	if err := s.ensureGraph(); err != nil {
		http.Error(w, "cannot load topology: "+err.Error(), 502)
		return
	}
	s.mu.Lock()
	result, err := s.graph.Find(input.Start, input.Goal)
	var points []xy
	var z float64
	if err == nil {
		var topo Topology
		err = json.Unmarshal(s.topology, &topo)
		if err == nil {
			byID := make(map[int]Edge, len(topo.Edges))
			for _, e := range topo.Edges {
				byID[e.ID] = e
			}
			points, err = makeRoutePoints(byID, result.EdgeIDs, topo.RouteResolutionM)
			for _, n := range topo.Nodes {
				if n.ID == input.Start {
					z = n.Z
					break
				}
			}
		}
	}
	s.mu.Unlock()
	if err != nil {
		http.Error(w, "route: "+err.Error(), 400)
		return
	}
	// Precompute pose before touching CARLA.
	yaw := math.Atan2(points[1].Y-points[0].Y, points[1].X-points[0].X) * 180 / math.Pi
	// Stop first and never resume on failures. Serializing commands prevents accidental overlap.
	if err := s.postAdapter("/vehicle/stop", map[string]any{}); err != nil {
		http.Error(w, err.Error(), 502)
		return
	}
	s.control.state = routeState{Status: "IDLE"}
	teleport := map[string]any{"position": map[string]float64{"x": points[0].X, "y": points[0].Y, "z": z}, "rotation": map[string]float64{"pitch": 0, "yaw": yaw, "roll": 0}, "reset_physics": true}
	if err := s.postAdapter("/vehicle/teleport", teleport); err != nil {
		s.failRoute(w, err)
		return
	}
	s.control.nextID++
	id := s.control.nextID
	if err := s.postAdapter("/vehicle/route", map[string]any{"route_id": id, "points": points}); err != nil {
		s.failRoute(w, err)
		return
	}
	if err := s.postAdapter("/vehicle/resume", map[string]any{}); err != nil {
		s.failRoute(w, err)
		return
	}
	s.control.state = routeState{Status: "RUNNING", RouteID: id, Start: input.Start, Goal: input.Goal, PointCount: len(points), LengthM: result.LengthM}
	writeJSON(w, s.control.state)
}
func (s *Server) failRoute(w http.ResponseWriter, err error) {
	// Best effort: if route/resume failed, keep vehicle inhibited.
	stopErr := s.postAdapter("/vehicle/stop", map[string]any{})
	message := err.Error()
	if stopErr != nil {
		message += "; WARNING stop also failed: " + stopErr.Error()
	}
	s.control.state = routeState{Status: "ERROR", Error: message}
	http.Error(w, message, 502)
}
func (s *Server) routeResetHandler(w http.ResponseWriter, r *http.Request) {
	s.control.mu.Lock()
	defer s.control.mu.Unlock()
	if err := s.postAdapter("/vehicle/stop", map[string]any{}); err != nil {
		s.control.state = routeState{Status: "ERROR", Error: "stop failed: " + err.Error()}
		http.Error(w, err.Error(), 502)
		return
	}
	s.control.state = routeState{Status: "IDLE"}
	writeJSON(w, s.control.state)
}
func (s *Server) routeStatusHandler(w http.ResponseWriter, r *http.Request) {
	s.control.mu.Lock()
	defer s.control.mu.Unlock()
	writeJSON(w, s.control.state)
}
func writeJSON(w http.ResponseWriter, v any) {
	w.Header().Set("Content-Type", "application/json")
	w.Header().Set("Cache-Control", "no-store")
	_ = json.NewEncoder(w).Encode(v)
}
