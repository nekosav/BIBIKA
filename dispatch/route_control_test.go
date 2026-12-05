package main

import (
	"bytes"
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"reflect"
	"sync"
	"testing"
	"time"
)

func TestStartAndResetSequence(t *testing.T) {
	var mu sync.Mutex
	var calls []string
	var sent struct {
		RouteID int64 `json:"route_id"`
		Points  []xy  `json:"points"`
	}
	upstream := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		mu.Lock()
		defer mu.Unlock()
		calls = append(calls, r.URL.Path)
		if r.URL.Path == "/map/topology" {
			w.Header().Set("Content-Type", "application/json")
			_, _ = w.Write([]byte(`{
				"resolution_m":1,"route_resolution_m":2,
				"nodes":[{"id":1,"x":0,"y":0},{"id":2,"x":4,"y":0},{"id":3,"x":4,"y":3}],
				"edges":[
					{"id":7,"from":1,"to":2,"type":"lane","length":4,"points":[{"x":0,"y":0},{"x":1,"y":0},{"x":2,"y":0},{"x":3,"y":0},{"x":4,"y":0}]},
					{"id":8,"from":2,"to":3,"type":"lane","length":3,"points":[{"x":4,"y":0},{"x":4,"y":1},{"x":4,"y":2},{"x":4,"y":3}]}
				]
			}`))
			return
		}
		if r.URL.Path == "/vehicle/route" {
			_ = json.NewDecoder(r.Body).Decode(&sent)
		}
		w.Header().Set("Content-Type", "application/json")
		_, _ = w.Write([]byte(`{"success":true}`))
	}))
	defer upstream.Close()
	s := &Server{adapter: upstream.URL, client: &http.Client{Timeout: time.Second}}
	s.control.state.Status = "IDLE"
	start := httptest.NewRecorder()
	s.routeStartHandler(start, httptest.NewRequest(http.MethodPost, "/api/route/start", bytes.NewBufferString(`{"start":1,"goal":3}`)))
	if start.Code != 200 {
		t.Fatalf("start %d: %s", start.Code, start.Body.String())
	}
	wantPoints := []xy{{0, 0}, {1, 0}, {3, 0}, {4, 0}, {4, 2}, {4, 3}}
	if !reflect.DeepEqual(sent.Points, wantPoints) || sent.RouteID != 1 {
		t.Fatalf("wrong route payload: %+v", sent)
	}
	if s.control.state.PointCount != len(wantPoints) {
		t.Fatalf("wrong point count: %d", s.control.state.PointCount)
	}
	mapResponse := httptest.NewRecorder()
	s.topologyHandler(mapResponse, httptest.NewRequest(http.MethodGet, "/api/map/topology", nil))
	var topology Topology
	if err := json.Unmarshal(mapResponse.Body.Bytes(), &topology); err != nil {
		t.Fatal(err)
	}
	if topology.ResolutionM != 1 || len(topology.Edges) != 2 || len(topology.Edges[0].Points) != 5 || len(topology.Edges[1].Points) != 4 {
		t.Fatalf("map geometry changed: %+v", topology)
	}
	reset := httptest.NewRecorder()
	s.routeResetHandler(reset, httptest.NewRequest(http.MethodPost, "/api/route/reset", nil))
	if reset.Code != 200 {
		t.Fatalf("reset %d: %s", reset.Code, reset.Body.String())
	}
	want := []string{"/map/topology", "/vehicle/stop", "/vehicle/teleport", "/vehicle/route", "/vehicle/resume", "/vehicle/stop"}
	if !reflect.DeepEqual(calls, want) {
		t.Fatalf("calls %v; want %v", calls, want)
	}
}
func TestNoResumeWhenRouteUploadFails(t *testing.T) {
	var mu sync.Mutex
	var calls []string
	upstream := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		mu.Lock()
		defer mu.Unlock()
		calls = append(calls, r.URL.Path)
		if r.URL.Path == "/map/topology" {
			_, _ = w.Write([]byte(`{"nodes":[{"id":1,"x":1,"y":2},{"id":2,"x":3,"y":3}],"edges":[{"id":7,"from":1,"to":2,"type":"lane","length":2.5,"points":[{"x":1,"y":2},{"x":3,"y":3}]}]}`))
			return
		}
		if r.URL.Path == "/vehicle/route" {
			http.Error(w, "route rejected", 400)
			return
		}
		_, _ = w.Write([]byte(`{}`))
	}))
	defer upstream.Close()
	s := &Server{adapter: upstream.URL, client: &http.Client{Timeout: time.Second}}
	response := httptest.NewRecorder()
	s.routeStartHandler(response, httptest.NewRequest(http.MethodPost, "/api/route/start", bytes.NewBufferString(`{"start":1,"goal":2}`)))
	if response.Code != 502 {
		t.Fatalf("got %d want 502", response.Code)
	}
	for _, c := range calls {
		if c == "/vehicle/resume" {
			t.Fatalf("resumed despite route failure: %v", calls)
		}
	}
	if s.control.state.Status != "ERROR" {
		t.Fatalf("status %v", s.control.state.Status)
	}
}
