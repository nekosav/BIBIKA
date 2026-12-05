package main

import (
	"context"
	"dispatch-mvp/internal/routing"
	"embed"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"log"
	"net/http"
	"os"
	"strconv"
	"strings"
	"sync"
	"time"
)

//go:embed web/*
var webFiles embed.FS

type Point struct {
	X         float64 `json:"x"`
	Y         float64 `json:"y"`
	Z         float64 `json:"z"`
	RoadID    int     `json:"road_id"`
	SectionID int     `json:"section_id"`
	LaneID    int     `json:"lane_id"`
	S         float64 `json:"s"`
}
type Node struct {
	ID int `json:"id"`
	Point
}
type Edge struct {
	ID        int     `json:"id"`
	From      int     `json:"from"`
	To        int     `json:"to"`
	Type      string  `json:"type"`
	RoadID    int     `json:"road_id"`
	SectionID int     `json:"section_id"`
	LaneID    int     `json:"lane_id"`
	Length    float64 `json:"length"`
	Points    []Point `json:"points"`
}
type Topology struct {
	ResolutionM      float64 `json:"resolution_m"`
	RouteResolutionM float64 `json:"route_resolution_m"`
	Nodes            []Node  `json:"nodes"`
	Edges            []Edge  `json:"edges"`
}

type Server struct {
	adapter    string
	client     *http.Client
	mu         sync.Mutex
	topology   []byte
	topologyAt time.Time
	graph      *routing.Graph
	control    routeControl
	video      videoControl
}

func (s *Server) upstream(ctx context.Context, path string) ([]byte, string, error) {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, s.adapter+path, nil)
	if err != nil {
		return nil, "", err
	}
	res, err := s.client.Do(req)
	if err != nil {
		return nil, "", err
	}
	defer res.Body.Close()
	body, err := io.ReadAll(io.LimitReader(res.Body, 100<<20))
	if err != nil {
		return nil, "", err
	}
	if res.StatusCode != http.StatusOK {
		return nil, "", fmt.Errorf("adapter %s: HTTP %d: %s", path, res.StatusCode, string(body[:min(len(body), 512)]))
	}
	return body, res.Header.Get("Content-Type"), nil
}

func (s *Server) topologyHandler(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		http.Error(w, "method not allowed", 405)
		return
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	refresh := r.URL.Query().Get("refresh") == "1"
	if refresh || len(s.topology) == 0 || time.Since(s.topologyAt) > time.Minute {
		body, _, err := s.upstream(r.Context(), "/map/topology")
		if err != nil {
			http.Error(w, err.Error(), http.StatusBadGateway)
			return
		}
		var value Topology
		if err := json.Unmarshal(body, &value); err != nil {
			http.Error(w, "invalid topology JSON: "+err.Error(), 502)
			return
		}
		if value.Nodes == nil || value.Edges == nil {
			http.Error(w, "topology must contain nodes and edges arrays", 502)
			return
		}
		nodeIDs := make(map[int]struct{}, len(value.Nodes))
		for _, node := range value.Nodes {
			if _, exists := nodeIDs[node.ID]; exists {
				http.Error(w, fmt.Sprintf("duplicate node id %d", node.ID), 502)
				return
			}
			nodeIDs[node.ID] = struct{}{}
		}
		edgeIDs := make(map[int]struct{}, len(value.Edges))
		for _, edge := range value.Edges {
			if _, exists := edgeIDs[edge.ID]; exists {
				http.Error(w, fmt.Sprintf("duplicate edge id %d", edge.ID), 502)
				return
			}
			edgeIDs[edge.ID] = struct{}{}
			if _, exists := nodeIDs[edge.From]; !exists {
				http.Error(w, fmt.Sprintf("edge %d references unknown from node %d", edge.ID, edge.From), 502)
				return
			}
			if _, exists := nodeIDs[edge.To]; !exists {
				http.Error(w, fmt.Sprintf("edge %d references unknown to node %d", edge.ID, edge.To), 502)
				return
			}
			if edge.Type != "lane" && edge.Type != "connection" {
				http.Error(w, fmt.Sprintf("edge %d has unknown type %q", edge.ID, edge.Type), 502)
				return
			}
			if len(edge.Points) < 2 {
				http.Error(w, fmt.Sprintf("edge %d has fewer than 2 points", edge.ID), 502)
				return
			}
		}
		ns := make([]routing.Node, 0, len(value.Nodes))
		es := make([]routing.Edge, 0, len(value.Edges))
		for _, n := range value.Nodes {
			ns = append(ns, routing.Node{ID: n.ID, X: n.X, Y: n.Y})
		}
		for _, e := range value.Edges {
			es = append(es, routing.Edge{ID: e.ID, From: e.From, To: e.To, Length: e.Length, Type: e.Type})
		}
		graph, err := routing.NewGraph(ns, es)
		if err != nil {
			http.Error(w, "invalid routing graph: "+err.Error(), 502)
			return
		}
		s.graph = graph
		s.topology = body
		s.topologyAt = time.Now()
	}
	w.Header().Set("Content-Type", "application/json; charset=utf-8")
	w.Header().Set("Cache-Control", "no-store")
	_, _ = w.Write(s.topology)
}

// GET /api/route?start=10&goal=20 searches the current directed graph.
func (s *Server) routeHandler(w http.ResponseWriter, r *http.Request) {
	// Load graph through the same cache path, refreshing on expiry.
	s.mu.Lock()
	ready := s.graph != nil && time.Since(s.topologyAt) <= time.Minute
	s.mu.Unlock()
	if !ready {
		recorder := &discardResponse{header: make(http.Header)}
		s.topologyHandler(recorder, r)
		if recorder.code >= 400 {
			http.Error(w, "cannot load topology: "+recorder.body.String(), http.StatusBadGateway)
			return
		}
	}
	start, err := strconv.Atoi(r.URL.Query().Get("start"))
	if err != nil {
		http.Error(w, "start must be an integer node id", 400)
		return
	}
	goal, err := strconv.Atoi(r.URL.Query().Get("goal"))
	if err != nil {
		http.Error(w, "goal must be an integer node id", 400)
		return
	}
	s.mu.Lock()
	g := s.graph
	s.mu.Unlock()
	result, err := g.Find(start, goal)
	if err != nil {
		code := 400
		if errors.Is(err, routing.ErrNoPath) {
			code = 404
		}
		http.Error(w, err.Error(), code)
		return
	}
	w.Header().Set("Content-Type", "application/json; charset=utf-8")
	w.Header().Set("Cache-Control", "no-store")
	_ = json.NewEncoder(w).Encode(result)
}

type discardResponse struct {
	header http.Header
	code   int
	body   strings.Builder
}

func (d *discardResponse) Header() http.Header         { return d.header }
func (d *discardResponse) WriteHeader(code int)        { d.code = code }
func (d *discardResponse) Write(p []byte) (int, error) { return d.body.Write(p) }

func (s *Server) proxy(path string) http.HandlerFunc {
	return func(w http.ResponseWriter, r *http.Request) {
		if r.Method != http.MethodGet {
			http.Error(w, "method not allowed", 405)
			return
		}
		body, contentType, err := s.upstream(r.Context(), path)
		if err != nil {
			http.Error(w, err.Error(), 502)
			return
		}
		if contentType == "" {
			contentType = "application/octet-stream"
		}
		w.Header().Set("Content-Type", contentType)
		w.Header().Set("Cache-Control", "no-store")
		_, _ = w.Write(body)
	}
}
func main() {
	adapter := strings.TrimRight(os.Getenv("CARLA_ADAPTER_URL"), "/")
	if adapter == "" {
		adapter = "http://127.0.0.1:8080"
	}
	listen := os.Getenv("DISPATCH_ADDR")
	if listen == "" {
		listen = ":8001"
	}
	videoManager := strings.TrimRight(os.Getenv("VIDEO_MANAGER_URL"), "/")
	if videoManager == "" {
		videoManager = "http://127.0.0.1:8081"
	}
	relay, err := newVideoRelay()
	if err != nil {
		log.Fatal(err)
	}
	s := &Server{
		adapter: adapter,
		client:  &http.Client{Timeout: 15 * time.Second},
		video: videoControl{
			manager: videoManager,
			client:  &http.Client{Timeout: 40 * time.Second},
			relay:   relay,
		},
	}
	s.control.state.Status = "IDLE"
	mux := http.NewServeMux()
	mux.HandleFunc("GET /api/map/topology", s.topologyHandler)
	mux.HandleFunc("GET /api/route", s.routeHandler)
	mux.HandleFunc("POST /api/route/start", s.routeStartHandler)
	mux.HandleFunc("POST /api/route/reset", s.routeResetHandler)
	mux.HandleFunc("GET /api/route/status", s.routeStatusHandler)
	mux.HandleFunc("GET /api/map/opendrive", s.proxy("/map/opendrive"))
	mux.HandleFunc("GET /api/vehicle/state", s.proxy("/vehicle/state"))
	mux.HandleFunc("POST /api/video/start", s.videoHandler)
	mux.HandleFunc("POST /api/video/stop", s.videoHandler)
	mux.HandleFunc("GET /api/video/status", s.videoHandler)
	mux.HandleFunc("POST /webrtc/publish", relay.publish)
	mux.HandleFunc("POST /webrtc/subscribe", relay.subscribe)
	mux.Handle("GET /", http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Cache-Control", "no-store, no-cache, must-revalidate")
		http.FileServerFS(webFiles).ServeHTTP(w, r)
	}))
	// Embedded files are at /web/index.html and /web/app.js.
	log.Printf("Dispatch listening on %s; open http://localhost:%s/web/", listen, strings.TrimPrefix(listen, ":"))
	if err := http.ListenAndServe(listen, mux); err != nil && !errors.Is(err, http.ErrServerClosed) {
		log.Fatal(err)
	}
}
