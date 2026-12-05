package main

import (
	"bytes"
	"encoding/json"
	"fmt"
	"io"
	"net/http"
	"strings"
	"sync"
)

type videoControl struct {
	mu      sync.Mutex
	manager string
	client  *http.Client
	relay   *videoRelay
}

func (s *Server) videoHandler(w http.ResponseWriter, r *http.Request) {
	path := strings.TrimPrefix(r.URL.Path, "/api")
	var payload []byte
	if r.Method == http.MethodPost {
		s.video.mu.Lock()
		defer s.video.mu.Unlock()
	}
	if path == "/video/start" {
		body, _, err := s.upstream(r.Context(), "/health")
		if err != nil {
			http.Error(w, err.Error(), http.StatusBadGateway)
			return
		}
		var vehicle struct {
			Running bool   `json:"running"`
			ActorID uint32 `json:"actor_id"`
		}
		if err := json.Unmarshal(body, &vehicle); err != nil {
			http.Error(w, "invalid adapter health response", http.StatusBadGateway)
			return
		}
		if !vehicle.Running || vehicle.ActorID == 0 {
			http.Error(w, "CARLA vehicle is not ready", http.StatusServiceUnavailable)
			return
		}
		payload = fmt.Appendf(nil, `{"actor_id":%d}`, vehicle.ActorID)
	}
	req, err := http.NewRequestWithContext(r.Context(), r.Method, s.video.manager+path, bytes.NewReader(payload))
	if err != nil {
		http.Error(w, err.Error(), http.StatusBadGateway)
		return
	}
	if len(payload) > 0 {
		req.Header.Set("Content-Type", "application/json")
	}
	res, err := s.video.client.Do(req)
	if err != nil {
		http.Error(w, "video_manager: "+err.Error(), http.StatusBadGateway)
		return
	}
	defer res.Body.Close()
	if path == "/video/stop" && res.StatusCode == http.StatusOK {
		s.video.relay.replace(nil)
	}
	body, err := io.ReadAll(io.LimitReader(res.Body, 64<<10))
	if err != nil {
		http.Error(w, "video_manager: "+err.Error(), http.StatusBadGateway)
		return
	}
	if res.StatusCode != http.StatusOK {
		var failure struct {
			Error string `json:"error"`
		}
		if json.Unmarshal(body, &failure) != nil || failure.Error == "" {
			failure.Error = res.Status
		}
		http.Error(w, "video_manager: "+failure.Error, http.StatusBadGateway)
		return
	}
	w.Header().Set("Content-Type", "application/json")
	w.Header().Set("Cache-Control", "no-store")
	_, _ = w.Write(body)
}
