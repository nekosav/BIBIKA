package main

import (
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"
)

func TestVideoStartUsesRunningAdapterActor(t *testing.T) {
	for _, tc := range []struct {
		name       string
		health     string
		wantStatus int
		wantActor  uint32
	}{
		{"running", `{"running":true,"actor_id":37}`, http.StatusOK, 37},
		{"stopped", `{"running":false,"actor_id":37}`, http.StatusServiceUnavailable, 0},
		{"missing actor", `{"running":true}`, http.StatusServiceUnavailable, 0},
		{"invalid actor", `{"running":true,"actor_id":-1}`, http.StatusBadGateway, 0},
	} {
		t.Run(tc.name, func(t *testing.T) {
			adapter := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
				if r.Method != http.MethodGet || r.URL.Path != "/health" {
					t.Errorf("adapter request: %s %s", r.Method, r.URL.Path)
				}
				_, _ = w.Write([]byte(tc.health))
			}))
			defer adapter.Close()
			actors := make(chan uint32, 1)
			manager := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
				if r.Method != http.MethodPost || r.URL.Path != "/video/start" {
					t.Errorf("video manager request: %s %s", r.Method, r.URL.Path)
				}
				var data struct {
					ActorID uint32 `json:"actor_id"`
				}
				if err := json.NewDecoder(r.Body).Decode(&data); err != nil {
					t.Error(err)
				}
				actors <- data.ActorID
				writeJSON(w, data)
			}))
			defer manager.Close()
			s := Server{adapter: adapter.URL, client: adapter.Client(), video: videoControl{manager: manager.URL, client: manager.Client()}}
			request := httptest.NewRequest(http.MethodPost, "/api/video/start", strings.NewReader(`{"actor_id":99}`))
			response := httptest.NewRecorder()
			s.videoHandler(response, request)
			if response.Code != tc.wantStatus {
				t.Errorf("status = %d, want %d: %s", response.Code, tc.wantStatus, response.Body)
			}
			select {
			case actor := <-actors:
				if actor != tc.wantActor || tc.wantActor == 0 {
					t.Errorf("forwarded actor = %d, want %d", actor, tc.wantActor)
				}
			default:
				if tc.wantActor != 0 {
					t.Error("video manager did not receive the actor")
				}
			}
		})
	}
}
