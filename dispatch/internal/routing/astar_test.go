package routing

import (
	"errors"
	"math"
	"testing"
)

func TestShortestDirectedRoute(t *testing.T) {
	nodes := []Node{{ID: 0, X: 0, Y: 0}, {ID: 1, X: 1, Y: 1}, {ID: 2, X: 1, Y: -1}, {ID: 3, X: 2, Y: 0}}
	edges := []Edge{{ID: 10, From: 0, To: 1, Length: 1.5, Type: "lane"}, {ID: 11, From: 1, To: 3, Length: 1.5, Type: "connection"}, {ID: 20, From: 0, To: 2, Length: 2.5, Type: "lane"}, {ID: 21, From: 2, To: 3, Length: 2.5, Type: "lane"}}
	g, err := NewGraph(nodes, edges)
	if err != nil {
		t.Fatal(err)
	}
	r, err := g.Find(0, 3)
	if err != nil {
		t.Fatal(err)
	}
	if math.Abs(r.LengthM-3) > 1e-8 || len(r.EdgeIDs) != 2 || r.EdgeIDs[0] != 10 || r.EdgeIDs[1] != 11 {
		t.Fatalf("unexpected route: %+v", r)
	}
	_, err = g.Find(3, 0)
	if !errors.Is(err, ErrNoPath) {
		t.Fatalf("expected directed no path, got %v", err)
	}
}
func TestParallelEdgesAndSameNode(t *testing.T) {
	g, err := NewGraph([]Node{{ID: 1}, {ID: 2, X: 2}}, []Edge{{ID: 7, From: 1, To: 2, Length: 5, Type: "lane"}, {ID: 8, From: 1, To: 2, Length: 2, Type: "connection"}})
	if err != nil {
		t.Fatal(err)
	}
	r, err := g.Find(1, 2)
	if err != nil || len(r.EdgeIDs) != 1 || r.EdgeIDs[0] != 8 {
		t.Fatalf("wrong parallel edge: %+v %v", r, err)
	}
	r, err = g.Find(1, 1)
	if err != nil || len(r.NodeIDs) != 1 || len(r.EdgeIDs) != 0 {
		t.Fatalf("wrong trivial path: %+v %v", r, err)
	}
}
func TestAdmissibilityWhenLengthShorterThanChord(t *testing.T) {
	g, err := NewGraph([]Node{{ID: 0}, {ID: 1, X: 10}, {ID: 2, X: 5, Y: 5}}, []Edge{{ID: 1, From: 0, To: 1, Length: 1, Type: "lane"}, Edge{ID: 2, From: 0, To: 2, Length: 2, Type: "lane"}, Edge{ID: 3, From: 2, To: 1, Length: 2, Type: "lane"}})
	if err != nil {
		t.Fatal(err)
	}
	r, err := g.Find(0, 1)
	if err != nil || r.LengthM != 1 {
		t.Fatalf("unexpected: %+v %v", r, err)
	}
}
func TestInvalidGraph(t *testing.T) {
	_, err := NewGraph([]Node{{ID: 1}}, []Edge{{ID: 1, From: 1, To: 2, Length: 1, Type: "lane"}})
	if err == nil {
		t.Fatal("expected unknown node error")
	}
	_, err = NewGraph([]Node{{ID: 1}}, []Edge{{ID: 1, From: 1, To: 1, Length: math.NaN(), Type: "lane"}})
	if err == nil {
		t.Fatal("expected length error")
	}
}
