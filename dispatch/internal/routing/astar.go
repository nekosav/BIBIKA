package routing

import (
	"container/heap"
	"errors"
	"fmt"
	"math"
)

type Node struct {
	ID int     `json:"id"`
	X  float64 `json:"x"`
	Y  float64 `json:"y"`
}
type Edge struct {
	ID     int     `json:"id"`
	From   int     `json:"from"`
	To     int     `json:"to"`
	Length float64 `json:"length"`
	Type   string  `json:"type"`
}
type Graph struct {
	nodes           map[int]Node
	adj             map[int][]Edge
	edges           map[int]Edge
	heuristicFactor float64
}
type Result struct {
	NodeIDs []int   `json:"node_ids"`
	EdgeIDs []int   `json:"edge_ids"`
	LengthM float64 `json:"length_m"`
	Visited int     `json:"visited"`
}

func NewGraph(nodes []Node, edges []Edge) (*Graph, error) {
	g := &Graph{nodes: make(map[int]Node, len(nodes)), adj: make(map[int][]Edge, len(nodes)), edges: make(map[int]Edge, len(edges)), heuristicFactor: 1}
	for _, n := range nodes {
		if !finite(n.X) || !finite(n.Y) {
			return nil, fmt.Errorf("node %d has non-finite coordinates", n.ID)
		}
		if _, ok := g.nodes[n.ID]; ok {
			return nil, fmt.Errorf("duplicate node %d", n.ID)
		}
		g.nodes[n.ID] = n
	}
	for _, e := range edges {
		if _, ok := g.edges[e.ID]; ok {
			return nil, fmt.Errorf("duplicate edge %d", e.ID)
		}
		a, ok := g.nodes[e.From]
		if !ok {
			return nil, fmt.Errorf("edge %d unknown from node %d", e.ID, e.From)
		}
		b, ok := g.nodes[e.To]
		if !ok {
			return nil, fmt.Errorf("edge %d unknown to node %d", e.ID, e.To)
		}
		if !finite(e.Length) || e.Length < 0 {
			return nil, fmt.Errorf("edge %d invalid length", e.ID)
		}
		if e.Type != "lane" && e.Type != "connection" {
			return nil, fmt.Errorf("edge %d invalid type", e.ID)
		}
		// Scale the straight-line heuristic down if the graph reports a shorter edge.
		// This preserves admissibility even with imperfect length metadata.
		chord := math.Hypot(a.X-b.X, a.Y-b.Y)
		if chord > 0 && e.Length/chord < g.heuristicFactor {
			g.heuristicFactor = e.Length / chord
		}
		g.adj[e.From] = append(g.adj[e.From], e)
		g.edges[e.ID] = e
	}
	return g, nil
}
func finite(f float64) bool { return !math.IsNaN(f) && !math.IsInf(f, 0) }
func (g *Graph) NearestNode(x, y float64) (int, bool) {
	if !finite(x) || !finite(y) {
		return 0, false
	}
	best := math.Inf(1)
	id := 0
	for _, n := range g.nodes {
		d := math.Hypot(n.X-x, n.Y-y)
		if d < best || (d == best && n.ID < id) {
			best = d
			id = n.ID
		}
	}
	return id, !math.IsInf(best, 1)
}
func (g *Graph) heuristic(a, b int) float64 {
	n := g.nodes[a]
	goal := g.nodes[b]
	return math.Hypot(n.X-goal.X, n.Y-goal.Y) * g.heuristicFactor
}

type item struct {
	node int
	g    float64
	f    float64
	seq  int
}
type queue []item

func (q queue) Len() int { return len(q) }
func (q queue) Less(i, j int) bool {
	if q[i].f == q[j].f {
		return q[i].seq < q[j].seq
	}
	return q[i].f < q[j].f
}
func (q queue) Swap(i, j int) { q[i], q[j] = q[j], q[i] }
func (q *queue) Push(x any)   { *q = append(*q, x.(item)) }
func (q *queue) Pop() any     { old := *q; n := len(old); v := old[n-1]; *q = old[:n-1]; return v }

var ErrNoPath = errors.New("no directed path between nodes")

func (g *Graph) Find(start, goal int) (Result, error) {
	if _, ok := g.nodes[start]; !ok {
		return Result{}, fmt.Errorf("unknown start node %d", start)
	}
	if _, ok := g.nodes[goal]; !ok {
		return Result{}, fmt.Errorf("unknown goal node %d", goal)
	}
	if start == goal {
		return Result{NodeIDs: []int{start}, EdgeIDs: []int{}}, nil
	}
	score := map[int]float64{start: 0}
	previousNode := make(map[int]int)
	previousEdge := make(map[int]int)
	q := &queue{}
	heap.Init(q)
	seq := 0
	heap.Push(q, item{node: start, f: g.heuristic(start, goal)})
	visited := 0
	for q.Len() > 0 {
		cur := heap.Pop(q).(item)
		if cur.g > score[cur.node]+1e-9 {
			continue
		} // stale heap entry
		visited++
		if cur.node == goal {
			nodes := []int{goal}
			edges := []int{}
			n := goal
			for n != start {
				edges = append(edges, previousEdge[n])
				n = previousNode[n]
				nodes = append(nodes, n)
			}
			for i, j := 0, len(nodes)-1; i < j; i, j = i+1, j-1 {
				nodes[i], nodes[j] = nodes[j], nodes[i]
			}
			for i, j := 0, len(edges)-1; i < j; i, j = i+1, j-1 {
				edges[i], edges[j] = edges[j], edges[i]
			}
			return Result{NodeIDs: nodes, EdgeIDs: edges, LengthM: score[goal], Visited: visited}, nil
		}
		for _, e := range g.adj[cur.node] {
			next := cur.g + e.Length
			if old, ok := score[e.To]; ok && next >= old-1e-9 {
				continue
			}
			score[e.To] = next
			previousNode[e.To] = cur.node
			previousEdge[e.To] = e.ID
			seq++
			heap.Push(q, item{node: e.To, g: next, f: next + g.heuristic(e.To, goal), seq: seq})
		}
	}
	return Result{Visited: visited}, ErrNoPath
}
