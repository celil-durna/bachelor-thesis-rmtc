package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"context"
	"fmt"
	"math"
)

//------------------------------- Greedy Min-Excess-Path subroutine --------------------------------
//
// This file implements a greedy variant of the Min-Excess-Path subroutine used in RootedOrienteering.
//
// Min-Excess-Path Goal:
// Let dist(u,v) be the shortest-path-distance from u to v
// For an s->t walk P, excess(P) = cost(P) - dist(s,t)
// The Min-Excess(k) subproblem tries to find an s->t walk that visits at least k distinct nodes
// while minimizing the excess (i.e. the extra cost beyond the shortest s->t path)
//
// It is not called directly by the approximation-near RMTC pipeline. Instead, RootedOrienteering does:
//
//  1) newMinExcessState(...): initialize a walk-state as the shortest path from s to t (within given budget)
//  2) state.extendToK()...):  incrementally extend the same walk-state to reach at least k distinct visited nodes
//
// Main idea of extendToK (greedy insertion):
// - Start from the current walk (initially shortest path s->t)
// - Repeatedly replace one walk edge (u,v) by a detour ("Abstecher") via an unvisited node x:
//   (u -> ... -> x) + (x -> ... -> v) using shortest paths for both parts
// - Choose the best edge (u,v) and detour by minimizing "cost increase per new visited node" (ratio),
//   while staying within the remaining budget
//
// Implementation notes:
// - Uses an on-demand Dijkstra cache (Dijkstra per source only when needed, then reused)
// - Dijkstra with a Decrease-Key Min-heap (like in greedy algorithm based on Prim)
// - Maintains an Unvisited list with swap-delete to avoid scanning 1...n each time
// - Uses MarkAt/MarkID to ensure each node is counted at most once when computing the gain of the two inserted paths
//
//--------------------------------------------------------------------------------------------------

// used in "newMinExcessState", "extendToK" and "dijkstra"
const INF = math.MaxInt

//--------------------------------- State (of Min-Excess-Path Walk) --------------------------------

// "minExcessState" stores the current walk and "bookkeeping" so it can be extended/updated for larger k
type minExcessState struct {
	Walk []int // current walk as a node sequence

	Cost            int // total cost of current walk
	RemainingBudget int // remaining budget (budget - current walk cost)

	Visited      []bool // visited[v] is true if v is visited / appears in current walk
	VisitedCount int    // number of distinct visited nodes

	// unvisited node list + position map for O(1) deletions (swap-delete)
	Unvisited []int
	Pos       []int // pos[v] is index of v in Unvisited, -1 if visited

	// marking arrays to count the gain on the two inserted paths (u->...->x + x->...->v) without double counting nodes
	// because the two shortest paths can have same nodes, so we must count each new node at most once
	// MarkAt[v] stores the last MarkID in which v was counted
	MarkAt []int
	MarkID int
}

//--------------------------------- Dijkstra / Shortest Path Cache ---------------------------------

// "dijkstraResult" stores shortest path information from a single source
type dijkstraResult struct {
	dist []int
	prev []int // prev[v] = predecessor of v on shortest path from source to v
}

// "dijkstraCache" computes Dijkstra from a source only when needed and caches results
// reuse one cache across all endpoints v and all k (in rooted Orienteering)
type dijkstraCache struct {
	g   *graph.Graph
	res map[int]*dijkstraResult
}

// "newDijkstraCache" creates a new Dijkstra cache
func newDijkstraCache(g *graph.Graph) *dijkstraCache {
	return &dijkstraCache{
		g:   g,
		res: make(map[int]*dijkstraResult),
	}
}

// "Get" returns cached result for specific source, and computing it via Dijkstra if needed
func (cache *dijkstraCache) Get(source int) *dijkstraResult {
	if result, ok := cache.res[source]; ok {
		return result
	}
	result := dijkstra(cache.g, source)
	cache.res[source] = result
	return result
}

//------------------------------------ Initialization of State -------------------------------------

// "newMinExcessState" builds the initial state from the shortest path from s to t
// Returns ok=false if t is unreachable or dist(s,t) > budget
func newMinExcessState(
	g *graph.Graph,
	dijkstraCache *dijkstraCache,
	s int,
	t int,
	budget int,
) (*minExcessState, bool) {

	// input validation
	if g == nil || g.NumNodes <= 0 {
		fmt.Println("Invalid graph")
		return nil, false
	}
	if dijkstraCache == nil {
		fmt.Println("Invalid cache input")
		return nil, false
	}
	if s < 1 || s > g.NumNodes || t < 1 || t > g.NumNodes {
		fmt.Println("Invalid s/t input")
		return nil, false
	}
	if budget <= 0 {
		fmt.Println("Invalid budget")
		return nil, false
	}
	// can not happen in RootedOrienteering
	if s == t {
		return nil, false
	}

	n := g.NumNodes

	// dijkstra / shortest path cache from source s
	res := dijkstraCache.Get(s)

	// cost of shortest path from s to t
	cost := res.dist[t]
	if cost == INF { // t unreachable (unconnected graph)
		return nil, false
	}
	if cost > budget { // base shortest path already exceeds budget
		return nil, false
	}

	remainingBudget := budget - cost

	// reconstruct shortest path from s to t as sequence of nodes
	walk := reconstructPathNodes(res.prev, s, t)
	if walk == nil {
		return nil, false
	}

	// mark all nodes in walk (first/now it is a shortest path) as visited
	visited := make([]bool, n+1)
	for _, v := range walk {
		visited[v] = true
	}

	// number of (distinct) visited nodes in the shortest path from s to t
	visitedCount := len(walk)

	// build pos[] + unvisited[] in one loop
	// Unvisited stores all nodes which are not in the current walk
	// Pos[v] stores the index of v in Unvisited (for O(1) deletions via swap-delete)
	pos := make([]int, n+1)
	unvisited := make([]int, 0, n-visitedCount)
	for v := 1; v <= n; v++ {
		pos[v] = -1
		if !visited[v] {
			pos[v] = len(unvisited)
			unvisited = append(unvisited, v)
		}
	}

	// set up MarkAt/MarkID
	// they are used during gain counting (avoid double counting nodes)
	markAt := make([]int, n+1)
	markID := 0

	// initialize and return the first state (of Min-Excess-Path Walk) for one specific endpoint v in rooted Orienteering
	state := &minExcessState{
		Walk:            walk,
		Cost:            cost,
		RemainingBudget: remainingBudget,
		Visited:         visited,
		VisitedCount:    visitedCount,
		Unvisited:       unvisited,
		Pos:             pos,
		MarkAt:          markAt,
		MarkID:          markID,
	}

	return state, true
}

//---------------------------- Greedy Extension of Walk / Updating State ---------------------------

// "extendToK" extends the current state until VisitedCount >= k
// returns true if k is reached, false if no feasible insertion exists or the remaining budget is exhausted.
func (state *minExcessState) extendToK(
	g *graph.Graph,
	dijkstraCache *dijkstraCache,
	edgeCostMap map[pair]int,
	k int,
) bool {

	// input validation
	if g == nil || g.NumNodes <= 0 {
		fmt.Println("Invalid graph")
		return false
	}
	if dijkstraCache == nil {
		fmt.Println("Invalid cache input")
		return false
	}
	if state == nil {
		return false
	}
	// should not happen after "NewMinExcessState"
	if len(state.Walk) <= 1 {
		return false
	}
	if k <= 0 {
		return false
	}
	// should not happen because we always call with k=VisitedCount+1 in "rootedOrienteering"
	if k <= state.VisitedCount {
		return true
	}

	// Main Loop: keep adding the best "detour" (Abstecher) via an unvisited node x by replacing one walk
	// edge (u,v) with shortestPath(u,x) + shortestPath(x,v) until the walk visits at least k distinct nodes
	for state.VisitedCount < k {

		// stop if there is no budget left for any insertion
		if state.RemainingBudget <= 0 {
			return false
		}

		// best insertion of this round:
		// replace edge Walk[i]->Walk[i+1] by shortestPath(u,x) + shortestPath(x,v)
		// we store the best choice (position i and node x) together with its cost increase and node gain
		bestFound := false
		bestI := -1
		bestX := -1
		bestCostIncrease := 0
		bestNodeGain := 0

		// current walk before insertion / extension
		walk := state.Walk

		// enumerate all edges (u,v) in current walk
		for i := 0; i < len(walk)-1; i++ {
			u := walk[i]
			v := walk[i+1]

			// cost of the current walk edge (u,v)
			edgeCostUV := edgeCost(edgeCostMap, u, v)

			// shortest path (dijkstra) results/data from u and v (on-demand cached)
			resU := dijkstraCache.Get(u)
			resV := dijkstraCache.Get(v)

			// scan all candidate insertion nodes x (unvisited only)
			for _, x := range state.Unvisited {

				// shortest path costs from u to x and from x to v
				distUX := resU.dist[x]
				distVX := resV.dist[x]              // undirected: dist(x,v)=dist(v,x)
				if distUX == INF || distVX == INF { // x not reachable from u or v
					continue
				}

				// insertion cost: shortestPath(u,x) + shortestPath(x,v) replaces edge (u,v)
				// so whole insertion cost is cost of both shortest paths minus edge (uv) cost
				sumDist := distUX + distVX
				costIncrease := sumDist - edgeCostUV

				// should not happen: with our construction, costIncrease should be >= 0
				if costIncrease < 0 {
					return false
				}

				// budget check for this insertion
				if costIncrease > state.RemainingBudget {
					continue
				}

				// compute node gain = number of newly visited nodes on shortestPath(u,x) plus shortestPath(x,v)
				// MarkAt/MarkID avoids double counting if both shortest paths have same nodes
				state.MarkID++

				gain1, ok1 := countNewNodesOnPrevPath(x, u, resU.prev, state.Visited, state.MarkAt, state.MarkID)
				if !ok1 {
					return false
				}
				gain2, ok2 := countNewNodesOnPrevPath(x, v, resV.prev, state.Visited, state.MarkAt, state.MarkID)
				if !ok2 {
					return false
				}

				nodeGain := gain1 + gain2

				// keep the best candidate by minimizing cost increase per gained node (compare via cross multiplication)
				// bestFound is false only initially (first feasible candidate becomes current best)
				if !bestFound || betterByRatio(costIncrease, nodeGain, bestCostIncrease, bestNodeGain) {
					bestFound = true
					bestI = i
					bestX = x
					bestCostIncrease = costIncrease
					bestNodeGain = nodeGain
				}
			}
		}

		// no feasible insertion found within the remaining budget
		if !bestFound {
			return false
		}

		// Apply best insertion:

		// replace edge (u,v) at position bestI by shortestPath(u,x) + shortestPath(x,v)
		u := state.Walk[bestI]
		v := state.Walk[bestI+1]
		x := bestX

		resU := dijkstraCache.Get(u)
		resV := dijkstraCache.Get(v)

		// reconstruct the two shortest paths that form the insertion:

		// u -> ... -> x
		// via prev[] from a Dijkstra rooted at u (prev points toward u, then we reverse to get u...x)
		path1 := reconstructPathNodes(resU.prev, u, x)
		if path1 == nil {
			return false
		}
		// x -> ... -> v
		// via prev[] from a Dijkstra rooted at v (prev points toward v)
		path2 := reconstructPathNodesToSource(resV.prev, x, v)
		if path2 == nil {
			return false
		}

		// build new walk: prefix + path1[1:] + path2[1:] + suffix (skip duplicate nodes u and x)
		newWalk := make([]int, 0, len(state.Walk)-3+len(path1)+len(path2)) //-3 because u, v, x counted double
		newWalk = append(newWalk, state.Walk[:bestI+1]...)
		newWalk = append(newWalk, path1[1:]...) // skip duplicate u
		newWalk = append(newWalk, path2[1:]...) // skip duplicate x
		newWalk = append(newWalk, state.Walk[bestI+2:]...)

		// update visited and unvisited nodes based on inserted paths (with swap-delete)
		for _, v := range path1 {
			state.markVisitedAndRemoveFromUnvisited(v)
		}
		for _, v := range path2 {
			state.markVisitedAndRemoveFromUnvisited(v)
		}

		// cost update
		state.Cost += bestCostIncrease
		state.RemainingBudget -= bestCostIncrease
		state.Walk = newWalk
	}

	return true
}

//----------------- Greedy Extension of Walk / Updating State for CMSA-Heuristics ------------------

// exact as same as extendToK, but this time with context and timeout logic for CMSA-Heuristics

// FOR CMSA-HEURISTICS TIMEOUT:
// context-aware variant used only by RootedOrienteeringCtx / ApproxNearGreedyCtx / CMSA_heuristics
// on timeout/cancel it returns false (so no further extension is applied)
// the original extendToK(...) stays unchanged for normal use
func (state *minExcessState) extendToKCtx(
	ctx context.Context,
	g *graph.Graph,
	dijkstraCache *dijkstraCache,
	edgeCostMap map[pair]int,
	k int,
) bool {

	// FOR CMSA-HEURISTICS TIMEOUT: stop immediately if timeout/cancel already happened
	if ctxDone(ctx) {
		return false
	}

	if g == nil || g.NumNodes <= 0 {
		fmt.Println("Invalid graph")
		return false
	}
	if dijkstraCache == nil {
		fmt.Println("Invalid cache input")
		return false
	}
	if state == nil {
		return false
	}
	if len(state.Walk) <= 1 {
		return false
	}
	if k <= 0 {
		return false
	}
	if k <= state.VisitedCount {
		return true
	}

	for state.VisitedCount < k {

		// FOR CMSA-HEURISTICS TIMEOUT: stop early if timeout/cancel happened
		if ctxDone(ctx) {
			return false
		}

		if state.RemainingBudget <= 0 {
			return false
		}

		bestFound := false
		bestI := -1
		bestX := -1
		bestCostIncrease := 0
		bestNodeGain := 0

		walk := state.Walk

		for i := 0; i < len(walk)-1; i++ {

			// FOR CMSA-HEURISTICS TIMEOUT: stop early between edge checks
			if ctxDone(ctx) {
				return false
			}

			u := walk[i]
			v := walk[i+1]

			edgeCostUV := edgeCost(edgeCostMap, u, v)

			resU := dijkstraCache.Get(u)
			resV := dijkstraCache.Get(v)

			for _, x := range state.Unvisited {

				// FOR CMSA-HEURISTICS TIMEOUT: stop early in candidate loop (main expensive)
				if ctxDone(ctx) {
					return false
				}

				distUX := resU.dist[x]
				distVX := resV.dist[x]
				if distUX == INF || distVX == INF {
					continue
				}

				sumDist := distUX + distVX
				costIncrease := sumDist - edgeCostUV

				if costIncrease < 0 {
					return false
				}

				if costIncrease > state.RemainingBudget {
					continue
				}

				state.MarkID++

				gain1, ok1 := countNewNodesOnPrevPath(x, u, resU.prev, state.Visited, state.MarkAt, state.MarkID)
				if !ok1 {
					return false
				}
				gain2, ok2 := countNewNodesOnPrevPath(x, v, resV.prev, state.Visited, state.MarkAt, state.MarkID)
				if !ok2 {
					return false
				}

				nodeGain := gain1 + gain2

				if !bestFound || betterByRatio(costIncrease, nodeGain, bestCostIncrease, bestNodeGain) {
					bestFound = true
					bestI = i
					bestX = x
					bestCostIncrease = costIncrease
					bestNodeGain = nodeGain
				}
			}
		}

		if !bestFound {
			return false
		}

		// FOR CMSA-HEURISTICS TIMEOUT: stop early before applying the selected insertion
		if ctxDone(ctx) {
			return false
		}

		u := state.Walk[bestI]
		v := state.Walk[bestI+1]
		x := bestX

		resU := dijkstraCache.Get(u)
		resV := dijkstraCache.Get(v)

		path1 := reconstructPathNodes(resU.prev, u, x)
		if path1 == nil {
			return false
		}

		path2 := reconstructPathNodesToSource(resV.prev, x, v)
		if path2 == nil {
			return false
		}

		newWalk := make([]int, 0, len(state.Walk)-3+len(path1)+len(path2))
		newWalk = append(newWalk, state.Walk[:bestI+1]...)
		newWalk = append(newWalk, path1[1:]...)
		newWalk = append(newWalk, path2[1:]...)
		newWalk = append(newWalk, state.Walk[bestI+2:]...)

		for _, v := range path1 {
			state.markVisitedAndRemoveFromUnvisited(v)
		}
		for _, v := range path2 {
			state.markVisitedAndRemoveFromUnvisited(v)
		}

		state.Cost += bestCostIncrease
		state.RemainingBudget -= bestCostIncrease
		state.Walk = newWalk
	}

	return true
}

//---------------------------------------- helper functions ----------------------------------------

// "countNewNodesOnPrevPath" follows prev[] from "from" to "to" and counts nodes that are not visited yet
// MarkAt/MarkID avoids double counting between the two paths in one candidate evaluation
func countNewNodesOnPrevPath(
	from int,
	to int,
	prev []int,
	visited []bool,
	markAt []int,
	markID int,
) (int, bool) {

	newCount := 0
	v := from

	for {
		if !visited[v] && markAt[v] != markID {
			markAt[v] = markID
			newCount++
		}
		if v == to {
			return newCount, true
		}
		v = prev[v]
		if v == -1 {
			return 0, false
		}
	}
}

// "betterByRatio" compares costIncrease/nodeGain < bestCostIncrease/bestNodeGain without floats (cross-multiplication)
// if equal, we prefer smaller costIncrease first -> this tends to leave more budget for later insertions
// and can lead to more total nodes overall
func betterByRatio(costIncrease, nodeGain, bestCostIncrease, bestNodeGain int) bool {

	left := int64(costIncrease) * int64(bestNodeGain)
	right := int64(bestCostIncrease) * int64(nodeGain)

	if left != right {
		return left < right
	}
	if costIncrease != bestCostIncrease {
		return costIncrease < bestCostIncrease
	}
	return nodeGain > bestNodeGain
}

// "reconstructPathNodes" builds the shortest path from "from" to "to" using prev[] returned by Dijkstra with "from" as source
// prev[] points toward "from", so we first follow prev[] from "to" back to "from" and then reverse the order
func reconstructPathNodes(prev []int, from, to int) []int {

	revPath := make([]int, 0)

	cur := to

	revPath = append(revPath, cur)

	for cur != from {
		p := prev[cur]
		if p == -1 {
			return nil
		}
		cur = p
		revPath = append(revPath, cur)
	}

	// reverse into forward order
	for i, j := 0, len(revPath)-1; i < j; i, j = i+1, j-1 {
		revPath[i], revPath[j] = revPath[j], revPath[i]
	}

	return revPath
}

// "reconstructPathNodesToSource" builds the shortest path from "from" to "to" using prev[] returned by Dijkstra with "to" as source
// prev[] points toward "to", so we can follow prev[] directly from "from" to "to" in forward order
func reconstructPathNodesToSource(prev []int, from, to int) []int {

	path := make([]int, 0)

	cur := from

	path = append(path, cur)

	for cur != to {
		p := prev[cur]
		if p == -1 {
			return nil
		}
		cur = p
		path = append(path, cur)
	}

	return path
}

// "markVisitedAndRemoveFromUnvisited" marks v as visited and removes it from Unvisited via swap-delete
func (state *minExcessState) markVisitedAndRemoveFromUnvisited(v int) {

	if state.Visited[v] {
		return
	}
	state.Visited[v] = true
	state.VisitedCount++

	i := state.Pos[v]

	last := len(state.Unvisited) - 1
	lastNode := state.Unvisited[last]
	state.Unvisited[i] = lastNode
	state.Pos[lastNode] = i
	state.Unvisited = state.Unvisited[:last]
	state.Pos[v] = -1 // not strictly needed but kept for testing/debugging (explicitly mark as "not longer in unvisited")
}
