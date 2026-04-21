package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"context"
	"fmt"
)

//------------------ Rooted Orienteering (with Greedy Min-Excess-Path subroutine) ------------------

// "RootedOrienteering" solves the Rooted Orienteering subproblem used in the approximation-near RMTC pipeline
// Rooted Orienteering Goal: Find a walk rooted at r, with total cost at most B, that covers as many nodes as possible
// For each endpoint v, we start from the shortest path root->v and incrementally extend the same walk-state (k-1 -> k)
// using the greedy Min-Excess-Path subroutine
// We always continue from the current number of visited nodes (nextK = current + 1)
// -> if one extension adds multiple new nodes, the skipped k values are covered automatically
// Returns: best walk, its total cost, and number of distinct visited nodes
func RootedOrienteering(g *graph.Graph, root int, budget int, edgeCostMap map[pair]int) ([]int, int, int) {

	// input validation
	if g == nil || g.NumNodes <= 0 {
		fmt.Println("Invalid graph input")
		return nil, 0, 0
	}
	if root < 1 || root > g.NumNodes {
		fmt.Println("Invalid root input")
		return nil, 0, 0
	}
	if budget <= 0 {
		fmt.Println("Invalid budget input")
		return nil, 0, 0
	}
	if edgeCostMap == nil {
		fmt.Println("Invalid edgeCostMap input")
		return nil, 0, 0
	}

	n := g.NumNodes

	// global on-demand dijkstra cache reused across all endpoints v
	// cache contains dist and prev array for v
	// dijkstra from a source v is computed only when dijkstraCache.Get(v) is called the first time
	// used in "newMinExcessState" and "extendToK"
	dijkstraCache := newDijkstraCache(g)

	// best solution found so far (over all endpoints v and all incremental k extensions)
	var bestWalk []int
	bestCost := 0
	bestVisitedCount := 0

	// process each endpoint v independently
	for v := 1; v <= n; v++ {

		// skip root
		if v == root {
			continue
		}

		// build the initial state from the shortest path from root to v
		// if v is unreachable or shortest path from root to v exceeds the budget, skip this endpoint
		state, ok := newMinExcessState(g, dijkstraCache, root, v, budget)
		if !ok {
			continue
		}

		// the initial walk (the shortest path from root to v) is already feasible within the budget
		// for this endpoint v it is the starting point for all later extensions (k grows from here)
		// compared to the current global best (which may come from earlier endpoints and their extended k-states),
		// this shortest-path walk may already cover more nodes, so we update if needed
		if state.VisitedCount > bestVisitedCount || (state.VisitedCount == bestVisitedCount && state.Cost < bestCost) {
			bestWalk = state.Walk
			bestCost = state.Cost
			bestVisitedCount = state.VisitedCount
		}

		// incrementally extend the same state (reuse k-1 -> k) for the current chosen endpoint v
		// in each step we try to visit at least one additional distinct node (nextK = current + 1)
		// one extension can add several new nodes at once, so we can skip some k values
		// if we cannot reach nextK for this endpoint v, then no larger k is reachable for v
		for state.VisitedCount < n {

			// next goal: one more visited node
			nextK := state.VisitedCount + 1

			// try to extend the current walk so that it visits at least nextK distinct nodes
			// if this fails for the current endpoint v, then no larger k is reachable for v,
			// so we can stop extending this endpoint and move on to the next v
			reachedNextK := state.extendToK(g, dijkstraCache, edgeCostMap, nextK)
			if !reachedNextK { // also state.VisitedCount < nextK
				break
			}

			// update global best if this extension of walk is better than the best found so far (across all endpoints)
			if state.VisitedCount > bestVisitedCount || (state.VisitedCount == bestVisitedCount && state.Cost < bestCost) {
				bestWalk = state.Walk
				bestCost = state.Cost
				bestVisitedCount = state.VisitedCount
			}
		}

	}

	// treat "root only" (no edges in tree) as no solution -> consistent with MILP
	if bestVisitedCount <= 1 {
		return nil, 0, 0
	}

	return bestWalk, bestCost, bestVisitedCount
}

//-------- Rooted Orienteering (with Greedy Min-Excess-Path subroutine) for CMSA-Heuristics --------

// exact as same as RootedOrienteering, but this time with context and timeout logic for CMSA-Heuristics

// FOR CMSA-HEURISTICS TIMEOUT:
// Context-aware variant used only by ApproxNearGreedyCtx / CMSA_heuristics
// On timeout/cancel it returns no solution (nil, 0, 0)
// The original RootedOrienteering(...) stays unchanged for normal use
func RootedOrienteeringCtx(ctx context.Context, g *graph.Graph, root int, budget int, edgeCostMap map[pair]int) ([]int, int, int) {

	// FOR CMSA-HEURISTICS TIMEOUT: stop immediately if timeout/cancel already happened
	if ctxDone(ctx) {
		return nil, 0, 0
	}

	if g == nil || g.NumNodes <= 0 {
		fmt.Println("Invalid graph input")
		return nil, 0, 0
	}
	if root < 1 || root > g.NumNodes {
		fmt.Println("Invalid root input")
		return nil, 0, 0
	}
	if budget <= 0 {
		fmt.Println("Invalid budget input")
		return nil, 0, 0
	}
	if edgeCostMap == nil {
		fmt.Println("Invalid edgeCostMap input")
		return nil, 0, 0
	}

	n := g.NumNodes

	dijkstraCache := newDijkstraCache(g)

	var bestWalk []int
	bestCost := 0
	bestVisitedCount := 0

	for v := 1; v <= n; v++ {

		// FOR CMSA-HEURISTICS TIMEOUT: stop between endpoint v iterations if timeout/cancel happened
		if ctxDone(ctx) {
			return nil, 0, 0
		}

		if v == root {
			continue
		}

		state, ok := newMinExcessState(g, dijkstraCache, root, v, budget)
		if !ok {
			continue
		}

		if state.VisitedCount > bestVisitedCount || (state.VisitedCount == bestVisitedCount && state.Cost < bestCost) {
			bestWalk = state.Walk
			bestCost = state.Cost
			bestVisitedCount = state.VisitedCount
		}

		for state.VisitedCount < n {

			// FOR CMSA-HEURISTICS TIMEOUT: stop between extension rounds if timeout/cancel happened
			if ctxDone(ctx) {
				return nil, 0, 0
			}

			nextK := state.VisitedCount + 1

			// FOR CMSA-HEURISTICS TIMEOUT: use context-aware extendToK variant
			// this is the main expensive step in ApproxNearGreedy/RootedOrienteering and can take the longest,
			// so timeout checks inside extendToKCtx(...) are especially important for CMSA-Heuristics
			reachedNextK := state.extendToKCtx(ctx, g, dijkstraCache, edgeCostMap, nextK)
			if !reachedNextK {
				break
			}

			if state.VisitedCount > bestVisitedCount || (state.VisitedCount == bestVisitedCount && state.Cost < bestCost) {
				bestWalk = state.Walk
				bestCost = state.Cost
				bestVisitedCount = state.VisitedCount
			}
		}

	}

	if bestVisitedCount <= 1 {
		return nil, 0, 0
	}

	return bestWalk, bestCost, bestVisitedCount
}
