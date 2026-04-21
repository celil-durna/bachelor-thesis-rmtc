// types used by exact.go, cmsa.go, cmsa_bsf.go, cmsa_pruning.go, cmsa_heuristics.go, approx_near_greedy.go and min_excess_greedy.go:

package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"context"
	"os"
	"path/filepath"
)

// findPythonPath tries a few relative locations for algorithms/solve_milp.py
// and returns the existing path
// if not found, it returns ""
func findPythonPath() string {
	possiblePaths := []string{
		filepath.Join("algorithms", "solve_milp.py"),       // when running from project root
		filepath.Join("..", "algorithms", "solve_milp.py"), // when running from /testing folder
	}
	var pythonScriptPath string
	for _, path := range possiblePaths {
		if _, err := os.Stat(path); err == nil {
			pythonScriptPath = path
			break
		}
	}
	return pythonScriptPath
}

// buildEdgeCostMap maps undirected edge pairs to their costs
// it stores each undirected edge only once (u<v)
// not needed for this project but parallel edges are also covered -> chooses minimum edge cost for the edge pair
func buildEdgeCostMap(g *graph.Graph) map[pair]int {
	edgeCostMap := make(map[pair]int)
	for u := 1; u <= g.NumNodes; u++ {
		for _, e := range g.AdjList[u] {
			v := e.To
			if u < v { // u<v to deduplicate (u,v)/(v,u)
				k := pair{u, v}
				// insert first time or update if we find a cheaper parallel edge
				if oldCost, ok := edgeCostMap[k]; !ok || e.Cost < oldCost {
					edgeCostMap[k] = e.Cost
				}
			}
		}
	}
	return edgeCostMap
}

// edgeCost returns the undirected edge cost for (u,v) from edgeCostMap with u < v
func edgeCost(edgeCostMap map[pair]int, u, v int) int {
	if u > v { // normalize to (u<v) to index edgeCostMap
		u, v = v, u
	}
	cost, _ := edgeCostMap[pair{U: u, V: v}]
	return cost
}

// FOR CMSA-HEURISTICS TIMEOUT:
// helper for timeout/cancel checks in long-running loops
// used for the ApproxNearGreedy timeout integration in CMSA_heuristics
// -> to stop early when the context is done (= approxRuntimeLimitSec reached)
func ctxDone(ctx context.Context) bool {
	return ctx != nil && ctx.Err() != nil
}
