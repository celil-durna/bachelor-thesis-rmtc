package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"context"
	"fmt"
)

//------------------------------ Approximation Near Greedy Algorithm  ------------------------------

// Computes an approximation-near solution for the Rooted MTC (RMTC) Problem
// using the 8-approximation pipeline from the paper, but replacing the Min-Excess Path subroutine with a greedy variant
// RMTC Goal: Find a tree rooted at r, with total cost at most B, that covers as many nodes as possible
// "ApproxNearGreedy" uses the following Pipeline idea:
// 1) Solve the rooted-orienteering subproblem to get a walk starting at the root r within budget B
// -> The rooted-orienteering subproblem uses a greedy min-excess-path subroutine
// 2) Convert walk to a tree by taking only first-visited edges for every node to solve the RMTC problem
// Returns: the selected edges of the tree, the total cost of the tree, and the number of nodes
func ApproxNearGreedy(g *graph.Graph, root int, budget int) ([]graph.EdgeWithFrom, int, int) {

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

	// build a edgeCostMap: maps undirected edge pairs (u<v) to their costs
	// not needed for this project, but parallel edges are also covered -> chooses minimum edge edgeCostMap for the edge pair
	// needed for "extendToK" in "RootedOrienteering" and for "walkToTree"
	edgeCostMap := buildEdgeCostMap(g)

	//--------------------------- (1) solve Rooted Orienteering Problem ----------------------------

	// rooted orienteering problem -> we get a walk starting at "root" with total cost at most "budget"
	// it uses a greedy min-excess-path subroutine
	walk, _, _ := RootedOrienteering(g, root, budget, edgeCostMap)
	if walk == nil { // no walk or just root, which we treat as no solution (-> consistent with MILP)
		return nil, 0, 0
	}

	//---------- (2) convert rooted Orienteering solution to RMTC solution (walk -> tree) ----------

	// convert walk to tree by taking only first-visited edges for every node
	tree, totalCost, nodeCount := walkToTree(g, walk, edgeCostMap)
	if tree == nil { // no tree or just root, which we treat as no solution (-> consistent with MILP)
		return nil, 0, 0
	}

	//----------------------------------------------------------------------------------------------

	return tree, totalCost, nodeCount
}

//-------------------- Approximation Near Greedy Algorithm for CMSA-Heuristics ---------------------

// exact as same as ApproximationNearGreedy, but this time with context and timeout logic for CMSA-Heuristics

// FOR CMSA-HEURISTICS TIMEOUT:
// context-aware variant used only by CMSA_heuristics
// on timeout/cancel it returns no solution (nil, 0, 0)
// the original ApproxNearGreedy(...) stays unchanged for normal use
func ApproxNearGreedyCtx(ctx context.Context, g *graph.Graph, root int, budget int) ([]graph.EdgeWithFrom, int, int) {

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

	edgeCostMap := buildEdgeCostMap(g)

	//--------------------------- (1) solve Rooted Orienteering Problem ----------------------------

	// FOR CMSA-HEURISTICS TIMEOUT: use context-aware rooted orienteering variant
	walk, _, _ := RootedOrienteeringCtx(ctx, g, root, budget, edgeCostMap)
	if walk == nil {
		return nil, 0, 0
	}

	// FOR CMSA-HEURISTICS TIMEOUT: if timeout happened meanwhile, return no solution
	if ctxDone(ctx) {
		return nil, 0, 0
	}

	//---------- (2) convert rooted Orienteering solution to RMTC solution (walk -> tree) ----------

	tree, totalCost, nodeCount := walkToTree(g, walk, edgeCostMap)
	if tree == nil {
		return nil, 0, 0
	}

	//----------------------------------------------------------------------------------------------

	return tree, totalCost, nodeCount
}

//---------------------------------------- helper functions ----------------------------------------

// "walkToTree" converts a walk (node list along real edges) to a tree
// by keeping only edges that discover a node for the first time
// This guarantees acyclic and connected on visited node set and cost <= walk cost
// tree cost <= walk cost because we only keep a subset of the walk edges
func walkToTree(g *graph.Graph, walk []int, edgeCostMap map[pair]int) ([]graph.EdgeWithFrom, int, int) {

	n := g.NumNodes

	inTree := make([]bool, n+1) // n+1 because 0-index based

	// root case
	root := walk[0]
	inTree[root] = true
	nodeCount := 1

	// slice that will contain the final edges (as EdgeWithFrom type) of the tree
	// preallocate capacity: n-1 edges because n nodes in best case
	tree := make([]graph.EdgeWithFrom, 0, n-1)
	totalCost := 0

	// scan edges of the walk in order: (walk[i] -> walk[i+1])
	for i := 0; i < len(walk)-1; i++ {

		u := walk[i]
		v := walk[i+1]

		// keep only first-discovered edges
		if !inTree[v] {

			// get undirected edge cost for (u,v)
			w := edgeCost(edgeCostMap, u, v)

			inTree[v] = true
			tree = append(tree, graph.EdgeWithFrom{From: u, To: v, Cost: w})
			totalCost += w
			nodeCount++
		}

	}

	// treat "root only" (no edges in tree) as no solution -> consistent with MILP
	if nodeCount == 1 {
		return nil, 0, 0
	}

	return tree, totalCost, nodeCount
}
