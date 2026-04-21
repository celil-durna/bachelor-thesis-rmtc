package main

import (
	"bachelorarbeit-rmtc/algorithms"
	"bachelorarbeit-rmtc/graph"
	"fmt"
	"math"
)

//---------------------------------------------- main ----------------------------------------------

func main() {
	fmt.Println()
	fmt.Println("Running algorithm tests ... (time limit 60 sec for CMSA on graph_02)")
	fmt.Println()
	//start := time.Now()
	testGraph01() // test if Prim-based and average-cost-based greedy, ApproxNearGreedy, and Exact Algorithm (MILP) is correct
	fmt.Println()
	testGraph02() // test if all algorithms are correct i.e trees and return the results
	//fmt.Printf("\nTests done in %s\n", time.Since(start))
	fmt.Println()
}

//--------------------------------------------- tests ----------------------------------------------

func testGraph01() {
	fmt.Println("-------- graph_01.gr ---------------------------------------------")
	const file = "graph_01.gr"
	const root = 1    // root settings
	const budget = 10 // budget settings

	g := graph.LoadGraphFromFile(file)
	if g == nil {
		fmt.Println("could not load graph_01.gr")
		return
	}

	// expected edge sets (undirected) from the algorithms for graph_01
	expectedPrim := []edge_pair{{1, 6}, {1, 8}}
	expectedAvg := []edge_pair{{1, 8}, {7, 8}}
	expectedMILP := []edge_pair{{1, 2}, {2, 3}, {2, 4}, {2, 5}}
	expectedApprox := []edge_pair{{1, 2}, {2, 3}, {2, 4}} // ApproxNearGreedy

	// Greedy (Prim)
	primEdges, primCost, primNodes := algorithms.GreedyPrim(g, root, budget)
	okPrim := equalUndirectedEdgeSet(primEdges, expectedPrim)
	fmt.Printf("  Greedy (Prim)      : edges=%d nodes=%d cost=%d  -> %v\n",
		len(primEdges), primNodes, primCost, getStatus(okPrim))
	fmt.Printf("    tree edges       : %s\n", formatEdges(primEdges))

	// Greedy (avg)
	avgEdges, avgCost, avgNodes := algorithms.GreedyAvgCost(g, root, budget)
	okAvg := equalUndirectedEdgeSet(avgEdges, expectedAvg)
	fmt.Printf("  Greedy (Avg-Cost)  : edges=%d nodes=%d cost=%d   -> %v\n",
		len(avgEdges), avgNodes, avgCost, getStatus(okAvg))
	fmt.Printf("    tree edges       : %s\n", formatEdges(avgEdges))

	// Approximation-Near (Greedy)
	approxEdges, approxCost, approxNodes := algorithms.ApproxNearGreedy(g, root, budget)
	okApprox := equalUndirectedEdgeSet(approxEdges, expectedApprox)
	fmt.Printf("  ApproxNearGreedy   : edges=%d nodes=%d cost=%d   -> %v\n",
		len(approxEdges), approxNodes, approxCost, getStatus(okApprox))
	fmt.Printf("    tree edges       : %s\n", formatEdges(approxEdges))

	// Exact / MILP (no time limit needed, small graph)
	var tl *float64 = nil
	exactEdges, exactCost, exactNodes := algorithms.ExactRMTC(g, root, budget, tl)
	okMILP := equalUndirectedEdgeSet(exactEdges, expectedMILP)
	fmt.Printf("  Exact (MILP)       : edges=%d nodes=%d cost=%d  -> %v\n",
		len(exactEdges), exactNodes, exactCost, getStatus(okMILP))
	fmt.Printf("    tree edges       : %s\n", formatEdges(exactEdges))
}

func testGraph02() {
	fmt.Println("-------- graph_02.gr (tree validity) -----------------------------")
	const file = "graph_02.gr"
	const root = 1

	g := graph.LoadGraphFromFile(file)
	if g == nil {
		fmt.Println("  ! could not load graph_02.gr")
		return
	}

	// Budget = 70% of MST
	mstCost, _ := algorithms.MSTCostPrim(g, root)
	budget := int(math.Round(0.7 * float64(mstCost)))

	timeLimit := 60.0 // 60 seconds global time limit

	type res struct {
		name      string
		edges     []graph.EdgeWithFrom
		totalCost int
		nodes     int
		ok        bool
	}

	var results []res

	// [algorithm_name_abbreviation]e = edges of tree of the specific algorithm
	// [algorithm_name_abbreviation]c = costs of tree of the specific algorithm
	// [algorithm_name_abbreviation]n = nodes count of tree of the specific algorithm

	// Greedy Prim (p)
	pe, pc, pn := algorithms.GreedyPrim(g, root, budget)
	results = append(results, res{"Greedy (Prim)", pe, pc, pn, isTree(pe, pn)})

	// Greedy Avg cost (ac)
	ace, acc, acn := algorithms.GreedyAvgCost(g, root, budget)
	results = append(results, res{"Greedy (Avg-Cost)", ace, acc, acn, isTree(ace, acn)})

	// Approximation-Near Greedy (a)
	ae, ac, an := algorithms.ApproxNearGreedy(g, root, budget)
	results = append(results, res{"ApproxNearGreedy", ae, ac, an, isTree(ae, an)})

	// Exact (e)
	limit := timeLimit
	ee, ec, en := algorithms.ExactRMTC(g, root, budget, &limit)
	results = append(results, res{"Exact (MILP)", ee, ec, en, isTree(ee, en)})

	// CMSA (c) with n_a = 11, age_max = 4, d_rate = 0.8
	ce, cc, cn := algorithms.CMSA(g, root, budget, 11, 4, 0.8, timeLimit)
	results = append(results, res{"CMSA", ce, cc, cn, isTree(ce, cn)})

	// CMSA_bsf (cb) (extra MILP timelimit per iteration)
	milpTimeLimit := 10.0
	cbe, cbc, cbn := algorithms.CMSA_bsf(g, root, budget, 11, 4, 0.8, timeLimit, milpTimeLimit)
	results = append(results, res{"CMSA_bsf", cbe, cbc, cbn, isTree(cbe, cbn)})

	// CMSA_pruning (cp)
	cpe, cpc, cpn := algorithms.CMSA_pruning(g, root, budget, 11, 4, 0.8, timeLimit)
	results = append(results, res{"CMSA_pruning", cpe, cpc, cpn, isTree(cpe, cpn)})

	// CMSA_heuristics (ch), where ApproxNearGreedy is runtime-limited and runs periodically
	approxInterval := 5.0
	approxRuntimeLimit := 10.0
	che, chc, chn := algorithms.CMSA_heuristics(g, root, budget, 11, 4, 0.8, timeLimit, approxInterval, approxRuntimeLimit)
	results = append(results, res{"CMSA_heuristics", che, chc, chn, isTree(che, chn)})

	// return results for all algorithms
	for _, r := range results {
		fmt.Printf("  %-18s : edges=%d nodes=%d cost=%d  -> tree: %v\n",
			r.name, len(r.edges), r.nodes, r.totalCost, getStatus(r.ok))
	}
}

//-------------------------------------------- helpers ---------------------------------------------

type edge_pair struct{ u, v int }

// undirected edge just with one orientation (u < v)
func edgeKey(u, v int) edge_pair {
	if u > v {
		u, v = v, u
	}
	return edge_pair{u, v}
}

// compare tree edges (undirected) with expected edge list for graph_01
func equalUndirectedEdgeSet(edges []graph.EdgeWithFrom, expected []edge_pair) bool {
	if len(edges) != len(expected) {
		return false
	}
	counts := make(map[edge_pair]int)
	for _, e := range edges {
		counts[edgeKey(e.From, e.To)]++
	}
	for _, p := range expected {
		if counts[p] == 0 {
			return false
		}
		counts[p]--
	}
	for _, c := range counts {
		if c != 0 {
			return false
		}
	}
	return true
}

// checks if the edges form a single connected component with |E| = |V| - 1 (i.e. a tree)
func isTree(edges []graph.EdgeWithFrom, nodeCount int) bool {
	if nodeCount == 0 {
		return false
	}
	if len(edges) != nodeCount-1 {
		return false
	}
	// collect used nodes
	nodes := make(map[int]struct{})
	for _, e := range edges {
		nodes[e.From] = struct{}{}
		nodes[e.To] = struct{}{}
	}
	if len(nodes) != nodeCount {
		return false
	}

	// DSU (Disjoint Set Union / Union-Find): quickly maintains connectivity and detects cycles
	parent := make(map[int]int)
	var find func(int) int
	find = func(x int) int {
		if parent[x] != x {
			parent[x] = find(parent[x])
		}
		return parent[x]
	}
	union := func(a, b int) {
		ra, rb := find(a), find(b)
		if ra != rb {
			parent[rb] = ra
		}
	}
	for v := range nodes {
		parent[v] = v
	}
	for _, e := range edges {
		union(e.From, e.To)
	}
	// count components
	comps := make(map[int]struct{})
	for v := range nodes {
		comps[find(v)] = struct{}{}
	}
	return len(comps) == 1
}

// prints edge list as undirected pairs (for graph_01)
func formatEdges(edges []graph.EdgeWithFrom) string {
	s := "["
	for i, e := range edges {
		u, v := e.From, e.To
		if u > v {
			u, v = v, u
		}
		s += fmt.Sprintf("(%d,%d)", u, v)
		if i != len(edges)-1 {
			s += ", "
		}
	}
	s += "]"
	return s
}

func getStatus(x bool) string {
	if x {
		return "OK"
	}
	return "FAIL"
}
