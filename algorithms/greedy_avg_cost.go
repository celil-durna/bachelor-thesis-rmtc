package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"container/heap"
	"fmt"
	"math"
)

//---------------------------- Greedy Algorithm based on average cost  ----------------------------

// Computes a heuristic solution for the Rooted MTC (RMTC) Problem
// RMTC Goal: Find a tree rooted at r, with total cost at most B, that covers as many nodes as possible
// "GreedyAvgCost" uses greedy approach: In each step, from all currently covered nodes (multi-source),
// choose the target whose path has the smallest average cost and stays within the budget
// Implementation details:
// -> Multi-source Dijkstra from newly covered nodes (not from all covered nodes)
// -> Slices (dist/prev/pathEdgeCount) are reused across rounds
// -> Dijkstra is budget-constrained (skip relaxations with newDist > remaining)
// -> Candidate set is only "uncovered" (maintained each round via swap-delete)
// -> Among these uncovered nodes, pick target t minimizing avg=dist[t]/pathEdgeCount[t], then reconstruct path
// -> update cost/budget, mark nodes from the path as covered, repeat
// Returns: the selected edges of the tree, the total cost of the tree, and the number of nodes
func GreedyAvgCost(g *graph.Graph, root int, budget int) ([]graph.EdgeWithFrom, int, int) {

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

	// number of nodes in graph g
	n := g.NumNodes

	// constant acts as "infinity" to initialize distance slice
	const INF = math.MaxInt

	// slice that will contain the final edges (as EdgeWithFrom type) of the tree
	// preallocate capacity: n-1 edges because n nodes in best case
	tree := make([]graph.EdgeWithFrom, 0, n-1)

	// will contain the total cost of the tree at the end
	totalCost := 0

	// remaining budget which decreases after each added path
	remaining := budget

	// reusable slice for newly covered nodes that act as additional sources for the next Dijkstra run
	newCovered := make([]int, n)

	// initialize the "uncovered" slice with first all nodes except the root (because root is covered first)
	// and a position slice pos[v] that stores the index of v inside "uncovered"
	// pickBestPathByAvgCost() always iterates exactly over the current nodes of "uncovered"
	// We update "uncovered" in every round via swap-delete which keeps deletions O(1) when a node becomes covered,
	uncovered := make([]int, 0, n-1) // we allocate n-1 (and not n) because root is not included
	pos := make([]int, n+1)          // indices represent the nodes and start at 1 (not 0) -> thats why we allocate n+1 so indices 1...n are valid
	for v := 1; v <= n; v++ {
		if v == root {
			continue
		}
		pos[v] = len(uncovered)
		uncovered = append(uncovered, v)
	}

	// not strictly needed for correctness of algorithm but kept for testing/debugging
	// explicitly mark root as "not in uncovered"
	pos[root] = -1

	// initialize dist and prev slice like standard Dijkstra
	// additionally initialize pathEdgeCount slice (with INF) to save number of edges for best path of a node
	// indices represent the nodes and start at 1 (not 0) -> thats why we allocate n+1 so indices 1...n are valid
	dist := make([]int, n+1)
	prev := make([]int, n+1)
	pathEdgeCount := make([]int, n+1)
	for i := 1; i <= n; i++ {
		dist[i] = INF
		prev[i] = -1
		pathEdgeCount[i] = INF
	}

	// initial source: root
	dist[root] = 0
	pathEdgeCount[root] = 0

	// first multi-source Dijkstra from the root (distance 0 at root as the only source)
	// it initializes dist, prev, pathEdgeCount -> we reuse them (to pick the best avg cost path) and update them in later rounds
	multiSourceDijkstraIncremental(g, remaining, dist, prev, pathEdgeCount, []int{root})

	// MAIN LOOP: grow the tree while paths within the remaining budget are available
	for {

		// select the uncovered target t with minimum avg = dist[t]/pathEdgeCount[t] within the remaining budget,
		// and reconstruct the corresponding shortest path to it
		// it returns that path (as edges) and its total cost (cost = dist[t])
		path, cost := pickBestPathByAvgCost(remaining, dist, prev, pathEdgeCount, uncovered)

		// no feasible path (not within remaining budget or no new nodes are available)
		if path == nil {
			break
		}

		// add the path to tree, update totalCost and remaining budget
		tree = append(tree, path...) // "..." to append all elements of path instead path slice self
		totalCost += cost
		remaining -= cost

		// optional quick check: if budget is exactly reached, stop -> skips the last (otherwise useless) Dijkstra and pickBestPathByAvgCost() run
		if remaining == 0 {
			break
		}

		// index for newCovered while adding newly covered nodes v
		// and count of newly covered nodes -> we pass newCovered[0:k] to next Dijkstra run
		k := 0

		// for each node on the chosen path: store it as newly covered, remove it from "uncovered",
		// and reset dist/prev/pathEdgeCount so it becomes a new multi-source for the next Dijkstra run
		for _, e := range path {

			u := e.To

			// store node u as newly covered (append into the reusable slice)
			newCovered[k] = u
			k++

			// remove node u from "uncovered" via swap-delete (O(1)) -> shorten slice by one
			// later pickBestPathByAvgCost() iterates exactly over this updated "uncovered" slice
			i := pos[u]
			last := len(uncovered) - 1
			lastNode := uncovered[last]
			uncovered[i] = lastNode
			pos[lastNode] = i
			uncovered = uncovered[:last]

			// not strictly needed for correctness of algorithm but kept for testing/debugging
			// explicitly mark u as "not longer in uncovered"
			pos[u] = -1

			// reset covered nodes u so they can act as a new multi-source for Dijkstra
			dist[u] = 0
			prev[u] = -1
			pathEdgeCount[u] = 0
		}

		// only run multi-source Dijkstra if we found newly covered nodes
		if k > 0 {
			// multi-source Dijkstra from the newly covered nodes
			// it updates dist, prev, pathEdgeCount -> we reuse them (to pick the best avg cost path)
			multiSourceDijkstraIncremental(g, remaining, dist, prev, pathEdgeCount, newCovered[:k])
		}
	}

	// number of nodes in the tree: tree with m edges has m+1 nodes
	nodeCount := len(tree) + 1

	// treat "root only" (no edges in tree) as no solution -> consistent with MILP
	if nodeCount == 1 {
		return nil, 0, 0
	}

	return tree, totalCost, nodeCount
}

//--------------------------------------- helper functions  ---------------------------------------

// "multiSourceDijkstraIncremental" runs Dijkstra with all newly covered nodes as sources (multi-source)
// It updates shortest distances, parents, and edge counts from the covered nodes to every other node in place
// incremental: it continues from the existing dist/prev/pathEdgeCount instead of recomputing everything new,
// so earlier covered nodes (already at dist=0) are not inserted again -> only newly covered nodes are new sources in heap this round
// It only explores where these new sources can improve dist or (at equal dist) reduce pathEdgeCount
func multiSourceDijkstraIncremental(
	g *graph.Graph,
	remaining int,
	dist []int,
	prev []int,
	pathEdgeCount []int,
	newCovered []int,
) {

	// initialize a min-heap to select the node with best/shortest distance
	// this time we use a lazy approach instead of Decrease-Key approach like in Greedy based on Prim:
	// lazy approach: improved distances for the same node are pushed as new heap items (duplicates),
	//                stale items are skipped when popped because cur.dist > dist[u]
	// Why lazy here?
	// -> we rebuild a new heap in every round, not a single heap for the entire run
	// -> Decrease-Key approach needs a heapPointers slice of size n on every Dijkstra call (extra memory and O(n) setup time each round)
	// -> With our budget early-exits i.e. skips, many nodes never get pushed/popped, doing decrease-key on them would be wasted work
	h := &nodeDistMinHeap{}
	heap.Init(h)

	// push all newly covered nodes (from the last path) into the heap so they act as new sources
	// (their dist[source] is already 0)
	for _, source := range newCovered {
		heap.Push(h, nodeDistItem{node: source, dist: dist[source]})
	}

	// standard Dijkstra from new sources (with early exits)
	for h.Len() > 0 {

		cur := heap.Pop(h).(nodeDistItem)
		u := cur.node

		// ignore if this heap entry is stale (we already have a shorter dist[u])
		if cur.dist > dist[u] {
			continue
		}

		// scan all neighbors v of the newly added node u
		// if edge (u->v) is within budget and improves dist, update dist/prev/pathEdgeCount and push v into the heap
		for _, e := range g.AdjList[u] {

			v := e.To

			// new distance via u
			newDist := dist[u] + e.Cost

			// early exit: skip this distance update and heap-push if it would exceed the remaining budget
			if newDist > remaining {
				continue
			}

			// one more edge
			newPathEdgeCount := pathEdgeCount[u] + 1

			// take new distance if better, or same distance but fewer edges to reach the node
			if newDist < dist[v] || (newDist == dist[v] && newPathEdgeCount < pathEdgeCount[v]) {
				dist[v] = newDist
				prev[v] = u
				pathEdgeCount[v] = newPathEdgeCount
				heap.Push(h, nodeDistItem{node: v, dist: newDist})
			}
		}
	}
}

// "pickBestPathByAvgCost" selects the uncovered target node t whose shortest path stays within the remaining budget
// and minimizes average cost (avg = dist[t] / pathEdgeCount[t])
// If multiple targets have the same avg, prefer the one with more edges
// It reconstruct and returns the chosen path (edges in forward order starting from covered nodes to t) and its total cost
func pickBestPathByAvgCost(
	remaining int,
	dist []int,
	prev []int,
	pathEdgeCount []int,
	uncovered []int,
) ([]graph.EdgeWithFrom, int) {

	// constant "infinity" to check if dist slice has "infinity" entry (unreachable node)
	const INF = math.MaxInt

	// current best choice
	bestT := -1
	bestDist := math.MaxInt
	bestPathEdgeCount := 0

	// scan all currently uncovered nodes as candidate targets t
	for _, t := range uncovered {

		// skip target t if unreachable or over remaining budget
		if dist[t] == INF || dist[t] > remaining {
			continue
		}

		// pick first feasible candidate,
		// then keep the one with lower avg cost (dist[t] / pathEdgeCount[t]),
		// if equal, prefer target t whose path add more new edges (and simultaneously nodes) instead prefering smaller total cost
		if bestT == -1 || betterAvgCostRatio(dist[t], pathEdgeCount[t], bestDist, bestPathEdgeCount) {
			bestT = t
			bestDist = dist[t]
			bestPathEdgeCount = pathEdgeCount[t]
		}
	}

	// no feasible target
	if bestT == -1 {
		return nil, 0
	}

	// if feasible target found, build/reconstruct the path to bestT (forward order: prev[v] -> v)
	path := reconstructPathEdges(bestT, dist, prev, bestPathEdgeCount)

	return path, dist[bestT]
}

// "betterAvgCostRatio" decides if a candidate target path is better than the current best
// selection rule:
//  1. lower avg cost (dist/pathEdgeCount) first
//     -> compare dist/pathEdgeCount < bestDist/bestPathEdgeCount via cross-multiplication to avoid float rounding:
//     dist * bestPathEdgeCount < bestDist * pathEdgeCount
//  2. if equal, prefer target t whose path add more new edges (and simultaneously nodes) instead prefering smaller total cost
//     -> pathEdgeCount > bestPathEdgeCount
func betterAvgCostRatio(dist, pathEdgeCount, bestDist, bestPathEdgeCount int) bool {
	left := int64(dist) * int64(bestPathEdgeCount)
	right := int64(bestDist) * int64(pathEdgeCount)
	if left != right {
		return left < right
	}
	return pathEdgeCount > bestPathEdgeCount
}

// "reconstructPathEdges" builds/reconstruct the edge list for the shortest path to t using dist[] and prev[]
// Edges are oriented prev[v] -> v and the slice is in forward order (covered nodes -> ... -> t)
// It computes and returns the edges as EdgeWithFrom type
func reconstructPathEdges(t int, dist []int, prev []int, bestPathEdgeCount int) []graph.EdgeWithFrom {

	// preallocate bestPathEdgeCount (number of edges in path) for path slice
	path := make([]graph.EdgeWithFrom, bestPathEdgeCount)

	// go through the edges of the path from edge with endnode t to the edge with covered startnode
	// and reconstruct the path in forward order (covered startnodes -> ... -> t)
	v := t
	for i := bestPathEdgeCount - 1; i >= 0; i-- {
		u := prev[v]
		w := dist[v] - dist[u] // calculate cost/weight w of edge
		path[i] = graph.EdgeWithFrom{From: u, To: v, Cost: w}
		v = u
	}

	return path
}

//------------------------------ Min-Heap Definitions (for Dijkstra) ------------------------------

// "nodeDistItem" represents a node with its distance for the Min-Heap of Dijkstra
type nodeDistItem struct {
	node int
	dist int
}

// "nodeDistMinHeap" is a Min-Heap based on distance (dist) of nodes for Dijkstra
// it is used to always extract the node with cheapest distance next
type nodeDistMinHeap []nodeDistItem

// returns the number of items in the heap
func (h nodeDistMinHeap) Len() int {
	return len(h)
}

// priority rule (Min-Heap): smaller distances come first
func (h nodeDistMinHeap) Less(i, j int) bool {
	return h[i].dist < h[j].dist
}

// swaps two items in the heap
func (h nodeDistMinHeap) Swap(i, j int) {
	h[i], h[j] = h[j], h[i]
}

// pushes a new node (with the distance) into the heap
func (h *nodeDistMinHeap) Push(x interface{}) {
	*h = append(*h, x.(nodeDistItem))
}

// removes and returns the node with cheapest distance
func (h *nodeDistMinHeap) Pop() interface{} {
	old := *h
	n := len(old)
	*h = old[:n-1]
	return old[n-1]
}
