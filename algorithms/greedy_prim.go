package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"container/heap"
	"fmt"
)

//---------------------------- Greedy Algorithm based on Prim  ----------------------------

// Computes a heuristic solution for the Rooted MTC (RMTC) Problem
// RMTC Goal: Find a tree rooted at r, with total cost at most B, that covers as many nodes as possible
// "GreedyPrim" uses greedy approach: In each step, add the cheapest edge that connects the current tree
// to an uncovered node, as long as total cost stays <= B
// Returns: the selected edges of the tree, the total cost of the tree, and the number of nodes
func GreedyPrim(g *graph.Graph, root int, budget int) ([]graph.EdgeWithFrom, int, int) {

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

	// slice that will contain the final edges (as EdgeWithFrom type) of the tree
	// preallocate capacity: n-1 edges because n nodes in best case
	tree := make([]graph.EdgeWithFrom, 0, n-1)

	// will contain the total cost of the tree at the end
	// also used to check if adding the next edge would exceed B
	totalCost := 0

	// slice that keeps track of which node have already been included in the tree
	// indices represent the nodes and start at 1 (not 0) -> thats why we allocate n+1 so indices 1...n are valid
	// every index holds a bool (default is false) -> true means that the node is inluded in the tree
	covered := make([]bool, n+1)

	// initialize a min-heap to select the best border edge (=edge that has one covered endpoint in the current tree and one uncovered endpoint outside)
	// min-heap of pointers to "borderEdgeItem"-items and ordered by edge cost
	// we use a Decrease-Key approach: improvements update the heap item cost, parent and index in-place (one heap item per target node) -> heap size <= n
	// lazy approach would push duplicates and heap would also contain stale edges which we would skip on pop via covered[v] -> heap size <= m
	h := &borderEdgeMinHeap{}
	heap.Init(h)

	// we need heapPointers slice for the Decrease-Key operation in the min-heap
	// it stores for each target node v, the pointer to v`s heap item (nil if not in heap)
	// purpose: O(1) access to the item so we can update item.cost, item.from (parent) and call heap.Fix(h, item.index)
	heapPointers := make([]*borderEdgeItem, n+1)

	// START: mark root as included in the tree and initialize candidates from the root
	// push heap item (with root as parent and cost of cheapest edge) for all nodes adjacent to the root
	// and add the pointer to the heap item to heapPointers
	covered[root] = true
	for _, neighbor := range g.AdjList[root] {
		v := neighbor.To
		// edge from root to the target node v found for the first time
		if heapPointers[v] == nil {
			heapItemV := &borderEdgeItem{from: root, to: v, cost: neighbor.Cost}
			heap.Push(h, heapItemV)
			heapPointers[v] = heapItemV
			// the following condition and codeblock is not strictly needed unless parallel edges exist
			// in this case, Decrease-Key: we update the heap item (just cost of cheaper edge) and index in heap with heap.Fix (reheapify)
		} else if neighbor.Cost < heapPointers[v].cost {
			heapPointers[v].cost = neighbor.Cost
			heap.Fix(h, heapPointers[v].index)
		}
	}

	// MAIN LOOP: grow the tree while edges are available (in min heap)
	for h.Len() > 0 {

		// get the cheapest candidate edge (from min-heap)
		currBestEdge := heap.Pop(h).(*borderEdgeItem)

		// target node u of the cheapest candidate edge
		u := currBestEdge.to

		// not strictly needed for correctness of algorithm but kept for testing/debugging
		// after popping a edge with target node u, it will not appear in the heap again, so we clear its pointer (set to nil)
		heapPointers[u] = nil

		// budget check: stop right before exceeding B (with cost of new edge)
		if totalCost+currBestEdge.cost > budget {
			break
		}

		// add the edge to the tree and mark target node u as included in the tree
		e := graph.EdgeWithFrom{From: currBestEdge.from, To: u, Cost: currBestEdge.cost}
		tree = append(tree, e)
		totalCost += currBestEdge.cost
		covered[u] = true

		// optional quick check: if budget is exactly reached, stop -> skips the last (otherwise useless) neighbor scan
		if totalCost == budget {
			break
		}

		// scan all neighbors of the newly added node u
		// for each uncovered neighbor v there are two cases:
		//  1) First time insertion (Push): v has no heap item yet (heapPointers[v] == nil)
		//     -> create a heap item for v with the current edge (u->v) as its initial best with its cost and parent u,
		//        and store the pointer in heapPointers[v] so we can later do Decrease-Key
		//  2) Improvement (Decrease-Key): v already has a heap item and the new edge (u->v) is cheaper than the current best cost for v
		//     -> improve the item`s cost and update the parent (now u) in the heap and reheapify with
		//        heap.Fix(h, heapPointers[v].index) using the item`s current heap index to do Decrease-Key
		for _, neighbor := range g.AdjList[u] {

			v := neighbor.To

			if covered[v] {
				continue
			}

			if heapPointers[v] == nil {
				// 1) Push
				heapItemV := &borderEdgeItem{from: u, to: v, cost: neighbor.Cost} // pointer to heap item for v
				heap.Push(h, heapItemV)
				heapPointers[v] = heapItemV

			} else if neighbor.Cost < heapPointers[v].cost {
				// 2) Decrease-Key
				heapPointers[v].from = u
				heapPointers[v].cost = neighbor.Cost
				heap.Fix(h, heapPointers[v].index)
			}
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

//--------------------------------- Min-Heap Definitions ----------------------------------

// "borderEdgeItem" is the heap item for a target node "to" which represents a border edge ("from"->"to")
// "from" represents the current best parent of "to"
// "to" represents the target node of the item
// "cost" represents the current best border edge cost to reach "to" from the current tree
// "index" represents the current position inside the heap slice, updated by Swap/Push/Pop and used by heap.Fix for Decrease-Key
type borderEdgeItem struct {
	from  int
	to    int
	cost  int
	index int
}

// "borderEdgeMinHeap" is a min-heap of pointers to borderEdgeItem based on edge cost
type borderEdgeMinHeap []*borderEdgeItem

// returns the number of items in the heap
func (h borderEdgeMinHeap) Len() int {
	return len(h)
}

// priority rule (Min-Heap): edges with smaller cost come first
func (h borderEdgeMinHeap) Less(i, j int) bool {
	if h[i].cost != h[j].cost {
		return h[i].cost < h[j].cost
	}
	return h[i].to < h[j].to // optional: if costs are equal, pick the smaller target node id -> deterministic for testing/debugging
}

// swaps two items in the heap slice and updates their index (for Decrease-Key)
func (h borderEdgeMinHeap) Swap(i, j int) {
	h[i], h[j] = h[j], h[i]
	h[i].index = i
	h[j].index = j
}

// pushes a new *borderEdgeMinHeap item into the heap
// sets its index to the current length (appended at end), then container/heap will reheapify and keep item.index updated through Swap calls
func (h *borderEdgeMinHeap) Push(x interface{}) {
	it := x.(*borderEdgeItem)
	it.index = len(*h)
	*h = append(*h, it)
}

// removes and returns the minimum item (cheapest edge)
// container/heap has already swapped the first item (cheapest edge) with the last item and reheapified on [0...n-2],
// so here we remove and return the last *borderEdgeItem item (cheapest edge) from the heap
func (h *borderEdgeMinHeap) Pop() interface{} {
	old := *h
	n := len(old)
	it := old[n-1]
	it.index = -1 // optional: mark its index as -1 for testing/debugging
	*h = old[:n-1]
	return it
}
