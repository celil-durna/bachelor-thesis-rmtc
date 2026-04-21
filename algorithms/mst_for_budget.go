package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"container/heap"
)

// MSTCostPrim calculates the total cost of the MST via prim
// it uses the same min-heap from GreedyPrim
// Returns: the total cost of the MST (and true if the graph is connected)
func MSTCostPrim(g *graph.Graph, root int) (int, bool) {

	// input validation
	if g == nil || g.NumNodes <= 0 {
		return 0, false
	}
	if root < 1 || root > g.NumNodes {
		return 0, false
	}

	// number of nodes in graph g
	n := g.NumNodes

	// will contain the total cost of the mst at the end
	mstCost := 0

	// slice that keeps track of which node have already been included in the tree
	covered := make([]bool, n+1)

	// min-heap of current border edges (Decrease-Key like GreedyPrim)
	h := &borderEdgeMinHeap{}
	heap.Init(h)
	heapPointers := make([]*borderEdgeItem, n+1) // for decrease-key like GreedyPrim

	// START: all neigbors of root in min-heap
	covered[root] = true
	coveredCount := 1
	for _, neighbor := range g.AdjList[root] {
		v := neighbor.To
		if heapPointers[v] == nil {
			heapItemV := &borderEdgeItem{from: root, to: v, cost: neighbor.Cost}
			heap.Push(h, heapItemV)
			heapPointers[v] = heapItemV
			// the following condition and codeblock is not strictly needed unless parallel edges exist
		} else if neighbor.Cost < heapPointers[v].cost {
			heapPointers[v].cost = neighbor.Cost
			heap.Fix(h, heapPointers[v].index)
		}
	}

	// MAIN LOOP: grow the tree while edges are available (in min heap)
	for h.Len() > 0 {

		currBestEdge := heap.Pop(h).(*borderEdgeItem)

		u := currBestEdge.to

		heapPointers[u] = nil

		// add edge cost
		mstCost += currBestEdge.cost
		covered[u] = true
		coveredCount++

		// all uncovered neigbors of node u in min-heap and update via decrease-key if better edge
		for _, neighbor := range g.AdjList[u] {
			v := neighbor.To
			if covered[v] {
				continue
			}
			if heapPointers[v] == nil {
				heapItemV := &borderEdgeItem{from: u, to: v, cost: neighbor.Cost}
				heap.Push(h, heapItemV)
				heapPointers[v] = heapItemV
			} else if neighbor.Cost < heapPointers[v].cost {
				heapPointers[v].from = u
				heapPointers[v].cost = neighbor.Cost
				heap.Fix(h, heapPointers[v].index)
			}
		}
	}

	// "is connected", if all nodes are covered
	isConnected := (coveredCount == n)

	return mstCost, isConnected
}
