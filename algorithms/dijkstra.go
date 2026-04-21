// dijkstra used by min_excess_greedy.go and cmsa_pruning.go

package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"container/heap"
)

//------------------------------------ Dijkstra (Decrease-Key) -------------------------------------

// "dijkstra" computes shortest path distances dist[] and parent pointers prev[] from a given source node
// it uses a Decrease-Key min-heap (like in greedy alg based on Prim): at most one heap item per node, updated via heap.Fix
func dijkstra(g *graph.Graph, source int) *dijkstraResult {

	n := g.NumNodes

	// dist[v] = shortest distance from source to v
	// prev[v] = predecessor of v on the shortest path (points toward the source)
	dist := make([]int, n+1)
	prev := make([]int, n+1)

	// initialize dist and prev slices
	for i := 1; i <= n; i++ {
		dist[i] = INF
		prev[i] = -1
	}
	dist[source] = 0

	// done[v] == true means dist[v] is final (we already popped v from the heap)
	done := make([]bool, n+1)

	// we need heapPointers slice for the Decrease-Key operation in the min-heap
	// heapPointers[v] stores the pointer to v`s heap item (nil if v is not in heap or already finalized)
	// purpose: O(1) access to the item so we can update item.cost and call heap.Fix(h, item.index)
	heapPointers := make([]*dijkstraItem, n+1)

	// initialize min-heap ordered by current distances
	h := &dijkstraMinHeap{}
	heap.Init(h)

	// Start: push source into the heap
	sourceItem := &dijkstraItem{to: source, cost: 0}
	heap.Push(h, sourceItem)
	heapPointers[source] = sourceItem

	// Main Loop: get the currently closest unfinished node and relax its outgoing edges
	for h.Len() > 0 {

		// extract-min: node u with the smallest current distance
		currBest := heap.Pop(h).(*dijkstraItem)
		u := currBest.to

		done[u] = true
		heapPointers[u] = nil

		// relax all edges u -> v
		for _, neighbor := range g.AdjList[u] {

			v := neighbor.To
			if done[v] {
				continue
			}

			// candidate distance via u
			newDist := dist[u] + neighbor.Cost

			// if we found an improvement, update dist/prev and update the heap distance for v
			if newDist < dist[v] {

				dist[v] = newDist
				prev[v] = u

				// 1) Push: first time v gets a heap item
				if heapPointers[v] == nil {
					heapItemV := &dijkstraItem{to: v, cost: newDist}
					heap.Push(h, heapItemV)
					heapPointers[v] = heapItemV

					// 2) Decrease-Key: improve existing heap item and reheapify via heap.Fix
				} else {
					heapPointers[v].cost = newDist
					heap.Fix(h, heapPointers[v].index)
				}
			}
		}
	}

	return &dijkstraResult{dist: dist, prev: prev}
}

//------------------------------ Min-Heap Definitions (for Dijkstra) -------------------------------

// "dijkstraItem" is the heap item for a node "to" which represents its current best distance in Dijkstra
// "to" represents the node id of the item
// "cost" represents the current best known distance dist[to] from the source
// "index" represents the current position inside the heap slice, updated by Swap/Push/Pop and used by heap.Fix for Decrease-Key
type dijkstraItem struct {
	to    int
	cost  int
	index int
}

// "dijkstraMinHeap" is a min-heap of pointers to dijkstraItem based on costs/distances
type dijkstraMinHeap []*dijkstraItem

// returns the number of items in the heap
func (h dijkstraMinHeap) Len() int {
	return len(h)
}

// priority rule (Min-Heap): smaller distances come first
func (h dijkstraMinHeap) Less(i, j int) bool {
	if h[i].cost != h[j].cost {
		return h[i].cost < h[j].cost
	}
	return h[i].to < h[j].to // optional: if distances are equal, pick the smaller target node id -> deterministic for testing/debugging
}

// swaps two items in the heap slice and updates their index (for Decrease-Key)
func (h dijkstraMinHeap) Swap(i, j int) {
	h[i], h[j] = h[j], h[i]
	h[i].index = i
	h[j].index = j
}

// pushes a new *dijkstraItem item into the heap
// sets its index to the current length (appended at end), then container/heap will reheapify and keep item.index updated through Swap calls
func (h *dijkstraMinHeap) Push(x interface{}) {
	it := x.(*dijkstraItem)
	it.index = len(*h)
	*h = append(*h, it)
}

// removes and returns the minimum item (node with smallest distance)
// container/heap has already swapped the first item (the minimum) with the last item
// and reheapified the range [0...n-2], so the minimum item is now at the end
func (h *dijkstraMinHeap) Pop() interface{} {
	old := *h
	n := len(old)
	it := old[n-1]
	it.index = -1 // optional: mark its index as -1 for testing/debugging
	*h = old[:n-1]
	return it
}
