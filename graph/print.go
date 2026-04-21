package graph

import (
	"fmt"
	"sort"
)

// NOT important for bachelor thesis task, maybe just for testing
// "PrintGraph" displays the graph's adjacency list in a readable format (and number of nodes and edges)
func (g *Graph) PrintGraph() {

	if g == nil || g.NumNodes <= 0 {
		fmt.Println("Invalid graph input")
		return
	}

	fmt.Println()

	edgeCount := 0

	for node := 1; node <= g.NumNodes; node++ {

		neighbors := g.AdjList[node]

		// sort neighbors by end node
		sort.Slice(neighbors, func(i, j int) bool {
			if neighbors[i].To != neighbors[j].To {
				return neighbors[i].To < neighbors[j].To
			}
			// just for parallel edges to the same "To", but not needed for this project
			return neighbors[i].Cost < neighbors[j].Cost
		})

		// print sorted adjacency list
		fmt.Printf("%d -> [", node)
		for i, e := range neighbors {
			if i > 0 {
				fmt.Print(", ")
			}
			fmt.Printf("%d (cost=%d)", e.To, e.Cost)
		}
		fmt.Println("]")

		edgeCount += len(neighbors)
	}

	// each edge appears twice in an undirected graph
	edgeCount /= 2

	fmt.Println()
	fmt.Println("Number of nodes:", g.NumNodes)
	fmt.Println("Number of edges:", edgeCount)
	fmt.Println()
}
