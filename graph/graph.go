package graph

// "Edge" represents an undirected weighted edge (in the adjaceny list)
// "To" is the end node, "Cost" is the edge weight
// "From" is not needed because the starting nodes are represented by the first dimension of the adjaceny list
type Edge struct {
	To   int
	Cost int
}

// graph structure using adjacency list
// "Graph" represents a undirected weighted graph with a specified number of nodes and an adjacency list
// "NumNodes" is the number of nodes, "AdjList" is the adjacency list
// the adjacency list is a slice of slices where the first dimension is the node and the second dimension is a slice/array of edges (with end node and weight)
type Graph struct {
	NumNodes int
	AdjList  [][]Edge
}

// "NewGraph" initializes a new graph with a given number of nodes
// the adjacency list is created as an empty 2D slice with 1-based indexing for nodes (1...numNodes)
func NewGraph(numNodes int) *Graph {
	g := &Graph{
		NumNodes: numNodes,
		AdjList:  make([][]Edge, numNodes+1), // slice with capacity for all nodes (1...numNodes)
	}
	// all nodes are initialized (to ensure nodes with degree 0 are also included later)
	for i := 1; i <= numNodes; i++ {
		g.AdjList[i] = []Edge{}
	}
	return g
}

// "AddEdge" adds an undirected edge between node u and node v with the given cost
// both nodes are added to each other's adjacency lists (because undirected graph)
func (g *Graph) AddEdge(u, v, cost int) {
	g.AdjList[u] = append(g.AdjList[u], Edge{To: v, Cost: cost})
	g.AdjList[v] = append(g.AdjList[v], Edge{To: u, Cost: cost})
}
