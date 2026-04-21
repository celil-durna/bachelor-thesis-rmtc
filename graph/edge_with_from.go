package graph

// "EdgeWithFrom" represents an undirected weighted edge
// it explicitly stores the start node too
// and not like "Edge" type which just stores end node and weight to save memory because we just need "Edge" it in the adjacency list
// "EdgeWithFrom" is used in every algorithm to store the edges
// "From" is the start node, "To" is the end node, "Cost" is the edge weight
type EdgeWithFrom struct {
	From int
	To   int
	Cost int
}
