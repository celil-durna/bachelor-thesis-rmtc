// types used by exact.go, cmsa.go, cmsa_bsf.go: and cmsa_pruning.go:

package algorithms

// "solverEdgeJSON" represents the json edge type we send to solve_milp.py
// each undirected edge appears once
type solverEdgeJSON struct {
	U    int `json:"u"`
	V    int `json:"v"`
	Cost int `json:"cost"`
}

// "pair" represents an undirected edge with U < V
// used for edgeCostMap -> maps edge to cost
type pair struct{ U, V int }

// "pyResult" represents the JSON structure returned by solve_milp.py
type pyResult struct {
	Status    string  `json:"status"`     // "OPTIMAL" | "TIME_LIMIT" | "INFEASIBLE" | "OTHER"
	NodeCount int     `json:"node_count"` // number of selected nodes
	TotalCost int     `json:"total_cost"` // sum of costs of selected edges
	Edges     [][]int `json:"edges"`      // list of undirected selected edges as [u,v] pairs
}
