/*
Note:

To solve the exact rooted Max Tree Coverage (RMTC) problem, optionally under a time limit, with MILP,
I used a Python script that uses Gurobi, instead of implementing everything directly in Go.

Why?
Implementing Mixed Integer Linear Programming (MILP) in Go is difficult:
- Go has no built-in or widely used libraries for MILP modeling -> also not for Gurobi
- While it's technically possible to use external solvers like Gurobi in Go (via cgo), it's very complex,
  requires working with low-level C bindings, and is generally not beginner-friendly, other methods are also too complex

But Python on the other hand has really good MILP support.
Gurobi provides a clean, high-level Python API that makes building and solving MILP models much easier and more readable.

So instead of trying to force MILP logic into Go,
I kept my Go program as the main driver and used Python only for solving the MILP.
The two parts communicate through JSON (stdin/stdout).

How the Go–Python communication works:
1. Go reads the graph (adjacency list) and builds a JSON input for RMTC
2. Go starts the Python script solve_milp.py and sends the JSON via stdin
3. Python solves the MILP with Gurobi and prints the RMTC solution as JSON (status, node_count, total_cost, edges)
4. Go reads that JSON from stdout and returns (tree, totalCost, numNodes)

---------------------------------

Requirements to run the code:
- Go Version 1.23.4 installed
- A valid Gurobi installation (with license)
  -> free for students: https://www.gurobi.com/features/academic-named-user-license/
- Python 3.13.1 or higher installed
- The `gurobipy` Python package (Gurobi’s official API)
  -> Install with: `pip install gurobipy`

IMPORTANT: If the command to run the program fails, you might need to change "python" to "python3" in exec.Command (line 139)

*/

package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"encoding/json"
	"fmt"
	"os/exec"
	"time"
)

//-------------------------------------- Exact Algorithm --------------------------------------

// Computes an exact solution for the Rooted MTC (RMTC) Problem
// RMTC Goal: Find a tree rooted at r, with total cost at most B, that covers as many nodes as possible
// "ExactRMTC" calls the Python MILP solver (Gurobi) to compute the solution
// Optional time limit: nil means no limit, otherwise >0 seconds -> it returns the best solution found so far
// Returns: the selected edges of the tree, the total cost of the tree, and the number of nodes
func ExactRMTC(g *graph.Graph, root int, budget int, timeLimitSec *float64) ([]graph.EdgeWithFrom, int, int) {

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

	// for timeLimitSec input: only nil means "no limit" -> if provided, it must be > 0
	useLimit := timeLimitSec != nil
	if useLimit && *timeLimitSec <= 0 {
		fmt.Println("Invalid time limit input (use nil for no limit, or >0 seconds)")
		return nil, 0, 0
	}

	// If a time limit is provided, record when RMTCExact started
	// and convert the limit from seconds (float64) to time.Duration
	// Later, right before starting the MILP, we will compute "remaining := time.Until(start.Add(timeLimitDur))"
	// to pass only the remaining time as the timelimit to python/gurobi
	var start time.Time
	var timeLimitDur time.Duration
	if useLimit {
		start = time.Now()
		timeLimitDur = time.Duration(*timeLimitSec * float64(time.Second))
	}

	// dynamically find the path to the Python script
	// this makes sure the script can be found regardless of where the Go program is run from
	// (in bachelorarbeit-rmtc folder for main.go or in testing folder for test.go)
	pythonScriptPath := findPythonPath()
	if pythonScriptPath == "" {
		fmt.Println("Error: solve_milp.py not found in expected locations")
		return nil, 0, 0
	}

	// build a edgeCostMap: maps undirected edge pairs (u<v) to their costs
	// not needed for this project, but parallel edges are also covered -> chooses minimum edge cost for the edge pair
	edgeCostMap := buildEdgeCostMap(g)

	// create the Python edge list exactly once per (u,v) with the minimal cost
	// the edge type solverEdgeJSON matches the JSON schema expected by solve_milp.py
	edges := make([]solverEdgeJSON, 0, len(edgeCostMap))
	for pair, cost := range edgeCostMap {
		edges = append(edges, solverEdgeJSON{U: pair.U, V: pair.V, Cost: cost})
	}

	// build the input map expected by solve_milp.py
	milpSolverInput := map[string]interface{}{
		"root":      root,
		"budget":    budget,
		"num_nodes": g.NumNodes,
		"edges":     edges, // list of solverEdgeJSON-edges
	}

	// If a time limit is provided, compute the remaining time after the other Go setups
	// and add the timelimit to the input map expected by solve_milp.py
	if useLimit {
		remaining := time.Until(start.Add(timeLimitDur))
		if remaining <= 0 {
			return nil, 0, 0
		}
		milpSolverInput["time_limit"] = remaining.Seconds()
	}

	// convert the milpSolverInput map into a JSON-formatted byte slice
	// this JSON will be sent to the Python script
	jsonData, err := json.Marshal(milpSolverInput)
	if err != nil {
		fmt.Println("Error: Could not encode data to JSON format:", err)
		return nil, 0, 0
	}

	// create the command to run the Python script
	// the script is located at "algorithms/solve_milp.py" from project root
	cmd := exec.Command("python", pythonScriptPath) // or "python3" if "python" does not work

	// open a pipe to the standard input of the script so we can send JSON data
	stdin, err := cmd.StdinPipe()
	if err != nil {
		fmt.Println("Error: Could not open pipe to Python script (stdin):", err)
		return nil, 0, 0
	}

	// send the JSON graph data to the Python script via stdin (in a separate goroutine)
	// (this avoids blocking if the Python process is still starting up)
	go func() { defer stdin.Close(); _, _ = stdin.Write(jsonData) }()

	// run the Python script and read its output (expected to be a JSON object with the solution)
	output, err := cmd.Output()
	if err != nil {
		fmt.Println("Error: Failed to run Python script:", err)
		return nil, 0, 0
	}

	// decode the JSON output from the Python script into pyResult
	// (with output status, number of nodes, total cost, the edges in the tree)
	var res pyResult
	err = json.Unmarshal(output, &res)
	if err != nil {
		fmt.Println("Error: Could not parse JSON output from Python script:", err)
		return nil, 0, 0
	}

	// no feasible solution (e.g. TIME_LIMIT without a solution or INFEASIBLE status)
	if len(res.Edges) == 0 && res.NodeCount == 0 {
		return nil, 0, 0
	}

	// rebuild the tree as []graph.EdgeWithFrom using the costs from edgeCostMap
	tree := make([]graph.EdgeWithFrom, 0, len(res.Edges))
	for _, e := range res.Edges { // res.Edges are undirected (u,v) pairs (not necessarily u<v)
		c := edgeCost(edgeCostMap, e[0], e[1]) // cost of edge (u,v) = (e[0],e[1])
		tree = append(tree, graph.EdgeWithFrom{From: e[0], To: e[1], Cost: c})
	}

	return tree, res.TotalCost, res.NodeCount
}
