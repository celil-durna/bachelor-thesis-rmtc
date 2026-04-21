/*
Note:

CMSA_pruning is a modified version of CMSA where we prune the subgraph E' before solving MILP in the Solve-step.
This file contains no comments except where it differs from the original CMSA implementation (cmsa.go).
In cmsa.go, everything (the rest) is completely commented and explained.

Differences of CMSA_pruning to original CMSA:
- Before solving the MILP in the Solve-step, we prune the current edge set E' to reduce the MILP size.
- Pruning rules:
  1) After running Dijkstra on the current subgraph G' = (V, E') starting at the root,
     keep only reachable nodes v, i.e. with shortest path distance dist[root->v] <= budget
  2) Remove all edges (u,v) from E' where u or v is not reachable within the budget, and also remove edges with cost > budget.
     (This also removes all components not connected to the root. We also delete their age entries to keep age map consistent with E'.)

IMPORTANT: If the command to run the program fails, you might need to change "python" to "python3" in exec.Command (line 194).

*/

package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"context"
	"encoding/json"
	"fmt"
	"os/exec"
	"time"
)

//------------------------------------- CMSA_pruning Algorithm --------------------------------------

func CMSA_pruning(
	g *graph.Graph,
	root int,
	budget int,
	nA int,
	ageMax int,
	dRate float64,
	timeLimitSec float64,
) ([]graph.EdgeWithFrom, int, int) {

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
	if timeLimitSec <= 0 {
		fmt.Println("Invalid timelimit input")
		return nil, 0, 0
	}
	if nA <= 0 {
		fmt.Println("Invalid n_a input")
		return nil, 0, 0
	}
	if ageMax < 0 {
		fmt.Println("Invalid age_max input")
		return nil, 0, 0
	}
	if dRate < 0 || dRate > 1 {
		fmt.Println("Invalid d_rate input")
		return nil, 0, 0
	}

	start := time.Now()

	deadline := start.Add(time.Duration(timeLimitSec * float64(time.Second)))

	pythonScriptPath := findPythonPath()
	if pythonScriptPath == "" {
		fmt.Println("Error: solve_milp.py not found in expected locations")
		return nil, 0, 0
	}

	edgeCostMap := buildEdgeCostMap(g)

	Eprime := make(map[pair]struct{})

	var exists struct{}

	age := make(map[pair]int)

	var bestTree []graph.EdgeWithFrom
	bestTotalCost, bestNodeCount := 0, 0

	//------------------------------------------ MAIN LOOP ------------------------------------------

	for {

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		//-------------------------------- (1) Construct & (2) Merge --------------------------------

		for range nA {

			if time.Now().After(deadline) {
				return bestTree, bestTotalCost, bestNodeCount
			}

			// "generateRandomTree" is in cmsa.go
			S := generateRandomTree(g, root, budget, dRate)

			for _, e := range S {
				u, v := e.From, e.To
				if u > v {
					u, v = v, u
				}
				k := pair{u, v}
				if _, ok := Eprime[k]; !ok {
					Eprime[k] = exists
					age[k] = 0
				}
			}
		}

		if len(Eprime) == 0 {
			continue
		}

		//----------------------------- (3) Solve (MILP on subgraph E') -----------------------------

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		//----------------------- Pruning of E' -----------------------

		// build subgraph as "Graph" type from E' so we can run Dijkstra on it
		subgraph := graph.NewGraph(g.NumNodes)
		for e := range Eprime {
			subgraph.AddEdge(e.U, e.V, edgeCostMap[e])
		}

		// dijkstra from root on the current subgraph to get dist slices
		resDijkstra := dijkstra(subgraph, root)

		// mark nodes as reachable which are within the budget
		// all components not connected to the root have nodes with dist[v] = INF, and thus also not reachable
		reachable := make([]bool, g.NumNodes+1)
		for v := 1; v <= g.NumNodes; v++ {
			if resDijkstra.dist[v] <= budget {
				reachable[v] = true
			}
		}

		// remove edges not completely inside the reachable set, and also remove edges with cost > budget
		for e := range Eprime {
			if !reachable[e.U] || !reachable[e.V] || edgeCostMap[e] > budget {
				delete(Eprime, e)
				delete(age, e) // keep age map consistent with E'
			}
		}

		// if pruning removed everything, skip Solve/Adapt step this round
		if len(Eprime) == 0 {
			continue
		}

		//-------------------------------------------------------------

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		// create the Python edge list with all edges from (pruned) E' exactly once per (u,v)
		edges := make([]solverEdgeJSON, 0, len(Eprime))
		for p := range Eprime {
			edges = append(edges, solverEdgeJSON{U: p.U, V: p.V, Cost: edgeCostMap[p]})
		}

		milpSolverInput := map[string]interface{}{
			"root":      root,
			"budget":    budget,
			"num_nodes": g.NumNodes,
			"edges":     edges,
		}

		jsonData, err := json.Marshal(milpSolverInput)
		if err != nil {
			fmt.Println("Error: Could not encode data to JSON format:", err)
			return nil, 0, 0
		}

		ctx, cancel := context.WithTimeout(context.Background(), time.Until(deadline))
		cmd := exec.CommandContext(ctx, "python", pythonScriptPath) // or "python3" if "python" does not work

		stdin, err := cmd.StdinPipe()
		if err != nil {
			cancel()
			fmt.Println("Error: Could not open pipe to Python script (stdin):", err)
			return nil, 0, 0
		}

		go func() { defer stdin.Close(); _, _ = stdin.Write(jsonData) }()

		output, err := cmd.Output()
		cancel()

		if err != nil {
			if ctx.Err() == context.DeadlineExceeded {
				return bestTree, bestTotalCost, bestNodeCount
			}
			fmt.Println("Error: Failed to run Python script:", err)
			return nil, 0, 0
		}

		var res pyResult
		err = json.Unmarshal(output, &res)
		if err != nil {
			fmt.Println("Error: Could not parse JSON output from Python script:", err)
			return nil, 0, 0
		}

		//----------------- (3) Solve (compare current solution with bsf-solution) ------------------

		improved := res.NodeCount > bestNodeCount || (res.NodeCount == bestNodeCount && res.TotalCost < bestTotalCost)

		inOpt := make(map[pair]struct{}, len(res.Edges))

		var improvedTree []graph.EdgeWithFrom
		if improved {
			improvedTree = make([]graph.EdgeWithFrom, 0, len(res.Edges))
		}

		for _, e := range res.Edges {
			u, v := e[0], e[1]
			if u > v {
				u, v = v, u
			}
			k := pair{u, v}
			inOpt[k] = exists

			if improved {
				c := edgeCostMap[k]
				improvedTree = append(improvedTree, graph.EdgeWithFrom{From: e[0], To: e[1], Cost: c})
			}
		}

		if improved {
			bestTree, bestTotalCost, bestNodeCount = improvedTree, res.TotalCost, res.NodeCount
		}

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		//---------------------------------------- (4) Adapt ----------------------------------------

		for e := range Eprime {
			if _, ok := inOpt[e]; ok {
				age[e] = 0
			} else {
				age[e]++
			}
			if age[e] > ageMax {
				delete(Eprime, e)
				delete(age, e)
			}
		}
	}
}
