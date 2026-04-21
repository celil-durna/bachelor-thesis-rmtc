/*
Note:

CMSA_bsf is a modified version of CMSA where the Solve-step is time-limited, so the MILP solver (Gurobi)
returns the best-so-far (bsf) solution for the subgraph E'.
This file contains no comments except where it differs from the original CMSA implementation (cmsa.go).
In cmsa.go, everything (the rest) is completely commented and explained.

Differences of CMSA_bsf to original CMSA:
- Additional parameter "milpTimeLimitSec": a separate time limit only for the MILP/Gurobi Solve-step per subgraph E'
- This time limit is passed to solve_milp.py as "time_limit", so Gurobi returns the best-so-far solution (bsf)
  within that limit (see solve_milp.py)
- If the global CMSA time left is smaller than MILP timelimit, use that smaller value
- No context.WithTimeout/CommandContext in the solve-step, so the MILP can stop by its own time limit and still
  return its best solution found so far

IMPORTANT: If the command to run the program fails, you might need to change "python" to "python3" in exec.Command (line 173)

*/

package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"encoding/json"
	"fmt"
	"os/exec"
	"time"
)

//--------------------------------------- CMSA_bsf Algorithm ----------------------------------------

func CMSA_bsf(
	g *graph.Graph,
	root int,
	budget int,
	nA int,
	ageMax int,
	dRate float64,
	timeLimitSec float64,
	milpTimeLimitSec float64, // additional parameter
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
	if milpTimeLimitSec <= 0 {
		fmt.Println("Invalid milp timelimit input")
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

		//------------- (3) Solve (MILP on subgraph E' with extra timelimit to get bsf) -------------

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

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

		// additional time-limit for Python to solve the MILP via Gurobi
		// -> This time limit will be passed to solve_milp.py as "time_limit", so Gurobi returns the best-so-far solution
		//    within that limit
		// If the remaining global CMSA timelimit is smaller than MILP timelimit, use that smaller remaining timelimit
		remaining := time.Until(deadline).Seconds()
		if remaining <= 0 {
			return bestTree, bestTotalCost, bestNodeCount
		}
		solveLimit := milpTimeLimitSec
		if remaining < solveLimit {
			solveLimit = remaining
		}
		milpSolverInput["time_limit"] = solveLimit

		jsonData, err := json.Marshal(milpSolverInput)
		if err != nil {
			fmt.Println("Error: Could not encode data to JSON format:", err)
			return nil, 0, 0
		}

		// no CommandContext here so the MILP can stop by its own time limit and still return its best solution found so far
		cmd := exec.Command("python", pythonScriptPath) // or "python3" if "python" does not work

		stdin, err := cmd.StdinPipe()
		if err != nil {
			fmt.Println("Error: Could not open pipe to Python script (stdin):", err)
			return nil, 0, 0
		}

		go func() { defer stdin.Close(); _, _ = stdin.Write(jsonData) }()

		output, err := cmd.Output()
		if err != nil {
			fmt.Println("Error: Failed to run Python script:", err)
			return nil, 0, 0
		}

		var res pyResult
		err = json.Unmarshal(output, &res)
		if err != nil {
			fmt.Println("Error: Could not parse JSON output from Python script:", err)
			return nil, 0, 0
		}

		// TIME_LIMIT but no feasible solution returned: skip Adapt step so we don`t age all edges because the solver had no time
		if res.NodeCount == 0 && len(res.Edges) == 0 && res.Status == "TIME_LIMIT" {
			continue
		}

		//-------------- (3) Solve (compare current solution with global bsf-solution) --------------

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
