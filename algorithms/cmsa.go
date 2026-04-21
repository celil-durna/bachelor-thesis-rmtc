/*
Note:

This file uses the same Go <-> Python bridge as in exact.go:
- JSON over stdin/stdout to call solve_milp.py (see the "Note" in exact.go for full details)

What`s different here vs exact.go:
- We solve MILP on a subgraph E′ (built from random trees), not the full graph
- The time limit is enforced in Go via a context deadline -> we do not pass "time_limit" to Python here
  (Python runs without an internal limit and keeps solving the MILP for E' until it returns the optimal solution)

// For the reasons why we use Python, how the Go-Python communication works, and the requirements to run the code,
// see the note at the top of exact.go

IMPORTANT: If the command to run the program fails, you might need to change "python" to "python3" in exec.Command (line 216)

*/

package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"context"
	"encoding/json"
	"fmt"
	"math"
	"math/rand"
	"os/exec"
	"time"
)

//----------------------------------------- CMSA Algorithm ------------------------------------------

// Computes a heuristic solution for the Rooted MTC (RMTC) Problem
// RMTC Goal: Find a tree rooted at r, with total cost at most B, that covers as many nodes as possible
// "CMSA" iterates four stages:
// 1) Construct (generate random trees),
// 2) Merge (merge edges of generated trees into E′),
// 3) Solve (run MILP only on the subgraph E′),
// 4) Adapt (update ages of edges and remove edges from E' which are not used by the MILP solution)
// nA (int): number of random trees generated per Construct stage
// ageMax (int >= 0): number of Adapt rounds an edge can be unused before we remove it
// dRate (float in [0,1]): greediness/randomness threshold used in generateRandomTree() (see that function for details)
// Time limit: enforced in Go via context deadline -> we do not pass a time_limit to Python here like in exact.go
// Returns: the selected edges of the tree, the total cost of the tree, and the number of nodes
func CMSA(
	g *graph.Graph,
	root int,
	budget int,
	nA int,
	ageMax int,
	dRate float64,
	timeLimitSec float64,
) ([]graph.EdgeWithFrom, int, int) {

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

	// CMSA start time
	// used to compute the deadline
	start := time.Now()

	// compute an absolute deadline: start time + timeLimitSec seconds
	// timeLimitSec is a float64 in seconds -> convert to time.Duration (ns-based) and add to start
	deadline := start.Add(time.Duration(timeLimitSec * float64(time.Second)))

	// dynamically find the path to the Python script
	// this makes sure the script can be found regardless of where the Go program is run from
	// (in bachelorarbeit-rmtc folder for main.go or in testing folder for test.go)
	pythonScriptPath := findPythonPath()
	if pythonScriptPath == "" {
		fmt.Println("Error: solve_milp.py not found in expected locations")
		return nil, 0, 0
	}

	// build a edgeCostMap: maps undirected edge pairs (u<v) to their costs
	// not needed for this project, but parallel edges are also covered -> chooses minimum edge edgeCostMap for the edge pair
	edgeCostMap := buildEdgeCostMap(g)

	// E': set of candidate undirected edges -> edges (u,v) are just stored one way (u<v)
	// We use map[pair]struct{} as a set: struct{} is a 0-byte membership marker
	// We, on purpose, do not use map[pair]bool: a bool costs value space per entry while we only need membership
	// Later we will merge all edges from the generated trees into E'
	// so we can solve the MILP for smaller sub-intance E'
	Eprime := make(map[pair]struct{})

	// 0-byte marker used for set membership (in both E′ and inOpt)
	var exists struct{}

	// age map: per undirected edge (u<v) we store an "age" counter
	// reset to 0 if the edge appears in the current MILP solution, otherwise increment
	// remove edges from E' whose age exceeds ageMax
	age := make(map[pair]int)

	// best-so-far solution:
	// -> bestTree: best-so-far tree (edges of the current best tree)
	// -> bestTotalCost: total cost of that tree
	// -> bestNodeCount: number of nodes in that tree
	// we update these inside the loop and return them at the end
	var bestTree []graph.EdgeWithFrom
	bestTotalCost, bestNodeCount := 0, 0

	//------------------------------------------ MAIN LOOP ------------------------------------------

	// repeat CMSA stages (Construct, Merge, Solve, Adapt) until deadline
	for {

		// if we are past the deadline, return the best-so-far solution
		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		//-------------------------------- (1) Construct & (2) Merge --------------------------------

		// repeat this block nA times: generate nA times a random tree and merge all edges into E'
		for range nA {

			//fmt.Printf("[CMSA] after Merge: |E'|=%d (nA=%d, ageMax=%d, dRate=%.2f)\n",
			//	len(Eprime), nA, ageMax, dRate)

			// if we are past the deadline, return the best-so-far solution
			if time.Now().After(deadline) {
				return bestTree, bestTotalCost, bestNodeCount
			}

			// generate a random tree S (starting from a root and staying within budget) with a given dRate
			// dRate: probability to pick the cheapest or a random border-edge while building the tree
			// S is returned as a list of edges (u,v), each edge appears once (not necessarily u<v)
			S := generateRandomTree(g, root, budget, dRate)

			// merge the edges from S into E'
			// the edges (u,v) are just stored one way (u<v)
			// reset age to 0 for new edges in E'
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

		// If nothing was merged into E' (because not enough budget for chosen edges or isolated node),
		// skip Solve/Adapt this round
		if len(Eprime) == 0 {
			continue
		}

		//----------------------------- (3) Solve (MILP on subgraph E') -----------------------------

		// if we are past the deadline, return the best-so-far solution
		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		// create the Python edge list with all edges from E' exactly once per (u,v) with the minimal cost
		// the edge type solverEdgeJSON matches the JSON schema expected by solve_milp.py
		edges := make([]solverEdgeJSON, 0, len(Eprime))
		for pair := range Eprime {
			edges = append(edges, solverEdgeJSON{U: pair.U, V: pair.V, Cost: edgeCostMap[pair]})
		}

		// build the input map expected by solve_milp.py
		milpSolverInput := map[string]interface{}{
			"root":      root,
			"budget":    budget,
			"num_nodes": g.NumNodes,
			"edges":     edges,
		}

		// convert the milpSolverInput map into a JSON-formatted byte slice
		// this JSON will be sent to the Python script
		jsonData, err := json.Marshal(milpSolverInput)
		if err != nil {
			fmt.Println("Error: Could not encode data to JSON format:", err)
			return nil, 0, 0
		}

		// Create a context with a deadline -> It auto-cancels when we reach deadline
		// You can also stop it earlier by calling cancel()
		ctx, cancel := context.WithTimeout(context.Background(), time.Until(deadline))

		// Launch Python bound to this context -> If the deadline is reached (or cancel() is called),
		// stop the process automatically
		cmd := exec.CommandContext(ctx, "python", pythonScriptPath) // or "python3" if "python" does not work

		// open a pipe to the standard input of the script so we can send JSON data
		// if this fails, cancel() cleans up the context and its timer
		stdin, err := cmd.StdinPipe()
		if err != nil {
			cancel()
			fmt.Println("Error: Could not open pipe to Python script (stdin):", err)
			return nil, 0, 0
		}

		// send the JSON graph data to the Python script via stdin (in a separate goroutine)
		// (this avoids blocking if the Python process is still starting up)
		go func() { defer stdin.Close(); _, _ = stdin.Write(jsonData) }()

		// run the Python script and read its output (expected to be a JSON object with the solution)
		output, err := cmd.Output()

		// stop the context`s timer and free resources (safe to call even if already expired)
		cancel()

		if err != nil {

			// if we are past the deadline, return the best-so-far solution
			if ctx.Err() == context.DeadlineExceeded {
				return bestTree, bestTotalCost, bestNodeCount
			}

			// other error while running Python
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

		//----------------- (3) Solve (compare current solution with bsf-solution) ------------------

		// solution gets improved if tree covers more nodes than best-so-far tree
		// (if equal, then compare total cost of tree)
		improved := res.NodeCount > bestNodeCount || (res.NodeCount == bestNodeCount && res.TotalCost < bestTotalCost)

		// inOpt: set of undirected edges returned by current MILP solution
		inOpt := make(map[pair]struct{}, len(res.Edges))

		// only allocate a slice for a better tree if we found an improvement
		var improvedTree []graph.EdgeWithFrom
		if improved {
			improvedTree = make([]graph.EdgeWithFrom, 0, len(res.Edges))
		}

		// iterate over all edges returned by current MILP solution
		for _, e := range res.Edges {

			// make sure u < v, so (u,v) is an undirected edge-key
			// and mark that this edge appears in the current MILP solution
			u, v := e[0], e[1]
			if u > v {
				u, v = v, u
			}
			k := pair{u, v}
			inOpt[k] = exists

			// if the current MILP solution improves the best-so-far solution, add this edge to improvedTree
			if improved {
				c := edgeCostMap[k]
				improvedTree = append(improvedTree, graph.EdgeWithFrom{From: e[0], To: e[1], Cost: c})
			}

		}

		// if the current MILP solution improves the best-so-far solution,
		// make this the new best tree: update tree, total cost, node count
		if improved {
			bestTree, bestTotalCost, bestNodeCount = improvedTree, res.TotalCost, res.NodeCount
		}

		// if we are past the deadline, return the best-so-far solution
		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		//---------------------------------------- (4) Adapt ----------------------------------------

		// age(e) = 0 for all edges in E' that are used in the current MILP solution
		// age(e) = age(e) + 1 for all other edges in E'
		// remove edges from E' whose age exceeds ageMax
		for e := range Eprime {
			if _, ok := inOpt[e]; ok {
				age[e] = 0
			} else {
				age[e]++
			}
			if age[e] > ageMax {
				delete(Eprime, e)
				delete(age, e) // remove age entry of the edge too (keep maps in sync)
			}
		}
	}

}

//-------------------------------------- generate random tree ---------------------------------------

// "generateRandomTree" generates a random tree (starting from a root and staying within budget) with a given dRate
// dRate (float in [0,1]): probability to pick the cheapest or a random border-edge while building the tree
// dRate < 0,5 -> more randomness
// dRate > 0,5 -> more greedy (cheapest edge)
// dRate = 0,5 -> balance
// It returns the tree as a list of edges (u,v), each edge appears once (not necessarily u<v)
func generateRandomTree(g *graph.Graph, root int, budget int, dRate float64) []graph.EdgeWithFrom {

	// input validation
	if g == nil || g.NumNodes <= 0 {
		fmt.Println("Invalid graph input while generating random tree")
		return nil
	}
	if root < 1 || root > g.NumNodes {
		fmt.Println("Invalid root input while generating random tree")
		return nil
	}
	if budget <= 0 {
		fmt.Println("Invalid budget input while generating random tree")
		return nil
	}

	// number of nodes in graph g
	n := g.NumNodes

	// constant acts as "infinity" to initialize bestCost slice later
	const INF = math.MaxInt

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

	// bestFrom is a slice that stores, for each target node v, the startnode for the current best (=cheapest) edge from the tree to v
	// bestCost is a slice that stores, for each target node v, the current best cost for an edge from the tree to v
	// bestCost initialized with INF (means: no edge known yet)
	// indices represent the nodes and start at 1 (not 0) -> thats why we allocate n+1 so indices 1...n are valid
	bestCost := make([]int, n+1)
	bestFrom := make([]int, n+1)
	for i := 1; i <= n; i++ {
		bestCost[i] = INF
	}

	// borderList is a slice that stores all border-nodes
	// preallocate capacity: n-1 nodes because root is not inluded
	borderList := make([]int, 0, n-1)

	// inBorder is a slice that marks for each node if its currently in the border
	// used to prevent adding the same node twice to borderList
	// indices represent the nodes and start at 1 (not 0) -> thats why we allocate n+1 so indices 1...n are valid
	inBorder := make([]bool, n+1)

	// START: mark root as included in the tree and initialize border from the root
	// update borderList with all nodes adjacent to the root
	covered[root] = true
	for _, e := range g.AdjList[root] {
		v := e.To
		if e.Cost < bestCost[v] { // this condition is not strictly needed unless parallel edges exist
			bestCost[v] = e.Cost
			bestFrom[v] = root
			if !inBorder[v] {
				inBorder[v] = true
				borderList = append(borderList, v)
			}
		}
	}

	// MAIN LOOP: grow the tree while nodes/edges are available (in border)
	for len(borderList) > 0 {

		// index of the chosen border node
		// (start with the first element as placeholder, so it gets selected if there is only a single node in the border)
		chosenIndex := 0

		// random number (float) controls cheapest vs. random selection
		// the paper uses interval [0,1] with "a <= dRate"
		// but Go`s rand.Float64() give us the interval [0,1), so we use "a < dRate" because
		// -> dRate = 0: a can also be exactly 0, so "a <= dRate" would (rarely) pick the cheapest edge instead of always random,
		//    but thats unintuitive at the extreme dRate=0
		// Using the strict condition "a < dRate" avoids this:
		// -> dRate = 0 means always random selection
		// -> dRate = 1 means always cheapest selection
		// The only small difference vs. the paper is the exact equality case (a = dRate = 0,5):
		// -> with "a < dRate" we pick random, while "a <= dRate" would pick the cheapest, but this has almost zero probability
		a := rand.Float64()

		if a < dRate {
			// with probability dRate: pick the node whose connecting border-edge to the current tree is the cheapest
			for i := 1; i < len(borderList); i++ {
				if bestCost[borderList[i]] < bestCost[borderList[chosenIndex]] {
					chosenIndex = i
				}
			}

		} else {
			// with probability (1-dRate): pick a random border-node
			chosenIndex = rand.Intn(len(borderList))
		}

		// the selected border node u
		// (if len(borderList) == 1, chosenIndex remains 0)
		u := borderList[chosenIndex]

		// budget check: stop right before exceeding B (with cost of new edge connected to border node u)
		if totalCost+bestCost[u] > budget {
			break
		}

		// remove u from the border-nodes (via swap-delete)
		last := len(borderList) - 1
		borderList[chosenIndex] = borderList[last]
		borderList = borderList[:last] // shorten slice by one after swapping
		inBorder[u] = false

		// add the edge (connected to border-node u) to the tree and mark the node as included in the tree
		e := graph.EdgeWithFrom{From: bestFrom[u], To: u, Cost: bestCost[u]}
		tree = append(tree, e)
		totalCost += bestCost[u]
		covered[u] = true

		// scan all neighbors of the newly added node u
		// For each uncovered neighbor v:
		// -> if edge (u -> v) is cheaper than the current best, update bestCost[v] and remember u as bestFrom[v]
		//    If v newly enters the border, mark it and append it to borderList
		for _, neighbor := range g.AdjList[u] {
			v := neighbor.To
			if covered[v] {
				continue
			}
			if neighbor.Cost < bestCost[v] {
				bestCost[v] = neighbor.Cost
				bestFrom[v] = u
				if !inBorder[v] {
					inBorder[v] = true
					borderList = append(borderList, v)
				}
			}
		}
	}

	// tree is a list of []EdgeWithFrom edges
	// edges (u,v) appear once (not necessarily u<v)
	return tree
}
