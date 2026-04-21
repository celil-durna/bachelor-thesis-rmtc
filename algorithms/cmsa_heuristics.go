/*
Note:

CMSA_heuristics is a modified version of CMSA where the Solve-step uses heuristics instead of MILP
on the subgraph E'. The heuristics used are GreedyPrim, GreedyAvgCost, and ApproxNearGreedy.
This file contains no comments except where it differs from the original CMSA implementation (cmsa.go).
In cmsa.go, everything (the rest) is completely commented and explained.

Differences of CMSA_heuristics to original CMSA:
- Solve-step: no MILP. We solve the current subgraph E' with heuristics
- GreedyPrim and GreedyAvgCost run in every Solve-step iteration
- ApproxNearGreedy is run only periodically and is disabled one run hits its runtime limit.
  We have the following parameter for this:
  1) Additional parameter "approxIntervalSec": minimum time between ApproxNearGreedy runs,
     so GreedyPrim and GreedyAvgCost can run many times in between
  2) Additional parameter "approxRuntimeLimitSec": per-call runtime limit for ApproxNearGreedy;
     disable ApproxNearGreedy immediately for the rest of the run if one call reaches this limit
- Adapt-step: inOpt is taken from the best heuristic solution of the current iteration
  (same role as the MILP solution in cmsa.go)

*/

package algorithms

import (
	"bachelorarbeit-rmtc/graph"
	"context"
	"fmt"
	"time"
)

//------------------------------------ CMSA_heuristics Algorithm ------------------------------------

func CMSA_heuristics(
	g *graph.Graph,
	root int,
	budget int,
	nA int,
	ageMax int,
	dRate float64,
	timeLimitSec float64,
	approxIntervalSec float64, // additional parameter
	approxRuntimeLimitSec float64, // additional parameter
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
	if approxIntervalSec <= 0 {
		fmt.Println("Invalid approxIntervalSec input")
		return nil, 0, 0
	}
	if approxRuntimeLimitSec <= 0 {
		fmt.Println("Invalid approxRuntimeLimitSec input")
		return nil, 0, 0
	}

	start := time.Now()

	deadline := start.Add(time.Duration(timeLimitSec * float64(time.Second)))

	// settings for when ApproxNearGreedy runs, and when we stop using it:

	// time gap between ApproxNearGreedy runs
	approxIntervalDur := time.Duration(approxIntervalSec * float64(time.Second))

	// max allowed runtime for one ApproxNearGreedy call
	approxRuntimeLimitDur := time.Duration(approxRuntimeLimitSec * float64(time.Second))

	// ApproxNearGreedy turned off if it hits the per-call timeout once -> useApprox = false
	useApprox := true

	// first time when ApproxNearGreedy is allowed to run
	// FOR CMSA-HEURISTICS TIMEOUT: set to start so ApproxNearGreedy can already run in the first iteration
	nextApproxTime := start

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

		//-------------------------- (3) Solve (Heuristics on subgraph E') --------------------------

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		// build subgraph as "Graph" type from E' so that heuristics can run on them
		subgraph := graph.NewGraph(g.NumNodes)
		for p := range Eprime {
			subgraph.AddEdge(p.U, p.V, edgeCostMap[p])
		}

		// run all heuristics on subgraph and take the best solution of this iteration:

		// current best solutions
		var curBestTree []graph.EdgeWithFrom       // t
		curBestTotalCost, curBestNodeCount := 0, 0 // c, n

		// 1) Greedy based on Prim
		t1, c1, n1 := GreedyPrim(subgraph, root, budget)
		if n1 > curBestNodeCount || (n1 == curBestNodeCount && c1 < curBestTotalCost) {
			curBestTree, curBestTotalCost, curBestNodeCount = t1, c1, n1
		}

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		// 2) Greedy based on average cost
		t2, c2, n2 := GreedyAvgCost(subgraph, root, budget)
		if n2 > curBestNodeCount || (n2 == curBestNodeCount && c2 < curBestTotalCost) {
			curBestTree, curBestTotalCost, curBestNodeCount = t2, c2, n2
		}

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		// 3) Approximation Near Greedy
		// ApproxNearGreedy runs only every approxIntervalSec seconds, and is disabled if it exceeds/hits approxRuntimeLimitSec once
		if useApprox && !time.Now().Before(nextApproxTime) && time.Until(deadline) > 0 {

			/// FOR CMSA-HEURISTICS TIMEOUT:
			// remaining runtime of the whole CMSA_heuristics call (global time limit)
			remainingGlobal := time.Until(deadline)

			// FOR CMSA-HEURISTICS TIMEOUT:
			// per-call timeout for ApproxNearGreedy
			approxRunTimeout := approxRuntimeLimitDur

			// FOR CMSA-HEURISTICS TIMEOUT:
			// do not give ApproxNearGreedy more time than the remaining global CMSA time
			// -> this keeps the overall CMSA_heuristics time limit valid
			if remainingGlobal < approxRunTimeout {
				approxRunTimeout = remainingGlobal
			}

			// FOR CMSA-HEURISTICS TIMEOUT:
			// create a context with timeout for this single ApproxNearGreedy call
			// the context is passed down so the called algorithm can stop itself when time is over
			ctxApprox, cancelApprox := context.WithTimeout(context.Background(), approxRunTimeout)

			// FOR CMSA-HEURISTICS TIMEOUT:
			// call the context-aware ApproxNearGreedy version
			// if the timeout is reached, stop immediately and return no solution
			t3, c3, n3 := ApproxNearGreedyCtx(ctxApprox, subgraph, root, budget)

			// FOR CMSA-HEURISTICS TIMEOUT:
			// read context status before cancel()
			// nil = finished normally (no timeout/cancel)
			// context.DeadlineExceeded = timeout reached
			// context.Canceled = canceled manually/elsewhere
			ctxErr := ctxApprox.Err()

			// FOR CMSA-HEURISTICS TIMEOUT:
			// release context resources
			cancelApprox()

			// FOR CMSA-HEURISTICS TIMEOUT: disable ApproxNearGreedy if one call timed out
			if ctxErr == context.DeadlineExceeded {
				useApprox = false // ApproxNearGreedy disabled for the rest of CMSA_heuristics
			} else {
				// schedule the next allowed ApproxNearGreedy run after the minimum gap
				nextApproxTime = time.Now().Add(approxIntervalDur)
			}

			if n3 > curBestNodeCount || (n3 == curBestNodeCount && c3 < curBestTotalCost) {
				curBestTree, curBestTotalCost, curBestNodeCount = t3, c3, n3
			}
		}

		if time.Now().After(deadline) {
			return bestTree, bestTotalCost, bestNodeCount
		}

		//----------------- (3) Solve (compare current solution with bsf-solution) ------------------

		// inOpt is taken from the best heuristic solution of this iteration (same role as MILP solution in cmsa.go)
		inOpt := make(map[pair]struct{}, len(curBestTree))
		if curBestNodeCount > 0 && len(curBestTree) > 0 {
			for _, e := range curBestTree {
				u, v := e.From, e.To
				if u > v {
					u, v = v, u
				}
				inOpt[pair{u, v}] = exists
			}
		}

		improved := curBestNodeCount > bestNodeCount || (curBestNodeCount == bestNodeCount && curBestNodeCount > 0 && curBestTotalCost < bestTotalCost)

		if improved {
			bestTree, bestTotalCost, bestNodeCount = curBestTree, curBestTotalCost, curBestNodeCount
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
