package main

import (
	"bachelorarbeit-rmtc/algorithms"
	"bachelorarbeit-rmtc/graph"
	"flag"
	"fmt"
	"math"
	"os"
	"time"
)

// prints the programs help text to understand the flags for running the program (shown with command "go run main.go -h")
// see README for more details
func usage() {
	fmt.Println()
	fmt.Fprintf(os.Stderr, `RMTC - How to run the algorithms?

Usage:
  go run main.go -file <path.to.gr> -algo <cmsa|cmsa-bsf|cmsa-pruning|cmsa-heuristics|approx-greedy|greedy-prim|greedy-avg|exact> -root <int> -budget <int> [more flags]
  or:
  go run main.go -file <path.to.gr> -algo <cmsa|cmsa-bsf|cmsa-pruning|cmsa-heuristics|approx-greedy|greedy-prim|greedy-avg|exact> -root <int> -budget_pct <0..1>   (fraction of MST, e.g. 0.7 for 70%%)

Important flags:
  -file         Path to .gr file (required)
  -algo         Algorithm: cmsa | cmsa-bsf | cmsa-pruning | cmsa-heuristics | approx-greedy | greedy-prim | greedy-avg | exact (default: greedy-prim)
  -root         Root node (1-based, default: 1)
  -budget       Budget B (>0) - absolute value
  -budget_pct   Budget as fraction in [0,1] — e.g. 0.7 for 70%% of MST

Time limit flag:
  -time         Time limit in seconds (for CMSA variants & Exact). For Exact: <=0 means "no limit".

CMSA parameter flag:
  -na           Number of random trees per iteration (default: 11)
  -agemax       Max age of an edge in E' (default: 4)
  -drate        Determinism rate in [0,1] (default: 0.8)

CMSA_bsf additional flag:
  -milp_time    Time limit in seconds for the MILP in Solve step per iteration

CMSA_heuristics additional flags:
  -approx_interval        Minimum time in seconds between ApproxNearGreedy runs
  -approx_runtime_limit   Disable ApproxNearGreedy if one run exceeds this runtime in seconds

`)
}

func main() {
	// non-deterministic randomness for CMSA
	//rand.Seed(time.Now().UnixNano())

	// Flags
	file := flag.String("file", "", "Path to .gr file")
	algo := flag.String("algo", "greedy-prim", "Algorithm: cmsa | cmsa-bsf | cmsa-pruning | cmsa-heuristics | approx-greedy | greedy-prim | greedy-avg | exact")
	root := flag.Int("root", 1, "Root node (1-based)")

	// absolut budget and budget as fraction (% of MST)
	absBudget := flag.Int("budget", 0, "Budget B (>0) — absolute value")
	budgetPct := flag.Float64("budget_pct", 0, "Budget as fraction in [0,1] — e.g. 0.7 for 70% of MST")

	// time limit
	timeLimit := flag.Float64("time", 0, "Time limit in seconds (CMSA variants & Exact)")

	// CMSA parameters
	na := flag.Int("na", 11, "CMSA: number of random trees generated per round")
	ageMax := flag.Int("agemax", 4, "CMSA: max age of an edge in E'")
	dRate := flag.Float64("drate", 0.8, "CMSA: determinism rate in [0,1]")

	// CMSA_bsf additional parameter
	milpTimeLimit := flag.Float64("milp_time", 30.0, "CMSA_bsf: MILP time limit in seconds per iteration")

	// CMSA_heuristics additional parameters
	approxInterval := flag.Float64("approx_interval", 10.0, "CMSA_heuristics: minimum time in seconds between ApproxNearGreedy runs")
	approxRuntimeLimit := flag.Float64("approx_runtime_limit", 30.0, "CMSA_heuristics: disable ApproxNearGreedy if one run exceeds this runtime in seconds")

	flag.Usage = usage
	flag.Parse()

	// Validation
	if *file == "" {
		usage()
		os.Exit(2)
	}
	if *root <= 0 {
		fmt.Println("Error: -root must be >= 1.")
		os.Exit(2)
	}
	if *algo != "cmsa" &&
		*algo != "cmsa-bsf" &&
		*algo != "cmsa-pruning" &&
		*algo != "cmsa-heuristics" &&
		*algo != "approx-greedy" &&
		*algo != "greedy-prim" &&
		*algo != "greedy-avg" &&
		*algo != "exact" {
		fmt.Println("Error: -algo must be one of {cmsa, cmsa-bsf, cmsa-pruning, cmsa-heuristics, approx-greedy, greedy-prim, greedy-avg, exact}.")
		os.Exit(2)
	}
	if (*algo == "cmsa" || *algo == "cmsa-bsf" || *algo == "cmsa-pruning" || *algo == "cmsa-heuristics") && (*dRate < 0.0 || *dRate > 1.0) {
		fmt.Println("Error: -drate must be in [0,1].")
		os.Exit(2)
	}
	if *algo == "cmsa-bsf" && *milpTimeLimit <= 0 {
		fmt.Println("Error: -milp_time must be > 0 for CMSA_bsf.")
		os.Exit(2)
	}
	if *algo == "cmsa-heuristics" && (*approxInterval <= 0 || *approxRuntimeLimit <= 0) {
		fmt.Println("Error: -approx_interval and -approx_runtime_limit must be > 0 for CMSA_heuristics.")
		os.Exit(2)
	}

	// Budget validation: either abs or pct (not both 0, not both > 0)
	if (*absBudget <= 0) && (*budgetPct <= 0) {
		fmt.Println("Error: provide either -budget > 0 OR -budget_pct in (0,1].")
		os.Exit(2)
	}
	if (*absBudget > 0) && (*budgetPct > 0) {
		fmt.Println("Error: do not set -budget and -budget_pct at the same time.")
		os.Exit(2)
	}
	if *budgetPct < 0 || *budgetPct > 1 {
		fmt.Println("Error: -budget_pct must be in [0,1] (e.g. 0.7 for 70%).")
		os.Exit(2)
	}

	// Load graph
	g := graph.LoadGraphFromFile(*file)
	if g == nil {
		os.Exit(1)
	}

	// Derive budget from MST if needed
	finalBudget := *absBudget
	var mstCost int
	var connected bool
	usedPct := false

	if finalBudget <= 0 {
		mstCost, connected = algorithms.MSTCostPrim(g, *root)
		if mstCost <= 0 {
			fmt.Println("Error: MST cost is 0 - is the graph empty?")
			os.Exit(2)
		}
		finalBudget = int(math.Round(float64(mstCost) * (*budgetPct))) // 0.7 => 70%
		if finalBudget <= 0 {
			fmt.Println("Error: resulting budget from -budget_pct is <= 0.")
			os.Exit(2)
		}
		usedPct = true
	}

	start := time.Now()

	// Run algorithm
	var (
		tree      []graph.EdgeWithFrom
		totalCost int
		nodeCount int
	)

	switch *algo {
	case "greedy-prim":
		tree, totalCost, nodeCount = algorithms.GreedyPrim(g, *root, finalBudget)

	case "greedy-avg":
		tree, totalCost, nodeCount = algorithms.GreedyAvgCost(g, *root, finalBudget)

	case "approx-greedy":
		tree, totalCost, nodeCount = algorithms.ApproxNearGreedy(g, *root, finalBudget)

	case "exact":
		// Time limit: nil => no limit
		var limitPtr *float64
		if *timeLimit > 0 {
			limit := *timeLimit
			limitPtr = &limit
		}
		tree, totalCost, nodeCount = algorithms.ExactRMTC(g, *root, finalBudget, limitPtr)

	case "cmsa":
		if *timeLimit <= 0 {
			fmt.Println("Error: -time > 0 is required for CMSA.")
			os.Exit(2)
		}
		tree, totalCost, nodeCount = algorithms.CMSA(g, *root, finalBudget, *na, *ageMax, *dRate, *timeLimit)

	case "cmsa-bsf":
		if *timeLimit <= 0 {
			fmt.Println("Error: -time > 0 is required for CMSA_bsf.")
			os.Exit(2)
		}
		tree, totalCost, nodeCount = algorithms.CMSA_bsf(g, *root, finalBudget, *na, *ageMax, *dRate, *timeLimit, *milpTimeLimit)

	case "cmsa-pruning":
		if *timeLimit <= 0 {
			fmt.Println("Error: -time > 0 is required for CMSA_pruning.")
			os.Exit(2)
		}
		tree, totalCost, nodeCount = algorithms.CMSA_pruning(g, *root, finalBudget, *na, *ageMax, *dRate, *timeLimit)

	case "cmsa-heuristics":
		if *timeLimit <= 0 {
			fmt.Println("Error: -time > 0 is required for CMSA_heuristics.")
			os.Exit(2)
		}
		tree, totalCost, nodeCount = algorithms.CMSA_heuristics(g, *root, finalBudget, *na, *ageMax, *dRate, *timeLimit, *approxInterval, *approxRuntimeLimit)
	}

	elapsed := time.Since(start)

	// Output
	if len(tree) == 0 || nodeCount == 0 {
		fmt.Printf("\nNo solution found (algorithm: %s).\n", *algo)
		os.Exit(0)
	}

	fmt.Printf("\nAlgorithm   : %s\n", *algo)
	fmt.Printf("File        : %s\n", *file)
	fmt.Printf("Root        : %d\n", *root)

	if usedPct {
		if !connected {
			fmt.Println("Note        : Graph is not connected - MST over the component reachable from the root.")
		}
		fmt.Printf("Budget      : %d  (%.2f%% of MST=%d)\n", finalBudget, *budgetPct*100.0, mstCost)
	} else {
		fmt.Printf("Budget      : %d\n", finalBudget)
	}

	if *algo == "cmsa" || *algo == "cmsa-bsf" || *algo == "cmsa-pruning" || *algo == "cmsa-heuristics" || *algo == "exact" {
		fmt.Printf("Time limit  : %.1fs\n", *timeLimit)
	}
	if *algo == "cmsa" || *algo == "cmsa-bsf" || *algo == "cmsa-pruning" || *algo == "cmsa-heuristics" {
		fmt.Printf("CMSA        : n_a=%d, age_max=%d, d_rate=%.2f\n", *na, *ageMax, *dRate)
	}
	if *algo == "cmsa-bsf" {
		fmt.Printf("CMSA_bsf    : milp_time=%.1fs\n", *milpTimeLimit)
	}
	if *algo == "cmsa-heuristics" {
		fmt.Printf("CMSA_heu    : approx_interval=%.1fs, approx_runtime_limit=%.1fs\n", *approxInterval, *approxRuntimeLimit)
	}
	fmt.Printf("Node Count  : %d\n", nodeCount)
	fmt.Printf("Edge Count  : %d\n", len(tree))
	fmt.Printf("Total cost  : %d\n", totalCost)
	fmt.Printf("Running time: %s\n", elapsed)
	fmt.Println()
}
