# Refined Algorithms for the Rooted Max Tree Coverage (RMTC) Problem

This repository contains refined algorithms for the Rooted Max Tree Coverage (RMTC) Problem, implemented as part of my bachelor thesis titled **"Refined Algorithms for the Rooted Max Tree Coverage Problem"**.

RMTC goal: given an undirected, weighted graph, a root node `r`, and a budget `B`, find a tree rooted at `r` whose total edge cost is ≤ `B` and that covers as many nodes as possible.

The implementation is mainly based on the paper "Simple Heuristics for the Rooted Max Tree Coverage Problem" (Zhou & Zhang, 2023). It includes the main algorithm of the paper (CMSA) as well as both greedy heuristic algorithms. In addition, this project extends and refines the approach with several variants of the main algorithm from the paper.

It is also based on the pipeline from "Approximation Algorithms for Orienteering and Discounted-Reward TSP" (Blum et al., 2007). Instead of implementing their approximation algorithm directly, this thesis uses the general pipeline concept with a greedy approach for a subroutine (the min-excess-path problem).

This README explains the structure of the folders and files in this project, and provides instructions for running the code, including the test cases.

In this project, the following approaches to the rooted Max Tree Coverage (RMTC) problem are implemented and evaluated:

- **Greedy based on Prim** (heuristic)
- **Greedy based on Average-Cost** (heuristic)
- **ApproxNearGreedy** (heuristic, greedy variant of an approximation pipeline)
- **Exact** (exact with optional time limit, MILP to solve whole instance)
- **CMSA** (heuristic, MILP to solve reduced subinstance)
- **CMSA_bsf** (CMSA variant: time-limited MILP Solve step returning best-so-far solutions of subgraph)
- **CMSA_pruning** (CMSA variant: prune the subgraph before the MILP solve-step)
- **CMSA_heuristics** (CMSA variant: heuristics in Solve step instead of MILP, includes GreedyPrim, GreedyAvgCost, and ApproxNearGreedy)


---

## Table of Contents
1. [Folder & File Structure](#folder--file-structure)  
2. [Graph Input Format (`.gr`)](#graph-input-format-gr)  
3. [Dependencies](#dependencies)  
4. [How to run the code](#how-to-run-the-code)  
5. [How to run test cases](#how-to-run-test-cases)  


---

## Folder & File Structure

- **`main.go`** – The main program to run all algorithms (with flags)
- **`algorithms/`**  
  - `cmsa.go` – CMSA (heuristic) using MILP
  - `cmsa_bsf.go` – CMSA variant with additional time limit in Solve step to get bsf solution using MILP
  - `cmsa_pruning.go` – CMSA variant with pruning of subgraph in Solve step before solving MILP
  - `cmsa_heuristics.go` – CMSA variant where Solve step uses heuristics instead of MILP
  - `exact.go` – Exact algorithm (with time limit) using MILP
  - `greedy_prim.go` – Greedy based on Prim (heuristic)
  - `greedy_avg_cost.go` – Greedy based on average cost (heuristic)
  - `approx_near_greedy.go` – Approximation Near Greedy algorithm (heuristic)
  - `rooted_orienteering.go` – Rooted Orienteering subproblem used in the ApproxNearGreedy (approx_near_greedy.go) pipeline 
  - `min_excess_greedy.go` – Greedy Min-Excess-Path subroutine used by Rooted Orienteering (rooted_orienteering.go)
  - `dijkstra.go` – Dijkstra shortest path implementation (with heap definitions), used by min_excess_greedy.go and cmsa_pruning.go
  - `types.go` – Shared structs (for JSON I/O with Python, etc.), used by exact.go, cmsa.go, cmsa_pruning.go and cmsa_bsf.go
  - `utils.go` – Utilities (locate `solve_milp.py`, build edge-cost maps, get edge cost for edge in edge-cost map), used by exact.go, cmsa.go, cmsa_pruning.go, cmsa_bsf.go, approx_near_greedy.go and min_excess_greedy.go
  - `mst_for_budget.go` – Helper MST via Prim to set budget B as percentage of MST cost  
  - `solve_milp.py` – Flow-based MILP (using Gurobi). Communicates with Go via JSON over stdin/stdout
- **`graph/`**  
  - `graph.go` – Defines the Graph-structure using an adjacency list (1-based nodes) and includes methods to initialize a graph and add edges
  - `loader.go` – Parser for `.gr` files  
  - `edge_with_from.go` – Edge type with explicit `From` (used for outputs of the algorithms)  
  - `print.go` – to print the graph’s adjacency list and basic info (used mainly for debugging or testing)
- **`benchmark_graphs/`**  
  - `different_graph_sizes/`  
    - `graph_size_200/`, `graph_size_250/`, `graph_size_300/`, `graph_size_350/`,  
      `graph_size_400/`, `graph_size_1000/`, `graph_size_4000/`, `graph_size_16000/`  
    - Each `graph_size_X/` folder contains 5 `.gr` instances like `graph_01.gr`, `graph_02.gr`, ... with **X nodes** each.
    - Used for the randomly generated Erdos-Renyi graph experiments
  - `different_graph_densities/`  
    - `graph_size_300/` → `density_1.5/`, `density_2.0/`, `density_2.5/`, `density_3.0/`, `density_3.5/`  
    - `graph_size_4000/` → `density_1.5/`, `density_2.0/`, `density_2.5/`, `density_3.0/`, `density_3.5/`
    - Each density folder contains 5 `.gr` instances like `graph_01.gr`, `graph_02.gr`, …, all with the **same node count** and **fixed density ratio = m/n**.
    - Used for the randomly generated Erdos-Renyi graph experiments
  - `road_network_berlin/`
    - `friedrichshain-center_net.tntp` – Original TNTP network file from the Transportation Networks for Research repository
    - `friedrichshain-center_node.tntp` – Original TNTP node-coordinate file from the same repository
    - `friedrichshain_thru_cc.gr` – Preprocessed graph instance used by the Go implementation (`.gr` format)
    - `friedrichshain_thru_cc.coords` – Preprocessed node coordinates used for visualization
    - Used for the real-world road-network experiment (Berlin Friedrichshain)
- **`testing/`**
  - `test_algorithms.go` – Contains test cases to validate the correctness of the algorithms. 
  - `graph_01.gr` – small instance for deterministic checks (for Prim-based Greedy, avg-cost-based Greedy, ApproxNearGreedy, Exact Algorithm) 
  - `graph_01_image.png` – visualization (image) of first smaller graph `graph_01.gr`
  - `graph_01_parameter_settings.txt` – notes (root, budget) for `graph_01.gr`
  - `graph_02.gr` – second instance to check the tree property (for all algorithms)
  - `graph_02_parameter_settings.txt` – notes (root, budget, CMSA-parameters with additional parameters for the different variants, time limit) for `graph_02.gr`


---

## Graph Input Format (`.gr`)

Parsed by `graph/loader.go`. Expected format:

- Lines starting with `c` are comments and ignored.
- A single `p` line defines the size:  
  `p <ignored> <num_nodes> <num_edges>`
- Each remaining line is an edge:  
  `<u> <v> <w>`  
  where `u` and `v` (1-based) are edge endpoints and `w` is the weight/cost.


---

## Dependencies

1. Ensure you have Go (Version 1.23.4 or higher) installed on your system. 
2. Ensure you have Python (Version 3.13.0 or higher) installed on your system. (for MILP)
3. Install Gurobi (you need a license).
    Free for students: https://www.gurobi.com/features/academic-named-user-license/
4. You need a Gurobi Python API (`gurobipy`). Install with `pip install gurobipy` command
5. IMPORTANT: If the command to run the program fails, you might need to change "python" to "python3" (in cmsa.go line 216, in cmsa_bsf.go line 173, in cmsa_pruning.go line 194, in exact.go line 139)


---

## How to run the code

1. Stay in the `bachelorarbeit-rmtc/` directory of the project.
2. Run the following command to run a selected algorithm and print the results.

   ```bash
   go run main.go -file <path_to_graph_file> -algo <name_of_algorithm> -root <int> -budget <int> [more flags]
   ```
   or:

   ```bash
   go run main.go -file <path_to_graph_file> -algo <name_of_algorithm> -root <int> -budget_pct <0..1> [more flags]
   ```

   **Important flags**
   - `-file` – Path to .gr file (required)  
   - `-algo` – Algorithms: cmsa | cmsa-bsf | cmsa-pruning | cmsa-heuristics | greedy-prim | greedy-avg | approx-greedy | exact (default: greedy-prim)  
   - `-root` – Root node (1-based, default: 1)  
   - `-budget` – Budget B (>0), absolute value
   - `-budget_pct` – Budget as fraction in [0,1], e.g. 0.7 = 70% of MST cost

   **Time limit flag**
   - `-time` – Time limit in seconds (for CMSA & Exact). Required for CMSA and all CMSA variants. For Exact: no flag or <=0 means "no limit".

   **CMSA parameter flag**
   - `-na` – Number of random trees generated per round (default: 11) 
   - `-agemax` – Maximum age of an edge in E' (default: 4) 
   - `-drate` – Determinism rate in [0,1] (default: 0.8)

   **CMSA_bsf additional flag**
   - `-milp_time` – Time limit in seconds for the MILP in Solve step per iteration
   
   **CMSA_heuristics additional flag**
   - `-approx_interval` – Minimum time in seconds between ApproxNearGreedy runs
   - `-approx_runtime_limit` – Disable ApproxNearGreedy if one run exceeds this runtime in seconds
  

---

For example to run **Greedy Algorithm based on Prim** with root=7, budget=600 on a benchmark graph with size n=200:
```bash
go run main.go -file benchmark_graphs/different_graph_sizes/graph_size_200/graph_01.gr -algo greedy-prim -root 7 -budget 600
```

For example to run **Greedy Algorithm based on Average Cost** with root=1, budget='70% of MST cost' on a benchmark graph with size n=4000:
```bash
go run main.go -file benchmark_graphs/different_graph_sizes/graph_size_4000/graph_03.gr -algo greedy-avg -root 1 -budget_pct 0.7
```

For example to run **ApproxNearGreedy Algorithm** with root=1, budget='70% of MST cost' on a benchmark graph with size n=300:
```bash
go run main.go -file benchmark_graphs/different_graph_sizes/graph_size_300/graph_01.gr -algo approx-greedy -root 1 -budget_pct 0.7
```

For example to run **CMSA** with root=1, budget='70% of MST cost', n_a=4, age_max=3, d_rate=0.8, and a timelimit of 60 seconds on a benchmark graph with size n=300 and density ratio=2.5:
```bash
go run main.go -file benchmark_graphs/different_graph_densities/graph_size_300/density_2.5/graph_01.gr -algo cmsa -root 1 -budget_pct 0.7 -na 4 -agemax 3 -drate 0.8 -time 60
```

For example to run **CMSA_bsf** with root=1, budget='70% of MST cost', n_a=4, age_max=3, d_rate=0.8,
a timelimit of 60 seconds, and a per-iteration MILP timelimit of 10 seconds on a benchmark graph with size n=300 and density ratio=2.5:
```bash
go run main.go -file benchmark_graphs/different_graph_densities/graph_size_300/density_2.5/graph_01.gr -algo cmsa-bsf -root 1 -budget_pct 0.7 -na 4 -agemax 3 -drate 0.8 -time 60 -milp_time 10
```

For example to run **CMSA_pruning** with root=1, budget='70% of MST cost', n_a=4, age_max=3, d_rate=0.8,
and a timelimit of 60 seconds on a benchmark graph with size n=300 and density ratio=2.5:
```bash
go run main.go -file benchmark_graphs/different_graph_densities/graph_size_300/density_2.5/graph_01.gr -algo cmsa-pruning -root 1 -budget_pct 0.7 -na 4 -agemax 3 -drate 0.8 -time 60
```

For example to run **CMSA_heuristics** with root=1, budget='70% of MST cost', n_a=4, age_max=3, d_rate=0.8,
a timelimit of 60 seconds, ApproxNearGreedy running every 20 seconds with runtime limit of 10 seconds
on a benchmark graph with size n=200:
```bash
go run main.go -file benchmark_graphs/different_graph_sizes/graph_size_200/graph_01.gr -algo cmsa-heuristics -root 1 -budget_pct 0.7 -na 4 -agemax 3 -drate 0.8 -time 60 -approx_interval 20 -approx_runtime_limit 10
```

For example to run the **Exact Algorithm** with root=1, budget='70% of MST cost', and a timelimit of 30 seconds on a benchmark graph with size n=4000 and density ratio=1.5:
```bash
go run main.go -file benchmark_graphs/different_graph_densities/graph_size_4000/density_1.5/graph_01.gr -algo exact -root 1 -budget_pct 0.7 -time 30
```


---

## How to run test cases

1. Navigate to the `testing/` directory of the project.
2. Run the following command:
   ```bash
   go run test_algorithms.go
