import json
import sys
import os
import time 
from gurobipy import Model, GRB

# solves the rooted Max Tree Coverage (RMTC) Problem exactly using MILP with flow-approach and Gurobi
# optional time limit: if maximum runtime in seconds is reached, the solver returns the best solution found so far
def solve_rmtc(root, budget, n, edges, time_limit=None):

    # start a high-resolution timer right before building the model
    # later we subtract this milp-setup-time so Gurobi`s TimeLimit can work with only the remaining time for optimize()
    start = time.perf_counter()

    # temporarily suppress Gurobi output to keep the terminal clean 
    # and just get the RMTC solution without other gurobi logs
    sys.stdout = open(os.devnull, 'w')  

    # create a new Gurobi model
    model = Model("rmtc")

    # model.Params.OutputFlag = 0 
    # model.Params.LogToConsole = 0
    
    # optional: write Gurobi logs to a file "gurobi.log"
    # not strictly necessary, but as we can not see them in the terminal, it could help
    model.Params.LogFile = "gurobi.log"


 # ---------------------------------- MILP Variables ----------------------------------

    # x[v] ∈ {0,1}  ->  node v selected?
    # y[e] ∈ {0,1}  ->  edge e selected?
    x = model.addVars(range(1, n + 1), vtype=GRB.BINARY, name="x")
    y = model.addVars(len(edges), vtype=GRB.BINARY, name="y")

    # f_uv[e]  ->  flow in direction u->v on edge e
    # f_vu[e]  ->  flow in direction v->u on edge e
    f_uv, f_vu = {}, {}
    for e, (u, v, _) in enumerate(edges):
        f_uv[e] = model.addVar()  
        f_vu[e] = model.addVar()  


 # --------------------------------- MILP Constraints ---------------------------------

        # (1)
        # f_uv[e] <= (n-1)y[e]  ->  u->v flow only if edge e is selected
        # f_vu[e] <= (n-1)y[e]  ->  v->u flow only if edge e is selected
        model.addConstr(f_uv[e] <= (n-1) * y[e])
        model.addConstr(f_vu[e] <= (n-1) * y[e])

        # (2)
        # f_uv[e] >= 0  ->  non-negativity of u->v flow
        # f_vu[e] >= 0  ->  non-negativity of v->u flow
        model.addConstr(f_uv[e] >= 0)
        model.addConstr(f_vu[e] >= 0)

    r = root

    out_r, in_r = [], [] # flow leaving/entering the root r
    for e, (u, v, _) in enumerate(edges):
        if u == r:
            out_r.append(f_uv[e]); in_r.append(f_vu[e])
        elif v == r:
            out_r.append(f_vu[e]); in_r.append(f_uv[e])

    # (3)
    # (∑ out_r) - (∑ in_r) = (∑_v x[v]) - 1  ->  ensures that enough "flow" is sent out from root (one unit per selected non-root node)
    model.addConstr(sum(out_r) - sum(in_r) == sum(x[v] for v in range(1, n + 1)) - 1)

    for v in range(1, n + 1):
        if v == r:
            continue
        out_v, in_v = [], [] # flow leaving/entering node v
        for e, (a, b, _) in enumerate(edges):
            if a == v:
                out_v.append(f_uv[e]); in_v.append(f_vu[e])
            elif b == v:
                out_v.append(f_vu[e]); in_v.append(f_uv[e])

        # (4)
        # ∀ v != r:  (∑ in_v) - (∑ out_v) = x[v]  ->  ensures that each selected node receives one unit of flow
        model.addConstr(sum(in_v) - sum(out_v) == x[v])

    # (3) and (4) are connectivity constraint: selected nodes must be reachable from the root via flow

    # (5)
    # (∑_v x[v]) = (∑_e y[e]) + 1  ->  tree constraint: number of selected nodes equals selected edges plus one 
    model.addConstr(sum(x[v] for v in range(1, n + 1)) == sum(y[e] for e in range(len(edges))) + 1)

    # (6)
    # (∑_e c_e · y[e]) <= B  ->  budget constraint: total cost of selected edges must not exceed the budget
    model.addConstr(sum(edges[e][2] * y[e] for e in range(len(edges))) <= budget)

    for v in range(1, n + 1):

        # (7)
        # ∀ v:  x[v] <= (∑_{e ∈ δ(v)} y[e])  ->  a selected node must be incident to at least one selected edge
        model.addConstr(x[v] <= sum(y[e] for e, (a, b, _) in enumerate(edges) if a == v or b == v))

    # (8)
    # x[r] = 1  ->  the root must be included
    model.addConstr(x[r] == 1)   


 # ---------------------------------- MILP Objective ----------------------------------

    # max ∑_v x[v]  ->  maximize number of selected nodes
    model.setObjective(sum(x[v] for v in range(1, n + 1)), GRB.MAXIMIZE)


 # ---------------------------------- MILP Timelimit ----------------------------------

    # apply the time limit only if provided
    # otherwise let Gurobi run without a limit (until optimal solution was found)
    if time_limit is not None:
        spent = time.perf_counter() - start # time spent on milp-setup (seconds) up to this point
        remaining = time_limit - spent # give only the remaining time to optimize()
        if remaining <= 0: # no time left, setup used the time budget: skip solve, report TIME_LIMIT
            sys.stdout = sys.__stdout__
            return {
                "status":     "TIME_LIMIT",
                "node_count": 0,
                "total_cost": 0,
                "edges":      []
            }
        
        model.setParam("TimeLimit", remaining) # if there is time left, pass the remaining time as timelimit to Gurobi


    # ---------------------------------- MILP Solve -----------------------------------

    # solve the MILP
    model.optimize()


    # ----------------------------- MILP Extract Solution -----------------------------

    # turn terminal output back on (after hiding Gurobi output before)
    sys.stdout = sys.__stdout__

    # solver status after optimize()
    status = model.Status
    
    # solver status code (OPTIMAL/TIME_LIMIT/INFEASIBLE/...) 
    # mapped to a readable string below so we can return the status 
    if status == GRB.OPTIMAL:
        status_str = "OPTIMAL"
    elif status == GRB.TIME_LIMIT:
        status_str = "TIME_LIMIT"
    elif status == GRB.INFEASIBLE:
        status_str = "INFEASIBLE"
    else:
        status_str = "OTHER"

    # has_sol is true if Gurobi found at least one feasible solution (so X/Y values are meaningful to read)
    has_sol = (model.SolCount > 0)
    
    tot_cost, sol_edges = 0, []

    # read/extract a solution only if we have one (OPTIMAL or TIME_LIMIT) and Gurobi found something
    if (status == GRB.OPTIMAL or status == GRB.TIME_LIMIT) and has_sol:

        for e, (u, v, c) in enumerate(edges):

            # collect all edges e where y[e] == 1 (i.e. selected in the RMTC solution)
            # we check y[e].X > 0.5 because Gurobi returns floating-point values (e.g. 0.99999 instead of 1)
            # so we use a threshold to safely interpret the result as binary
            if y[e].X > 0.5:
                sol_edges.append([u, v])
                tot_cost += c

        # count all nodes v where x[v] == 1 (i.e. selected in the RMTC solution)
        # again use a 0.5 threshold to interpret floating-point values as binary
        node_count = sum(1 for v in range(1, n + 1) if x[v].X > 0.5)

    # no feasible solution -> return an empty result
    else:
        node_count = 0
        tot_cost   = 0
    
    # compact JSON-like dict for Go
    # in main, we will JSON-serialize it and print to stdout
    return {
        "status":     status_str,
        "node_count": node_count,
        "total_cost": tot_cost,
        "edges":      sol_edges,
    }


# --------------------------------------- MAIN ---------------------------------------

if __name__ == "__main__":

    # read input data from stdin (sent from the Go program)
    input_data = json.load(sys.stdin)

    # extract root, budget, number of nodes from input data
    root      = int(input_data["root"])
    budget    = int(input_data["budget"])
    n         = int(input_data["num_nodes"])

    # extract time limit from input data if provided
    # otherwise keep None so the solver runs without a limit
    time_limit = input_data.get("time_limit", None)
    if time_limit is not None:
        time_limit = float(time_limit)

    # extract edges from input data: [{"u":..,"v":..,"cost":..}, ...]
    # build [(u, v, cost), ...] as ints (1-based node IDs)
    edges = [(int(e["u"]), int(e["v"]), int(e["cost"])) for e in input_data["edges"]]

    # solve the RMTC Problem
    res = solve_rmtc(root, budget, n, edges, time_limit)

    # Write solution as JSON to stdout (Go reads the RMTC solution via cmd.Output())
    # Example: {"status":"OPTIMAL","node_count":7,"total_cost":23,"edges":[[1,3],[3,5],[1,2],[2,4],[4,6],[3,7]]}
    print(json.dumps(res))
