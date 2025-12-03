import gurobipy as gp
from gurobipy import GRB
import csv
import sys

def solve_simple_routing(csv_file):
    # Load data from CSV file
    legs = {}
    airports = set()

    try:
        with open(csv_file, mode='r') as file:
            reader = csv.reader(file)
            next(reader)  # skip header

            for row in reader:
                # extract information
                origin = row[0]
                destination = row[1]
                distance = int(row[2])
                # populate legs dictionary
                legs[(origin, destination)] = distance

                # populate airports set
                airports.add(origin)
                airports.add(destination)
    except ValueError:
        print("Error processing routes_data.csv. Please check the file format.")
        sys.exit(1)
    except FileNotFoundError:
        print("routes_data.csv file not found. Please ensure the file is in the correct directory.")
        sys.exit(1)
    except Exception as e:
        print(f"An unexpected error occurred: {e}")
        sys.exit(1)

    # sort airports list
    airports = sorted(list(airports))

    # Display loaded data for verification
    print("Loaded Legs Data:")
    for leg, distance in legs.items():
        print(f"Leg: {leg}, Distance: {distance} km")

    best_routes = {}

    # optimize each route
    for origin in airports:
        for destination in airports:
            if origin == destination:
                # skip same origin-destination pairs
                continue
            try:
                # create a model for each origin-destination pair
                m = gp.Model(f"route_{origin}_to_{destination}")
                # create decision variables for each leg
                    ## Decision variable: whether to include leg (i,j) in the route
                x = m.addVars(legs.keys(), vtype=GRB.BINARY, name="leg")

                # set objective: minimize total distance
                m.setObjective(gp.quicksum(legs[i, j] * x[i,j] for (i, j) in legs.keys()), GRB.MINIMIZE)

                # 1) airort flow constraints
                for ap in airports:
                    if ap == origin:
                        # origin constraint: exactly one outgoing leg, no incoming legs

                            ## one outgoing leg
                        m.addConstr(gp.quicksum(x[ap, j] for j in airports if (ap, j) in legs.keys()) == 1, name=f"out_{ap}")
                            ## no incoming legs
                        m.addConstr(gp.quicksum(x[i, ap] for i in airports if (i, ap) in legs.keys()) == 0, name=f"in_{ap}")
                    elif ap == destination:
                        # destination constraint: exactly one incoming leg, no outgoing legs

                            ## one incoming leg
                        m.addConstr(gp.quicksum(x[i, ap] for i in airports if (i, ap) in legs.keys()) == 1, name=f"in_{ap}")
                            ## no outgoing legs
                        m.addConstr(gp.quicksum(x[ap, j] for j in airports if (ap, j) in legs.keys()) == 0, name=f"out_{ap}")
                    else:
                        # intermediate airport constraint: equal incoming and outgoing legs

                            ## equal incoming and outgoing legs
                        m.addConstr(gp.quicksum(x[i, ap] for i in airports if (i, ap) in legs.keys()) ==
                                    gp.quicksum(x[ap, j] for j in airports if (ap, j) in legs.keys()), name=f"flow_{ap}")
                #2) maximum 2 legs
                m.addConstr(gp.quicksum(x[i, j] for (i, j) in legs.keys()) <= 2, name="max_legs")
                #3) 200 km range
                for (i, j) in legs.keys():
                    if legs[i, j] > 200:
                        m.addConstr(x[i, j] == 0, name=f"range_{i}_{j}")
                
                # optimize the model
                m.optimize()

                # extract the best route
                if m.status == GRB.OPTIMAL:
                    route = []
                    for (i, j) in legs.keys():
                        if x[i, j].X == 1:
                            route.append((i, j))
                
                    if len(route) == 0:
                        best_routes[(origin, destination)] = (None)
                    elif len(route) == 1:
                        best_routes[(origin, destination)] = (m.ObjVal, f"Direct: {route[0]}")
                    else:
                        best_routes[(origin, destination)] = (m.ObjVal, f"1st leg: {route[0]}, 2nd leg:{route[1]}")
                else:
                    best_routes[(origin, destination)] = (None)
            except gp.GurobiError as e:
                print(f"Gurobi Error: {e.message}")
                best_routes[(origin, destination)] = (None)
            except Exception as e:
                print(f"An unexpected error occurred: {e}")
                best_routes[(origin, destination)] = (None)
    # Display best routes
    for route, result in best_routes.items():
        origin, destination = route
        if result is None or result[0] is None:
            print(f"No feasible route from {origin} to {destination}.")
        else:
            distance, route_desc = result
            print(f"Best route from {origin} to {destination}: Distance = {distance} km, Route = {route_desc}")
    return best_routes

if __name__ == "__main__":
    solve_simple_routing(sys.argv[1])