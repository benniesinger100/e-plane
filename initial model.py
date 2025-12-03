import gurobipy as gp
from gurobipy import GRB

# Initailize Models 
m = gp.Model("E-Plane Fleet Routing and Assignment")

# Sets
planes = []
airports = []
time_steps = range(1,25) #24 to sim 1 day, hour by hour by default
delta_t = 1  # time step duration in hours
itineraries = []
# used to ensure hub and spoke
itinerary_pairs = {}

routes_by_itinerary = {}

# Parameters

## Route Information
routes_data = "" 

### Loop to fill out t[t,i,r] 
t_t_i_r = {} 
### Loop to fill out ϕ[i,l]
ϕ_i_l = {}

## Plane Information
plane_capacities = {}
plane_hubs = {}
C_c_b = {}
C_o_b = {}
E_p = {}
η_p = {}
lambda_p = {}
DOD_p = {}
C_p_op = {}

soc_i = {}
soc_upper = {}
soc_lower = {}

E_c = {}
η_ch = {}
η_dch = {}

max_τ_p = {}


### Loop to fill out H[p,l]
H_p_l = {}
### Loop to fill out k[p]
K_p = {}
### Loop to fill out oc_k[p]
oc_K_p = {} 


## Itinerary Definitions
itinerary_demands = {}
F_i = {} # max planes allowed

## Battery Information

ϒ_t_r = {}
ϒ_t_r_o = {}
Λ_l_r = {} ##### seen as same as above - must change!!
wf_t_l = {}  # weather factor at time t at location l
Ψ_stop = {}
Ψ_hub = {}

## Airport Information
N_l = {}
P_l = {} # charger rate at location l
c_t_l_grid = {} 

## Big M
M = 1e6


# Decision Variables
a_p_i_r = m.addVars(planes, itineraries, routes_by_itinerary, vtype = GRB.BINARY, name = "assignment")
x_p_t_i = m.addVars(planes, time_steps, itineraries, vtype = GRB.BINARY, name = "inOperation")
n_p_i = m.addVars(planes, itineraries, vtype=GRB.INTEGER, name = "passengers")
s_plus = m.addVars(planes, itineraries, vtype=GRB.CONTINUOUS, name="EmptySeats")
s_minus = m.addVars(itineraries, vtype=GRB.CONTINUOUS, name="UnmetDemand")
o_p_i = m.addVars(planes, itineraries, vtype=GRB.BINARY, name="Over Capacity")
w_p_i_r = m.addVars(planes, itineraries, routes_by_itinerary, vtype=GRB.BINARY, name="Over Capacity (Route)")
x_stop_p_t_l = m.addVars(planes, time_steps, airports, vtype=GRB.BINARY, name="isStopped")
x_hub_p_t = m.addVars(planes, time_steps, vtype=GRB.BINARY, name="atHub")

## Dependant
p_dch = m.addvars(planes, time_steps, vtype=GRB.CONTINUOUS, name="Power Discharged")
p_ch = m.addvars(planes, time_steps, airports, vtype=GRB.CONTINUOUS, name="Power Charged")
p_ch_max = m.addvars(planes, time_steps, airports, vtype=GRB.CONTINUOUS, name="Power Charged")
soc = m.addVars(planes, time_steps, lb = 0, ub = 100, vtype=GRB.CONTINUOUS, name="State of Charge")
τ_p = m.addVars(planes, lb= 0, vtype=GRB.CONTINUOUS, name="Total Flight Time")

#Objective Function (fill in later)
C_ch = {p: gp.quicksum(c_t_l_grid[t,l] * delta_t * p_ch[p,t,l] for t in time_steps for l in airports) for p in planes} # (2)

E_tp = {p: gp.quicksum(E_p[p] *  η_p[p] * lambda_p[p] * DOD_p[p]) for p in planes} # (4)
C_deg = {p: (C_c_b[p]/E_tp[p]) * gp.quicksum(p_ch[p,t,l] * delta_t for t in time_steps for l in airports) for p in planes} #(3)

c_p_minus = 0
c_p_plus = 0
C_i_pen = {i: gp.quicksum(c_p_minus*s_minus[i] for i in itineraries) + gp.quicksum(c_p_plus*s_plus[p,i] for p in planes) for i in itineraries} # (5)

m.setObjective(gp.quicksum(C_ch[p] + C_deg[p] + C_p_op[p] for p in planes) + gp.quicksum(C_i_pen[i] for i in itineraries), GRB.MINIMIZE, name="(1)") 

# Constraints

## Fleet Assignments
m.addConstrs((gp.quicksum(a_p_i_r[p, i, r] for r in routes_by_itinerary[i]) <= 1 for p in planes for i in itineraries), name = "(6)")
m.addConstrs((x_p_t_i[p,t,i] == gp.quicksum(a_p_i_r[p,i,r] * t_t_i_r.get((t,i,r),0) for r in routes_by_itinerary[i]) for p in planes for t in time_steps for i in itineraries), name = "(7)")
m.addConstrs((gp.quicksum(x_p_t_i[p, t, i] for i in itineraries) <= 1 for p in planes for t in time_steps), name = "(8)")
m.addConstrs((gp.quicksum(a_p_i_r[p, i_out, r] for r in routes_by_itinerary[i_out]) == gp.quicksum(a_p_i_r[p, i_ret, r] for r in routes_by_itinerary[i_ret]) 
              for p in planes 
              for i_out, i_ret in itinerary_pairs.items()), 
              name = "(9)")
m.addConstrs((gp.quicksum((a_p_i_r[p, i, r] for r in routes_by_itinerary[i]) <= H_p_l[p,l]*ϕ_i_l[i,l])
              for p in planes
              for i in itineraries
              for l in airports), name = "(10)")

## Passenger Demand
m.addConstrs(((gp.quicksum(n_p_i[p,i] for p in planes) <= itinerary_demands[i]) for i in itineraries), name="(11)") 
m.addConstrs(((0<= n_p_i[p,i] <= plane_capacities[p]) for p in planes for i in itineraries), name="(12)")
m.addConstrs((n_p_i[p,i] <= M*gp.quicksum(a_p_i_r[p,i,r] for r in routes_by_itinerary[i]) for p in planes for i in itineraries), name="(13)")

m.addConstrs((gp.quicksum(n_p_i[p,i] - s_plus[p,i] for p in planes) <= itinerary_demands[i]  for i in itineraries), name="(14)")
m.addConstrs((gp.quicksum(n_p_i[p,i] for p in planes) + s_minus[i] >= itinerary_demands[i] for i in itineraries), name="(15)")
m.addConstrs(((n_p_i[p,i] + s_plus[p,i] == gp.quicksum((a_p_i_r[p,i,r] * plane_capacities[p] for r in routes_by_itinerary[i]))) for p in planes for i in itineraries), name="(16)")
m.addConstrs(((s_plus[p,i] <= M*gp.quicksum(a_p_i_r[p,i,r] for r in routes_by_itinerary[i])) for p in planes for i in itineraries), name="(17)")

## Passenger Overload
m.addConstrs(((n_p_i[p,i] - oc_K_p[p] <= M*o_p_i[p,i]) for p in planes for i in itineraries), name="(18)") 
m.addConstrs(((oc_K_p[p]+1-n_p_i[p,i] <= M*(1-o_p_i[p,i])) for p in planes for i in itineraries), name="(19)")

m.addConstrs((w_p_i_r[p,i,r] >= o_p_i[p,i] + a_p_i_r[p,i,r] -1 for p in planes for i in itineraries for r in routes_by_itinerary[i]), name="(21)")
m.addConstrs((w_p_i_r[p,i,r] <= o_p_i[p,i] for p in planes for i in itineraries for r in routes_by_itinerary[i]), name="(22)")
m.addConstrs((w_p_i_r[p,i,r] <= a_p_i_r[p,i,r] for p in planes for i in itineraries for r in routes_by_itinerary[i]), name="(23)")
m.addConstrs((o_p_i[p,i] <= M*gp.quicksum(a_p_i_r[p,i,r] for r in routes_by_itinerary[i]) for p in planes for i in itineraries), name="(24)")

## Battery Operation
m.addConstrs((p_dch[p,t]  == gp.quicksum(a_p_i_r[p,i,r]*ϒ_t_r.get((t,r),0) + a_p_i_r[p,i,r]*ϒ_t_r_o.get((t,r),0) for i in itineraries for r in routes_by_itinerary[i]) for p in planes for t in time_steps), name="(25)")

m.addConstrs((x_stop_p_t_l[p,t,l] == gp.quicksum(a_p_i_r[p,i,r]*Λ_l_r.get((r,l),0) for i in itineraries for r in routes_by_itinerary[i]) for p in planes for t in time_steps for l in airports), name="(26)")
m.addConstrs((gp.quicksum(x_stop_p_t_l[p,t,l] <= N_l[l] for p in planes) for t in time_steps for l in airports), name="(27)")

m.addConstrs((gp.quicksum(x_p_t_i[p,t,i] for i in itineraries) + gp.quicksum(x_stop_p_t_l[p,t,l] for l in airports) + x_hub_p_t[p,t] == 1 for p in planes for t in time_steps), name="(28)")

m.addConstrs(((p_ch_max[p,t,l] == P_l[l]*(x_stop_p_t_l[p,t,l] + x_hub_p_t[p,t]*H_p_l[p,l])*wf_t_l[t,l]) for p in planes for t in time_steps for l in airports), name="(29)")
m.addConstrs((0<= Ψ_stop[p,t,l] <= p_ch_max[p,t,l] for p in planes for t in time_steps for l in airports), name="(30)")
m.addConstrs((0<= Ψ_hub[p,t,l] <= p_ch_max[p,t,l] for p in planes for t in time_steps for l in airports), name="(31)")
m.addConstrs((p_ch[p,t,l] == Ψ_hub[p,t,l] + Ψ_stop[p,t,l] for p in planes for t in time_steps for l in airports), name="(32)")


m.addConstrs((soc[p,1] == soc_i[p] + ((100*delta_t/ E_c[p]) * (gp.quicksum(p_ch[p,1,l]*η_ch[p] - p_dch[p,1]/η_dch[p] for l in airports))) for p in planes), name="(33-1)")
m.addConstrs((soc[p,t] == soc[p,t-1] + ((100*delta_t/ E_c[p]) * (gp.quicksum(p_ch[p,t,l]*η_ch[p] - p_dch[p,t]/η_dch[p] for l in airports))) for p in planes for t in time_steps if t>1), name="(33-2+)")

## Upper and Lower Bounds
m.addConstrs((τ_p[p] == (delta_t*gp.quicksum(x_p_t_i[p,t,i] for t in time_steps for i in itineraries)) for p in planes), name="(34)")
m.addConstrs((τ_p[p] <= max_τ_p[p] for p in planes), name="(35)")

m.addConstrs((soc_lower[p] <= soc[p,t] <= soc_upper[p] for p in planes for t in time_steps), name="(36)")

m.addConstrs((gp.quicksum(a_p_i_r[p,i,r] for p in planes for r in routes_by_itinerary[i]) <= F_i[i] for i in itineraries), name="(37)")
