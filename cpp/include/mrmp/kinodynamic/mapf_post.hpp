#pragma once

#include <set>
#include <string>
#include <vector>

#include "mrmp/core/capabilities.hpp"
#include "mrmp/core/planner.hpp"
#include "mrmp/core/trace.hpp"
#include "mrmp/core/types.hpp"

namespace mrmp::kinodynamic {

// MAPF-POST — plan post-processing, the first algorithm of the kinodynamic branch.
//
// Hönig, Kumar, Cohen, Ma, Xu, Ayanian & Koenig (ICAPS 2016), "Multi-Agent Path
// Finding with Kinematic Constraints": MAPF solvers plan on a graph in discrete
// steps; real robots move continuously at finite velocity. MAPF-POST plans no new
// paths. It takes the search branch's collision-free discrete plan (CBS runs here,
// silently, as the underlying solver) and converts it into a plan-execution
// schedule: per-agent routes with wait actions removed plus one earliest arrival
// time per retained location.
//
// The conversion (the paper's Algorithm 1):
//
// * TPG. A vertex is an event — "agent j enters location s at discrete step t"
//   (waits removed: the first occurrence of each retained location keeps its step).
//   Type-1 edges chain each agent's own events in route order. Type-2 edges encode
//   the plan's collision-freeness as precedence: for every location two agents both
//   enter, an edge runs from the EARLIER visitor's event to the LATER one (the scan
//   stops at the first later visit — later ones are implied by transitivity). The
//   earlier visitor always has an outgoing move edge, since an agent located there
//   would collide with the later one, and the later visitor arrives at a step >= 1
//   and so has an incoming one.
// * Augmentation. Every Type-1 edge e (length l(e) = 1 here, always — retained
//   cells are adjacent) splits into v -> m1 (length delta), m1 -> m2 (l - 2*delta),
//   m2 -> v' (delta); each Type-2 edge is rewired from the earlier visitor's safety
//   marker m1 (delta past its cell, on the outgoing edge) to the later visitor's
//   marker m2 (delta before its cell, on the incoming edge). The paper requires
//   l(e) > 2*delta, so only 0 < delta < 0.5 is accepted. At delta = 0.5 both markers
//   of an edge fall on its midpoint: an agent waiting there can be hit by the one
//   following it.
// * STN. Every augmented edge becomes a simple temporal constraint [LB, inf] with
//   LB = its length / v_k (that agent's own velocity limit) and Type-2 edges get
//   [0, inf]; each agent's first event is pinned to t = 0 ([0, 0] from X_S). The
//   graph stays acyclic (Type-2 edges always point forward in discrete step), so the
//   STN is always consistent (paper Theorem 1) and the EARLIEST schedule exists. It
//   is computed as max-relaxation Bellman-Ford on the constraint edges, which yields
//   the paper's t(v) = -dist(v, X_S) over the distance graph; expanded_nodes counts
//   every relaxation that strictly improved a label (the algorithm's own work metric,
//   never the base search's).
//
// Execution (the uniform velocity model, core `timed_position`): an agent crosses
// each edge of the augmented graph, marker to marker, at a constant speed. If it has
// to wait for a later cell it slows down between the two markers instead of stopping
// on the cell, so it leaves the cell's cloud at its scheduled marker time. Safety
// (paper Theorem 2): point agents executing the schedule this way keep graph distance
// >= 2*delta*v_min/v_max > 0, where v_min and v_max are the slowest and fastest of
// those speeds. The Type-2 edge lets the later visitor reach its marker only after the
// earlier one has passed its own.
//
// The earliest schedule already minimizes both flow time (sum_of_costs, the goal
// arrival times summed) and makespan over all schedules of this TPG. The paper's LP
// that maximizes v_min is not implemented. The non-holonomic extension (orientation
// vertices, rotate actions) is out of scope: robots here stay point agents on a grid.
//
// Determinism across languages: vertex numbering and edge-list order are fixed by
// construction order (agents in index order, segments ascending; Type-2 scans agent
// index then step then other-agent index), and delta plus every demo vmax value are
// dyadic rationals so all times are exactly representable doubles — the strict
// improvement counts and arrival times are bit-identical across languages.
class MapfPost final : public core::KinodynamicPlanner {
 public:
  explicit MapfPost(core::ParamSet params) : KinodynamicPlanner(std::move(params)) {}

  std::string name() const override { return "mapf_post"; }
  std::set<core::Capability> required_capabilities() const override {
    return {core::Capability::DISCRETE_SPACE};
  }

  core::TimedPlanResult plan(const core::DiscreteSpace& space,
                             const std::vector<core::AgentTask>& tasks,
                             core::TraceRecorder* recorder) override;

 private:
  // One STN constraint: the tail's time plus LB never exceeds the head's.
  struct Edge {
    int src = 0;
    int dst = 0;
    double lb = 0.0;
  };

  // The augmented TPG as a flat edge list plus the initial labels (every vertex -inf,
  // every agent's first event pinned to 0). Vertex ids ascend agent by agent (each
  // agent's events in step order), then markers take the remaining ids in chain order.
  static void build_stn(const std::vector<std::vector<core::Cell>>& paths,
                        const std::vector<std::vector<core::Cell>>& routes,
                        const std::vector<std::vector<int>>& steps,
                        const std::vector<core::AgentTask>& tasks, double delta,
                        std::vector<double>& labels, std::vector<Edge>& edges,
                        std::vector<std::vector<int>>& event_ids);

  // Max-relaxation Bellman-Ford on the constraint edges — the DAG's unique fixed point.
  // Every pass reads every edge in construction order; a pass that improves nothing stops
  // the loop. Returns the count of relaxations that strictly improved a label.
  static int relax(std::vector<double>& labels, const std::vector<Edge>& edges);
};

}  // namespace mrmp::kinodynamic
