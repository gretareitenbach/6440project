#ifndef CITY_ROAD_NETWORK_H_
#define CITY_ROAD_NETWORK_H_

#include <queue>
#include <vector>

#include <glm/glm.hpp>

#include "CityParams.hpp"
#include "DensityMap.hpp"
#include "WaterMap.hpp"
#include "SpatialGrid.hpp"
#include "Random.hpp"

namespace GLOO {
// How the local constraints changed an accepted segment. Used for stats and
// for the "color roads by constraint" debug view.
enum class ConstraintResult {
  None = 0,       // accepted exactly as the global goals proposed it
  Cut,            // crossed an existing road; cut at the intersection
  Snapped,        // ended near an existing intersection; snapped onto it
  Extended,       // ended just short of a road; extended to meet it
  WaterAdjusted,  // highway rotated to avoid the water
  Bridge,         // highway allowed to cross the river (short crossing)
  kCount
};

enum class RejectReason { Water = 0, SharpAngle, Overlap, TooShort, Bounds };

struct RoadNode {
  glm::vec2 position;
  int degree;
};

struct RoadSegment {
  int a;  // node index
  int b;  // node index
  bool highway;
  ConstraintResult constraint;
};

// A maximal run of same-class segments joined end to end through nodes that
// have exactly two roads. Chains are what we draw as splines.
struct RoadChain {
  std::vector<int> nodes;  // node indices in order
  bool highway;
  bool closed;             // loop (first node == last node, not repeated)
};

struct RejectedProposal {
  glm::vec2 a;
  glm::vec2 b;
  bool highway;
  RejectReason reason;
};

struct RoadStats {
  int proposals = 0;
  int accepted = 0;
  int by_constraint[(int)ConstraintResult::kCount] = {0, 0, 0, 0, 0, 0};
  int rejected_water = 0;
  int rejected_angle = 0;
  int rejected_overlap = 0;
  int rejected_other = 0;
  double milliseconds = 0.0;
};

// Road network grown with the extended L-system of Parish & Muller,
// "Procedural Modeling of Cities" (SIGGRAPH 2001), Sec. 3. Instead of string
// rewriting we use the equivalent priority-queue formulation:
//
//   queue <- initial highway proposals
//   while queue not empty and #segments < max:
//     p <- pop proposal with smallest time
//     if LocalConstraints(p) accepts (possibly modifying p):
//       add p to the network
//       if p was not cut/snapped: push GlobalGoals(p) with time + delay
class RoadNetwork {
 public:
  void Generate(const CityParams& params,
                const DensityMap& density,
                const WaterMap& water);

  const std::vector<RoadNode>& GetNodes() const {
    return nodes_;
  }
  const std::vector<RoadSegment>& GetSegments() const {
    return segments_;
  }
  const std::vector<RejectedProposal>& GetRejected() const {
    return rejected_;
  }
  // Groups segments into chains for spline rendering.
  std::vector<RoadChain> BuildChains() const;

  const RoadStats& GetStats() const {
    return stats_;
  }
  glm::vec2 PositionA(const RoadSegment& s) const {
    return nodes_[s.a].position;
  }
  glm::vec2 PositionB(const RoadSegment& s) const {
    return nodes_[s.b].position;
  }

 private:
  struct Proposal {
    int a_node;
    glm::vec2 dir;  // unit direction
    float length;
    bool highway;
    int time;
    int order;  // tie-breaker so the queue is deterministic

    // Filled in by the local constraints.
    glm::vec2 b;
    int b_node = -1;      // existing node the segment ends on, if any
    int split_seg = -1;   // existing segment to split at b, if any
    ConstraintResult constraint = ConstraintResult::None;
  };
  struct ProposalLater {
    bool operator()(const Proposal& x, const Proposal& y) const {
      if (x.time != y.time)
        return x.time > y.time;
      return x.order > y.order;
    }
  };

  // ---- Local constraints (Sec. 3.3) ----
  bool ApplyLocalConstraints(Proposal& p);
  bool ApplyWaterConstraint(Proposal& p);
  bool ApplyEndpointConstraint(Proposal& p, const glm::vec2& a,
                               const glm::vec2& end, ConstraintResult type);
  bool IsValidFinalSegment(const Proposal& p);

  // ---- Global goals (Sec. 3.2) ----
  void ApplyGlobalGoals(const Proposal& accepted);
  glm::vec2 ContinueDirection(const glm::vec2& dir, const glm::vec2& from,
                              bool highway);
  glm::vec2 BranchDirection(const glm::vec2& dir, float side);
  void Push(int node, const glm::vec2& dir, float length, bool highway,
            int time);

  // ---- Graph helpers ----
  int AddNode(const glm::vec2& p);
  int AddSegment(int a, int b, bool highway, ConstraintResult c);
  int SplitSegment(int seg, const glm::vec2& p);
  int FindNearbyNode(const glm::vec2& p, float radius, int exclude_a);
  bool FindFirstCrossing(const glm::vec2& a, const glm::vec2& b, int a_node,
                         int& seg_out, float& t_out, glm::vec2& point_out);
  void Reject(const Proposal& p, RejectReason reason);

  const CityParams* params_ = nullptr;
  const DensityMap* density_ = nullptr;
  const WaterMap* water_ = nullptr;
  Random rng_;

  std::vector<RoadNode> nodes_;
  std::vector<RoadSegment> segments_;
  std::vector<std::vector<int>> node_segments_;  // adjacency
  std::vector<RejectedProposal> rejected_;
  SpatialGrid segment_grid_;
  SpatialGrid node_grid_;
  std::vector<int> scratch_;
  std::priority_queue<Proposal, std::vector<Proposal>, ProposalLater> queue_;
  int next_order_ = 0;
  int current_time_ = 0;
  RoadStats stats_;
};
}  // namespace GLOO

#endif
