#include "RoadNetwork.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "Geometry2D.hpp"

namespace GLOO {
namespace {
const float kDegToRad = 3.14159265358979f / 180.0f;

// Snap a direction to the nearest of the four grid axes (+x, -x, +z, -z).
glm::vec2 SnapToGridAxis(const glm::vec2& d) {
  if (std::fabs(d.x) >= std::fabs(d.y)) {
    return glm::vec2(d.x >= 0.0f ? 1.0f : -1.0f, 0.0f);
  }
  return glm::vec2(0.0f, d.y >= 0.0f ? 1.0f : -1.0f);
}

// Acute angle between the *lines* through u and v, in [0, pi/2].
float LineAngle(const glm::vec2& u, const glm::vec2& v) {
  float angle = Geometry2D::AngleBetween(u, v);
  return std::min(angle, 3.14159265358979f - angle);
}
}  // namespace

void RoadNetwork::Generate(const CityParams& params,
                           const DensityMap& density,
                           const WaterMap& water) {
  auto start_time = std::chrono::steady_clock::now();

  params_ = &params;
  density_ = &density;
  water_ = &water;
  rng_ = Random(params.seed);

  nodes_.clear();
  segments_.clear();
  node_segments_.clear();
  rejected_.clear();
  segment_grid_.Clear(params.highway_length);
  node_grid_.Clear(params.highway_length);
  queue_ = std::priority_queue<Proposal, std::vector<Proposal>, ProposalLater>();
  next_order_ = 0;
  stats_ = RoadStats();

  // Axiom: two highways leaving the city center in opposite directions.
  int origin = AddNode(glm::vec2(0.0f));
  glm::vec2 heading(1.0f, 0.0f);
  if (params.pattern == RoadPattern::Organic) {
    heading = Geometry2D::Rotate(heading, rng_.Uniform(0.0f, 6.2831853f));
  }
  Push(origin, heading, params.highway_length, true, 0);
  Push(origin, -heading, params.highway_length, true, 0);

  while (!queue_.empty() && (int)segments_.size() < params.max_segments) {
    Proposal p = queue_.top();
    queue_.pop();
    current_time_ = p.time;
    stats_.proposals++;

    if (!ApplyLocalConstraints(p)) {
      continue;
    }

    // Commit the (possibly modified) segment to the network.
    int b_node = p.b_node;
    if (p.split_seg >= 0) {
      b_node = SplitSegment(p.split_seg, p.b);
    } else if (b_node < 0) {
      b_node = AddNode(p.b);
    }
    AddSegment(p.a_node, b_node, p.highway, p.constraint);
    stats_.accepted++;
    stats_.by_constraint[(int)p.constraint]++;

    // Cut, snapped and extended segments close off a block, so they stop.
    bool severed = p.constraint == ConstraintResult::Cut ||
                   p.constraint == ConstraintResult::Snapped ||
                   p.constraint == ConstraintResult::Extended;
    if (!severed) {
      p.b_node = b_node;
      ApplyGlobalGoals(p);
    }
  }

  auto end_time = std::chrono::steady_clock::now();
  stats_.milliseconds =
      std::chrono::duration<double, std::milli>(end_time - start_time).count();
}

// ---------------------------------------------------------------------------
// Local constraints
// ---------------------------------------------------------------------------

bool RoadNetwork::ApplyLocalConstraints(Proposal& p) {
  const CityParams& P = *params_;
  glm::vec2 a = nodes_[p.a_node].position;
  p.b = a + p.dir * p.length;
  p.b_node = -1;
  p.split_seg = -1;
  p.constraint = ConstraintResult::None;

  // Keep the city inside its square.
  if (std::fabs(p.b.x) > P.city_radius || std::fabs(p.b.y) > P.city_radius) {
    Reject(p, RejectReason::Bounds);
    return false;
  }

  // (1) Water: reject, or for highways try to bend along the shore.
  if (!ApplyWaterConstraint(p)) {
    return false;
  }

  // (2) Intersection: if the proposal crosses a road, cut it there.
  // (3) Snap: if it ends near an existing intersection, snap onto it.
  // (4) Extend: if it ends just short of a road, extend it to meet the road.
  if (!ApplyEndpointConstraint(p, a, p.b, ConstraintResult::Cut)) {
    return false;
  }
  if (p.constraint == ConstraintResult::None ||
      p.constraint == ConstraintResult::WaterAdjusted) {
    int node = FindNearbyNode(p.b, P.snap_radius, p.a_node);
    if (node >= 0) {
      p.b = nodes_[node].position;
      p.b_node = node;
      p.constraint = ConstraintResult::Snapped;
      // Snapping moved the endpoint, so make sure we did not create a new
      // crossing on the way.
      int seg;
      float t;
      glm::vec2 x;
      if (FindFirstCrossing(a, p.b, p.a_node, seg, t, x) &&
          segments_[seg].a != node && segments_[seg].b != node) {
        Reject(p, RejectReason::Overlap);
        return false;
      }
    }
  }
  if (p.constraint == ConstraintResult::None ||
      p.constraint == ConstraintResult::WaterAdjusted) {
    glm::vec2 extended = a + p.dir * (glm::length(p.b - a) + P.snap_radius);
    if (!ApplyEndpointConstraint(p, a, extended, ConstraintResult::Extended)) {
      return false;
    }
  }

  return IsValidFinalSegment(p);
}

bool RoadNetwork::ApplyWaterConstraint(Proposal& p) {
  if (!water_->IsEnabled()) {
    return true;
  }
  const float kMargin = 0.1f;
  glm::vec2 a = nodes_[p.a_node].position;
  if (!water_->SegmentTouches(a, p.b, kMargin)) {
    return true;
  }
  if (p.highway && params_->highway_bridges) {
    // Bridge: keep the heading and stretch the segment across the river, but
    // only if the far bank is close (roughly perpendicular crossings).
    float max_len = p.length + params_->max_bridge_widths * 2.0f *
                                   water_->GetHalfWidth();
    for (float len = p.length; len <= max_len; len += 0.25f * p.length) {
      glm::vec2 b = a + p.dir * len;
      if (std::fabs(b.x) > params_->city_radius ||
          std::fabs(b.y) > params_->city_radius)
        break;
      if (!water_->PointTouches(b, 2.0f * kMargin)) {
        p.length = len;
        p.b = b;
        p.constraint = ConstraintResult::Bridge;
        return true;
      }
    }
  }
  if (p.highway) {
    // "Adjust": rotate in growing steps, alternating sides, until dry.
    const float step = 10.0f * kDegToRad;
    float max_turn = params_->max_water_turn_deg * kDegToRad;
    for (float turn = step; turn <= max_turn + 1e-4f; turn += step) {
      for (int s = -1; s <= 1; s += 2) {
        glm::vec2 dir = Geometry2D::Rotate(p.dir, s * turn);
        glm::vec2 b = a + dir * p.length;
        if (std::fabs(b.x) > params_->city_radius ||
            std::fabs(b.y) > params_->city_radius)
          continue;
        if (!water_->SegmentTouches(a, b, kMargin)) {
          p.dir = dir;
          p.b = b;
          p.constraint = ConstraintResult::WaterAdjusted;
          return true;
        }
      }
    }
  }
  Reject(p, RejectReason::Water);
  return false;
}

// Looks for the first existing road crossed by [a, end]. If one is found,
// the proposal is shortened to end there (on the road's nearby endpoint if
// the crossing is close to it, otherwise on a new node that splits the road).
bool RoadNetwork::ApplyEndpointConstraint(Proposal& p,
                                          const glm::vec2& a,
                                          const glm::vec2& end,
                                          ConstraintResult type) {
  int seg;
  float t;
  glm::vec2 x;
  if (!FindFirstCrossing(a, end, p.a_node, seg, t, x)) {
    return true;  // nothing crossed; proposal unchanged
  }
  const RoadSegment& s = segments_[seg];
  glm::vec2 sa = nodes_[s.a].position, sb = nodes_[s.b].position;

  // Crossing at a very shallow angle makes slivers; reject instead.
  if (LineAngle(end - a, sb - sa) <
      params_->min_intersection_angle_deg * kDegToRad) {
    Reject(p, RejectReason::SharpAngle);
    return false;
  }

  // Prefer an existing intersection if the crossing is right next to one.
  float near_dist = 0.5f * params_->snap_radius;
  int end_node = -1;
  if (glm::length(x - sa) < near_dist) {
    end_node = s.a;
  } else if (glm::length(x - sb) < near_dist) {
    end_node = s.b;
  }
  if (end_node == p.a_node) {
    Reject(p, RejectReason::Overlap);
    return false;
  }

  p.constraint = type;
  if (end_node >= 0) {
    p.b = nodes_[end_node].position;
    p.b_node = end_node;
    p.split_seg = -1;
  } else {
    p.b = x;
    p.b_node = -1;
    p.split_seg = seg;
  }
  return true;
}

bool RoadNetwork::IsValidFinalSegment(const Proposal& p) {
  const CityParams& P = *params_;
  glm::vec2 a = nodes_[p.a_node].position;
  glm::vec2 ab = p.b - a;
  float len = glm::length(ab);
  if (len < 0.25f * P.street_length) {
    Reject(p, RejectReason::TooShort);
    return false;
  }
  float min_angle = P.min_intersection_angle_deg * kDegToRad;

  // No duplicate edges, and no sliver angles at either endpoint.
  for (int id : node_segments_[p.a_node]) {
    const RoadSegment& s = segments_[id];
    int other = s.a == p.a_node ? s.b : s.a;
    if (other == p.b_node) {
      Reject(p, RejectReason::Overlap);
      return false;
    }
    glm::vec2 out = nodes_[other].position - a;
    if (Geometry2D::AngleBetween(out, ab) < min_angle) {
      Reject(p, RejectReason::SharpAngle);
      return false;
    }
  }
  if (p.b_node >= 0) {
    for (int id : node_segments_[p.b_node]) {
      const RoadSegment& s = segments_[id];
      int other = s.a == p.b_node ? s.b : s.a;
      glm::vec2 out = nodes_[other].position - p.b;
      if (Geometry2D::AngleBetween(out, -ab) < min_angle) {
        Reject(p, RejectReason::SharpAngle);
        return false;
      }
    }
    if (nodes_[p.b_node].degree >= 4) {
      Reject(p, RejectReason::Overlap);
      return false;
    }
  }

  // No road may run right alongside another one without touching it.
  float clearance = 0.3f * P.snap_radius;
  glm::vec2 lo = glm::min(a, p.b) - glm::vec2(clearance);
  glm::vec2 hi = glm::max(a, p.b) + glm::vec2(clearance);
  segment_grid_.Query(lo, hi, scratch_);
  for (int id : scratch_) {
    const RoadSegment& s = segments_[id];
    if (s.a == p.a_node || s.b == p.a_node || s.a == p.b_node ||
        s.b == p.b_node || id == p.split_seg)
      continue;
    if (Geometry2D::SegmentSegmentDistance(a, p.b, nodes_[s.a].position,
                                           nodes_[s.b].position) <
        clearance) {
      Reject(p, RejectReason::Overlap);
      return false;
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// Global goals
// ---------------------------------------------------------------------------

void RoadNetwork::ApplyGlobalGoals(const Proposal& accepted) {
  const CityParams& P = *params_;
  glm::vec2 a = nodes_[accepted.a_node].position;
  glm::vec2 b = nodes_[accepted.b_node].position;
  glm::vec2 dir = glm::normalize(b - a);
  float pop = density_->Sample(b);
  bool organic = P.pattern == RoadPattern::Organic;

  if (accepted.highway) {
    // Highways keep going, steering toward population in organic mode.
    Push(accepted.b_node, ContinueDirection(dir, b, true), P.highway_length,
         true, current_time_ + 1);

    for (int s = -1; s <= 1; s += 2) {
      glm::vec2 side_dir = BranchDirection(dir, (float)s);
      if (rng_.Chance(P.highway_branch_prob)) {
        Push(accepted.b_node, side_dir, P.highway_length, true,
             current_time_ + 1);
      } else if (rng_.Chance(P.street_branch_prob * pop)) {
        // Streets wait so that highways spread out across the map first.
        Push(accepted.b_node, side_dir, P.street_length, false,
             current_time_ + 1 + P.street_delay);
      }
    }
  } else {
    // Streets only grow where enough people live.
    if (pop < P.min_street_density) {
      return;
    }
    float length = P.street_length;
    if (organic) {
      length *= rng_.Uniform(0.85f, 1.15f);
    }
    Push(accepted.b_node, ContinueDirection(dir, b, false), length, false,
         current_time_ + 1);
    for (int s = -1; s <= 1; s += 2) {
      if (rng_.Chance(P.street_branch_prob * pop)) {
        Push(accepted.b_node, BranchDirection(dir, (float)s), length, false,
             current_time_ + 1);
      }
    }
  }
}

glm::vec2 RoadNetwork::ContinueDirection(const glm::vec2& dir,
                                         const glm::vec2& from,
                                         bool highway) {
  const CityParams& P = *params_;
  if (P.pattern == RoadPattern::Grid) {
    return SnapToGridAxis(dir);  // rectangular grid: always straight ahead
  }
  float max_angle = P.organic_angle_deg * kDegToRad;
  if (!highway) {
    return Geometry2D::Rotate(dir, rng_.Uniform(-max_angle, max_angle) * 0.6f);
  }
  // Organic highways cast a few rays and follow the most populated one.
  int samples = std::max(P.highway_samples, 2);
  glm::vec2 best = dir;
  float best_score = -1.0f;
  for (int i = 0; i < samples; i++) {
    float angle = -max_angle + 2.0f * max_angle * i / (samples - 1);
    glm::vec2 cand = Geometry2D::Rotate(dir, angle);
    float score = density_->Sample(from + cand * P.highway_length * 1.5f) +
                  0.05f * rng_.Uniform();
    if (score > best_score) {
      best_score = score;
      best = cand;
    }
  }
  return best;
}

glm::vec2 RoadNetwork::BranchDirection(const glm::vec2& dir, float side) {
  const CityParams& P = *params_;
  glm::vec2 perp = Geometry2D::Perp(dir) * side;
  if (P.pattern == RoadPattern::Grid) {
    return SnapToGridAxis(perp);
  }
  float jitter = P.organic_angle_deg * kDegToRad * 0.5f;
  return Geometry2D::Rotate(perp, rng_.Uniform(-jitter, jitter));
}

void RoadNetwork::Push(int node,
                       const glm::vec2& dir,
                       float length,
                       bool highway,
                       int time) {
  Proposal p;
  p.a_node = node;
  p.dir = glm::normalize(dir);
  p.length = length;
  p.highway = highway;
  p.time = time;
  p.order = next_order_++;
  queue_.push(p);
}

// ---------------------------------------------------------------------------
// Graph helpers
// ---------------------------------------------------------------------------

int RoadNetwork::AddNode(const glm::vec2& p) {
  RoadNode n;
  n.position = p;
  n.degree = 0;
  nodes_.push_back(n);
  node_segments_.emplace_back();
  int id = (int)nodes_.size() - 1;
  node_grid_.Insert(id, p, p);
  return id;
}

int RoadNetwork::AddSegment(int a, int b, bool highway, ConstraintResult c) {
  RoadSegment s;
  s.a = a;
  s.b = b;
  s.highway = highway;
  s.constraint = c;
  segments_.push_back(s);
  int id = (int)segments_.size() - 1;
  node_segments_[a].push_back(id);
  node_segments_[b].push_back(id);
  nodes_[a].degree++;
  nodes_[b].degree++;
  glm::vec2 pa = nodes_[a].position, pb = nodes_[b].position;
  segment_grid_.Insert(id, glm::min(pa, pb), glm::max(pa, pb));
  return id;
}

// Splits segment `seg` at point p, returning the new middle node. The first
// half keeps the old id (its grid cells still cover it), the second half is
// appended as a new segment.
int RoadNetwork::SplitSegment(int seg, const glm::vec2& p) {
  int mid = AddNode(p);
  RoadSegment old = segments_[seg];

  // Detach the old far endpoint.
  std::vector<int>& adj_b = node_segments_[old.b];
  adj_b.erase(std::remove(adj_b.begin(), adj_b.end(), seg), adj_b.end());
  nodes_[old.b].degree--;

  segments_[seg].b = mid;
  node_segments_[mid].push_back(seg);
  nodes_[mid].degree++;

  AddSegment(mid, old.b, old.highway, old.constraint);
  return mid;
}

int RoadNetwork::FindNearbyNode(const glm::vec2& p,
                                float radius,
                                int exclude_a) {
  node_grid_.Query(p - glm::vec2(radius), p + glm::vec2(radius), scratch_);
  int best = -1;
  float best_dist = radius;
  for (int id : scratch_) {
    if (id == exclude_a || nodes_[id].degree >= 4)
      continue;
    float d = glm::length(nodes_[id].position - p);
    if (d < best_dist) {
      best_dist = d;
      best = id;
    }
  }
  return best;
}

bool RoadNetwork::FindFirstCrossing(const glm::vec2& a,
                                    const glm::vec2& b,
                                    int a_node,
                                    int& seg_out,
                                    float& t_out,
                                    glm::vec2& point_out) {
  segment_grid_.Query(glm::min(a, b), glm::max(a, b), scratch_);
  bool found = false;
  t_out = 2.0f;
  for (int id : scratch_) {
    const RoadSegment& s = segments_[id];
    if (s.a == a_node || s.b == a_node)
      continue;  // roads sharing our start node are handled by angle checks
    float t, u;
    if (Geometry2D::SegmentIntersection(a, b, nodes_[s.a].position,
                                        nodes_[s.b].position, t, u) &&
        t > 1e-4f && t < t_out) {
      t_out = t;
      seg_out = id;
      found = true;
    }
  }
  if (found) {
    point_out = a + t_out * (b - a);
  }
  return found;
}

void RoadNetwork::Reject(const Proposal& p, RejectReason reason) {
  switch (reason) {
    case RejectReason::Water:
      stats_.rejected_water++;
      break;
    case RejectReason::SharpAngle:
      stats_.rejected_angle++;
      break;
    case RejectReason::Overlap:
      stats_.rejected_overlap++;
      break;
    default:
      stats_.rejected_other++;
      break;
  }
  if (reason == RejectReason::Bounds) {
    return;  // not interesting to draw
  }
  RejectedProposal r;
  r.a = nodes_[p.a_node].position;
  r.b = r.a + p.dir * p.length;
  r.highway = p.highway;
  r.reason = reason;
  rejected_.push_back(r);
}
// ---------------------------------------------------------------------------
// Chains for spline rendering
// ---------------------------------------------------------------------------

std::vector<RoadChain> RoadNetwork::BuildChains() const {
  std::vector<RoadChain> chains;
  std::vector<char> used(segments_.size(), 0);

  // A node continues a chain if exactly two roads of the same class meet there.
  auto passes_through = [&](int node) {
    const std::vector<int>& adj = node_segments_[node];
    return adj.size() == 2 &&
           segments_[adj[0]].highway == segments_[adj[1]].highway;
  };
  auto walk = [&](int start_node, int first_seg) {
    RoadChain chain;
    chain.highway = segments_[first_seg].highway;
    chain.closed = false;
    chain.nodes.push_back(start_node);
    int node = start_node, seg = first_seg;
    while (true) {
      used[seg] = 1;
      const RoadSegment& s = segments_[seg];
      node = (s.a == node) ? s.b : s.a;
      if (node == start_node) {
        chain.closed = true;  // came back around a loop
        break;
      }
      chain.nodes.push_back(node);
      if (!passes_through(node))
        break;
      const std::vector<int>& adj = node_segments_[node];
      seg = (adj[0] == seg) ? adj[1] : adj[0];
      if (used[seg])
        break;
    }
    chains.push_back(chain);
  };

  // Open chains start at dead ends, junctions and class changes...
  for (int n = 0; n < (int)nodes_.size(); n++) {
    if (passes_through(n))
      continue;
    for (int seg : node_segments_[n]) {
      if (!used[seg])
        walk(n, seg);
    }
  }
  // ...and whatever is left are closed loops.
  for (int seg = 0; seg < (int)segments_.size(); seg++) {
    if (!used[seg])
      walk(segments_[seg].a, seg);
  }
  return chains;
}
}  // namespace GLOO
