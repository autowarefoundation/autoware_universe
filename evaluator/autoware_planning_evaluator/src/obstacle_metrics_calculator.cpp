// Copyright 2025 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/planning_evaluator/obstacle_metrics_calculator.hpp"

#include "autoware/planning_evaluator/metrics/metrics_utils.hpp"
#include "autoware_utils/geometry/geometry.hpp"

#include <Eigen/Geometry>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>

#include <boost/container/small_vector.hpp>
#include <boost/geometry.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <vector>

namespace planning_diagnostics
{
namespace
{
// Refine a bracketed transition between a separated and an overlapping footprint.
// Interpolation preserves the orientation of each pose, including in reverse.
template <typename Intersects>
double contact_fraction(Intersects intersects)
{
  double lo = 0.0;
  double hi = 1.0;
  constexpr int refinement_steps = 16;
  for (int i = 0; i < refinement_steps; ++i) {
    const double mid = (lo + hi) * 0.5;
    if (intersects(mid)) {
      hi = mid;
    } else {
      lo = mid;
    }
  }
  return hi;
}

double ego_contact_fraction(
  const EgoTrajectoryPoint & outside, const EgoTrajectoryPoint & inside, const Polygon2d & obstacle,
  const VehicleInfo & vehicle, double margin)
{
  // Reuse the local footprint and apply one rotation per trial pose. Building
  // the full vehicle polygon at every bisection step dominates dense sampling.
  const auto local = vehicle.createFootprint(margin);
  Polygon2d polygon;
  polygon.outer().resize(local.size());
  return contact_fraction([&](double ratio) {
    const auto pose =
      autoware_utils::calc_interpolated_pose(outside.pose, inside.pose, ratio, false);
    const auto & q = pose.orientation;
    const auto r = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
    for (size_t i = 0; i < local.size(); ++i) {
      polygon.outer()[i].x() = pose.position.x + r(0, 0) * local[i].x() + r(0, 1) * local[i].y();
      polygon.outer()[i].y() = pose.position.y + r(1, 0) * local[i].x() + r(1, 1) * local[i].y();
    }
    return metrics::utils::polygon_intersects(polygon, obstacle);
  });
}

struct Projection
{
  double min;
  double max;
};

Projection project(const Polygon2d & polygon, double nx, double ny)
{
  double lo = std::numeric_limits<double>::infinity();
  double hi = -lo;
  for (const auto & p : polygon.outer()) {
    const double d = nx * p.x() + ny * p.y();
    lo = std::min(lo, d);
    hi = std::max(hi, d);
  }
  return {lo, hi};
}

// On a strictly convex ring a local projection extreme is global. Start
// each search at the previous supporting vertex as the axis rotates.
struct Support
{
  const Polygon2d & polygon;
  bool convex = metrics::utils::is_large_convex_ring(polygon);
  size_t lo = 0;
  size_t hi = 0;

  Projection operator()(double nx, double ny)
  {
    if (!convex) {
      return project(polygon, nx, ny);
    }
    const auto & ring = polygon.outer();
    const size_t n = ring.size() - 1;
    const auto dot = [&](size_t i) { return nx * ring[i].x() + ny * ring[i].y(); };
    const auto extreme = [&](size_t & i, auto better) {
      const auto improves = [&](size_t j) {
        const double candidate = dot(j);
        const double current = dot(i);
        if (candidate != current) {
          return better(candidate, current);
        }
        // Large map coordinates can round distinct projections to the
        // same value. Project the local edge to resolve the tie.
        const double dx = ring[j].x() - ring[i].x();
        const double dy = ring[j].y() - ring[i].y();
        return better(nx * dx + ny * dy, 0.0);
      };
      while (true) {
        const size_t next = i + 1 == n ? 0 : i + 1;
        const size_t prev = i == 0 ? n - 1 : i - 1;
        if (improves(next)) {
          i = next;
        } else if (improves(prev)) {
          i = prev;
        } else {
          return dot(i);
        }
      }
    };
    return {extreme(lo, std::less<>{}), extreme(hi, std::greater<>{})};
  }
};

// Project both footprints on the local lateral axis. A longitudinal gap alone
// says nothing about whether a vehicle enters the other's path from the side.
bool laterally_separated(const Polygon2d & a, const Polygon2d & b, double yaw)
{
  const double nx = -std::sin(yaw);
  const double ny = std::cos(yaw);
  const auto ego = project(a, nx, ny);
  const auto object = project(b, nx, ny);
  return ego.max < object.min || object.max < ego.min;
}

bool ego_enters_from_side(
  const std::vector<EgoTrajectoryPoint> & ego, ObstacleTrajectoryPoint & object,
  const Shape & shape)
{
  const size_t first = object.first_overlapping_ego_trajectory_index;
  object.setPolygon(shape);
  return first > 0 &&
         laterally_separated(
           *object.polygon, *ego[first - 1].polygon, tf2::getYaw(object.pose.orientation));
}

bool object_enters_from_side(
  const std::vector<EgoTrajectoryPoint> & ego, std::vector<ObstacleTrajectoryPoint> & object,
  size_t begin, const Shape & shape)
{
  if (begin > 0) {
    const auto & host = ego[object[begin].first_overlapping_ego_trajectory_index];
    // A prediction knot can already be inside the lateral corridor while
    // still behind ego. Check back to the previous synchronized sample.
    const auto at_entry = std::lower_bound(
      ego.begin(), ego.end(), object[begin].time_from_start_s,
      [](const auto & p, double t) { return p.time_from_start_s < t; });
    const double start = at_entry == ego.begin() ? 0.0 : std::prev(at_entry)->time_from_start_s;
    for (size_t k = begin; k > 0; --k) {
      auto & previous = object[k - 1];
      previous.setPolygon(shape);
      if (
        laterally_separated(*host.polygon, *previous.polygon, tf2::getYaw(host.pose.orientation))) {
        return true;
      }
      if (previous.time_from_start_s <= start) {
        break;
      }
    }
  }
  return false;
}

// A point in this plane is a pair of independent times, one on each
// trajectory segment. Start with [0,1] x [0,1] in segment-relative time.
struct TimePair
{
  double ego;
  double object;
};
using TimePairs = boost::container::small_vector<TimePair, 8>;

// Intersect the feasible time pairs with a linear constraint gap(u,v) <= 0.
template <typename Gap>
void clip_times(TimePairs & pairs, Gap gap)
{
  if (std::none_of(pairs.begin(), pairs.end(), [&](TimePair t) { return gap(t) > 0.0; })) {
    return;
  }
  TimePairs clipped;
  auto a = pairs.back();
  double ga = gap(a);
  for (const auto & b : pairs) {
    const double gb = gap(b);
    if ((ga > 0.0) != (gb > 0.0)) {
      const double r = ga / (ga - gb);
      clipped.push_back({a.ego + r * (b.ego - a.ego), a.object + r * (b.object - a.object)});
    }
    if (gb <= 0.0) {
      clipped.push_back(b);
    }
    a = b;
    ga = gb;
  }
  pairs.swap(clipped);
}

// Along each separating axis the two projected intervals must overlap.
// Interpolating the support of each convex footprint is exact for translation
// and approximates rotation between samples. Include axes from both endpoints.
double signed_time_gap(
  const EgoTrajectoryPoint & e0, const EgoTrajectoryPoint & e1, const ObstacleTrajectoryPoint & o0,
  const ObstacleTrajectoryPoint & o1, double horizon)
{
  const double ego_dt = e1.time_from_start_s - e0.time_from_start_s;
  const double object_dt = o1.time_from_start_s - o0.time_from_start_s;
  const double end = std::min(1.0, (horizon - e0.time_from_start_s) / ego_dt);
  TimePairs pairs{{0.0, 0.0}, {end, 0.0}, {end, 1.0}, {0.0, 1.0}};
  Support start{*o0.polygon};
  Support finish{*o1.polygon};
  for (const auto * polygon : {&*e0.polygon, &*e1.polygon, &*o0.polygon, &*o1.polygon}) {
    const auto & ring = polygon->outer();
    for (size_t k = 0; k < ring.size(); ++k) {
      const auto & a = ring[k];
      const auto & b = ring[(k + 1) % ring.size()];
      const double nx = a.y() - b.y();
      const double ny = b.x() - a.x();
      if (nx == 0.0 && ny == 0.0) {
        continue;
      }
      const auto ego_start = project(*e0.polygon, nx, ny);
      const auto ego_end = project(*e1.polygon, nx, ny);
      const auto object_start = start(nx, ny);
      const auto object_end = finish(nx, ny);
      clip_times(pairs, [&](TimePair t) {
        const double ego_min = ego_start.min + t.ego * (ego_end.min - ego_start.min);
        const double object_max = object_start.max + t.object * (object_end.max - object_start.max);
        return ego_min - object_max;
      });
      if (pairs.empty()) {
        return std::numeric_limits<double>::infinity();
      }
      clip_times(pairs, [&](TimePair t) {
        const double object_min = object_start.min + t.object * (object_end.min - object_start.min);
        const double ego_max = ego_start.max + t.ego * (ego_end.max - ego_start.max);
        return object_min - ego_max;
      });
      if (pairs.empty()) {
        return std::numeric_limits<double>::infinity();
      }
    }
  }

  // The signed time difference is linear, so its extrema lie at vertices.
  // Straddling the diagonal means a simultaneous contact between samples.
  double lo = std::numeric_limits<double>::infinity();
  double hi = -lo;
  for (const auto & t : pairs) {
    const double gap =
      e0.time_from_start_s - o0.time_from_start_s + t.ego * ego_dt - t.object * object_dt;
    lo = std::min(lo, gap);
    hi = std::max(hi, gap);
  }
  return hi < 0.0 ? hi : std::max(0.0, lo);
}

// A crossing can momentarily cover the entire lane. Require the lateral
// motion to settle before treating the object as a follower.
bool is_following(
  const EgoTrajectoryPoint & ego, const ObstacleTrajectoryPoint & previous,
  const ObstacleTrajectoryPoint & object, double stop_velocity_mps)
{
  const double yaw = tf2::getYaw(ego.pose.orientation);
  const double nx = -std::sin(yaw);
  const double ny = std::cos(yaw);
  const double lateral_motion = nx * (object.pose.position.x - previous.pose.position.x) +
                                ny * (object.pose.position.y - previous.pose.position.y);
  const double dt = object.time_from_start_s - previous.time_from_start_s;
  if (std::abs(lateral_motion) > stop_velocity_mps * dt) {
    return false;
  }
  // Exact containment would require perfect alignment for equal-width cars.
  const auto a = project(*ego.polygon, nx, ny);
  const auto b = project(*object.polygon, nx, ny);
  const double overlap = std::min(a.max, b.max) - std::max(a.min, b.min);
  constexpr double aligned_fraction = 0.9;
  return overlap >= aligned_fraction * std::min(a.max - a.min, b.max - b.min);
}

// A rear cut-in can start before the car reaches the first ego footprint.
// Trace the lateral movement back from contact, stopping at a reversal or
// an established following pose. Compare headings at the same path location
// so that a bend alone does not look like a lane change.
bool still_cutting_in(
  const std::vector<EgoTrajectoryPoint> & ego, std::vector<ObstacleTrajectoryPoint> & object,
  size_t begin, size_t contact, const Shape & shape, double stop_velocity_mps)
{
  if (begin == 0) {
    return false;
  }
  const bool observed_entry = object_enters_from_side(ego, object, begin, shape);
  const auto & entry = ego[object[begin].first_overlapping_ego_trajectory_index];
  double direction = 0.0;
  for (size_t k = contact; k > 0; --k) {
    auto & from = object[k - 1];
    auto & to = object[k];
    const auto * host = &entry;
    if (k >= begin) {
      const auto distance = [&](const auto & p) {
        return autoware_utils::calc_squared_distance2d(p.pose, to.pose);
      };
      host = &*std::min_element(
        ego.begin() + to.first_overlapping_ego_trajectory_index,
        ego.begin() + to.last_overlapping_ego_trajectory_index + 1,
        [&](const auto & a, const auto & b) { return distance(a) < distance(b); });
      to.setPolygon(shape);
      if (is_following(*host, from, to, stop_velocity_mps)) {
        return false;
      }
    }
    // Once the entry itself is observed, minor changes in lateral motion
    // do not cancel it. Check only whether the car settled into following.
    if (observed_entry) {
      if (k == begin) {
        return true;
      }
      continue;
    }
    const double yaw = tf2::getYaw(host->pose.orientation);
    const auto offset = [&](const Pose & pose) {
      return std::cos(yaw) * (pose.position.y - host->pose.position.y) -
             std::sin(yaw) * (pose.position.x - host->pose.position.x);
    };
    const double dy = offset(to.pose) - offset(from.pose);
    if (k == contact) {
      // A slow drift away from the centerline after crossing behind ego
      // is no longer an entry. A fast crossing may still be in progress.
      if (
        dy * offset(to.pose) >= 0.0 &&
        std::abs(dy) <= stop_velocity_mps * (to.time_from_start_s - from.time_from_start_s)) {
        return false;
      }
      direction = std::copysign(1.0, dy);
    }
    if (direction * dy <= 0.0) {
      return false;
    }
    if (k <= begin) {
      from.setPolygon(shape);
      if (laterally_separated(*entry.polygon, *from.polygon, tf2::getYaw(entry.pose.orientation))) {
        return true;
      }
    }
  }
  return false;
}

// Keep each change of object motion, even inside an ego segment.
void add_prediction_knots(
  std::vector<ObstacleTrajectoryPoint> & samples,
  const autoware_perception_msgs::msg::PredictedPath & path, double dt)
{
  const double end = samples.back().time_from_start_s;
  const size_t count = samples.size();
  size_t next = 1;
  constexpr double time_epsilon_s = 1e-9;
  for (size_t k = 1; k < path.path.size() && k * dt < end - time_epsilon_s; ++k) {
    const double t = k * dt;
    while (samples[next].time_from_start_s < t - time_epsilon_s) {
      ++next;
    }
    if (samples[next].time_from_start_s > t + time_epsilon_s) {
      samples.emplace_back(path.path[k], t);
    }
  }
  if (samples.size() > count) {
    std::inplace_merge(
      samples.begin(), samples.begin() + count, samples.end(),
      [](const auto & a, const auto & b) { return a.time_from_start_s < b.time_from_start_s; });
  }
}

double calculate_pet(
  const std::vector<EgoTrajectoryPoint> & ego, std::vector<ObstacleTrajectoryPoint> & object,
  const Shape & shape, double speed, double stop_velocity_mps)
{
  const double horizon = object.back().time_from_start_s;
  // A single jittery segment can exceed the speed threshold on a parked car.
  // If reported stopped, require a predicted excursion of two seconds
  // of motion at that threshold (or the available horizon when shorter).
  constexpr double motion_window_s = 2.0;
  const double min_motion = stop_velocity_mps * std::min(motion_window_s, horizon);
  if (speed <= stop_velocity_mps && std::none_of(object.begin(), object.end(), [&](const auto & p) {
        return calc_distance2d(p.pose, object.front().pose) > min_motion;
      })) {
    return std::numeric_limits<double>::infinity();
  }
  double pet = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < object.size(); ++i) {
    if (!object[i].is_overlapping_with_ego_trajectory) {
      continue;
    }
    const size_t begin = i;
    size_t entry_row = i;
    while (i + 1 < object.size() && object[i + 1].is_overlapping_with_ego_trajectory) {
      ++i;
      if (
        object[i].first_overlapping_ego_trajectory_index <
        object[entry_row].first_overlapping_ego_trajectory_index) {
        entry_row = i;
      }
    }

    // Ego can follow a lead vehicle through a shared position. When ego
    // passes first, require evidence of a crossing or a lateral entry.
    bool leaves_side = false;
    if (i + 1 < object.size()) {
      object[i + 1].setPolygon(shape);
      const auto & host = ego[object[i].last_overlapping_ego_trajectory_index];
      leaves_side = laterally_separated(
        *host.polygon, *object[i + 1].polygon, tf2::getYaw(host.pose.orientation));
    }
    const bool enters_side = object_enters_from_side(ego, object, begin, shape) ||
                             ego_enters_from_side(ego, object[entry_row], shape);

    // Once a rear merge has finished, a small drift must not restart it.
    // A subsequent exit starts only after the last aligned following pose.
    size_t first_aligned = i + 1;
    size_t last_aligned = 0;
    if (enters_side || leaves_side) {
      for (size_t row = std::max(begin, size_t{1}); row <= i; ++row) {
        auto & point = object[row];
        const auto & host = ego[point.last_overlapping_ego_trajectory_index];
        if (host.time_from_start_s >= point.time_from_start_s) {
          continue;
        }
        point.setPolygon(shape);
        if (is_following(host, object[row - 1], point, stop_velocity_mps)) {
          first_aligned = std::min(first_aligned, row);
          last_aligned = row;
        }
      }
    }

    // Sampled overlaps bound the search. Test each pair of segments separately
    // so the outbound and return legs of a U-turn never share an exit time.
    for (size_t k = std::max(begin, size_t{1}); k <= i + 1 && k < object.size(); ++k) {
      const bool allow_ego_first =
        (enters_side && k <= first_aligned) || (leaves_side && k > last_aligned);
      auto & a = object[k - 1];
      auto & b = object[k];
      if (
        calc_distance2d(a.pose, b.pose) <=
        stop_velocity_mps * (b.time_from_start_s - a.time_from_start_s)) {
        continue;
      }
      const auto first = std::min(
        a.first_overlapping_ego_trajectory_index, b.first_overlapping_ego_trajectory_index);
      const auto last =
        std::max(a.last_overlapping_ego_trajectory_index, b.last_overlapping_ego_trajectory_index);
      for (size_t j = std::max(first, size_t{1}); j <= last + 1 && j < ego.size(); ++j) {
        const auto & e0 = ego[j - 1];
        const auto & e1 = ego[j];
        if (e0.time_from_start_s >= horizon || !std::isfinite(e1.time_from_start_s)) {
          break;
        }
        if (
          (!allow_ego_first && e1.time_from_start_s < a.time_from_start_s) ||
          e0.time_from_start_s - b.time_from_start_s >= pet ||
          a.time_from_start_s - e1.time_from_start_s >= pet) {
          continue;
        }
        a.setPolygon(shape);
        b.setPolygon(shape);
        const double gap = signed_time_gap(e0, e1, a, b, horizon);
        if (std::abs(gap) <= 1e-9) {
          return std::numeric_limits<double>::infinity();
        }
        if (gap > 0.0 || allow_ego_first) {
          pet = std::min(pet, std::abs(gap));
        }
      }
    }
  }
  return pet;
}

// For fixed t, distance is monotone in braking magnitude, including after stopping.
// Invert s = vt - bt²/2 before stopping and s = v²/(2b) afterwards.
double braking_at_distance(double v, double t, double s)
{
  if (s <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  if (s < 0.5 * v * t) {
    return v * v / (2.0 * s);
  }
  return std::max(0.0, 2.0 * (v * t - s) / (t * t));
}

// The shared timeline already includes the prediction knots and contact sample.
std::vector<double> braking_sample_times(const std::vector<ObstacleTrajectoryPoint> & obstacle)
{
  constexpr double target_step_s = 0.02;
  constexpr double max_subdivisions = 64.0;  // Bound work on long, slow ego segments.
  std::vector<double> times;
  for (size_t i = 1; i < obstacle.size(); ++i) {
    const double start = obstacle[i - 1].time_from_start_s;
    const double end = obstacle[i].time_from_start_s;
    const auto n =
      static_cast<size_t>(std::min(max_subdivisions, std::ceil((end - start) / target_step_s)));
    for (size_t k = 1; k < n; ++k) {
      times.push_back(start + (end - start) * k / n);
    }
    times.push_back(end);
  }
  return times;
}

// Integrate the same segment acceleration used to build the ego timeline.
EgoTrajectoryPoint interpolate_ego(
  const EgoTrajectoryPoint & a, const EgoTrajectoryPoint & b, double t)
{
  const double u = (t - a.time_from_start_s) / (b.time_from_start_s - a.time_from_start_s);
  const double velocity = a.velocity_mps + u * (b.velocity_mps - a.velocity_mps);
  const double ratio = u * (a.velocity_mps + velocity) / (a.velocity_mps + b.velocity_mps);
  const auto pose = autoware_utils::calc_interpolated_pose(a.pose, b.pose, ratio, false);
  const double s =
    a.distance_from_start_m + ratio * (b.distance_from_start_m - a.distance_from_start_m);
  return EgoTrajectoryPoint(pose, velocity, t, s);
}

struct Contact
{
  size_t ego_end;
  size_t object_end;
  double separated_time;
  double overlapping_time;
  double ttc;
};

struct FootprintRadii
{
  double ego;
  double object;

  double sum() const { return ego + object; }
};

// Roll and pitch also move the projected corners. Use the shortest rotation
// between the two poses, matching the spherical interpolation of the path.
double rotation_travel(const Pose & p, const Pose & q, double radius)
{
  const auto & a = p.orientation;
  const auto & b = q.orientation;
  const Eigen::Quaterniond from(a.w, a.x, a.y, a.z);
  const Eigen::Quaterniond to(b.w, b.x, b.y, b.z);
  return radius * from.angularDistance(to);
}

// Each center stays on its segment, even under acceleration. Project both
// swept intervals on the ego axes before constructing intermediate footprints.
bool separated_during_segment(
  const EgoTrajectoryPoint & u, const EgoTrajectoryPoint & v, const ObstacleTrajectoryPoint & a,
  const ObstacleTrajectoryPoint & b, FootprintRadii radii)
{
  const double turn =
    rotation_travel(u.pose, v.pose, radii.ego) + rotation_travel(a.pose, b.pose, radii.object);
  const auto separate = [&](double nx, double ny) {
    const auto sweep = [&](const auto & from, const auto & to) {
      const auto bounds = project(*from.polygon, nx, ny);
      const double delta = nx * (to.pose.position.x - from.pose.position.x) +
                           ny * (to.pose.position.y - from.pose.position.y);
      return Projection{bounds.min + std::min(0.0, delta), bounds.max + std::max(0.0, delta)};
    };
    const auto host = sweep(u, v);
    const auto target = sweep(a, b);
    constexpr double tolerance_m = 1e-6;
    return host.min - target.max > turn + tolerance_m || target.min - host.max > turn + tolerance_m;
  };
  const double yaw = tf2::getYaw(u.pose.orientation);
  const double x = std::cos(yaw);
  const double y = std::sin(yaw);
  return separate(-y, x) || separate(x, y);
}

size_t contact_subdivisions(
  const EgoTrajectoryPoint & a, const EgoTrajectoryPoint & b, const Pose & start, const Pose & end,
  FootprintRadii radii, double max_step)
{
  const double dx = (b.pose.position.x - a.pose.position.x) - (end.position.x - start.position.x);
  const double dy = (b.pose.position.y - a.pose.position.y) - (end.position.y - start.position.y);
  const double dt = b.time_from_start_s - a.time_from_start_s;
  const double travel = std::hypot(dx, dy) + 0.5 * std::abs(b.velocity_mps - a.velocity_mps) * dt +
                        rotation_travel(a.pose, b.pose, radii.ego) +
                        rotation_travel(start, end, radii.object);
  // Even a small change in relative speed can close and reopen a narrow gap.
  // Retain the 10 ms time check and bound work on very long intervals.
  constexpr double time_step_s = 0.01;
  constexpr double max_subdivisions = 256.0;
  const double n = std::max(dt / time_step_s, travel / max_step);
  return static_cast<size_t>(std::clamp(std::ceil(n), 1.0, max_subdivisions));
}

template <typename Predict>
std::optional<Contact> first_contact(
  const std::vector<EgoTrajectoryPoint> & ego, std::vector<ObstacleTrajectoryPoint> & object,
  const Shape & shape, const VehicleInfo & vehicle, double margin, FootprintRadii radii,
  double max_step, Predict predict)
{
  const double radius = radii.sum();
  size_t j = 1;
  for (size_t i = 1; i < object.size(); ++i) {
    auto & a = object[i - 1];
    const auto & b = object[i];
    const double start = a.time_from_start_s;
    const double end = b.time_from_start_s;
    while (ego[j].time_from_start_s < end) {
      ++j;
    }
    const auto & u = ego[j - 1];
    const auto & v = ego[j];
    // Both centers stay inside their segment bounds, even under acceleration.
    const auto separated = [radius](double x0, double x1, double y0, double y1) {
      return std::min(x0, x1) > std::max(y0, y1) + radius ||
             std::min(y0, y1) > std::max(x0, x1) + radius;
    };
    if (
      separated(u.pose.position.x, v.pose.position.x, a.pose.position.x, b.pose.position.x) ||
      separated(u.pose.position.y, v.pose.position.y, a.pose.position.y, b.pose.position.y)) {
      continue;
    }

    a.setPolygon(shape);
    if (separated_during_segment(u, v, a, b, radii)) {
      continue;
    }
    const size_t n = contact_subdivisions(
      interpolate_ego(u, v, start), interpolate_ego(u, v, end), a.pose, b.pose, radii, max_step);
    const auto intersects = [&](double t) {
      auto host = interpolate_ego(u, v, t);
      const auto pose = predict(t);
      if (calc_distance2d(host.pose, pose) > radius) {
        return false;
      }
      host.setPolygon(vehicle, margin);
      return metrics::utils::polygon_intersects(
        *host.polygon, autoware_utils::to_polygon2d(pose, shape));
    };
    double previous = start;
    for (size_t k = 1; k <= n; ++k) {
      const double t = k == n ? end : start + (end - start) * k / n;
      if (intersects(t)) {
        const double fraction =
          contact_fraction([&](double f) { return intersects(previous + f * (t - previous)); });
        return Contact{j, i, previous, t, previous + fraction * (t - previous)};
      }
      previous = t;
    }
  }
  return std::nullopt;
}

// A moving obstacle can leave the first contact position and still occupy the
// road between two distant waypoints. Keep adjacent braking footprints within
// one vehicle width, without changing the timing of the planned encounter.
std::vector<EgoTrajectoryPoint> refine_braking_path(
  const std::vector<EgoTrajectoryPoint> & path, const VehicleInfo & vehicle, double margin)
{
  std::vector<EgoTrajectoryPoint> refined;
  for (size_t i = 1; i < path.size() && std::isfinite(path[i].time_from_start_s); ++i) {
    const auto & a = path[i - 1];
    const auto & b = path[i];
    const double dt = b.time_from_start_s - a.time_from_start_s;
    const double travel = dt * std::max(std::abs(a.velocity_mps), std::abs(b.velocity_mps));
    if (travel > vehicle.vehicle_width_m) {
      if (refined.empty()) {
        refined.insert(refined.end(), path.begin(), path.begin() + i);
      }
      const auto count =
        static_cast<size_t>(std::min(256.0, std::ceil(travel / vehicle.vehicle_width_m)));
      for (size_t k = 1; k < count; ++k) {
        auto p = interpolate_ego(a, b, a.time_from_start_s + dt * k / count);
        p.setPolygon(vehicle, margin);
        refined.push_back(std::move(p));
      }
    }
    if (!refined.empty()) {
      refined.push_back(b);
    }
  }
  return refined;
}

template <typename Predict>
double calculate_drac(
  const std::vector<EgoTrajectoryPoint> & path,
  const std::vector<ObstacleTrajectoryPoint> & obstacle, const Shape & shape,
  const VehicleInfo & vehicle, double margin, double contact_radius, Predict predict)
{
  const auto refined = refine_braking_path(path, vehicle, margin);
  const auto & ego = refined.empty() ? path : refined;
  const double v = std::abs(ego.front().velocity_mps);
  const auto boundary = [&](size_t outside, size_t inside, const Polygon2d & polygon) {
    const double fraction =
      ego_contact_fraction(ego[outside], ego[inside], polygon, vehicle, margin);
    return ego[outside].distance_from_start_m +
           fraction * (ego[inside].distance_from_start_m - ego[outside].distance_from_start_m);
  };

  // At each time a contiguous occupied stretch of the path forbids a range of
  // braking magnitudes. A stronger brake can cause a new conflict elsewhere.
  double required = 0.0;
  std::vector<std::pair<double, double>> forbidden;
  const auto add_interval = [&](double t, size_t first, size_t last, const Polygon2d & polygon) {
    const double moving_time = required > 0.0 ? std::min(t, v / required) : t;
    const double reachable = moving_time * (v - 0.5 * required * moving_time);
    if (first > 0 && ego[first - 1].distance_from_start_m >= reachable) {
      return;
    }
    const double entry = first == 0 ? 0.0 : boundary(first - 1, first, polygon);
    if (entry >= reachable) {
      return;
    }
    // Do not infer an escape past an occupied trajectory endpoint.
    double exit = v * t;
    if (
      ego[last].distance_from_start_m < reachable && last + 1 < ego.size() &&
      std::isfinite(ego[last + 1].time_from_start_s)) {
      exit = boundary(last + 1, last, polygon);
    }
    const double hi = braking_at_distance(v, t, entry);
    if (exit >= reachable) {
      required = std::max(required, hi);
    } else {
      forbidden.emplace_back(braking_at_distance(v, t, exit), hi);
    }
  };

  // Start at the horizon so a binding endpoint can prune earlier samples.
  const auto times = braking_sample_times(obstacle);
  std::optional<ObstacleTrajectoryPoint> later;
  for (auto it = times.rbegin(); it != times.rend(); ++it) {
    ObstacleTrajectoryPoint point(predict(*it), *it);
    point.setPolygon(shape);
    const auto overlaps = [&](size_t j) {
      const auto & p = ego[j].pose.position;
      const double dx = p.x - point.pose.position.x;
      const double dy = p.y - point.pose.position.y;
      return dx * dx + dy * dy <= contact_radius * contact_radius &&
             metrics::utils::polygon_intersects(*ego[j].polygon, *point.polygon);
    };
    // A single footprint may cover both legs of a U-turn. Never fill in the
    // unoccupied distance between two visits to the same part of the road.
    const double max_distance = v * (later ? later->time_from_start_s : *it);
    for (size_t j = 0; j < ego.size() && std::isfinite(ego[j].time_from_start_s); ++j) {
      if (j > 0 && ego[j - 1].distance_from_start_m > max_distance) {
        break;
      }
      if (!overlaps(j)) {
        continue;
      }
      const size_t first = j;
      while (j + 1 < ego.size() && std::isfinite(ego[j + 1].time_from_start_s) && overlaps(j + 1)) {
        ++j;
      }
      add_interval(*it, first, j, *point.polygon);
      if (!std::isfinite(required)) {
        return required;
      }
      // The instant this particular stretch clears can be the binding constraint.
      if (!later || metrics::utils::polygon_intersects(*ego[first].polygon, *later->polygon)) {
        continue;
      }
      // Refine clearance at the first occupied station. A later station can
      // still touch after this one clears, shifting the inferred entry forward.
      const double ratio = contact_fraction([&](double f) {
        const auto pose = autoware_utils::calc_interpolated_pose(later->pose, point.pose, f, false);
        return metrics::utils::polygon_intersects(
          *ego[first].polygon, autoware_utils::to_polygon2d(pose, shape));
      });
      const double t = later->time_from_start_s - ratio * (later->time_from_start_s - *it);
      const auto pose =
        autoware_utils::calc_interpolated_pose(later->pose, point.pose, ratio, false);
      const auto polygon = autoware_utils::to_polygon2d(pose, shape);
      for (size_t k = first; k <= j; ++k) {
        if (!metrics::utils::polygon_intersects(*ego[k].polygon, polygon)) {
          continue;
        }
        const size_t begin = k;
        while (k < j && metrics::utils::polygon_intersects(*ego[k + 1].polygon, polygon)) {
          ++k;
        }
        add_interval(t, begin, k, polygon);
        if (!std::isfinite(required)) {
          return required;
        }
      }
    }
    later = std::move(point);
  }

  std::sort(forbidden.begin(), forbidden.end());
  for (const auto & [lo, hi] : forbidden) {
    if (lo > required) {
      break;
    }
    required = std::max(required, hi);
  }
  return required;
}

bool is_rear_impact(
  const EgoTrajectoryPoint & ego, const ObstacleTrajectoryPoint & previous,
  const ObstacleTrajectoryPoint & current)
{
  const double yaw = tf2::getYaw(ego.pose.orientation);
  const double direction = ego.velocity_mps < 0.0 ? -1.0 : 1.0;
  const double ux = direction * std::cos(yaw);
  const double uy = direction * std::sin(yaw);
  const double dx = current.pose.position.x - previous.pose.position.x;
  const double dy = current.pose.position.y - previous.pose.position.y;
  if (dx * ux + dy * uy <= std::abs(dx * uy - dy * ux)) {
    return false;  // Transverse or opposing motion.
  }
  const auto behind = [&](double x, double y) {
    return project(*previous.polygon, x, y).max <= project(*ego.polygon, x, y).min;
  };
  if (behind(ux, uy)) {
    return true;
  }
  // On a bend the two cars have different headings. Just before rear contact,
  // only the following car's longitudinal axis may still separate the boxes.
  const double other_yaw = tf2::getYaw(previous.pose.orientation);
  const double ox = std::cos(other_yaw);
  const double oy = std::sin(other_yaw);
  return ox * ux + oy * uy > std::abs(ox * uy - oy * ux) && behind(ox, oy);
}
}  // namespace

void ObstacleMetricsCalculator::setVehicleInfo(const VehicleInfo & vehicle_info)
{
  vehicle_info_ = vehicle_info;
}

void ObstacleMetricsCalculator::setPredictedObjects(const PredictedObjects & objects)
{
  predicted_objects_ = objects;
}

void ObstacleMetricsCalculator::setEgoPose(const nav_msgs::msg::Odometry & ego_odometry)
{
  ego_odometry_ = ego_odometry;
}

void ObstacleMetricsCalculator::setTrajectory(const Trajectory & traj)
{
  trajectory_ = traj;
}

void ObstacleMetricsCalculator::clearData()
{
  predicted_objects_.reset();
  ego_odometry_.reset();
  trajectory_.reset();

  for (auto & [metric, metrics_vector] : obstacle_metrics_) {
    metrics_vector.clear();
  }
}

std::vector<std::pair<std::string, Accumulator<double>>> ObstacleMetricsCalculator::getMetric(
  const Metric metric) const
{
  const auto it = obstacle_metrics_.find(metric);
  if (it != obstacle_metrics_.end()) {
    return it->second;
  }
  return {};
}

void ObstacleMetricsCalculator::setMetricNeed(const Metric metric, bool need)
{
  // Only allow setting for obstacle metrics
  for (const auto obstacle_metric : obstacle_metric_types) {
    if (obstacle_metric == metric) {
      metrics_need_[metric] = need;
      return;
    }
  }
}

bool ObstacleMetricsCalculator::isDataReady() const
{
  return trajectory_.has_value() && !trajectory_->points.empty() &&
         predicted_objects_.has_value() && ego_odometry_.has_value() && vehicle_info_.has_value();
}

void ObstacleMetricsCalculator::PreprocessEgoTrajectory()
{
  ego_trajectory_points_.clear();
  ego_max_reachable_distance_ = 0.0;
  double vel_curr = ego_odometry_->twist.twist.linear.x;

  // Find closest point to ego pose and trim past trajectory
  size_t p0_index = 0;
  double last_dist_to_ego =
    calc_distance2d(ego_odometry_->pose.pose, trajectory_->points.front().pose);

  for (size_t i = 1; i < trajectory_->points.size(); ++i) {
    const double dist_to_ego =
      calc_distance2d(ego_odometry_->pose.pose, trajectory_->points.at(i).pose);
    if (dist_to_ego > last_dist_to_ego) {
      break;
    }
    last_dist_to_ego = dist_to_ego;
    p0_index = i;
  }

  // Insert first point at ego pose
  ego_trajectory_points_.emplace_back(ego_odometry_->pose.pose, vel_curr, 0.0, 0.0);

  // Process trajectory points
  double time_from_start_s = 0.0;
  double distance_from_start_m = 0.0;

  for (size_t i = p0_index + 1; i < trajectory_->points.size(); ++i) {
    const auto & p_curr = trajectory_->points.at(i);
    const auto & trajectory_point_prev = ego_trajectory_points_.back();

    // Skip if segment distance is too small
    const double segment_dist = calc_distance2d(trajectory_point_prev.pose, p_curr.pose);
    if (segment_dist < parameters.min_spatial_interval_m) {
      continue;
    }

    if (parameters.use_ego_traj_vel) {
      vel_curr = p_curr.longitudinal_velocity_mps;
      const double vel_lower_bound = std::sqrt(
        std::max(
          0.0, trajectory_point_prev.velocity_mps * trajectory_point_prev.velocity_mps +
                 2.0 * parameters.limit_min_accel * segment_dist));
      vel_curr = std::copysign(
        std::max(std::abs(vel_curr), vel_lower_bound),
        vel_curr == 0.0 ? trajectory_point_prev.velocity_mps : vel_curr);
    }
    // Keep geometry beyond the first stop for obstacle_distance only.
    const double average_speed = 0.5 * std::abs(vel_curr + trajectory_point_prev.velocity_mps);
    const bool stopped =
      std::abs(trajectory_point_prev.velocity_mps) <= parameters.stop_velocity_mps;
    const double segment_time = !stopped && average_speed > 0.0
                                  ? segment_dist / average_speed
                                  : std::numeric_limits<double>::infinity();
    if (segment_time < parameters.min_time_interval_s) {
      continue;
    }
    time_from_start_s += segment_time;
    distance_from_start_m += segment_dist;
    ego_trajectory_points_.emplace_back(
      p_curr.pose, vel_curr, time_from_start_s, distance_from_start_m);

    // update max reachable distance if the ego trajectory point is before the first stop point.
    if (std::isfinite(time_from_start_s)) {
      const double dist_from_ego = calc_distance2d(ego_odometry_->pose.pose, p_curr.pose);
      ego_max_reachable_distance_ = std::max(ego_max_reachable_distance_, dist_from_ego);
    }
  }

  // set polygon for all ego trajectory points
  for (auto & ego_trajectory_point : ego_trajectory_points_) {
    ego_trajectory_point.setPolygon(*vehicle_info_, parameters.collision_thr_m);
  }
}

void ObstacleMetricsCalculator::ProcessObstaclesTrajectory()
{
  // calculate ego margin using the first ego trajectory point's pose and polygon
  if (ego_trajectory_points_.empty()) {
    return;
  }

  const auto & first_ego_point = ego_trajectory_points_.front();

  const auto ego_margin_min = metrics::utils::calculate_point_to_polygon_boundary_distances(
                                first_ego_point.pose, first_ego_point.polygon.value())
                                .first;
  // An initially tilted footprint may expand as the vehicle levels out.
  double ego_radius = 0.0;
  for (const auto & p : vehicle_info_->createFootprint(parameters.collision_thr_m)) {
    ego_radius = std::max(ego_radius, std::hypot(p.x(), p.y()));
  }

  // Every interpolated position is inside the bounds of the path's sample
  // positions. Include both footprint radii when rejecting distant paths.
  using Box = bg::model::box<Point2d>;
  Box ego_bounds;
  bg::assign_inverse(ego_bounds);
  for (const auto & p : ego_trajectory_points_) {
    if (!std::isfinite(p.time_from_start_s)) {
      break;
    }
    bg::expand(ego_bounds, Point2d{p.pose.position.x, p.pose.position.y});
  }

  size_t overlap_count = 0;
  for (const auto & object : predicted_objects_->objects) {
    obstacle_trajectory_points_.clear();

    const auto & obstacle_pose = object.kinematics.initial_pose_with_covariance.pose;
    const auto & obstacle_twist = object.kinematics.initial_twist_with_covariance.twist.linear;
    const std::string object_uuid = metrics::utils::uuid_to_string(object.object_id);
    const auto obstacle_polygon = autoware_utils::to_polygon2d(obstacle_pose, object.shape);
    const auto [obstacle_margin_min, obstacle_margin_max] =
      metrics::utils::calculate_point_to_polygon_boundary_distances(
        obstacle_pose, obstacle_polygon);
    const auto & dimensions = object.shape.dimensions;
    const FootprintRadii radii{
      ego_radius, object.shape.type == Shape::BOUNDING_BOX
                    ? 0.5 * std::hypot(dimensions.x, dimensions.y)
                    : obstacle_margin_max};
    const double contact_radius = radii.sum();

    // Honor prediction timestamps. With no timed path use the object-frame twist.
    const auto & paths = object.kinematics.predicted_paths;
    const auto path = std::max_element(
      paths.begin(), paths.end(),
      [](const auto & a, const auto & b) { return a.confidence < b.confidence; });
    const double dt =
      path == paths.end() ? 0.0 : path->time_step.sec + 1e-9 * path->time_step.nanosec;
    const bool timed = path != paths.end() && dt > 0.0 && path->path.size() >= 2;
    const double speed = std::hypot(obstacle_twist.x, obstacle_twist.y);
    const double yaw =
      tf2::getYaw(obstacle_pose.orientation) + std::atan2(obstacle_twist.y, obstacle_twist.x);
    // Future checks must start at the same pose as the prediction interpolator.
    // Current overlap and distance still use the measurement.
    const auto & start_pose = timed ? path->path.front() : obstacle_pose;
    obstacle_trajectory_points_.emplace_back(start_pose, 0.0);
    if (start_pose == obstacle_pose) {
      obstacle_trajectory_points_.front().polygon = obstacle_polygon;
    }

    const auto predict = [&](double t) {
      if (!timed) {
        auto pose = obstacle_pose;
        pose.position.x += t * speed * std::cos(yaw);
        pose.position.y += t * speed * std::sin(yaw);
        return pose;
      }
      const double index = t / dt;
      const size_t k = std::min(static_cast<size_t>(index), path->path.size() - 2);
      return autoware_utils::calc_interpolated_pose(
        path->path[k], path->path[k + 1], std::min(1.0, index - k), false);
    };

    const auto can_reach = [&]() {
      if (timed) {
        const Point2d initial{obstacle_pose.position.x, obstacle_pose.position.y};
        Box bounds(initial, initial);
        for (const auto & pose : path->path) {
          bg::expand(bounds, Point2d{pose.position.x, pose.position.y});
        }
        return bg::distance(ego_bounds, bounds) <= contact_radius;
      }
      const double reach =
        speed > 0.0 ? speed * ego_trajectory_points_.back().time_from_start_s : 0.0;
      return calc_distance2d(first_ego_point.pose, obstacle_pose) <=
             reach + ego_max_reachable_distance_ + contact_radius;
    };
    if (std::abs(first_ego_point.velocity_mps) > parameters.stop_velocity_mps && can_reach()) {
      for (size_t i = 1; i < ego_trajectory_points_.size(); ++i) {
        const double t = ego_trajectory_points_[i].time_from_start_s;
        if (!std::isfinite(t)) {
          break;
        }
        if (timed && t > dt * (path->path.size() - 1)) {
          const double end = dt * (path->path.size() - 1);
          if (end - obstacle_trajectory_points_.back().time_from_start_s > 1e-9) {
            obstacle_trajectory_points_.emplace_back(path->path.back(), end);
          }
          break;
        }
        obstacle_trajectory_points_.emplace_back(predict(t), t);
      }
    }

    if (metrics_need_[Metric::obstacle_distance]) {
      double obstacle_distance = std::numeric_limits<double>::max();
      for (const auto & ego_trajectory_point : ego_trajectory_points_) {
        const double dist = calc_distance2d(ego_trajectory_point.pose, obstacle_pose);
        obstacle_distance = std::min(obstacle_distance, dist);
      }

      // add to metric statistics
      Accumulator<double> obstacle_distance_metric;
      obstacle_distance_metric.add(obstacle_distance);
      obstacle_metrics_[Metric::obstacle_distance].emplace_back(
        object_uuid, obstacle_distance_metric);
    }

    if (
      calc_distance2d(first_ego_point.pose, obstacle_pose) <= contact_radius &&
      metrics::utils::polygon_intersects(*first_ego_point.polygon, obstacle_polygon)) {
      ++overlap_count;
      continue;
    }
    auto & samples = obstacle_trajectory_points_;
    if (samples.size() < 2) {
      continue;
    }
    if (timed) {
      add_prediction_knots(samples, *path, dt);
    }
    const auto contact = first_contact(
      ego_trajectory_points_, samples, object.shape, *vehicle_info_, parameters.collision_thr_m,
      radii, parameters.max_relative_displacement_m, predict);

    // The first overlap and the end of the prediction can both constrain
    // braking, even when they lie between the same two ego waypoints.
    std::vector<EgoTrajectoryPoint> extended;
    const auto add_station = [&](double t) {
      const auto at = std::lower_bound(
        ego_trajectory_points_.begin(), ego_trajectory_points_.end(), t,
        [](const auto & p, double time) { return p.time_from_start_s < time; });
      if (at == ego_trajectory_points_.end() || at->time_from_start_s <= t) {
        return;
      }
      auto station = interpolate_ego(*std::prev(at), *at, t);
      if (!contact && calc_distance2d(station.pose, samples.back().pose) > contact_radius) {
        return;
      }
      if (extended.empty()) {
        extended = ego_trajectory_points_;
      }
      station.setPolygon(*vehicle_info_, parameters.collision_thr_m);
      extended.insert(extended.begin() + (at - ego_trajectory_points_.begin()), std::move(station));
    };
    // Insert in reverse order to keep the original indices valid.
    const double horizon = samples.back().time_from_start_s;
    add_station(horizon);
    if (contact && contact->overlapping_time < horizon) {
      add_station(contact->overlapping_time);
    }
    const auto & ego = extended.empty() ? ego_trajectory_points_ : extended;
    const double inner_radius = ego_margin_min + obstacle_margin_min;
    const auto find_overlaps = [&](ObstacleTrajectoryPoint & obstacle_trajectory_point) {
      for (size_t j = 0; j < ego.size(); ++j) {
        const auto & ego_trajectory_point = ego[j];

        if (!std::isfinite(ego_trajectory_point.time_from_start_s)) {
          break;
        }

        const double dist_sq = autoware_utils::calc_squared_distance2d(
          ego_trajectory_point.pose, obstacle_trajectory_point.pose);
        if (dist_sq > contact_radius * contact_radius) {
          continue;
        }
        bool is_overlapping = dist_sq <= inner_radius * inner_radius;
        if (!is_overlapping) {
          obstacle_trajectory_point.setPolygon(object.shape);
          is_overlapping = metrics::utils::polygon_intersects(
            ego_trajectory_point.polygon.value(), obstacle_trajectory_point.polygon.value());
        }

        if (is_overlapping) {
          obstacle_trajectory_point.is_overlapping_with_ego_trajectory = true;
          obstacle_trajectory_point.first_overlapping_ego_trajectory_index =
            std::min(obstacle_trajectory_point.first_overlapping_ego_trajectory_index, j);
          obstacle_trajectory_point.last_overlapping_ego_trajectory_index =
            std::max(obstacle_trajectory_point.last_overlapping_ego_trajectory_index, j);
        }
      }
    };
    if (!contact) {
      if (metrics_need_[Metric::obstacle_pet]) {
        for (auto & sample : samples) {
          find_overlaps(sample);
        }
        const double pet =
          calculate_pet(ego, samples, object.shape, speed, parameters.stop_velocity_mps);
        if (std::isfinite(pet)) {
          Accumulator<double> result;
          result.add(pet);
          obstacle_metrics_[Metric::obstacle_pet].emplace_back(object_uuid, result);
        }
      }
      continue;
    }

    const size_t i = contact->object_end;
    const double t = contact->overlapping_time;
    if (t < samples[i].time_from_start_s) {
      samples.emplace(samples.begin() + i, predict(t), t);
    }
    // Classify with the last separated poses, including when contact occurs
    // between two original samples. A lateral entry still counts.
    const double before = contact->separated_time;
    const size_t j = contact->ego_end;
    auto host = interpolate_ego(ego_trajectory_points_[j - 1], ego_trajectory_points_[j], before);
    host.setPolygon(*vehicle_info_, parameters.collision_thr_m);
    ObstacleTrajectoryPoint previous(predict(before), before);
    previous.setPolygon(object.shape);
    if (is_rear_impact(host, previous, samples[i])) {
      size_t begin = i;
      find_overlaps(samples[i]);
      while (begin > 0) {
        find_overlaps(samples[begin - 1]);
        if (!samples[begin - 1].is_overlapping_with_ego_trajectory) {
          break;
        }
        --begin;
      }
      if (!samples[begin].is_overlapping_with_ego_trajectory) {
        continue;
      }
      if (
        !ego_enters_from_side(ego, samples[begin], object.shape) &&
        !still_cutting_in(ego, samples, begin, i, object.shape, parameters.stop_velocity_mps)) {
        continue;
      }
    }
    if (metrics_need_[Metric::obstacle_ttc]) {
      Accumulator<double> result;
      result.add(contact->ttc);
      obstacle_metrics_[Metric::obstacle_ttc].emplace_back(object_uuid, result);
    }
    if (metrics_need_[Metric::obstacle_drac]) {
      const double drac = calculate_drac(
        ego, samples, object.shape, *vehicle_info_, parameters.collision_thr_m, contact_radius,
        predict);
      // Keep +inf when no finite braking magnitude avoids the encounter.
      // Coasting requires no positive DRAC and stays out of the aggregate.
      if (drac > 0.0) {
        Accumulator<double> result;
        result.add(drac);
        obstacle_metrics_[Metric::obstacle_drac].emplace_back(object_uuid, result);
      }
    }
  }
  if (metrics_need_[Metric::obstacle_overlap_count]) {
    Accumulator<double> count;
    count.add(static_cast<double>(overlap_count));
    obstacle_metrics_[Metric::obstacle_overlap_count].emplace_back("worst", count);
  }
}

void ObstacleMetricsCalculator::CollectWorstMetrics()
{
  for (const auto & [metric, is_needed] : metrics_need_) {
    if (!is_needed || metric == Metric::obstacle_overlap_count) {
      continue;
    }

    const auto & metric_values = obstacle_metrics_[metric];
    if (metric_values.empty()) {
      continue;
    }

    const bool find_min =
      (metric == Metric::obstacle_distance || metric == Metric::obstacle_ttc ||
       metric == Metric::obstacle_pet);

    double worst_value =
      find_min ? std::numeric_limits<double>::max() : std::numeric_limits<double>::lowest();

    for (const auto & [obj_id, accumulator] : metric_values) {
      if (accumulator.count() == 0) {
        continue;
      }

      if (find_min) {
        worst_value = std::min(worst_value, accumulator.min());
      } else {  // Metric::obstacle_drac
        worst_value = std::max(worst_value, accumulator.max());
      }
    }

    Accumulator<double> worst_accumulator;
    worst_accumulator.add(worst_value);
    if (parameters.worst_only) {
      obstacle_metrics_[metric].clear();
    }
    obstacle_metrics_[metric].emplace_back("worst", worst_accumulator);
  }
}

void ObstacleMetricsCalculator::calculateMetrics()
{
  // Step 0. Check if data ready and pre-process trajectory
  if (!isDataReady()) {
    return;
  }
  PreprocessEgoTrajectory();
  ProcessObstaclesTrajectory();

  CollectWorstMetrics();
}
}  // namespace planning_diagnostics
