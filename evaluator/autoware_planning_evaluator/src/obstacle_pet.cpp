// Copyright 2026 Tier IV, Inc.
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

#include "autoware/planning_evaluator/metrics/metrics_utils.hpp"
#include "obstacle_encounter.hpp"

#include <boost/container/small_vector.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <utility>
#include <vector>

namespace planning_diagnostics::obstacle
{
Projection project(const Polygon2d & polygon, const Point2d & axis)
{
  double lo = std::numeric_limits<double>::infinity();
  double hi = -lo;
  for (const auto & p : polygon.outer()) {
    const double d = axis.x() * p.x() + axis.y() * p.y();
    lo = std::min(lo, d);
    hi = std::max(hi, d);
  }
  return {lo, hi};
}

namespace
{
// On a strictly convex ring a local projection extreme is global. Start
// each search at the previous supporting vertex as the axis rotates.
struct Support
{
  const Polygon2d & polygon;
  bool convex = metrics::utils::is_large_convex_ring(polygon);
  size_t lo = 0;
  size_t hi = 0;

  Projection operator()(const Point2d & axis)
  {
    if (!convex) {
      return project(polygon, axis);
    }
    const auto & ring = polygon.outer();
    const size_t n = ring.size() - 1;
    const auto dot = [&](size_t i) { return axis.x() * ring[i].x() + axis.y() * ring[i].y(); };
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
        return better(axis.x() * dx + axis.y() * dy, 0.0);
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
  const Point2d axis{-std::sin(yaw), std::cos(yaw)};
  const auto ego = project(a, axis);
  const auto object = project(b, axis);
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

template <typename T>
struct Segment
{
  const T & from;
  const T & to;
};

using EgoSegment = Segment<EgoTrajectoryPoint>;
using ObjectSegment = Segment<ObstacleTrajectoryPoint>;

// Along each separating axis the two projected intervals must overlap.
// Interpolating the support of each convex footprint is exact for translation
// and approximates rotation between samples. Include axes from both endpoints.

struct ObjectSegmentProjection
{
  Support start;
  Support finish;
};

bool clip_axis(
  TimePairs & pairs, EgoSegment ego, ObjectSegmentProjection & projection, Point2d axis)
{
  const auto object_start = projection.start(axis);
  const auto object_end = projection.finish(axis);
  const auto ego_start = project(*ego.from.polygon, axis);
  const auto ego_end = project(*ego.to.polygon, axis);
  clip_times(pairs, [&](TimePair t) {
    const double ego_min = ego_start.min + t.ego * (ego_end.min - ego_start.min);
    const double object_max = object_start.max + t.object * (object_end.max - object_start.max);
    return ego_min - object_max;
  });

  if (pairs.empty()) {
    return false;
  }
  clip_times(pairs, [&](TimePair t) {
    const double object_min = object_start.min + t.object * (object_end.min - object_start.min);
    const double ego_max = ego_start.max + t.ego * (ego_end.max - ego_start.max);
    return object_min - ego_max;
  });

  return !pairs.empty();
}

bool clip_footprint(
  TimePairs & pairs, EgoSegment host, ObjectSegmentProjection & projection,
  const Polygon2d & polygon)
{
  const auto & ring = polygon.outer();
  for (size_t k = 0; k < ring.size(); ++k) {
    const auto & a = ring[k];
    const auto & b = ring[(k + 1) % ring.size()];
    const double nx = a.y() - b.y();
    const double ny = b.x() - a.x();
    if (nx == 0.0 && ny == 0.0) {
      continue;
    }

    if (!clip_axis(pairs, host, projection, {nx, ny})) {
      return false;
    }
  }
  return true;
}

double closest_time_gap(
  const TimePairs & pairs, double initial_gap, double ego_dt, double object_dt)
{
  // The signed time difference is linear, so its extrema lie at vertices.
  // Straddling the diagonal means a simultaneous contact between samples.
  double lo = std::numeric_limits<double>::infinity();
  double hi = -lo;
  for (const auto & t : pairs) {
    const double gap = initial_gap + t.ego * ego_dt - t.object * object_dt;
    lo = std::min(lo, gap);
    hi = std::max(hi, gap);
  }
  return hi < 0.0 ? hi : std::max(0.0, lo);
}

double signed_time_gap(EgoSegment host, ObjectSegment target, double horizon)
{
  const auto & [e0, e1] = host;
  const auto & [o0, o1] = target;
  const double ego_dt = e1.time_from_start_s - e0.time_from_start_s;
  const double object_dt = o1.time_from_start_s - o0.time_from_start_s;
  const double end = std::min(1.0, (horizon - e0.time_from_start_s) / ego_dt);
  TimePairs pairs{{0.0, 0.0}, {end, 0.0}, {end, 1.0}, {0.0, 1.0}};
  ObjectSegmentProjection projection{{*o0.polygon}, {*o1.polygon}};
  for (const auto * polygon : {&*e0.polygon, &*e1.polygon, &*o0.polygon, &*o1.polygon}) {
    if (!clip_footprint(pairs, host, projection, *polygon)) {
      return std::numeric_limits<double>::infinity();
    }
  }
  return closest_time_gap(pairs, e0.time_from_start_s - o0.time_from_start_s, ego_dt, object_dt);
}

// A crossing can momentarily cover the entire lane. Require the lateral
// motion to settle before treating the object as a follower.
bool is_following(
  const EgoTrajectoryPoint & ego, const ObstacleTrajectoryPoint & previous,
  const ObstacleTrajectoryPoint & object, double stop_velocity_mps)
{
  const double yaw = tf2::getYaw(ego.pose.orientation);
  const Point2d axis{-std::sin(yaw), std::cos(yaw)};
  const double lateral_motion = axis.x() * (object.pose.position.x - previous.pose.position.x) +
                                axis.y() * (object.pose.position.y - previous.pose.position.y);
  const double dt = object.time_from_start_s - previous.time_from_start_s;
  if (std::abs(lateral_motion) > stop_velocity_mps * dt) {
    return false;
  }
  // Exact containment would require perfect alignment for equal-width cars.
  const auto a = project(*ego.polygon, axis);
  const auto b = project(*object.polygon, axis);
  const double overlap = std::min(a.max, b.max) - std::max(a.min, b.min);
  constexpr double aligned_fraction = 0.9;
  return overlap >= aligned_fraction * std::min(a.max - a.min, b.max - b.min);
}

struct SharedPath
{
  const EgoPath & ego;
  Samples & object;
  const Shape & shape;
  double stop_velocity_mps;

  const EgoTrajectoryPoint & closest(const ObstacleTrajectoryPoint & point) const
  {
    const auto distance = [&](const auto & p) {
      return autoware_utils::calc_squared_distance2d(p.pose, point.pose);
    };
    return *std::min_element(
      ego.begin() + point.first_overlapping_ego_trajectory_index,
      ego.begin() + point.last_overlapping_ego_trajectory_index + 1,
      [&](const auto & a, const auto & b) { return distance(a) < distance(b); });
  }

  bool following(size_t k, const EgoTrajectoryPoint & host) const
  {
    object[k].setPolygon(shape);
    return is_following(host, object[k - 1], object[k], stop_velocity_mps);
  }

  // An offset follower may never reach the 90% overlap used to end a merge.
  // For a departure with no side entry, exclude preceding parallel travel.
  bool parallel(size_t k) const
  {
    const auto & host = closest(object[k]);
    const auto & q = object[k].pose.position;
    const double yaw = tf2::getYaw(host.pose.orientation);
    // Adjacent traffic grazing the edge of the path is not an offset follower.
    const auto corridor = project(*host.polygon, {-std::sin(yaw), std::cos(yaw)});
    const double lateral = q.y * std::cos(yaw) - q.x * std::sin(yaw);
    if (lateral < corridor.min || lateral > corridor.max) {
      return false;
    }
    const auto & p = object[k - 1].pose.position;
    const double along = (q.x - p.x) * std::cos(yaw) + (q.y - p.y) * std::sin(yaw);
    const auto motion = lateral_motion(k, host);
    return along > 0.0 && std::abs(motion.change) <= stop_velocity_mps * motion.duration;
  }

  // Once a side entry is observed, only an established following pose cancels it.
  bool still_cutting_in(size_t begin, size_t contact) const
  {
    if (begin == 0) {
      return false;
    }
    for (size_t k = contact; k >= begin; --k) {
      if (following(k, closest(object[k]))) {
        return false;
      }
    }
    return object_enters_from_side(ego, object, begin, shape) || approaching(begin, contact);
  }

  struct LateralMotion
  {
    double offset;
    double change;
    double duration;

    // Slow drift away from the centerline ends an entry. A fast crossing
    // can still be in progress after the centerline has been crossed.
    bool drifting_away(double threshold) const
    {
      return change * offset >= 0.0 && std::abs(change) <= threshold * duration;
    }
  };

  LateralMotion lateral_motion(size_t k, const EgoTrajectoryPoint & host) const
  {
    const auto & from = object[k - 1];
    const auto & to = object[k];
    const double yaw = tf2::getYaw(host.pose.orientation);
    const auto offset = [&](const Pose & pose) {
      return std::cos(yaw) * (pose.position.y - host.pose.position.y) -
             std::sin(yaw) * (pose.position.x - host.pose.position.x);
    };
    const double current = offset(to.pose);
    return {current, current - offset(from.pose), to.time_from_start_s - from.time_from_start_s};
  }

  bool outside_entry(size_t k, const EgoTrajectoryPoint & entry) const
  {
    object[k].setPolygon(shape);
    return laterally_separated(
      *entry.polygon, *object[k].polygon, tf2::getYaw(entry.pose.orientation));
  }

  // A cut-in can start before the first ego footprint. Trace lateral motion
  // back from contact, comparing headings at the same path location.
  bool approaching(size_t begin, size_t contact) const
  {
    const auto & entry = ego[object[begin].first_overlapping_ego_trajectory_index];
    const auto last = lateral_motion(contact, closest(object[contact]));
    if (last.drifting_away(stop_velocity_mps)) {
      return false;
    }
    const double direction = std::copysign(1.0, last.change);
    for (size_t k = contact; k > 0; --k) {
      const auto & host = k >= begin ? closest(object[k]) : entry;
      if (direction * lateral_motion(k, host).change <= 0.0) {
        return false;
      }
      if (k <= begin && outside_entry(k - 1, entry)) {
        return true;
      }
    }
    return false;
  }

  struct Run
  {
    size_t begin;
    size_t last;
    size_t entry;
  };

  Run overlap_run(size_t begin) const
  {
    size_t i = begin;
    size_t entry_row = i;
    while (i + 1 < object.size() && object[i + 1].is_overlapping_with_ego_trajectory) {
      ++i;
      if (
        object[i].first_overlapping_ego_trajectory_index <
        object[entry_row].first_overlapping_ego_trajectory_index) {
        entry_row = i;
      }
    }

    return {begin, i, entry_row};
  }

  bool exits_side(size_t last) const
  {
    if (last + 1 >= object.size()) {
      return false;
    }
    object[last + 1].setPolygon(shape);
    const auto & host = ego[object[last].last_overlapping_ego_trajectory_index];
    return laterally_separated(
      *host.polygon, *object[last + 1].polygon, tf2::getYaw(host.pose.orientation));
  }

  struct Passage
  {
    size_t entry_end;
    size_t exit_begin;

    void mark_following(size_t k, bool leaves)
    {
      entry_end = std::min(entry_end, k);
      if (leaves) {
        exit_begin = k;
      }
    }

    bool allows_ego_first(size_t k) const { return k <= entry_end || k > exit_begin; }
  };

  bool settled(size_t k, bool enters) const
  {
    const auto & p = object[k];
    const auto & host = ego[p.last_overlapping_ego_trajectory_index];
    if (host.time_from_start_s >= p.time_from_start_s) {
      return false;
    }
    return following(k, host) || (!enters && parallel(k));
  }

  bool enters_side(const Run & run) const
  {
    return object_enters_from_side(ego, object, run.begin, shape) ||
           ego_enters_from_side(ego, object[run.entry], shape);
  }

  Passage passage(const Run & run) const
  {
    const bool enters = enters_side(run);
    const bool leaves = exits_side(run.last);
    Passage window{enters ? run.last + 1 : 0, leaves ? 0 : object.size()};
    if (!enters && !leaves) {
      return window;
    }
    for (size_t k = std::max(run.begin, size_t{1}); k <= run.last; ++k) {
      if (settled(k, enters)) {
        window.mark_following(k, leaves);
      }
    }
    return window;
  }

  struct GapSearch
  {
    bool allow_ego_first;
    double pet;

    // Simultaneous occupancy invalidates PET for this object.
    bool include_gap(double gap)
    {
      if (std::abs(gap) <= 1e-9) {
        return false;
      }
      if (gap > 0.0 || allow_ego_first) {
        pet = std::min(pet, std::abs(gap));
      }
      return true;
    }

    bool can_improve(EgoSegment host, ObjectSegment target) const
    {
      if (!allow_ego_first && host.to.time_from_start_s < target.from.time_from_start_s) {
        return false;
      }
      return host.from.time_from_start_s - target.to.time_from_start_s < pet &&
             target.from.time_from_start_s - host.to.time_from_start_s < pet;
    }
  };

  bool improve_gap(size_t k, GapSearch & search) const
  {
    auto & a = object[k - 1];
    auto & b = object[k];
    const double horizon = object.back().time_from_start_s;
    const auto first =
      std::min(a.first_overlapping_ego_trajectory_index, b.first_overlapping_ego_trajectory_index);
    const auto last =
      std::max(a.last_overlapping_ego_trajectory_index, b.last_overlapping_ego_trajectory_index);
    const auto limit = std::min(last + 2, ego.size());
    for (size_t j = std::max(first, size_t{1}); j < limit; ++j) {
      const auto & e0 = ego[j - 1];
      const auto & e1 = ego[j];
      if (e0.time_from_start_s >= horizon || !std::isfinite(e1.time_from_start_s)) {
        break;
      }

      if (!search.can_improve({e0, e1}, {a, b})) {
        continue;
      }
      a.setPolygon(shape);
      b.setPolygon(shape);
      const double gap = signed_time_gap({e0, e1}, {a, b}, horizon);
      if (!search.include_gap(gap)) {
        return false;
      }
    }
    return true;
  }

  bool evaluate(const Run & run, double & pet) const
  {
    const auto window = passage(run);
    // Test each segment pair separately so the legs of a U-turn never share an exit time.
    const auto limit = std::min(run.last + 2, object.size());
    for (size_t k = std::max(run.begin, size_t{1}); k < limit; ++k) {
      const auto & a = object[k - 1];
      const auto & b = object[k];
      if (
        calc_distance2d(a.pose, b.pose) <=
        stop_velocity_mps * (b.time_from_start_s - a.time_from_start_s)) {
        continue;
      }
      GapSearch search{window.allows_ego_first(k), pet};
      if (!improve_gap(k, search)) {
        return false;
      }
      pet = search.pet;
    }
    return true;
  }
};

}  // namespace

bool Encounter::has_motion() const
{
  const auto & object = samples;
  const double stop_velocity_mps = params.stop_velocity_mps;
  if (predict.speed > stop_velocity_mps) {
    return true;
  }
  const double horizon = object.back().time_from_start_s;
  // A single jittery segment can exceed the speed threshold on a parked car.
  // If reported stopped, require a predicted excursion of two seconds
  // of motion at that threshold (or the available horizon when shorter).
  constexpr double motion_window_s = 2.0;
  const double min_motion = stop_velocity_mps * std::min(motion_window_s, horizon);

  return std::any_of(object.begin(), object.end(), [&](const auto & p) {
    return calc_distance2d(p.pose, object.front().pose) > min_motion;
  });
}

double Encounter::calculate_pet(const EgoPath & ego) const
{
  const double stop_velocity_mps = params.stop_velocity_mps;
  if (!has_motion()) {
    return std::numeric_limits<double>::infinity();
  }
  for (auto & sample : samples) {
    find_overlaps(ego, sample);
  }
  const auto & object = samples;
  const SharedPath path{ego, samples, shape, stop_velocity_mps};
  double pet = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < object.size(); ++i) {
    if (!object[i].is_overlapping_with_ego_trajectory) {
      continue;
    }

    const auto run = path.overlap_run(i);
    if (!path.evaluate(run, pet)) {
      return std::numeric_limits<double>::infinity();
    }
    i = run.last;
  }
  return pet;
}

bool Encounter::ignore_rear_contact(
  const EgoPath & path, const EgoPath & ego, const Contact & contact) const
{
  const size_t i = contact.object_end;
  const double t = contact.overlapping_time;
  if (t < samples[i].time_from_start_s) {
    samples.emplace(samples.begin() + i, predict(t), t);
  }
  // Classify with the last separated poses, including when contact occurs
  // between two original samples. A lateral entry still counts.
  const double before = contact.separated_time;
  const size_t j = contact.ego_end;
  auto host = interpolate_ego(path[j - 1], path[j], before);
  host.setPolygon(vehicle, params.collision_thr_m);
  ObstacleTrajectoryPoint previous(predict(before), before);
  previous.setPolygon(shape);
  if (!is_rear_impact(host, previous, samples[i])) {
    return false;
  }
  size_t begin = i;
  find_overlaps(ego, samples[i]);
  if (!samples[i].is_overlapping_with_ego_trajectory) {
    return true;
  }
  while (begin > 0) {
    find_overlaps(ego, samples[begin - 1]);
    if (!samples[begin - 1].is_overlapping_with_ego_trajectory) {
      break;
    }
    --begin;
  }
  const SharedPath shared{ego, samples, shape, params.stop_velocity_mps};
  return !ego_enters_from_side(ego, samples[begin], shape) && !shared.still_cutting_in(begin, i);
}
}  // namespace planning_diagnostics::obstacle
