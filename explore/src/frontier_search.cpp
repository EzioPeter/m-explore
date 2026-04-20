#include <explore/frontier_search.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <queue>
#include <unordered_set>
#include <utility>

#include <costmap_2d/cost_values.h>
#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/Point.h>

#include <explore/costmap_tools.h>

namespace frontier_exploration
{
using costmap_2d::LETHAL_OBSTACLE;
using costmap_2d::NO_INFORMATION;
using costmap_2d::FREE_SPACE;

FrontierSearch::FrontierSearch(costmap_2d::Costmap2D* costmap,
                               double potential_scale, double gain_scale,
                               double min_frontier_size,
                               double travel_point_min_offset,
                               double travel_point_max_offset,
                               double travel_point_clearance)
  : costmap_(costmap)
  , potential_scale_(potential_scale)
  , gain_scale_(gain_scale)
  , min_frontier_size_(min_frontier_size)
  , travel_point_min_offset_(travel_point_min_offset)
  , travel_point_max_offset_(
        std::max(travel_point_min_offset, travel_point_max_offset))
  , travel_point_clearance_(travel_point_clearance)
{
}

std::vector<Frontier> FrontierSearch::searchFrom(geometry_msgs::Point position)
{
  std::vector<Frontier> frontier_list;

  unsigned int mx, my;
  if (!costmap_->worldToMap(position.x, position.y, mx, my)) {
    ROS_ERROR("Robot out of costmap bounds, cannot search for frontiers");
    return frontier_list;
  }

  std::lock_guard<costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));

  map_ = costmap_->getCharMap();
  size_x_ = costmap_->getSizeInCellsX();
  size_y_ = costmap_->getSizeInCellsY();

  std::vector<bool> frontier_flag(size_x_ * size_y_, false);
  std::vector<bool> visited_flag(size_x_ * size_y_, false);

  std::queue<unsigned int> bfs;

  unsigned int clear, pos = costmap_->getIndex(mx, my);
  if (nearestCell(clear, pos, FREE_SPACE, *costmap_)) {
    bfs.push(clear);
  } else {
    bfs.push(pos);
    ROS_WARN("Could not find nearby clear cell to start search");
  }
  visited_flag[bfs.front()] = true;

  while (!bfs.empty()) {
    unsigned int idx = bfs.front();
    bfs.pop();

    for (unsigned nbr : nhood4(idx, *costmap_)) {
      if (map_[nbr] <= map_[idx] && !visited_flag[nbr]) {
        visited_flag[nbr] = true;
        bfs.push(nbr);
      } else if (isNewFrontierCell(nbr, frontier_flag)) {
        frontier_flag[nbr] = true;
        Frontier new_frontier = buildNewFrontier(nbr, pos, frontier_flag);
        if (new_frontier.size * costmap_->getResolution() >=
            min_frontier_size_) {
          frontier_list.push_back(new_frontier);
        }
      }
    }
  }

  for (auto& frontier : frontier_list) {
    frontier.cost = frontierCost(frontier);
  }
  std::sort(
      frontier_list.begin(), frontier_list.end(),
      [](const Frontier& f1, const Frontier& f2) { return f1.cost < f2.cost; });

  return frontier_list;
}

Frontier FrontierSearch::buildNewFrontier(unsigned int initial_cell,
                                          unsigned int reference,
                                          std::vector<bool>& frontier_flag)
{
  Frontier output;
  output.centroid.x = 0;
  output.centroid.y = 0;
  output.size = 0;
  output.min_distance = std::numeric_limits<double>::infinity();

  unsigned int ix, iy;
  costmap_->indexToCells(initial_cell, ix, iy);
  costmap_->mapToWorld(ix, iy, output.initial.x, output.initial.y);
  output.middle = output.initial;
  output.travel_point = output.initial;

  std::queue<unsigned int> bfs;
  bfs.push(initial_cell);
  std::vector<unsigned int> frontier_cells;
  frontier_cells.reserve(64);
  std::vector<unsigned int> travel_seeds;
  travel_seeds.reserve(64);

  unsigned int rx, ry;
  double reference_x, reference_y;
  costmap_->indexToCells(reference, rx, ry);
  costmap_->mapToWorld(rx, ry, reference_x, reference_y);

  double closest_frontier_distance = std::numeric_limits<double>::infinity();
  double best_travel_distance = std::numeric_limits<double>::infinity();

  auto updateTravelPoint = [&](unsigned int frontier_cell) {
    for (unsigned int free_nbr : nhood4(frontier_cell, *costmap_)) {
      if (map_[free_nbr] != FREE_SPACE) {
        continue;
      }

      unsigned int mx, my;
      double wx, wy;
      costmap_->indexToCells(free_nbr, mx, my);
      costmap_->mapToWorld(mx, my, wx, wy);

      double distance = std::hypot(reference_x - wx, reference_y - wy);
      if (distance < best_travel_distance) {
        best_travel_distance = distance;
        output.travel_point.x = wx;
        output.travel_point.y = wy;
      }

      travel_seeds.push_back(free_nbr);
    }
  };

  auto addFrontierCell = [&](unsigned int cell) {
    unsigned int mx, my;
    double wx, wy;
    costmap_->indexToCells(cell, mx, my);
    costmap_->mapToWorld(mx, my, wx, wy);

    geometry_msgs::Point point;
    point.x = wx;
    point.y = wy;
    output.points.push_back(point);
    frontier_cells.push_back(cell);

    output.size++;
    output.centroid.x += wx;
    output.centroid.y += wy;

    double frontier_distance = std::hypot(reference_x - wx, reference_y - wy);
    if (frontier_distance < closest_frontier_distance) {
      closest_frontier_distance = frontier_distance;
      output.middle.x = wx;
      output.middle.y = wy;
    }

    updateTravelPoint(cell);
  };

  addFrontierCell(initial_cell);

  while (!bfs.empty()) {
    unsigned int idx = bfs.front();
    bfs.pop();

    for (unsigned int nbr : nhood8(idx, *costmap_)) {
      if (isNewFrontierCell(nbr, frontier_flag)) {
        frontier_flag[nbr] = true;
        addFrontierCell(nbr);
        bfs.push(nbr);
      }
    }
  }

  output.centroid.x /= output.size;
  output.centroid.y /= output.size;
  if (selectSafeTravelPoint(frontier_cells, travel_seeds, reference_x,
                            reference_y, output)) {
    output.min_distance =
        std::hypot(reference_x - output.travel_point.x,
                   reference_y - output.travel_point.y);
  } else if (std::isfinite(best_travel_distance)) {
    output.min_distance = best_travel_distance;
  } else {
    output.travel_point = output.middle;
    output.min_distance = closest_frontier_distance;
  }
  return output;
}

bool FrontierSearch::isNewFrontierCell(unsigned int idx,
                                       const std::vector<bool>& frontier_flag)
{
  if (map_[idx] != NO_INFORMATION || frontier_flag[idx]) {
    return false;
  }

  for (unsigned int nbr : nhood4(idx, *costmap_)) {
    if (map_[nbr] == FREE_SPACE) {
      return true;
    }
  }

  return false;
}

double FrontierSearch::frontierCost(const Frontier& frontier)
{
  return (potential_scale_ * frontier.min_distance *
          costmap_->getResolution()) -
         (gain_scale_ * frontier.size * costmap_->getResolution());
}

bool FrontierSearch::cellHasObstacleClearance(unsigned int mx, unsigned int my,
                                              unsigned int clearance_cells)
{
  if (mx >= size_x_ || my >= size_y_) {
    return false;
  }

  if (clearance_cells == 0) {
    return true;
  }

  if (mx < clearance_cells || my < clearance_cells ||
      mx + clearance_cells >= size_x_ || my + clearance_cells >= size_y_) {
    return false;
  }

  for (unsigned int y = my - clearance_cells; y <= my + clearance_cells; ++y) {
    for (unsigned int x = mx - clearance_cells; x <= mx + clearance_cells;
         ++x) {
      const unsigned char cost = map_[costmap_->getIndex(x, y)];
      if (cost != FREE_SPACE && cost != NO_INFORMATION) {
        return false;
      }
    }
  }

  return true;
}

bool FrontierSearch::selectSafeTravelPoint(
    const std::vector<unsigned int>& frontier_cells,
    const std::vector<unsigned int>& travel_seeds, double reference_x,
    double reference_y, Frontier& frontier)
{
  if (frontier_cells.empty() || travel_seeds.empty()) {
    return false;
  }

  const double resolution = costmap_->getResolution();
  const double min_offset = std::max(resolution, travel_point_min_offset_);
  const double max_offset = std::max(min_offset, travel_point_max_offset_);
  const unsigned int max_depth =
      std::max(1u, static_cast<unsigned int>(std::ceil(max_offset / resolution)));
  const unsigned int clearance_cells =
      std::max(0, static_cast<int>(std::ceil(travel_point_clearance_ /
                                             std::max(resolution, 1e-3))));

  std::vector<std::pair<int, int>> frontier_xy;
  frontier_xy.reserve(frontier_cells.size());
  for (unsigned int frontier_cell : frontier_cells) {
    unsigned int fx, fy;
    costmap_->indexToCells(frontier_cell, fx, fy);
    frontier_xy.emplace_back(static_cast<int>(fx), static_cast<int>(fy));
  }

  std::queue<std::pair<unsigned int, unsigned int>> bfs;
  std::unordered_set<unsigned int> visited;
  visited.reserve(travel_seeds.size() * 8);
  for (unsigned int seed : travel_seeds) {
    if (seed >= size_x_ * size_y_ || map_[seed] != FREE_SPACE) {
      continue;
    }
    if (visited.insert(seed).second) {
      bfs.emplace(seed, 0u);
    }
  }

  if (bfs.empty()) {
    return false;
  }

  bool found = false;
  double best_reference_distance = std::numeric_limits<double>::infinity();
  double best_frontier_distance = -std::numeric_limits<double>::infinity();

  while (!bfs.empty()) {
    const unsigned int idx = bfs.front().first;
    const unsigned int depth = bfs.front().second;
    bfs.pop();

    unsigned int mx, my;
    costmap_->indexToCells(idx, mx, my);

    if (cellHasObstacleClearance(mx, my, clearance_cells)) {
      double min_frontier_distance = std::numeric_limits<double>::infinity();
      const int cell_x = static_cast<int>(mx);
      const int cell_y = static_cast<int>(my);
      for (const auto& frontier_cell : frontier_xy) {
        const double dx = static_cast<double>(cell_x - frontier_cell.first);
        const double dy = static_cast<double>(cell_y - frontier_cell.second);
        min_frontier_distance =
            std::min(min_frontier_distance,
                     resolution * std::hypot(dx, dy));
      }

      if (min_frontier_distance >= min_offset - 1e-6 &&
          min_frontier_distance <= max_offset + 1e-6) {
        double wx, wy;
        costmap_->mapToWorld(mx, my, wx, wy);
        const double reference_distance =
            std::hypot(reference_x - wx, reference_y - wy);

        if (reference_distance + 1e-6 < best_reference_distance ||
            (std::fabs(reference_distance - best_reference_distance) <= 1e-6 &&
             min_frontier_distance > best_frontier_distance)) {
          best_reference_distance = reference_distance;
          best_frontier_distance = min_frontier_distance;
          frontier.travel_point.x = wx;
          frontier.travel_point.y = wy;
          found = true;
        }
      }
    }

    if (depth >= max_depth) {
      continue;
    }

    for (unsigned int nbr : nhood8(idx, *costmap_)) {
      if (map_[nbr] != FREE_SPACE) {
        continue;
      }
      if (visited.insert(nbr).second) {
        bfs.emplace(nbr, depth + 1);
      }
    }
  }

  return found;
}
}
