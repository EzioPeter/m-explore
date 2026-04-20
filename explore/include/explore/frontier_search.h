#ifndef FRONTIER_SEARCH_H_
#define FRONTIER_SEARCH_H_

#include <cstdint>
#include <vector>

#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/Point.h>

namespace frontier_exploration
{
struct Frontier {
  std::uint32_t size;
  double min_distance;
  double cost;
  geometry_msgs::Point initial;
  geometry_msgs::Point centroid;
  geometry_msgs::Point middle;
  geometry_msgs::Point travel_point;
  std::vector<geometry_msgs::Point> points;
};

class FrontierSearch
{
public:
  FrontierSearch()
  {
  }

  FrontierSearch(costmap_2d::Costmap2D* costmap, double potential_scale,
                 double gain_scale, double min_frontier_size,
                 double travel_point_min_offset,
                 double travel_point_max_offset,
                 double travel_point_clearance);

  std::vector<Frontier> searchFrom(geometry_msgs::Point position);

protected:
  Frontier buildNewFrontier(unsigned int initial_cell, unsigned int reference,
                            std::vector<bool>& frontier_flag);

  bool isNewFrontierCell(unsigned int idx,
                         const std::vector<bool>& frontier_flag);

  double frontierCost(const Frontier& frontier);

  bool cellHasObstacleClearance(unsigned int mx, unsigned int my,
                                unsigned int clearance_cells);

  bool selectSafeTravelPoint(const std::vector<unsigned int>& frontier_cells,
                             const std::vector<unsigned int>& travel_seeds,
                             double reference_x, double reference_y,
                             Frontier& frontier);

private:
  costmap_2d::Costmap2D* costmap_;
  unsigned char* map_;
  unsigned int size_x_, size_y_;
  double potential_scale_, gain_scale_;
  double min_frontier_size_;
  double travel_point_min_offset_;
  double travel_point_max_offset_;
  double travel_point_clearance_;
};
}
#endif
