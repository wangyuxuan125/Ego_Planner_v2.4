#pragma once

#include <Eigen/Eigen>
#include <vector>

// Use YOUR decomp_util headers (many versions put classes in global namespace)
#include "decomp_util/ellipsoid_decomp.h"
#include "decomp_geometry/polyhedron.h"

// forward declarations
class GridMap;
namespace poly_traj { class Trajectory; }

namespace ego_planner {

class CorridorGenerator
{
public:
  struct Options
  {
    double obstacle_sample_res = 0.20;
    double local_box_margin    = 2.0;
    bool   use_endpoints_only  = true;
    double seed_shrink         = 0.0;

    // MINVO-aware adaptive bbox
    bool enable_minvo_adaptive_bbox = true;
    double minvo_bbox_gain_x = 0.35;
    double minvo_bbox_gain_y = 0.35;
    double minvo_bbox_gain_z = 0.35;
  };

  CorridorGenerator() = default;
  explicit CorridorGenerator(const Options& opt) : opt_(opt) {}

  // IMPORTANT: Polyhedron/EllipsoidDecomp are assumed to be in GLOBAL namespace
  bool buildPerPieceCorridor(
      const poly_traj::Trajectory& traj,
      const std::vector<double>& durs,
      const std::vector<Eigen::Matrix<double,3,6>>& minvo_ctrl_pts,
      std::vector<Polyhedron<3>>& poly_out,
      std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>* bboxes_out,
      std::vector<int>* obs_count_out,
      GridMap* grid_map) const;

private:
  Options opt_;

  bool computeBBox(const std::vector<Eigen::Vector3d>& seeds,
                   Eigen::Vector3d& bmin, Eigen::Vector3d& bmax) const;

  void shrinkSeeds(std::vector<Eigen::Vector3d>& seeds) const;

  void sampleInflatedObstaclesInBox(
    GridMap* grid_map,
    const Eigen::Vector3d& bmin,
    const Eigen::Vector3d& bmax,
    vec_Vecf<3>& obs_pts) const;

};

} // namespace ego_planner
