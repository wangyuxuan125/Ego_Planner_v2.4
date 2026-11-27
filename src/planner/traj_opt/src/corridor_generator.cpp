#include "optimizer/corridor_generator.h"
#include "optimizer/poly_traj_utils.hpp"

#include <ros/ros.h>
#include <algorithm>
#include <cmath>

#include "plan_env/grid_map.h"

static constexpr bool kDebugAdaptiveCorridor = false;

namespace ego_planner
{

static inline double clamp01(double v, double lo, double hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

bool CorridorGenerator::computeBBox(const std::vector<Eigen::Vector3d>& seeds,
                                    Eigen::Vector3d& bmin,
                                    Eigen::Vector3d& bmax) const
{
  if (seeds.empty())
  {
    ROS_ERROR("[CorridorGenerator] computeBBox got empty seeds");
    return false;
  }

  for (size_t i = 0; i < seeds.size(); ++i)
  {
    const auto& p = seeds[i];
    if (!p.allFinite())
    {
      ROS_ERROR("[CorridorGenerator] seed[%zu] invalid: [%f, %f, %f]",
                i, p.x(), p.y(), p.z());
      return false;
    }
  }

  bmin = seeds.front();
  bmax = seeds.front();

  for (const auto& p : seeds)
  {
    bmin = bmin.cwiseMin(p);
    bmax = bmax.cwiseMax(p);
  }

  if (!bmin.allFinite() || !bmax.allFinite())
  {
    ROS_ERROR("[CorridorGenerator] bbox before margin invalid: "
              "bmin=[%f, %f, %f], bmax=[%f, %f, %f]",
              bmin.x(), bmin.y(), bmin.z(),
              bmax.x(), bmax.y(), bmax.z());
    return false;
  }

  if (!std::isfinite(opt_.local_box_margin))
  {
    ROS_ERROR("[CorridorGenerator] local_box_margin invalid: %f",
              opt_.local_box_margin);
    return false;
  }

  bmin.array() -= opt_.local_box_margin;
  bmax.array() += opt_.local_box_margin;

  if (!bmin.allFinite() || !bmax.allFinite())
  {
    ROS_ERROR("[CorridorGenerator] bbox after margin invalid: "
              "bmin=[%f, %f, %f], bmax=[%f, %f, %f], margin=%f",
              bmin.x(), bmin.y(), bmin.z(),
              bmax.x(), bmax.y(), bmax.z(),
              opt_.local_box_margin);
    return false;
  }

  return true;
}

void CorridorGenerator::shrinkSeeds(std::vector<Eigen::Vector3d>& seeds) const
{
  if (opt_.seed_shrink <= 0.0 || seeds.empty())
    return;

  Eigen::Vector3d c = Eigen::Vector3d::Zero();
  for (const auto& p : seeds)
    c += p;
  c /= static_cast<double>(seeds.size());

  const double a = clamp01(opt_.seed_shrink, 0.0, 0.49);
  for (auto& p : seeds)
    p = (1.0 - a) * p + a * c;
}

void CorridorGenerator::sampleInflatedObstaclesInBox(
    GridMap* grid_map,
    const Eigen::Vector3d& bmin,
    const Eigen::Vector3d& bmax,
    vec_Vecf<3>& obs_pts) const
{
  obs_pts.clear();
  if (!grid_map)
    return;

  pcl::PointCloud<pcl::PointXYZ> cloud;
  grid_map->getInflatedCloudCopy(cloud);

  obs_pts.reserve(cloud.size());
  for (const auto& pt : cloud.points)
  {
    if (pt.x < bmin.x() || pt.x > bmax.x())
      continue;
    if (pt.y < bmin.y() || pt.y > bmax.y())
      continue;
    if (pt.z < bmin.z() || pt.z > bmax.z())
      continue;

    obs_pts.emplace_back(pt.x, pt.y, pt.z);
  }

  ROS_WARN("[Corridor] bbox filtered obs = %zu", obs_pts.size());
}

bool CorridorGenerator::buildPerPieceCorridor(
    const poly_traj::Trajectory& traj,
    const std::vector<double>& durs,
    const std::vector<Eigen::Matrix<double, 3, 6>>& minvo_ctrl_pts,
    std::vector<Polyhedron<3>>& poly_out,
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>* bboxes_out,
    std::vector<int>* obs_count_out,
    GridMap* grid_map) const
{
  const int N = static_cast<int>(durs.size());
  if (N <= 0)
  {
    ROS_WARN("[CorridorGenerator] empty durations");
    return false;
  }

  if (static_cast<int>(minvo_ctrl_pts.size()) != N)
  {
    ROS_ERROR("[CorridorGenerator] minvo_ctrl_pts size mismatch: %zu vs %d",
              minvo_ctrl_pts.size(), N);
    return false;
  }

  if (!grid_map)
  {
    ROS_ERROR("[CorridorGenerator] grid_map is null");
    return false;
  }

  poly_out.clear();
  poly_out.resize(N);

  if (bboxes_out)
  {
    bboxes_out->clear();
    bboxes_out->reserve(N);
  }

  for (int i = 0; i < N; ++i)
  {
    const ros::Time t_piece0 = ros::Time::now();
    const double Ti = durs[i];

    if (!std::isfinite(Ti) || Ti <= 1e-6)
    {
      ROS_WARN("[CorridorGenerator] bad duration T=%.6f at piece %d", Ti, i);
      return false;
    }

    // 1) MINVO control points as raw seeds (for reference / optional use)
    std::vector<Eigen::Vector3d> minvo_seeds;
    minvo_seeds.reserve(6);
    for (int k = 0; k < 6; ++k)
    {
      minvo_seeds.push_back(minvo_ctrl_pts[i].col(k));
    }

    for (int k = 0; k < 6; ++k)
    {
      const auto& s = minvo_seeds[k];
      if (!s.allFinite())
      {
        ROS_ERROR("[Corridor] piece %d minvo seed[%d] not finite", i, k);
        return false;
      }
      if (s.cwiseAbs().maxCoeff() > 1e3)
      {
        ROS_ERROR("[Corridor] piece %d minvo seed[%d] too large: [%f, %f, %f]",
                  i, k, s.x(), s.y(), s.z());
        return false;
      }
    }

    // 2) Use trajectory samples to build obstacle-aware corridor bbox/path
    std::vector<Eigen::Vector3d> traj_samples;
    traj_samples.reserve(11);
    for (int s = 0; s <= 10; ++s)
    {
      double tt = Ti * (static_cast<double>(s) / 10.0);
      Eigen::Vector3d pt = traj.getPiece(i).getPos(tt);

      if (!pt.allFinite())
      {
        ROS_ERROR("[CorridorGenerator] traj sample not finite at piece %d, sample %d", i, s);
        return false;
      }

      traj_samples.push_back(pt);
    }
    // 2.1 build local frame from trajectory direction
    Eigen::Vector3d p0 = traj_samples.front();
    Eigen::Vector3d p1 = traj_samples.back();

    Eigen::Vector3d tangent = p1 - p0;
    double tang_norm = tangent.norm();
    if (tang_norm < 1e-6)
    {
      ROS_ERROR("[CorridorGenerator] piece %d tangent degenerate", i);
      return false;
    }
    tangent /= tang_norm;

    // choose a reference axis not parallel to tangent
    Eigen::Vector3d ref(0.0, 0.0, 1.0);
    if (std::fabs(tangent.dot(ref)) > 0.9)
    {
      ref = Eigen::Vector3d(1.0, 0.0, 0.0);
    }

    Eigen::Vector3d normal1 = tangent.cross(ref).normalized();
    Eigen::Vector3d normal2 = tangent.cross(normal1).normalized();

    auto projectToLocal = [&](const Eigen::Vector3d& p)
    {
      Eigen::Vector3d d = p - p0;
      return Eigen::Vector3d(d.dot(tangent), d.dot(normal1), d.dot(normal2));
    };

    // 2.2 local extent of trajectory samples
    Eigen::Vector3d traj_local_bmin = projectToLocal(traj_samples.front());
    Eigen::Vector3d traj_local_bmax = traj_local_bmin;

    for (const auto& p : traj_samples)
    {
      Eigen::Vector3d q = projectToLocal(p);
      traj_local_bmin = traj_local_bmin.cwiseMin(q);
      traj_local_bmax = traj_local_bmax.cwiseMax(q);
    }

    Eigen::Vector3d traj_local_extent = traj_local_bmax - traj_local_bmin;

    // 2.3 local extent of MINVO control points
    Eigen::Vector3d minvo_local_bmin = projectToLocal(minvo_ctrl_pts[i].col(0));
    Eigen::Vector3d minvo_local_bmax = minvo_local_bmin;

    for (int k = 1; k < 6; ++k)
    {
      Eigen::Vector3d q = projectToLocal(minvo_ctrl_pts[i].col(k));
      minvo_local_bmin = minvo_local_bmin.cwiseMin(q);
      minvo_local_bmax = minvo_local_bmax.cwiseMax(q);
    }

    Eigen::Vector3d minvo_local_extent = minvo_local_bmax - minvo_local_bmin;

    // 2.4 local centroid deviation between trajectory samples and MINVO ctrl points
    Eigen::Vector3d traj_center = Eigen::Vector3d::Zero();
    for (const auto& p : traj_samples)
    {
      traj_center += p;
    }
    traj_center /= static_cast<double>(traj_samples.size());

    Eigen::Vector3d minvo_center = Eigen::Vector3d::Zero();
    for (int k = 0; k < 6; ++k)
    {
      minvo_center += minvo_ctrl_pts[i].col(k);
    }
    minvo_center /= 6.0;

    Eigen::Vector3d traj_center_local  = projectToLocal(traj_center);
    Eigen::Vector3d minvo_center_local = projectToLocal(minvo_center);

    double dev_n1 = std::fabs(minvo_center_local.y() - traj_center_local.y());
    double dev_n2 = std::fabs(minvo_center_local.z() - traj_center_local.z());
    if (kDebugAdaptiveCorridor)
    {
    ROS_WARN("[CENTER-DEV] piece %d traj_center_local=[%f,%f,%f] minvo_center_local=[%f,%f,%f] dev=[%f,%f]",
         i,
         traj_center_local.x(), traj_center_local.y(), traj_center_local.z(),
         minvo_center_local.x(), minvo_center_local.y(), minvo_center_local.z(),
         dev_n1, dev_n2);
    }
    // ROS_WARN("[LOCAL-EXTENT] piece %d traj_local=[%f,%f,%f] minvo_local=[%f,%f,%f]",
    //          i,
    //          traj_local_extent.x(), traj_local_extent.y(), traj_local_extent.z(),
    //          minvo_local_extent.x(), minvo_local_extent.y(), minvo_local_extent.z());

    // 3) world bbox center still from trajectory samples
    std::vector<Eigen::Vector3d> corridor_seeds = traj_samples;
    shrinkSeeds(corridor_seeds);

    // for (const auto& p : corridor_seeds)
    // {
    //   if (!p.allFinite())
    //   {
    //     ROS_ERROR("[CorridorGenerator] Found NaN/Inf in corridor seeds at piece %d", i);
    //     return false;
    //   }
    // }

    // 3.1 trajectory bbox (main corridor center/extent source)
    Eigen::Vector3d traj_bmin = corridor_seeds.front();
    Eigen::Vector3d traj_bmax = corridor_seeds.front();
    for (const auto& p : corridor_seeds)
    {
      traj_bmin = traj_bmin.cwiseMin(p);
      traj_bmax = traj_bmax.cwiseMax(p);
    }

    if (!traj_bmin.allFinite() || !traj_bmax.allFinite())
    {
      ROS_ERROR("[CorridorGenerator] Invalid traj bbox at piece %d", i);
      return false;
    }
    // 4) local adaptive shaping: only normal directions use MINVO
    const double extent_floor_t  = 0.30;
    const double extent_floor_n1 = 0.10;
    const double extent_floor_n2 = 0.08;

    Eigen::Vector3d traj_local_eff;
    traj_local_eff.x() = std::max(traj_local_extent.x(), extent_floor_t);
    traj_local_eff.y() = std::max(traj_local_extent.y(), extent_floor_n1);
    traj_local_eff.z() = std::max(traj_local_extent.z(), extent_floor_n2);

    Eigen::Vector3d local_ratio;
    local_ratio.x() = minvo_local_extent.x() / traj_local_eff.x();
    local_ratio.y() = minvo_local_extent.y() / traj_local_eff.y();
    local_ratio.z() = minvo_local_extent.z() / traj_local_eff.z();

    auto adaptiveGain = [](double ratio, double base_gain)
    {
      double extra = 0.0;
      if (ratio > 1.2)
      {
        extra = 0.08 * std::min(ratio - 1.2, 2.5);
      }
      double g = base_gain + extra;
      if (g > 0.45) g = 0.45;
      if (g < 0.0)  g = 0.0;
      return g;
    };

    double g_n1 = opt_.minvo_bbox_gain_x;
    double g_n2 = opt_.minvo_bbox_gain_y;

    if (opt_.enable_minvo_adaptive_bbox)
    {
      g_n1 = adaptiveGain(local_ratio.y(), opt_.minvo_bbox_gain_x);
      g_n2 = adaptiveGain(local_ratio.z(), opt_.minvo_bbox_gain_y);
    }
    
    double local_extent_t  = traj_local_extent.x();

    const double lambda_dev_n1 = 1.0;
    const double lambda_dev_n2 = 1.0;

    double minvo_shape_n1 = minvo_local_extent.y() + lambda_dev_n1 * dev_n1;
    double minvo_shape_n2 = minvo_local_extent.z() + lambda_dev_n2 * dev_n2;

    double local_extent_n1 = std::max(traj_local_extent.y(), g_n1 * minvo_shape_n1);
    double local_extent_n2 = std::max(traj_local_extent.z(), g_n2 * minvo_shape_n2);
    
    // ---------- soft lower bound (capped blend) ----------
    const double pref_cross_n1 = 0.04;
    const double pref_cross_n2 = 0.03;
    const double alpha_n1 = 0.35;   // 0~1, larger => stronger pull to preferred thickness
    const double alpha_n2 = 0.35;

    double target_n1 = std::max(local_extent_n1, pref_cross_n1);
    double target_n2 = std::max(local_extent_n2, pref_cross_n2);

    local_extent_n1 = (1.0 - alpha_n1) * local_extent_n1 + alpha_n1 * target_n1;
    local_extent_n2 = (1.0 - alpha_n2) * local_extent_n2 + alpha_n2 * target_n2;

    // ---------- hard upper cap ----------
    const double max_cross_ratio_n1 = 0.25;   // relative to tangential piece length
    const double max_cross_ratio_n2 = 0.25;

    const double max_cross_n1 = std::max(0.12, max_cross_ratio_n1 * local_extent_t);
    const double max_cross_n2 = std::max(0.12, max_cross_ratio_n2 * local_extent_t);

    local_extent_n1 = std::min(local_extent_n1, max_cross_n1);
    local_extent_n2 = std::min(local_extent_n2, max_cross_n2);
    if (kDebugAdaptiveCorridor)
    {
    ROS_WARN("[ADAPT-LOCAL] piece %d traj_local=[%f,%f,%f] minvo_local=[%f,%f,%f] dev=[%f,%f] shape=[%f,%f] ratio=[%f,%f,%f] gain_n=[%f,%f] local_used=[%f,%f,%f] pref=[%f,%f] max_cap=[%f,%f]",
         i,
         traj_local_extent.x(), traj_local_extent.y(), traj_local_extent.z(),
         minvo_local_extent.x(), minvo_local_extent.y(), minvo_local_extent.z(),
         dev_n1, dev_n2,
         minvo_shape_n1, minvo_shape_n2,
         local_ratio.x(), local_ratio.y(), local_ratio.z(),
         g_n1, g_n2,
         local_extent_t, local_extent_n1, local_extent_n2,
         pref_cross_n1, pref_cross_n2,
         max_cross_n1, max_cross_n2);
    }
    // 5) reconstruct conservative world bbox
    Eigen::Vector3d center = 0.5 * (traj_bmin + traj_bmax);
    
    Eigen::Vector3d half_world =
        0.5 * std::abs(local_extent_t)  * tangent.cwiseAbs() +
        0.5 * std::abs(local_extent_n1) * normal1.cwiseAbs() +
        0.5 * std::abs(local_extent_n2) * normal2.cwiseAbs();
    
    Eigen::Vector3d bmin = center - half_world;
    Eigen::Vector3d bmax = center + half_world;

    // add fixed margin
    bmin.array() -= opt_.local_box_margin;
    bmax.array() += opt_.local_box_margin;

    if (!bmin.allFinite() || !bmax.allFinite())
    {
      ROS_ERROR("[CorridorGenerator] Invalid adaptive bbox at piece %d: "
                "[%f, %f, %f] -> [%f, %f, %f]",
                i, bmin.x(), bmin.y(), bmin.z(),
                bmax.x(), bmax.y(), bmax.z());
      return false;
    }

    // optional debug
    // ROS_WARN("[ADAPT-BBOX] piece %d traj_extent=[%f, %f, %f] minvo_extent=[%f, %f, %f] adaptive_extent=[%f, %f, %f]",
    //          i,
    //          traj_extent.x(), traj_extent.y(), traj_extent.z(),
    //          minvo_extent.x(), minvo_extent.y(), minvo_extent.z(),
    //          adaptive_extent.x(), adaptive_extent.y(), adaptive_extent.z());
    
    if (!bmin.allFinite() || !bmax.allFinite())
    {
      ROS_ERROR("[CorridorGenerator] Invalid bounding box at piece %d: "
                "[%f, %f, %f] -> [%f, %f, %f]",
                i, bmin.x(), bmin.y(), bmin.z(),
                bmax.x(), bmax.y(), bmax.z());
      return false;
    }

    if (bboxes_out)
    {
      bboxes_out->push_back({bmin, bmax});
    }

    // 4) obstacles from inflated occupancy
    const ros::Time t_samp0 = ros::Time::now();
    vec_Vecf<3> obs;
    sampleInflatedObstaclesInBox(grid_map, bmin, bmax, obs);
    if (obs_count_out)
    {
    obs_count_out->push_back(static_cast<int>(obs.size()));
    }
    // 5) decomp path: use trajectory samples
    vec_Vecf<3> path;
    // for (const auto& p : traj_samples)
    for (const auto& p : traj_samples)
      path.push_back(p);

    if ((Eigen::Vector3d(path.back()) - Eigen::Vector3d(path.front())).norm() < 1e-3)
    {
      ROS_WARN("[CorridorGenerator] piece %d path degenerate", i);
      return false;
    }

    // 6) EllipsoidDecomp
    EllipsoidDecomp<3> decomp;
    decomp.set_obs(obs);

    Eigen::Vector3d half_bbox = 0.5 * (bmax - bmin);
    if (!half_bbox.allFinite())
  {
    ROS_ERROR("[CorridorGenerator] half_bbox invalid at piece %d", i);
    return false;
  }

  half_bbox.x() = std::max(half_bbox.x(), 1e-3);
  half_bbox.y() = std::max(half_bbox.y(), 1e-3);
  half_bbox.z() = std::max(half_bbox.z(), 1e-3);

    decomp.set_local_bbox(half_bbox);

    const ros::Time t_dil0 = ros::Time::now();
    decomp.dilate(path);

    const auto polys = decomp.get_polyhedrons();
    if (polys.empty())
    {
      ROS_WARN("[CorridorGenerator] decomp failed at piece %d (no polyhedrons)", i);
      return false;
    }

    poly_out[i] = polys.front();

    ROS_WARN("[Corridor] piece %d sampling_dt=%.3f dilate_dt=%.3f total_dt=%.3f obs=%zu",
             i,
             (ros::Time::now() - t_samp0).toSec(),
             (ros::Time::now() - t_dil0).toSec(),
             (ros::Time::now() - t_piece0).toSec(),
             obs.size());
  }

  return true;
}

}  // namespace ego_planner