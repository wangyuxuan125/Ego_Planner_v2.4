#include <traj_utils/planning_visualization.h>
#include <geometry_msgs/Point.h>
#include <visualization_msgs/Marker.h>

using std::cout;
using std::endl;
namespace ego_planner
{
  PlanningVisualization::PlanningVisualization(ros::NodeHandle &nh)
  {
    node = nh;

    goal_point_pub = nh.advertise<visualization_msgs::Marker>("goal_point", 2);
    global_list_pub = nh.advertise<visualization_msgs::Marker>("global_list", 2);
    init_list_pub = nh.advertise<visualization_msgs::Marker>("init_list", 2);
    optimal_list_pub = nh.advertise<visualization_msgs::Marker>("optimal_list", 2);
    failed_list_pub = nh.advertise<visualization_msgs::Marker>("failed_list", 2);
    a_star_list_pub = nh.advertise<visualization_msgs::Marker>("a_star_list", 20);
    corridor_poly_pub_ = nh.advertise<visualization_msgs::MarkerArray>("corridor_poly", 1);
    corridor_bbox_pub_ = nh.advertise<visualization_msgs::MarkerArray>("corridor_bboxes", 1);
    minvo_ctrl_pts_pub_ = nh.advertise<visualization_msgs::Marker>("minvo_ctrl_pts", 1);
    minvo_hull_pub_ = node.advertise<visualization_msgs::Marker>("minvo_hull_edges", 1);
    minvo_hull_mesh_pub_ = node.advertise<visualization_msgs::Marker>("minvo_hull_mesh", 10);
    // intermediate_pt0_pub = nh.advertise<visualization_msgs::Marker>("pt0_dur_opt", 10);
    // intermediate_grad0_pub = nh.advertise<visualization_msgs::MarkerArray>("grad0_dur_opt", 10);
    // intermediate_pt1_pub = nh.advertise<visualization_msgs::Marker>("pt1_dur_opt", 10);
    // intermediate_grad1_pub = nh.advertise<visualization_msgs::MarkerArray>("grad1_dur_opt", 10);
    // intermediate_grad_smoo_pub = nh.advertise<visualization_msgs::MarkerArray>("smoo_grad_dur_opt", 10);
    // intermediate_grad_dist_pub = nh.advertise<visualization_msgs::MarkerArray>("dist_grad_dur_opt", 10);
    // intermediate_grad_feas_pub = nh.advertise<visualization_msgs::MarkerArray>("feas_grad_dur_opt", 10);
    // intermediate_grad_swarm_pub = nh.advertise<visualization_msgs::MarkerArray>("swarm_grad_dur_opt", 10);
  }

  // // real ids used: {id, id+1000}
  void PlanningVisualization::displayMarkerList(ros::Publisher &pub, const vector<Eigen::Vector3d> &list, double scale,
                                                Eigen::Vector4d color, int id, bool show_sphere /* = true */ )
  {
    visualization_msgs::Marker sphere, line_strip;
    sphere.header.frame_id = line_strip.header.frame_id = "world";
    sphere.header.stamp = line_strip.header.stamp = ros::Time::now();
    sphere.type = visualization_msgs::Marker::SPHERE_LIST;
    line_strip.type = visualization_msgs::Marker::LINE_STRIP;
    sphere.action = line_strip.action = visualization_msgs::Marker::ADD;
    sphere.id = id;
    line_strip.id = id + 1000;

    sphere.pose.orientation.w = line_strip.pose.orientation.w = 1.0;
    sphere.color.r = line_strip.color.r = color(0);
    sphere.color.g = line_strip.color.g = color(1);
    sphere.color.b = line_strip.color.b = color(2);
    sphere.color.a = line_strip.color.a = color(3) > 1e-5 ? color(3) : 1.0;
    sphere.scale.x = scale;
    sphere.scale.y = scale;
    sphere.scale.z = scale;
    line_strip.scale.x = scale / 2;
    geometry_msgs::Point pt;
    for (int i = 0; i < int(list.size()); i++)
    {
      pt.x = list[i](0);
      pt.y = list[i](1);
      pt.z = list[i](2);
      if (show_sphere) sphere.points.push_back(pt);
      line_strip.points.push_back(pt);
    }
    if (show_sphere) pub.publish(sphere);
    pub.publish(line_strip);
  }

  // real ids used: {id, id+1}
  void PlanningVisualization::generatePathDisplayArray(visualization_msgs::MarkerArray &array,
                                                       const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id)
  {
    visualization_msgs::Marker sphere, line_strip;
    sphere.header.frame_id = line_strip.header.frame_id = "world";
    sphere.header.stamp = line_strip.header.stamp = ros::Time::now();
    sphere.type = visualization_msgs::Marker::SPHERE_LIST;
    line_strip.type = visualization_msgs::Marker::LINE_STRIP;
    sphere.action = line_strip.action = visualization_msgs::Marker::ADD;
    sphere.id = id;
    line_strip.id = id + 1;

    sphere.pose.orientation.w = line_strip.pose.orientation.w = 1.0;
    sphere.color.r = line_strip.color.r = color(0);
    sphere.color.g = line_strip.color.g = color(1);
    sphere.color.b = line_strip.color.b = color(2);
    sphere.color.a = line_strip.color.a = color(3) > 1e-5 ? color(3) : 1.0;
    sphere.scale.x = scale;
    sphere.scale.y = scale;
    sphere.scale.z = scale;
    line_strip.scale.x = scale / 3;
    geometry_msgs::Point pt;
    for (int i = 0; i < int(list.size()); i++)
    {
      pt.x = list[i](0);
      pt.y = list[i](1);
      pt.z = list[i](2);
      sphere.points.push_back(pt);
      line_strip.points.push_back(pt);
    }
    array.markers.push_back(sphere);
    array.markers.push_back(line_strip);
  }

  // real ids used: {1000*id ~ (arrow nums)+1000*id}
  void PlanningVisualization::generateArrowDisplayArray(visualization_msgs::MarkerArray &array,
                                                        const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id)
  {
    visualization_msgs::Marker arrow;
    arrow.header.frame_id = "world";
    arrow.header.stamp = ros::Time::now();
    arrow.type = visualization_msgs::Marker::ARROW;
    arrow.action = visualization_msgs::Marker::ADD;

    // geometry_msgs::Point start, end;
    // arrow.points

    arrow.color.r = color(0);
    arrow.color.g = color(1);
    arrow.color.b = color(2);
    arrow.color.a = color(3) > 1e-5 ? color(3) : 1.0;
    arrow.scale.x = scale;
    arrow.scale.y = 2 * scale;
    arrow.scale.z = 2 * scale;

    geometry_msgs::Point start, end;
    for (int i = 0; i < int(list.size() / 2); i++)
    {
      // arrow.color.r = color(0) / (1+i);
      // arrow.color.g = color(1) / (1+i);
      // arrow.color.b = color(2) / (1+i);

      start.x = list[2 * i](0);
      start.y = list[2 * i](1);
      start.z = list[2 * i](2);
      end.x = list[2 * i + 1](0);
      end.y = list[2 * i + 1](1);
      end.z = list[2 * i + 1](2);
      arrow.points.clear();
      arrow.points.push_back(start);
      arrow.points.push_back(end);
      arrow.id = i + id * 1000;

      array.markers.push_back(arrow);
    }
  }

  void PlanningVisualization::displayGoalPoint(Eigen::Vector3d goal_point, Eigen::Vector4d color, const double scale, int id)
  {
    visualization_msgs::Marker sphere;
    sphere.header.frame_id = "world";
    sphere.header.stamp = ros::Time::now();
    sphere.type = visualization_msgs::Marker::SPHERE;
    sphere.action = visualization_msgs::Marker::ADD;
    sphere.id = id;

    sphere.pose.orientation.w = 1.0;
    sphere.color.r = color(0);
    sphere.color.g = color(1);
    sphere.color.b = color(2);
    sphere.color.a = color(3);
    sphere.scale.x = scale;
    sphere.scale.y = scale;
    sphere.scale.z = scale;
    sphere.pose.position.x = goal_point(0);
    sphere.pose.position.y = goal_point(1);
    sphere.pose.position.z = goal_point(2);

    goal_point_pub.publish(sphere);
  }

  void PlanningVisualization::displayGlobalPathList(vector<Eigen::Vector3d> init_pts, const double scale, int id)
  {

    if (global_list_pub.getNumSubscribers() == 0)
    {
      return;
    }

    Eigen::Vector4d color(0, 0.5, 0.5, 1);
    displayMarkerList(global_list_pub, init_pts, scale, color, id);
  }

  void PlanningVisualization::displayMultiInitPathList(vector<vector<Eigen::Vector3d>> init_trajs, const double scale)
  {

    if (init_list_pub.getNumSubscribers() == 0)
    {
      return;
    }

    static int last_nums = 0;

    for ( int id=0; id<last_nums; id++ )
    {
      Eigen::Vector4d color(0, 0, 0, 0);
      vector<Eigen::Vector3d> blank;
      displayMarkerList(init_list_pub, blank, scale, color, id, false);
      ros::Duration(0.001).sleep();
    }
    last_nums = 0;

    for ( int id=0; id<(int)init_trajs.size(); id++ )
    {
      Eigen::Vector4d color(0, 0, 1, 0.7);
      displayMarkerList(init_list_pub, init_trajs[id], scale, color, id, false);
      ros::Duration(0.001).sleep();
      last_nums++;
    }

  }

  void PlanningVisualization::displayInitPathList(vector<Eigen::Vector3d> init_pts, const double scale, int id)
  {

    if (init_list_pub.getNumSubscribers() == 0)
    {
      return;
    }

    Eigen::Vector4d color(0, 0, 1, 1);
    displayMarkerList(init_list_pub, init_pts, scale, color, id);
  }

  void PlanningVisualization::displayMultiOptimalPathList(vector<vector<Eigen::Vector3d>> optimal_trajs, const double scale) // zxzxzx
  {

    if (optimal_list_pub.getNumSubscribers() == 0)
    {
      return;
    }

    static int last_nums = 0;

    for ( int id=0; id<last_nums; id++ )
    {
      Eigen::Vector4d color(0, 0, 0, 0);
      vector<Eigen::Vector3d> blank;
      displayMarkerList(optimal_list_pub, blank, scale, color, id + 10, false);
      ros::Duration(0.001).sleep();
    }
    last_nums = 0;

    for ( int id=0; id<(int)optimal_trajs.size(); id++ )
    {
      Eigen::Vector4d color(1, 0, 0, 0.7);
      displayMarkerList(optimal_list_pub, optimal_trajs[id], scale, color, id + 10, false);
      ros::Duration(0.001).sleep();
      last_nums++;
    }

  }

  void PlanningVisualization::displayOptimalList(Eigen::MatrixXd optimal_pts, int id)
  {

    if (optimal_list_pub.getNumSubscribers() == 0)
    {
      return;
    }

    vector<Eigen::Vector3d> list;
    for (int i = 0; i < optimal_pts.cols(); i++)
    {
      Eigen::Vector3d pt = optimal_pts.col(i).transpose();
      list.push_back(pt);
    }
    Eigen::Vector4d color(1, 0, 0, 1);
    displayMarkerList(optimal_list_pub, list, 0.15, color, id);
  }

  void PlanningVisualization::displayFailedList(Eigen::MatrixXd failed_pts, int id)
  {

    if (failed_list_pub.getNumSubscribers() == 0)
    {
      return;
    }

    vector<Eigen::Vector3d> list;
    for (int i = 0; i < failed_pts.cols(); i++)
    {
      Eigen::Vector3d pt = failed_pts.col(i).transpose();
      list.push_back(pt);
    }
    Eigen::Vector4d color(0.3, 0, 0, 1);
    displayMarkerList(failed_list_pub, list, 0.15, color, id);
  }

  void PlanningVisualization::displayAStarList(std::vector<std::vector<Eigen::Vector3d>> a_star_paths, int id /* = Eigen::Vector4d(0.5,0.5,0,1)*/)
  {

    if (a_star_list_pub.getNumSubscribers() == 0)
    {
      return;
    }

    int i = 0;
    vector<Eigen::Vector3d> list;

    Eigen::Vector4d color = Eigen::Vector4d(0.5 + ((double)rand() / RAND_MAX / 2), 0.5 + ((double)rand() / RAND_MAX / 2), 0, 1); // make the A star pathes different every time.
    double scale = 0.05 + (double)rand() / RAND_MAX / 10;

    for (auto block : a_star_paths)
    {
      list.clear();
      for (auto pt : block)
      {
        list.push_back(pt);
      }
      //Eigen::Vector4d color(0.5,0.5,0,1);
      displayMarkerList(a_star_list_pub, list, scale, color, id + i); // real ids used: [ id ~ id+a_star_paths.size() ]
      i++;
    }
  }

  void PlanningVisualization::displayArrowList(ros::Publisher &pub, const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id)
  {
    visualization_msgs::MarkerArray array;
    // clear
    pub.publish(array);

    generateArrowDisplayArray(array, list, scale, color, id);

    pub.publish(array);
  }

  void PlanningVisualization::displayIntermediatePt(std::string type, Eigen::MatrixXd &pts, int id, Eigen::Vector4d color)
  {
    std::vector<Eigen::Vector3d> pts_;
    pts_.reserve(pts.cols());
    for ( int i=0; i<pts.cols(); i++ )
    {
      pts_.emplace_back(pts.col(i));
    }

    if ( !type.compare("0") )
    {
      displayMarkerList(intermediate_pt0_pub, pts_, 0.1, color, id);
    }
    else if ( !type.compare("1") )
    {
      displayMarkerList(intermediate_pt1_pub, pts_, 0.1, color, id);
    }
  }

  void PlanningVisualization::displayIntermediateGrad(std::string type, Eigen::MatrixXd &pts, Eigen::MatrixXd &grad, int id, Eigen::Vector4d color)
  {
    if ( pts.cols() != grad.cols() )
    {
      ROS_ERROR("pts.cols() != grad.cols()");
      return;
    }
    std::vector<Eigen::Vector3d> arrow_;
    arrow_.reserve(pts.cols()*2);
    if ( !type.compare("swarm") )
    {
      for ( int i=0; i<pts.cols(); i++ )
      {
        arrow_.emplace_back(pts.col(i));
        arrow_.emplace_back(grad.col(i));
      }
    }
    else
    {
      for ( int i=0; i<pts.cols(); i++ )
      {
        arrow_.emplace_back(pts.col(i));
        arrow_.emplace_back(pts.col(i)+grad.col(i));
      }
    }
    

    if ( !type.compare("grad0") )
    {
      displayArrowList(intermediate_grad0_pub, arrow_, 0.05, color, id);
    }
    else if ( !type.compare("grad1") )
    {
      displayArrowList(intermediate_grad1_pub, arrow_, 0.05, color, id);
    }
    else if ( !type.compare("dist") )
    {
      displayArrowList(intermediate_grad_dist_pub, arrow_, 0.05, color, id);
    }
    else if ( !type.compare("smoo") )
    {
      displayArrowList(intermediate_grad_smoo_pub, arrow_, 0.05, color, id);
    }
    else if ( !type.compare("feas") )
    {
      displayArrowList(intermediate_grad_feas_pub, arrow_, 0.05, color, id);
    }
    else if ( !type.compare("swarm") )
    {
      displayArrowList(intermediate_grad_swarm_pub, arrow_, 0.02, color, id);
    }
    
  }
void PlanningVisualization::displayCorridorBBoxes(
    const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& bboxes,
    double alpha,
    int base_id,
    Eigen::Vector4d color)
{
   if (!corridor_bbox_pub_) return;
   if (corridor_bbox_pub_.getNumSubscribers() == 0) return;
  
   // 1. 先扫描合法边界框的数量
   int valid_cnt = 0;
   for (const auto& bb : bboxes) {
       const Eigen::Vector3d& bmin = bb.first;
       const Eigen::Vector3d& bmax = bb.second;
       Eigen::Vector3d c = 0.5 * (bmin + bmax);
       Eigen::Vector3d s = (bmax - bmin).cwiseMax(Eigen::Vector3d(0.01, 0.01, 0.01));
       if (c.allFinite() && s.allFinite()) {
           valid_cnt++;
       }
   }

   if (valid_cnt == 0) {
      //  ROS_WARN("[PlanningVisualization] no valid corridor bbox, skip publish and keep previous markers");
       return;  // 无合法边界框，不清除原有标记
   }

   visualization_msgs::MarkerArray ma;
  
   // 2. 至少有一个合法边界框，先清除旧的标记
   visualization_msgs::Marker clear;
   clear.header.frame_id = "world";
   clear.header.stamp = ros::Time::now();
   clear.ns = "corridor_bbox";
   clear.id = 0;
   clear.action = visualization_msgs::Marker::DELETEALL;
   ma.markers.push_back(clear);
  
   int id = base_id + 1;
  
   // 3. 再次遍历，添加所有边界框标记（内部有额外的合法性检查）
   for (const auto& bb : bboxes)
   {
     const Eigen::Vector3d& bmin = bb.first;
     const Eigen::Vector3d& bmax = bb.second;
    
     visualization_msgs::Marker mk;
     mk.header.frame_id = "world";
     mk.header.stamp = ros::Time::now();
     mk.ns = "corridor_bbox";
     mk.id = id++;
     mk.type = visualization_msgs::Marker::CUBE;
     mk.action = visualization_msgs::Marker::ADD;
    
     mk.pose.orientation.w = 1.0;
    
     Eigen::Vector3d c = 0.5 * (bmin + bmax);
     Eigen::Vector3d s = (bmax - bmin).cwiseMax(Eigen::Vector3d(0.01, 0.01, 0.01));
      
     ROS_WARN("[PlanningVisualization] bbox marker: "
              "bmin=[%f, %f, %f], bmax=[%f, %f, %f], "
              "center=[%f, %f, %f], scale=[%f, %f, %f]",
              bmin.x(), bmin.y(), bmin.z(),
              bmax.x(), bmax.y(), bmax.z(),
              c.x(), c.y(), c.z(),
              s.x(), s.y(), s.z());

     mk.pose.position.x = c.x();
     mk.pose.position.y = c.y();
     mk.pose.position.z = c.z();
    
     mk.scale.x = s.x();
     mk.scale.y = s.y();
     mk.scale.z = s.z();
    
     // 位置有效性检查
     if (!std::isfinite(mk.pose.position.x) ||
         !std::isfinite(mk.pose.position.y) ||
         !std::isfinite(mk.pose.position.z)) 
     {
         ROS_ERROR("[PlanningVisualization] Invalid marker position: [%f, %f, %f]",
                   mk.pose.position.x, mk.pose.position.y, mk.pose.position.z);
         continue;  // 跳过当前无效边界框
     }

     // 尺寸有效性检查
     if (!std::isfinite(mk.scale.x) ||
         !std::isfinite(mk.scale.y) ||
         !std::isfinite(mk.scale.z)) 
     {
         ROS_ERROR("[PlanningVisualization] Invalid marker scale: [%f, %f, %f]",
                   mk.scale.x, mk.scale.y, mk.scale.z);
         continue;
     }

     // 设置颜色（绿色半透明）
     mk.color.r = color(0);
     mk.color.g = color(1);
     mk.color.b = color(2);
     mk.color.a = (color(3) > 1e-5) ? color(3) : alpha;
    
     ma.markers.push_back(mk);
   }

   // 4. 发布标记数组
   corridor_bbox_pub_.publish(ma);
}

void PlanningVisualization::displayMinvoControlPoints(
    const std::vector<Eigen::Matrix<double, 3, 6>> &minvo_ctrl_pts,
    double scale,
    int base_id)
{
  if (minvo_ctrl_pts_pub_.getNumSubscribers() == 0) return;

  visualization_msgs::Marker mk;
  mk.header.frame_id = "world";
  mk.header.stamp = ros::Time::now();
  mk.ns = "minvo_ctrl_pts";
  mk.id = base_id;
  mk.type = visualization_msgs::Marker::SPHERE_LIST;
  mk.action = visualization_msgs::Marker::ADD;

  mk.pose.orientation.w = 1.0;
  mk.scale.x = scale;
  mk.scale.y = scale;
  mk.scale.z = scale;

  mk.color.r = 1.0;
  mk.color.g = 1.0;
  mk.color.b = 0.0;
  mk.color.a = 1.0;

  geometry_msgs::Point pt;
  for (size_t i = 0; i < minvo_ctrl_pts.size(); ++i)
  {
    for (int k = 0; k < 6; ++k)
    {
      const Eigen::Vector3d p = minvo_ctrl_pts[i].col(k);
      if (!p.allFinite()) continue;

      pt.x = p.x();
      pt.y = p.y();
      pt.z = p.z();
      mk.points.push_back(pt);
    }
  }

  minvo_ctrl_pts_pub_.publish(mk);
}

void ego_planner::PlanningVisualization::displayMinvoHullEdges(
    const std::vector<Eigen::Matrix<double, 3, 6>>& minvo_ctrl_pts,
    double line_width,
    Eigen::Vector4d color,
    int base_id)
{
  visualization_msgs::Marker mk;
  mk.header.frame_id = "world";
  mk.header.stamp = ros::Time::now();
  mk.ns = "minvo_hull_edges";
  mk.id = base_id;
  mk.type = visualization_msgs::Marker::LINE_LIST;
  mk.action = visualization_msgs::Marker::ADD;

  mk.pose.orientation.w = 1.0;
  mk.scale.x = line_width;

  mk.color.r = color(0);
  mk.color.g = color(1);
  mk.color.b = color(2);
  mk.color.a = color(3);

  mk.lifetime = ros::Duration(0.0);

  // 先定义一个“骨架边集”
  // 每个 pair 表示连接哪两个控制点
  static const std::vector<std::pair<int, int>> edges = {
      {0, 1}, {1, 2}, {2, 3}, {3, 4}, {4, 5},
      {0, 2}, {1, 3}, {2, 4}, {3, 5},
      {0, 3}, {1, 4}, {2, 5}
  };

  for (size_t i = 0; i < minvo_ctrl_pts.size(); ++i)
  {
    const auto& P = minvo_ctrl_pts[i];

    for (const auto& e : edges)
    {
      int a = e.first;
      int b = e.second;

      geometry_msgs::Point p1, p2;
      p1.x = P(0, a);
      p1.y = P(1, a);
      p1.z = P(2, a);

      p2.x = P(0, b);
      p2.y = P(1, b);
      p2.z = P(2, b);

      mk.points.push_back(p1);
      mk.points.push_back(p2);
    }
  }

  minvo_hull_pub_.publish(mk);
}

void PlanningVisualization::displayMinvoHullMeshes(
    const std::vector<std::vector<Eigen::Vector3d>>& hull_triangles,
    Eigen::Vector4d color,
    int base_id)
{
  int id = base_id;

  for (size_t i = 0; i < hull_triangles.size(); ++i)
  {
    visualization_msgs::Marker mk;
    mk.header.frame_id = "world";
    mk.header.stamp = ros::Time::now();
    mk.ns = "minvo_hull_mesh";
    mk.id = id++;
    mk.type = visualization_msgs::Marker::TRIANGLE_LIST;
    mk.action = visualization_msgs::Marker::ADD;
    mk.pose.orientation.w = 1.0;
    mk.scale.x = 1.0;
    mk.scale.y = 1.0;
    mk.scale.z = 1.0;
    mk.color.r = color(0);
    mk.color.g = color(1);
    mk.color.b = color(2);
    mk.color.a = color(3);

    const auto& tris = hull_triangles[i];
    for (const auto& p : tris)
    {
      geometry_msgs::Point pt;
      pt.x = p.x();
      pt.y = p.y();
      pt.z = p.z();
      mk.points.push_back(pt);
    }

    minvo_hull_mesh_pub_.publish(mk);
  }
}

  // PlanningVisualization::
} // namespace ego_planner