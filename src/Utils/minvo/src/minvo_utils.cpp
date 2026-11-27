#include "minvo/minvo_utils.hpp"
#include <ros/ros.h>
namespace minvo
{

const Mat66 &A01()
{
  static const Mat66 A =
      (Mat66() <<
       -79.5837097913806,   195.526821013038,  -166.603631137505,   56.8683988246712,  -6.46503649660679,     0.260474708371243,
        26.3654407673715,  -70.8914903708776,   66.5558793572502,  -25.3725569949548,   3.35277406455404,   0.00968089606969824,
        22.4147585486446,  -54.7808722722145,   48.3134273220385,  -17.8480845537943,   2.22641882548886,    0.0550089943983305,
        47.4689633589822,  -117.644883200914,   101.228690533556,   -35.116442694724,     4.327740260416,     0.024467823255367,
       -14.0975848432438,   42.1043390385591,  -43.4326955886502,   17.8189602621191,  -2.36555761860098,     0.242624872326409,
       -2.56786804037398,   5.68608579240922,  -6.06167048669021,   3.64972515668286,  -1.07633903525113,     0.407742705578953
      ).finished();
  static bool printed = false;
  if(!printed){
    ROS_WARN("[MINVO] A01Inv() is being used.");
    printed = true;
  }
  return A;
}

const Mat66 &A01Inv()
{
  // 注意：这是运行时初始化一次的静态量；如果你追求极致性能，也可以离线算好 inv(A) 直接写常量
  static const Mat66 invA = A01().inverse();
  return invA;
}

inline Eigen::Matrix<double, 3, 6> pieceCoeffDescToMinvoCtrlPts(
    const Eigen::Matrix<double, 3, 6>& C_desc, double T)
{
  return powerCoeffDescTauToMinvoCtrlPts(C_desc, T);  // 你已有就直接调用
}
} // namespace minvo
