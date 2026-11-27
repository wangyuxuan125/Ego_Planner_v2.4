#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

namespace minvo
{

// ===== Configuration =====
constexpr int kOrder = 5;          // polynomial order
constexpr int kBasis = kOrder + 1; // number of basis functions = 6

using Mat66 = Eigen::Matrix<double, kBasis, kBasis>;
using Vec6  = Eigen::Matrix<double, kBasis, 1>;
using Mat36 = Eigen::Matrix<double, 3, kBasis>;

// ===== Basis utilities =====

/// Descending power vector for s in [0,1]:
/// T(s) = [s^5, s^4, s^3, s^2, s, 1]^T
inline Vec6 powerVecDesc(double s)
{
  Vec6 T;
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double s4 = s3 * s;
  const double s5 = s4 * s;
  T << s5, s4, s3, s2, s, 1.0;
  return T;
}

/// Descending power vector for t in [0,T]:
/// T(t) = [t^5, t^4, t^3, t^2, t, 1]^T
inline Vec6 powerVecDescTime(double t)
{
  Vec6 T;
  const double t2 = t * t;
  const double t3 = t2 * t;
  const double t4 = t3 * t;
  const double t5 = t4 * t;
  T << t5, t4, t3, t2, t, 1.0;
  return T;
}

// ===== MINVO matrices (provided by you) =====

/// MINVO A matrix on s in [0,1] with descending power basis:
/// phi(s) = A01 * T(s),  sum(phi)=1, phi>=0
const Mat66 &A01();

/// Inverse of A01 (cached). Used for coefficient->control points conversion
const Mat66 &A01Inv();

// ===== Evaluate MINVO basis =====

/// Evaluate MINVO basis functions at s in [0,1]
inline Vec6 phi(double s)
{
  return A01() * powerVecDesc(s);
}

// ===== Conversion: polynomial coefficients <-> MINVO control points =====
//
// Your trajectory piece uses local time t in [0, T_piece] and coefficients in
// descending-power form:
//
// p(t) = C_tau_desc * [t^5,t^4,t^3,t^2,t,1]^T
// where C_tau_desc is 3x6 and column j corresponds to t^(5-j).
//
// We want MINVO control points P (3x6) such that, with normalized s=t/T:
// p(s) = P * phi(s)  and phi(s)=A01*T(s)
//
// Steps:
// 1) Convert coefficients from variable t to s=t/T:
//    C_s_desc.col(j) = C_tau_desc.col(j) * T^(5-j)
// 2) Convert to MINVO control points:
//    C_s_desc = P * A01  =>  P = C_s_desc * inv(A01)

/// Scale descending-power coefficients from local time t in [0,T] to normalized s in [0,1].
/// Input:  C_tau_desc (3x6) for p(t)
/// Output: C_s_desc   (3x6) for p(s), s=t/T
inline Mat36 scaleCoeffDescTauToCoeffDescS(const Mat36 &C_tau_desc, double T)
{
  if (T <= 0.0)
    throw std::runtime_error("minvo::scaleCoeffDescTauToCoeffDescS: T must be > 0");

  Mat36 C_s_desc = C_tau_desc;
  // col(0)*=T^5, col(1)*=T^4, ..., col(5)*=T^0
//   double Tp = 1.0;
  // build from T^0 upwards then assign reversed to avoid pow in a loop
  // Tpows[k] = T^k
  double Tpows[kBasis];
  Tpows[0] = 1.0;
  for (int k = 1; k < kBasis; ++k)
    Tpows[k] = Tpows[k - 1] * T;

  for (int j = 0; j < kBasis; ++j)
  {
    const int power = kOrder - j;      // 5-j
    C_s_desc.col(j) *= Tpows[power];   // T^(5-j)
  }
  return C_s_desc;
}

/// Convert descending-power coeffs on s∈[0,1] to MINVO control points.
/// C_s_desc = P*A01  =>  P = C_s_desc * inv(A01)
inline Mat36 powerCoeffDescToMinvoCtrlPts(const Mat36 &C_s_desc)
{
  return C_s_desc * A01Inv();
}

/// Convenience: directly from coeffs on t∈[0,T] to MINVO control points.
inline Mat36 powerCoeffDescTauToMinvoCtrlPts(const Mat36 &C_tau_desc, double T_piece)
{
  const Mat36 C_s_desc = scaleCoeffDescTauToCoeffDescS(C_tau_desc, T_piece);
  return powerCoeffDescToMinvoCtrlPts(C_s_desc);
}

/// (Optional) Convert MINVO control points back to descending-power coeffs on s∈[0,1]:
/// C_s_desc = P * A01
inline Mat36 minvoCtrlPtsToPowerCoeffDescS(const Mat36 &P)
{
  return P * A01();
}

// ===== Optional: quick checks =====

/// Check partition of unity for a given s (debug use)
inline double sumPhi(double s)
{
  return phi(s).sum();
}

} // namespace minvo
