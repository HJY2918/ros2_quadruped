#ifndef MATRIX_UTILS_HPP
#define MATRIX_UTILS_HPP

#include <eigen3/Eigen/Eigen>
#include <quad_utils/mathtools/math_types.hpp>

namespace math {

/**
 * @brief Compute the Kronecker product. A composite array made of blocks of the
 second array scaled by the first
 * @param[in] m1 first matrix
 * @param[in] m2 second matrix
 * @return A result of the Kronecker product
 */
Eigen::MatrixXd kron(const Eigen::MatrixXd &m1, const Eigen::MatrixXd &m2);

/**
 * @brief Create a block diagonal matrix from provided matrices 2 input version
 * @param m1 first matrix
 * @param m2 second matrix
 * @return Created a block diagonal matrix
 */
Eigen::MatrixXd block_diag(const Eigen::MatrixXd &m1, const Eigen::MatrixXd &m2);

/**
 * @brief Create a block diagonal matrix from provided matrices 3 input version
 * @param[in] m1 first matrix
 * @param[in] m2 second matrix
 * @param[in] m3 third matrix
 * @return Created a block diagonal matrix
 */
Eigen::MatrixXd block_diag(const Eigen::MatrixXd &m1, const Eigen::MatrixXd &m2,
                           const Eigen::MatrixXd &m3);

/**
 * @brief  Gives a new shape to an array without changing its data.
 * @param[in] x input matrix
 * @param[in] r the number of row elements
 * @param[in] c the number of column elements
 * @return The new shape matrix
 */
Eigen::MatrixXd reshape(Eigen::MatrixXd x, uint32_t r, uint32_t c);


inline RotMat<double> quadToRotMat(const Vec4<double> &q)
{
  double e0 = q(0); // w
  double e1 = q(1); // x
  double e2 = q(2); // y
  double e3 = q(3); // z

  RotMat<double> R;
  R << 1 - 2 * (e2 * e2 + e3 * e3), 2 * (e1 * e2 - e0 * e3),
          2 * (e1 * e3 + e0 * e2), 2 * (e1 * e2 + e0 * e3),
          1 - 2 * (e1 * e1 + e3 * e3), 2 * (e2 * e3 - e0 * e1),
          2 * (e1 * e3 - e0 * e2), 2 * (e2 * e3 + e0 * e1),
          1 - 2 * (e1 * e1 + e2 * e2);
  return R;
}

inline Vec3<double> rotMatToRPY(const RotMat<double> &R) {
    Vec3<double> rpy;
    rpy(0) = atan2(R(2, 1), R(2, 2));
    rpy(1) = asin(-R(2, 0));
    rpy(2) = atan2(R(1, 0), R(0, 0));
    return rpy;
}

inline Mat3<double> skew(const Vec3<double> &v) {
    Mat3<double> m;
    m << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
    return m;
}

inline Vec3<double> rotMatToExp(const RotMat<double> &rm) {
    double cosValue = rm.trace() / 2.0 - 1 / 2.0;
    if (cosValue > 1.0f) {
        cosValue = 1.0f;
    } else if (cosValue < -1.0f) {
        cosValue = -1.0f;
    }

    const double angle = acos(cosValue);
    Vec3<double> exp;
    if (fabs(angle) < 1e-5) {
        exp = Vec3<double>(0, 0, 0);
    } else if (fabs(angle - M_PI) < 1e-5) {
        exp = angle * Vec3<double>(rm(0, 0) + 1, rm(0, 1), rm(0, 2)) /
              sqrt(2 * (1 + rm(0, 0)));
    } else {
        exp = angle / (2.0f * sin(angle)) *
              Vec3<double>(rm(2, 1) - rm(1, 2), rm(0, 2) - rm(2, 0), rm(1, 0) - rm(0, 1));
    }
    return exp;
}


inline Mat3<double> rpyToRotMat(const Vec3<double> &rpy) {
    // 绕 X 轴旋转（Roll）
    Mat3<double> R_x = Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX()).toRotationMatrix();
    // 绕 Y 轴旋转（Pitch）
    Mat3<double> R_y = Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()).toRotationMatrix();
    // 绕 Z 轴旋转（Yaw）
    Mat3<double> R_z = Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
    // 总的旋转矩阵
    Mat3<double> R = R_z * R_y * R_x;  // 按照 Z-Y-X 顺序组合旋转
    return R;
}

inline Eigen::Vector3d Log(const Eigen::Matrix3d &R) {
  Eigen::Vector3d v;
  double cosValue = (R.trace() - 1.0) / 2.0;
  // Clamp cosValue to avoid domain errors due to numerical issues
  cosValue = std::min(1.0, std::max(-1.0, cosValue));

  const double angle = acos(cosValue); // The angle of rotation
  if (fabs(angle) < 1e-6) {
    v.setZero();
  } else if (fabs(angle - M_PI) < 1e-6) { // pi附近的特殊情况，感觉有点问题
      v = angle * Vec3<double>(R(0, 0) + 1, R(0, 1), R(0, 2)) /
            sqrt(2 * (1 + R(0, 0)));
  } else {
      v = angle / (2.0 * sin(angle)) *
            Vec3<double>(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  }

  return v;
}


inline RotMat<double> Exp(const Vec3<double> &w) {
    double theta = w.norm();
    Mat3<double> w_hat = skew(w);
    if (theta < 1e-6) {
      return Eigen::Matrix3d::Identity();
    } else { 
      Eigen::Matrix3d R = Eigen::Matrix3d::Identity() + sin(theta) / theta * w_hat + (1 - cos(theta)) / (theta * theta) * w_hat * w_hat;
      return R;
    }
}

inline Mat3<double> rightJacobianofSO3(const Vec3<double> &w) {
  Mat3<double> w_hat = skew(w);
  double theta = w.norm();
  if (theta < 1e-6) {
    return Eigen::Matrix3d::Identity();
  } else {
    return Eigen::Matrix3d::Identity() - (1 - cos(theta)) / (pow(theta, 2)) * w_hat + (theta - sin(theta)) / (pow(theta, 3)) * w_hat * w_hat;
  }

}

} // namespace math

#endif // MATRIX_UTILS_HPP
