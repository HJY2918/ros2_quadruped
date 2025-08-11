#ifndef MATH_UTILS_HPP
#define MATH_UTILS_HPP

#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <eigen3/Eigen/Eigen>

namespace math_utils
{

/**
 * @brief Linearly interpolate data (a + t*(b-a)). DOES NOT CHECK FOR
 * EXTRAPOLATION.
 * @param[in] a
 * @param[in] b
 * @param[in] t
 * @return Double for interpolated value.
 */
inline double lerp(double a, double b, double t) { return (a + t * (b - a)); }

/**
 * @brief Wrap to [0,2*pi)
 * @param[in] val value to wrap
 * @return Wrapped value
 */
inline double wrapTo2Pi(double val) {
  return fmod(2 * M_PI + fmod(val, 2 * M_PI), 2 * M_PI);
}

/**
 * @brief Wrap to [-pi,pi)
 * @param[in] val value to wrap
 * @return Wrapped value
 */
inline double wrapToPi(double val) {
  return -M_PI + wrapTo2Pi(val + M_PI);
  // double new_val = fmod(val + M_PI, 2*M_PI);
  // while (new_val < 0) {
  //   new_val += 2*M_PI;
  // }
  // return new_val-M_PI;
}

/**
 * @brief Wrap data to [-pi,pi)
 * @param[in] data data to wrap
 * @return Wrapped data
 */
inline std::vector<double> wrapToPi(const std::vector<double> &data) {
  std::vector<double> data_wrapped = data;
  for (size_t i = 0; i < data.size(); i++) {
    data_wrapped[i] = wrapToPi(data[i]);
  }
  return data_wrapped;
}

/**
 * @brief Interpolate data from column vectors contained in a matrix (vector of
 * row vectors) provided an input vector and query point 
 * 从包含在矩阵（行向量的向量）中的列向量插入数据，提供输入向量和查询点
 * @param[in] input_vec Input vector
 * @param[in] output_mat Collection of row vectors such that each row
 * corresponds to exactly one element in the input vector
 * @param[in] input_val Query point
 * @return Vector of interpolated values
 */
std::vector<double> interpMat(
    const std::vector<double> &input_vec,
    const std::vector<std::vector<double>> &output_mat,
    const double query_point);

/**
 * @brief Interpolate data from column vectors contained in a matrix (vector of
 * row vectors) provided an input vector and query point
 * 从包含在矩阵（行向量的向量）中的列向量插入数据，提供输入向量和查询点
 * @param[in] input_vec Input vector
 * @param[in] output_mat Collection of row vectors such that each row
 * corresponds to exactly one element in the input vector
 * @param[in] input_val Query point
 * @return Vector of interpolated values
 */
Eigen::Vector3d interpVector3d(const std::vector<double> &input_vec,
                               const std::vector<Eigen::Vector3d> &output_mat,
                               const double query_point);

/**
 * @brief Interpolate data from Eigen::Vector3d contained in a matrix (vector of
 * row vectors) provided an input vector and query point
 * @param[in] input_vec Input vector
 * @param[in] output_mat Collection of row vectors such that each row
 * corresponds to exactly one element in the input vector
 * @param[in] input_val Query point
 * @return Vector of interpolated values
 */
std::vector<Eigen::Vector3d> interpMatVector3d(
    const std::vector<double> &input_vec,
    const std::vector<std::vector<Eigen::Vector3d>> &output_mat,
    const double query_point);

/**
 * @brief Obtain the correct int within a parameterized vector of ints
 * 在int的参数化向量中获得正确的int
 * @param[in] input_vec Input vector
 * @param[in] output_vec Output vector of ints
 * @param[in] input_val Query point
 * @return Correct output int corresponsing to the query point
 */
int interpInt(const std::vector<double> &input_vec,
              std::vector<int> &output_vec, const double query_point);

/**
 * @brief Filter a stl vector with a moving average window.
 * 用移动平均窗口过滤一个静态向量。
 * @param[in] data Input vector
 * @param[in] window_size the width of the moving window. If even, function will
 * add one to maintain symmetry
 * @return Vector of filtered values
 */
std::vector<double> movingAverageFilter(const std::vector<double> &data,
                                        int window_size);

/**
 * @brief Differentiate an input vector with the central difference method
 * @param[in] data Input vector
 * @param[in] dt The (constant) timestep between values in data.
 * @return Vector of differentiated signal
 */
std::vector<double> centralDiff(const std::vector<double> &data, double dt);

/**
 * @brief Wrap a given scalar to within PI of a given target by adding or
 * subtracting 2*PI
 * 通过添加或减去2*PI，将给定标量包装到给定目标的PI内
 * @tparam ScalarType
 * @param[in] val Value to be wrapped to val_target
 * @param[in] val_target Target to wrap towards
 */
template <typename ScalarType>
void wrapToTarget(ScalarType &val, const ScalarType &val_target = 0.0) {
  while (val_target - val > M_PI) {
    val += 2.0 * M_PI;
  }
  while (val_target - val < -M_PI) {
    val -= 2.0 * M_PI;
  }
}

/**
 * @brief Unwrap a phase variable by filtering out differences > pi
 * 
 * @param[in] vec Input vector containing a wrapped signal
 * @return Flag for if the vector was modified by unwrapping
 */
template <typename VecType>
bool unwrapVector(VecType &vec) {
  bool modified = false;
  for (int i = 1; i < vec.size(); i++) {
    double diff = vec[i] - vec[i - 1];
    if (diff > M_PI) {
      modified = true;
      for (int j = i; j < vec.size(); j++) {
        vec[j] = vec[j] - 2 * M_PI;
      }
    } else if (diff < -M_PI) {
      modified = true;
      for (int j = i; j < vec.size(); j++) {
        vec[j] = vec[j] + 2 * M_PI;
      }
    }
  }
  return modified;
}

/**
 * @brief Unwrap a phase variable by filtering out differences > pi
 * 通过过滤掉差> pi来展开相位变量
 * @param[in] vec Input vector containing a wrapped signal
 * @return Vector of unwrapped signal
 */
template <typename VecType>
VecType getUnwrappedVector(const VecType &vec) {
  VecType vec_unwrapped = vec;
  unwrapVector(vec_unwrapped);
  return vec_unwrapped;
}

/**
 * @brief Selective damping least square matrix inverse
 * 选择性阻尼最小二乘矩阵逆
 * @param[in] jacobian Input matrix
 * @return Pseudo-inverse of the input matrix
 */
Eigen::MatrixXd sdlsInv(const Eigen::MatrixXd &jacobian);

}


#endif // MATH_UTILS_HPP