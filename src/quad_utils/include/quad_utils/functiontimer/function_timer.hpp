#ifndef FUNCTION_TIMER_HPP
#define FUNCTION_TIMER_HPP

#include <chrono>
#include <iostream>


namespace quad_utils
{
/// 这个 FunctionTimer 类是一个轻量级的 函数执行时间计时器，
/// 用于 测量函数执行的时间并报告该时间。
/// 它通过 std::chrono 提供的时间工具来计算代码段的执行时间，并允许用户以不同的方式输出结果。
// 成员函数说明：
// 构造函数 FunctionTimer(const char* function_name)：
// 构造函数接受一个函数名称（function_name），并记录函数开始的时间（调用时开始计时）。function_name_ 用于在报告时输出当前函数的名称。

// reportSilent()：
// 计算并返回从构造函数开始到当前时间点的 时间间隔，但 不输出到终端。
// 返回值是一个 double 类型的时间，单位是秒（s）。

// reportStatistics()：
// 计算并打印从构造函数到当前时间的 时间间隔，并将结果输出到终端。
// 输出格式：Time spent in <function_name> = <time> seconds

// reportStatistics(int n)：
// 计算 多次执行的平均时间。传入的 n 是函数执行的次数，它会将总时间除以 n，并输出平均时间。
// 输出格式：Average time spent in <function_name> = <average_time> seconds

// reportAndRestart()：
// 计算并打印执行时间（调用 reportStatistics()），然后 重置计时器，重新开始计时。

//! A lightweight class for measuring and reporting the duration of functions
//! calls
/*!
  FunctionTimer keeps track of the amount of time elapsed between start and stop
  calls, and reporting this along with the name of the function. For some reason
  the logic in this class takes about 1e-7 s to run so timing functions faster
  than that will yield inaccurate solutions compared to standard steady clock
  methods. For functions that take longer than 1e-6 s it should work.
*/
class FunctionTimer {
 public:
  /**
   * @brief Constructor for FunctionTimer Class
   * @return Constructed object of type FunctionTimer
   */
  FunctionTimer(const char* function_name) {
    function_name_ = const_cast<char*>(function_name);
    start_time_ = std::chrono::steady_clock::now();
  }

  /**
   * @brief Report the statistics without printing to the terminal
   * @return Time in seconds
   */
  double reportSilent() {
    stop_time_ = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed =
        std::chrono::duration_cast<std::chrono::duration<double>>(stop_time_ -
                                                                  start_time_);
    double current_time = elapsed.count();
    return current_time;
  }

  /**
   * @brief Report the statistics to the terminal
   */
  double reportStatistics() {
    double current_time = reportSilent();
    printf("Time spent in %s = %.2es\n", function_name_, current_time);
    return current_time;
  }

  /**
   * @brief Report the averaged statistics to the terminal over a given number
   * of iterations
   * @param[in] n Number of iterations executed during elapsed time (used for
   * averaging)
   */
  double reportStatistics(int n) {
    double avg_time = reportSilent() / n;
    printf("Average time spent in %s = %.2es\n", function_name_, avg_time);
    return avg_time;
  }

  /**
   * @brief Report the statistics to the terminal and restart the clock
   */
  void reportAndRestart() {
    reportStatistics();
    start_time_ = std::chrono::steady_clock::now();
  }

 private:
  /// The time at the start of the function call
  std::chrono::time_point<std::chrono::steady_clock> start_time_;

  /// The time at the which the report is queried
  std::chrono::time_point<std::chrono::steady_clock> stop_time_;

  /// Name of the function being timed
  char* function_name_;
};

}


#endif // FUNCTION_TIMER_HPP