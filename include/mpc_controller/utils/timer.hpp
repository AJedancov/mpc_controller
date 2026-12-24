#include "rclcpp/rclcpp.hpp"
#include <chrono>

#ifndef TIMER_HPP_
#define TIMER_HPP_

/**
 * @brief Scoped RAII timer that logs elapsed wall time via rclcpp.
 * 
 * Starts timing on construction and records the elapsed time on destruction 
 * (i.e., when the enclosing scope ends).
 * 
 * Usage:
 * ```
 * #include "mpc_controller/utils/timer.hpp"
 * void foo() {
 *     Timer timer();
 *     tested_function();
 * }   // elapsed time is logged here
 * ```
 */
class Timer{
public:
  Timer(const std::string & logger_name = "Timer"): 
    logger_(rclcpp::get_logger(logger_name)),
    start_timepoint_(std::chrono::high_resolution_clock::now())
  {}

  ~Timer(){
    auto end_timepoint = std::chrono::high_resolution_clock::now();
    auto start = std::chrono::time_point_cast<std::chrono::microseconds>(start_timepoint_).time_since_epoch().count();
    auto end = std::chrono::time_point_cast<std::chrono::microseconds>(end_timepoint).time_since_epoch().count();

    auto duration_us = end - start;
    auto duration_ms = duration_us * 0.001;

    RCLCPP_INFO_STREAM(logger_, duration_us << " us / "  << duration_ms << " ms");
  }

private:
  rclcpp::Logger logger_;
  std::chrono::time_point<std::chrono::high_resolution_clock> start_timepoint_;
};

#endif // TIMER_HPP_
