#define USE_ROS2
#define USE_PCL
#include "common_utils/common_utils.hpp"

int common_utils_odr_helper() {
  auto tw = ros2_utils::stop();
  (void)tw;
  auto level = ext::get_log_level("INFO");
  (void)level;
  return 123;
}
