#include <gtest/gtest.h>

#include <chrono>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

#define USE_ROS2
#define USE_PCL
#include "common_utils/common_utils.hpp"

int common_utils_odr_helper();

TEST(CommonUtilsTest, OdrMultipleTranslationUnits) {
  EXPECT_EQ(common_utils_odr_helper(), 123);
}

TEST(EigenUtilsTest, SetVectorXAndApproxEq) {
  std::vector<double> v = {1.0, 2.0, 3.0};
  Eigen::VectorXd ev1   = common_utils::set_vectorx(v);
  Eigen::VectorXd ev2   = common_utils::set_vectorx(std::vector<double>{1.0, 2.0, 3.0});
  Eigen::VectorXd ev3(2);
  ev3 << 1.0, 2.0;

  ASSERT_EQ(ev1.size(), 3);
  EXPECT_TRUE(common_utils::approx_eq(ev1, ev2));
  EXPECT_FALSE(common_utils::approx_eq(ev1, ev3));
}

TEST(MathUtilsTest, EdgeCases) {
  std::vector<double> empty_vec;
  EXPECT_DOUBLE_EQ(common_utils::get_average(empty_vec), 0.0);
  EXPECT_DOUBLE_EQ(common_utils::get_average(std::vector<double>{2.0, 4.0, 6.0}), 4.0);

  EXPECT_DOUBLE_EQ(common_utils::transform_range(5.0, 2.0, 2.0, 10.0, 20.0), 10.0);
  EXPECT_DOUBLE_EQ(common_utils::transform_range(5.0, 0.0, 10.0, 0.0, 100.0), 50.0);

  EXPECT_NEAR(common_utils::normalize_angle(3.0 * common_utils::PI), -common_utils::PI, 1e-9);
  EXPECT_NEAR(common_utils::normalize_angle(-common_utils::HALF_PI), -common_utils::HALF_PI, 1e-9);
}

TEST(StringUtilsTest, FormatSplitToString) {
  EXPECT_EQ(common_utils::format("plain text"), "plain text");
  EXPECT_EQ(common_utils::format("%s=%d", "x", 42), "x=42");

  auto parts = common_utils::split("/a/b/c/", "/");
  ASSERT_EQ(parts.size(), 3u);
  EXPECT_EQ(parts[0], "a");
  EXPECT_EQ(parts[1], "b");
  EXPECT_EQ(parts[2], "c");

  auto multi = common_utils::split("foo::bar::baz", "::");
  ASSERT_EQ(multi.size(), 3u);
  EXPECT_EQ(multi[1], "bar");

  EXPECT_EQ(common_utils::to_string(std::vector<int>{}), "[]");
  EXPECT_EQ(common_utils::to_string(std::vector<int>{1, 2, 3}), "[1, 2, 3]");
}

TEST(UnitUtilsTest, NoNamespaceCollisionAndCast) {
  using namespace common_utils;
  EXPECT_NEAR((unit_cast<unit::si::m, unit::si::base>(1000.0)), 1.0, 1e-9);
  EXPECT_NEAR((unit_cast<unit::time::m, unit::time::s>(1.0)), 60.0, 1e-9);
  EXPECT_NEAR((unit_cast<unit::angle::deg, unit::angle::rad>(180.0)), constants::PI, 1e-9);
  EXPECT_NEAR((unit_cast<unit::angle::rad, unit::angle::deg>(constants::HALF_PI)), 90.0, 1e-9);
}

TEST(TimerTest, CyclicAndPeriodUnits) {
  ext::Timerd timer;
  std::this_thread::sleep_for(std::chrono::milliseconds(25));
  EXPECT_TRUE(timer.cyclic<common_utils::unit::time::ms>(15.0));
  EXPECT_FALSE(timer.cyclic<common_utils::unit::time::ms>(500.0));

  timer.reset();
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
  double p_ms = timer.period<common_utils::unit::time::ms>();
  EXPECT_GE(p_ms, 10.0);
  EXPECT_LT(p_ms, 500.0);
}

TEST(GridMapTest, NonSquareContainResizeAndRosConversion) {
  ext::GridMap map;
  map.resize(10, 5);
  EXPECT_EQ(map.col(), 10u);
  EXPECT_EQ(map.row(), 5u);
  EXPECT_TRUE(map.is_contain(Eigen::Vector2d(9.0, 4.0)));
  EXPECT_FALSE(map.is_contain(Eigen::Vector2d(10.0, 4.0)));
  EXPECT_FALSE(map.is_contain(Eigen::Vector2d(4.0, 5.0)));

  map.set(Eigen::Vector2d(3.0, 2.0), 100);
  EXPECT_TRUE(map.is_wall(3, 2));
  EXPECT_FALSE(map.is_wall(2, 3));

  map.info.resolution = 0.5;
  map.info.origin     = Eigen::Vector3d(1.0, 2.0, 0.7);
  std_msgs::msg::Header header;
  header.frame_id = "map";
  auto msg        = ros2_utils::make_nav_gridmap(header, map);
  auto roundtrip  = ros2_utils::make_gridmap(msg);
  EXPECT_NEAR(roundtrip.info.origin.x(), 1.0, 1e-6);
  EXPECT_NEAR(roundtrip.info.origin.y(), 2.0, 1e-6);
  EXPECT_NEAR(roundtrip.info.origin.z(), 0.7, 1e-6);
}

TEST(LoggerTest, CopyAssignAndStream) {
  ext::Logger log1;
  log1.set_name("node1");
  log1.set_log_level(ext::LogLevel::WARN);

  ext::Logger log2;
  log2 = log1;
  EXPECT_EQ(log2.get_log_level(), ext::LogLevel::WARN);
  EXPECT_EQ(log2.get_name(), "[node1]");

  std::ostringstream oss;
  oss << log2;
  EXPECT_EQ(oss.str(), "Log Level:WARN");
}

TEST(PathTest, EmptyLerpNearestAndRosFloatPath) {
  ext::Pathd empty_path;
  EXPECT_EQ(empty_path.length(), -1.0);
  EXPECT_TRUE(empty_path.lerp(1.0).isApprox(Eigen::Vector3d::Zero()));
  EXPECT_EQ(empty_path.get_nearest_point_index(Eigen::Vector2d(0.0, 0.0)), 0u);

  ext::Pathd path;
  path.points.emplace_back(0.0, 0.0, 0.0);
  path.points.emplace_back(2.0, 0.0, 1.0);
  auto mid = path.lerp(1.0);
  EXPECT_NEAR(mid.x(), 1.0, 1e-9);
  EXPECT_NEAR(mid.y(), 0.0, 1e-9);
  EXPECT_NEAR(mid.z(), 0.5, 1e-9);

  nav_msgs::msg::Path nav_path = ros2_utils::make_nav_path(std_msgs::msg::Header(), path);
  ext::Pathf path_f            = ros2_utils::make_path<float>(nav_path);
  ASSERT_EQ(path_f.points.size(), 2u);
  EXPECT_NEAR(path_f.points[1].x(), 2.0f, 1e-5f);
  EXPECT_NEAR(path_f.points[1].z(), 1.0f, 1e-5f);
}

TEST(QueueTest, CopyMoveEqualityAndLimit) {
  ext::queue<int> q(3);
  q.pop(); // Safe on empty
  EXPECT_FALSE(q.push_limit(1));
  EXPECT_FALSE(q.push_limit(2));
  EXPECT_FALSE(q.push_limit(3));
  EXPECT_TRUE(q.push_limit(4));
  ASSERT_EQ(q.size(), 3u);
  EXPECT_EQ(q.front(), 2);
  EXPECT_EQ(q.back(), 4);

  ext::queue<int> q_copy(q);
  EXPECT_TRUE(q == q_copy);

  ext::queue<int> q_diff(3);
  q_diff.push_limit(9);
  q_diff.push_limit(9);
  q_diff.push_limit(9);
  EXPECT_FALSE(q == q_diff);
  EXPECT_TRUE(q != q_diff);
}

TEST(PclUtilsTest, ExtractCloudNegativeAndPassthroughValidation) {
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.push_back(pcl::PointXYZ(1.0f, 2.0f, 3.0f));
  cloud.push_back(pcl::PointXYZ(4.0f, 5.0f, 6.0f));

  pcl::PointIndices::Ptr empty_inliers(new pcl::PointIndices);
  auto pos = pcl_utils::extract_cloud(cloud, empty_inliers, false);
  auto neg = pcl_utils::extract_cloud(cloud, empty_inliers, true);
  EXPECT_EQ(pos.size(), 0u);
  EXPECT_EQ(neg.size(), 2u);

  EXPECT_THROW(pcl_utils::passthrough_filter("x", "y", cloud, std::vector<double>{0.0, 1.0}), std::invalid_argument);
}

TEST(Ros2UtilsTest, MarkersStopAndQuaternionRoundtrip) {
  auto tw = ros2_utils::stop();
  EXPECT_DOUBLE_EQ(tw.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(tw.angular.z, 0.0);

  auto q     = ros2_utils::EulerToQuaternion(0.1, 0.2, 0.3);
  auto euler = ros2_utils::QuaternionToEuler(q);
  EXPECT_NEAR(euler.x, 0.1, 1e-6);
  EXPECT_NEAR(euler.y, 0.2, 1e-6);
  EXPECT_NEAR(euler.z, 0.3, 1e-6);

  auto color  = ros2_utils::make_color(1.0, 0.0, 0.0, 1.0);
  auto header = std_msgs::msg::Header();
  auto m1     = ros2_utils::make_point_marker(header, ros2_utils::make_geometry_point(1.0, 2.0, 3.0), 1, color);
  auto m2     = ros2_utils::make_point_maker(header, ros2_utils::make_geometry_point(1.0, 2.0, 3.0), 1, color);
  EXPECT_EQ(m1.id, m2.id);
  EXPECT_DOUBLE_EQ(m1.pose.position.x, 1.0);
}
