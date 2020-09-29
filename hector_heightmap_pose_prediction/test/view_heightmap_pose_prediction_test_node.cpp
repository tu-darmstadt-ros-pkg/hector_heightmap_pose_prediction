/*
 * Copyright (C) 2019  Stefan Fabian
 *
 * This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "pose_estimation_scenarios.h"

#include <hector_heightmap_pose_prediction/heightmap_pose_predictor.h>
#include <hector_math_ros/message_conversions/geometry_msgs.hpp>
#include <map_bag/math/index.hpp>
#include <map_bag_ros/map_bag_publisher.hpp>
#include <map_bag_ros/message_conversions/point_cloud.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <fstream>
#include <thread>

using ScalarType = float;
using namespace hector_heightmap_pose_prediction;
using hector_math::poseToTransformMsg;

template<typename Scalar>
void dumpSettings( const HeightmapPosePredictorSettings<Scalar> &settings, Scalar resolution,
                   const std::string &path, const rclcpp::Logger &logger )
{
  std::ofstream output( path, std::ios_base::out );
  if ( !output.is_open() ) {
    RCLCPP_ERROR( logger, "Couldn't open file to dump settings!" );
    return;
  }
  output << "# Resolution" << std::endl << resolution << std::endl;
  output << "# Contact threshold" << std::endl << settings.contact_threshold << std::endl;
  output << "# Rotation contact threshold" << std::endl
         << settings.rotation_contact_threshold << std::endl;
  output.flush();
  output.close();
}

template<typename Derived>
void dumpEigenDenseBase( const Eigen::DenseBase<Derived> &heightmap, const std::string &path,
                         const rclcpp::Logger &logger )
{
  std::ofstream output( path, std::ios_base::out );
  if ( !output.is_open() ) {
    RCLCPP_ERROR( logger, "Couldn't open file to dump heightmap!" );
    return;
  }
  for ( Eigen::Index x = 0; x < heightmap.rows(); ++x ) {
    for ( Eigen::Index y = 0; y < heightmap.cols(); ++y ) {
      output << heightmap( x, y );
      if ( y != heightmap.cols() - 1 )
        output << ",";
    }
    if ( x != heightmap.rows() - 1 )
      output << std::endl;
  }
  output.flush();
  output.close();
}

template<typename Derived>
void dumpEigenVector( const std::vector<Derived, Eigen::aligned_allocator<Derived>> &vector,
                      const std::string &path, const rclcpp::Logger &logger )
{
  std::ofstream output( path, std::ios_base::out );
  if ( !output.is_open() ) {
    RCLCPP_ERROR( logger, "Couldn't open file to dump heightmap!" );
    return;
  }
  for ( auto &vec : vector ) {
    for ( Eigen::Index x = 0; x < vec.rows(); ++x ) {
      output << vec( x );
      if ( x != vec.rows() - 1 )
        output << ",";
    }
    output << std::endl;
  }
  output.flush();
  output.close();
}

//! Converts the finite cells of a heightmap to points at cell centers, shifted by offset.
inline map_bag::PointCloud heightmapToPointCloud( const map_bag::HeightmapRef &heightmap,
                                                  const Eigen::Vector3f &offset,
                                                  const std::string &frame )
{
  const auto elevation = heightmap.elevation();
  map_bag::PointCloud cloud;
  cloud.header.frame = frame;
  cloud.header.stamp = std::chrono::system_clock::now();
  cloud.xyz.resize( 3, elevation.size() );
  Eigen::Index count = 0;
  for ( Eigen::Index y = 0; y < elevation.cols(); ++y ) {
    for ( Eigen::Index x = 0; x < elevation.rows(); ++x ) {
      if ( !std::isfinite( elevation( x, y ) ) )
        continue;
      const Eigen::Vector2f xy =
          map_bag::math::indexToCoordinate( heightmap.origin2D(), elevation.rows(), elevation.cols(), x,
                                      y, heightmap.resolution() )
              .cast<float>();
      cloud.xyz.col( count++ ) = offset + Eigen::Vector3f( xy.x(), xy.y(), elevation( x, y ) );
    }
  }
  cloud.xyz.conservativeResize( 3, count );
  return cloud;
}

template<typename Scalar>
PoseEstimationScenario<Scalar> getScenario( const PoseEstimationScenarios<Scalar> &scenarios,
                                            const std::string &name,
                                            const rclcpp::Logger &logger )
{
  for ( const auto &scenario : scenarios.flatMapScenarios() )
    if ( scenario.name == name )
      return scenario;
  for ( const auto &scenario : scenarios.rampScenarios() )
    if ( scenario.name == name )
      return scenario;
  for ( const auto &scenario : scenarios.realScenarios() )
    if ( scenario.name == name )
      return scenario;
  RCLCPP_ERROR( logger, "Unknown scenario: %s", name.c_str() );
  std::cout << "Scenarios:" << std::endl;
  for ( const auto &scenario : scenarios.flatMapScenarios() )
    std::cout << scenario.name << std::endl;
  for ( const auto &scenario : scenarios.rampScenarios() )
    std::cout << scenario.name << std::endl;
  for ( const auto &scenario : scenarios.realScenarios() )
    std::cout << scenario.name << std::endl;
  std::exit( 1 );
}

template<typename Scalar>
visualization_msgs::msg::MarkerArray buildSupportPolygonMarkerArray(
    const hector_math::Vector3List<Scalar> &points, const std::vector<Scalar> &edge_stabilities,
    const std::string &frame )
{
  visualization_msgs::msg::MarkerArray msg;
  // Contact point spheres
  for ( size_t i = 0; i < points.size(); ++i ) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame;
    m.ns = "contacts";
    m.id = static_cast<int>( i );
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.pose.position.x = points[i].x();
    m.pose.position.y = points[i].y();
    m.pose.position.z = points[i].z();
    m.pose.orientation.w = 1;
    m.scale.x = m.scale.y = m.scale.z = 0.03;
    m.color.a = 1;
    m.color.g = 1;
    msg.markers.push_back( m );
  }
  // Edges
  for ( size_t i = 0; i < points.size(); ++i ) {
    size_t j = ( i + 1 ) % points.size();
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame;
    m.ns = "edges";
    m.id = static_cast<int>( i );
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    geometry_msgs::msg::Point p1, p2;
    p1.x = points[i].x();
    p1.y = points[i].y();
    p1.z = points[i].z();
    p2.x = points[j].x();
    p2.y = points[j].y();
    p2.z = points[j].z();
    m.points.push_back( p1 );
    m.points.push_back( p2 );
    m.pose.orientation.w = 1;
    m.scale.x = 0.01;
    m.color.a = 1;
    const Scalar stability = edge_stabilities[i];
    if ( stability < 0 ) {
      m.color.r = 1;
    } else {
      m.color.g = 1;
    }
    msg.markers.push_back( m );
  }
  return msg;
}

template<typename Scalar>
int showScenario( const std::string &urdf, const PoseEstimationScenario<Scalar> &scenario,
                  rclcpp::Node::SharedPtr node )
{
  auto logger = node->get_logger();
  std::string world_frame = node->declare_parameter<std::string>( "world_frame", "world" );

  auto urdf_model = std::make_shared<urdf::Model>();
  urdf_model->initString( urdf );
  auto model = std::make_shared<UrdfRobotHeightmapProvider<Scalar>>(
      static_cast<Scalar>( scenario.map->resolution() ), urdf_model );
  HeightmapPosePredictor<Scalar, true> estimator( scenario.map, model );
  estimator.settings().contact_threshold = 0.02;
  Pose<Scalar> pose = scenario.initial_pose;
  SupportPolygon<Scalar> support_polygon;
  Scalar stability = estimator.predictPoseAndSupportPolygon( pose, support_polygon );
  DebugInformation<Scalar, true> debug_information = estimator.debugInformation();
  RCLCPP_INFO( logger, "Pose estimated in %lu iterations", debug_information.iterations.size() );
  for ( size_t i = 0; i < debug_information.iterations.size(); ++i ) {
    RCLCPP_INFO( logger, "Iteration: %lu", i );
    RCLCPP_INFO( logger, "Moved robot up to %f above ground",
                 debug_information.iterations[i].min_value );
    RCLCPP_INFO( logger, "Min beta: %f", debug_information.iterations[i].min_beta );
    if ( std::abs( debug_information.iterations[i].min_angle ) > 1E-5 ) {
      RCLCPP_INFO( logger, "Robot was rotated by %f degrees",
                   debug_information.iterations[i].min_angle * 180 / M_PI );
    }
  }
  RCLCPP_INFO( logger, "Final pose:" );
  RCLCPP_INFO_STREAM( logger, "X, Y, Z: " << pose.translation().transpose() );
  RCLCPP_INFO_STREAM( logger, "X, Y, Z, W: " << pose.orientation().coeffs().transpose() );
  const auto &q = pose.orientation();
  tf2::Matrix3x3 m( tf2::Quaternion( q.x(), q.y(), q.z(), q.w() ) );
  double r, p, y;
  m.getRPY( r, p, y );
  RCLCPP_INFO( logger, "RPY: %f, %f, %f", r * 180 / M_PI, p * 180 / M_PI, y * 180 / M_PI );
  RCLCPP_INFO_STREAM( logger, "Stability: " << stability );

  std::string dump_path = node->declare_parameter<std::string>( "dump_path", "" );
  if ( !dump_path.empty() ) {
    std::string base = dump_path + ( dump_path[dump_path.size() - 1] == '/' ? "" : "_" );
    dumpSettings( estimator.settings(), static_cast<Scalar>( scenario.map->resolution() ),
                  base + "settings.txt", logger );
    int i = 0;
    for ( auto &iteration : debug_information.iterations ) {
      std::string iteration_base = base + "iteration_" + std::to_string( i );
      dumpEigenDenseBase( iteration.world_heightmap->elevation(),
                          iteration_base + "_ground.txt", logger );
      dumpEigenDenseBase( iteration.robot_heightmap->elevation(),
                          iteration_base + "_robot.txt", logger );
      dumpEigenVector( iteration.hull_candidates, iteration_base + "_hull_candidates.txt", logger );
      dumpEigenVector( iteration.hull, iteration_base + "_hull.txt", logger );
      dumpEigenDenseBase( iteration.com_in_heightmap, iteration_base + "_com.txt", logger );
      dumpEigenDenseBase( iteration.origin, iteration_base + "_origin.txt", logger );
      dumpEigenDenseBase( iteration.rotation_axis, iteration_base + "_rotation_axis.txt", logger );
      dumpEigenDenseBase( Eigen::Matrix<Scalar, 1, 1>( iteration.min_angle ),
                          iteration_base + "_min_angle.txt", logger );
      dumpEigenDenseBase( Eigen::Matrix<Scalar, 1, 1>( iteration.min_value ),
                          iteration_base + "_min_value.txt", logger );
      dumpEigenDenseBase( Eigen::Matrix<Scalar, 1, 1>( iteration.min_beta ),
                          iteration_base + "_min_beta.txt", logger );
      ++i;
    }
    RCLCPP_INFO( logger, "Debug information dumped to '%s'.", dump_path.c_str() );
  }

  std::string robot_frame = urdf_model->getRoot()->name;

  const auto &last_iteration = debug_information.iterations.back();

  rclcpp::QoS latched_qos( 1 );
  latched_qos.transient_local();

  map_bag_ros::MapBagPublisher map_publisher( *node, "/scenario_map", scenario.map );

  auto com_pub = node->create_publisher<visualization_msgs::msg::Marker>( "/com", latched_qos );
  visualization_msgs::msg::Marker com_marker;
  com_marker.header.frame_id = robot_frame;
  com_marker.type = visualization_msgs::msg::Marker::SPHERE;
  const hector_math::Vector3<Scalar> &com = model->centerOfMass();
  com_marker.pose.position.x = com.x();
  com_marker.pose.position.y = com.y();
  com_marker.pose.position.z = com.z();
  com_marker.pose.orientation.w = 1;
  com_marker.scale.x = com_marker.scale.y = com_marker.scale.z = 0.05;
  com_marker.color.a = 1;
  com_marker.color.r = 1;
  com_pub->publish( com_marker );

  auto gravity_direction_pub =
      node->create_publisher<visualization_msgs::msg::Marker>( "/gravity", latched_qos );
  visualization_msgs::msg::Marker gravity_marker;
  gravity_marker.header.frame_id = robot_frame;
  gravity_marker.type = visualization_msgs::msg::Marker::ARROW;
  gravity_marker.points.push_back( com_marker.pose.position );
  geometry_msgs::msg::Point gravity_end;
  gravity_end.x = com.x() + 0.1 * 1 / 9.81 * last_iteration.gravity_direction.x();
  gravity_end.y = com.y() + 0.1 * 1 / 9.81 * last_iteration.gravity_direction.y();
  gravity_end.z = com.z() + 0.1 * 1 / 9.81 * last_iteration.gravity_direction.z();
  gravity_marker.points.push_back( gravity_end );
  gravity_marker.pose.orientation.w = 1;
  gravity_marker.scale.x = 0.01;
  gravity_marker.scale.y = gravity_marker.scale.z = 0.025;
  gravity_marker.color.a = 1;
  gravity_marker.color.r = 1;
  gravity_direction_pub->publish( gravity_marker );

  // COM dropped vertically onto the ground under the robot.
  auto projected_com_pub =
      node->create_publisher<visualization_msgs::msg::Marker>( "/projected_com", latched_qos );
  const hector_math::Vector3<Scalar> com_world = pose * com;
  visualization_msgs::msg::Marker projected_com_marker;
  projected_com_marker.header.frame_id = world_frame;
  projected_com_marker.type = visualization_msgs::msg::Marker::SPHERE;
  projected_com_marker.pose.position.x = com_world.x();
  projected_com_marker.pose.position.y = com_world.y();
  projected_com_marker.pose.position.z =
      scenario.map->getElevationAt( com_world.template cast<double>() );
  projected_com_marker.pose.orientation.w = 1;
  projected_com_marker.scale.x = projected_com_marker.scale.y = 0.05;
  projected_com_marker.scale.z = 0.01;
  projected_com_marker.color.a = 1;
  projected_com_marker.color.r = 1;
  projected_com_pub->publish( projected_com_marker );

  // Visualize contact points
  auto support_polygon_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/support_polygon", latched_qos );
  visualization_msgs::msg::MarkerArray support_polygon_msg = buildSupportPolygonMarkerArray<Scalar>(
      support_polygon.contact_hull_points, support_polygon.edge_stabilities, world_frame );
  support_polygon_pub->publish( support_polygon_msg );

  // Robot heightmap is world-axis aligned and relative to the robot origin; ground is in world.
  using map_bag_ros::message_conversions::pointCloudToMsg;
  auto robot_heightmap_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>( "/robot_heightmap", latched_qos );
  robot_heightmap_pub->publish( pointCloudToMsg( heightmapToPointCloud(
      *last_iteration.robot_heightmap, pose.translation().template cast<float>(), world_frame ) ) );
  auto ground_heightmap_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>( "/ground_heightmap", latched_qos );
  ground_heightmap_pub->publish( pointCloudToMsg( heightmapToPointCloud(
      *last_iteration.world_heightmap, Eigen::Vector3f::Zero(), world_frame ) ) );

  static tf2_ros::StaticTransformBroadcaster broadcaster( node );
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = world_frame;
  transform.header.stamp = node->now();
  transform.child_frame_id = robot_frame;
  transform.transform = poseToTransformMsg( pose );
  broadcaster.sendTransform( transform );

  rclcpp::spin( node );
  return 0;
}

int main( int argc, char **argv )
{
  rclcpp::init( argc, argv );
  auto node = std::make_shared<rclcpp::Node>( "view_heightmap_pose_prediction_test_node" );
  auto logger = node->get_logger();

  int sleep_for_debug = node->declare_parameter<int>( "sleep", 0 );
  if ( sleep_for_debug > 0 ) {
    RCLCPP_INFO( logger, "Waiting %d seconds for debugger to attach.", sleep_for_debug );
    std::this_thread::sleep_for( std::chrono::seconds( sleep_for_debug ) );
  }

  std::string scenario_name = node->declare_parameter<std::string>( "scenario", "" );
  if ( scenario_name.empty() ) {
    RCLCPP_ERROR( logger, "No scenario provided!" );
    return 1;
  }
  int result;
  if ( std::is_same<ScalarType, float>::value ) {
    PoseEstimationScenarios<float> scenarios;
    PoseEstimationScenario<float> scenario = getScenario( scenarios, scenario_name, logger );
    result = showScenario<float>( scenarios.modelString(), scenario, node );
  } else {
    PoseEstimationScenarios<double> scenarios;
    PoseEstimationScenario<double> scenario = getScenario( scenarios, scenario_name, logger );
    result = showScenario<double>( scenarios.modelString(), scenario, node );
  }
  rclcpp::shutdown();
  return result;
}
