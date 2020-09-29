/*
 * Copyright (C) 2022  Stefan Fabian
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
#define EIGEN_RUNTIME_NO_MALLOC
#include <hector_heightmap_pose_prediction/heightmap_pose_predictor.h>
#include <hector_heightmap_pose_prediction/robot_heightmap_providers/urdf_robot_heightmap_provider.h>
#include <map_bag/io.hpp>
#include <map_bag/map_bag.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <benchmark/benchmark.h>
#include <fstream>
#include <random>

using namespace hector_heightmap_pose_prediction;
using namespace hector_math;
using benchmark::kMicrosecond;

template<typename Scalar>
typename UrdfRobotHeightmapProvider<Scalar>::Ptr loadRobotModel( Scalar resolution )
{
  std::string package_path =
      ament_index_cpp::get_package_share_directory( "hector_heightmap_pose_prediction" );
  // Inefficient, doesn't matter here but don't copy this approach
  std::ifstream urdf_stream( package_path + "/test/urdf/jasmine_2018_ugv.urdf" );
  std::string urdf( ( std::istreambuf_iterator<char>( urdf_stream ) ),
                    std::istreambuf_iterator<char>() );

  auto model = std::make_shared<urdf::Model>();
  if ( !model->initString( urdf ) ) {
    throw std::runtime_error( "Failed to load robot description!" );
  }

  std::unordered_map<std::string, Scalar> joint_states = {
      { "arm_yaw_joint", 1.57 },
      { "arm_pitch_joint_0", 1.57079 },
      { "arm_pitch_joint_1", -1.50765 },
      { "arm_pitch_joint_2", 0.0912959 },
      { "arm_roll_joint", -1.56992 },
      { "gripper_servo_joint", -0.00030924 },
      { "gripper_finger_joint_0", 0 },
      { "gripper_finger_joint_1", 0 },
      { "sensor_head_pitch_joint", 4.34193e-05 },
      { "sensor_head_yaw_joint", 0.000121365 },
      { "spin_lidar_spin_joint", -4.23135e-05 } };
  auto provider =
      std::make_shared<UrdfRobotHeightmapProvider<Scalar>>( resolution, model, joint_states );
  provider->disableHeightmapCache();
  return provider;
}

enum InitialOrientation { Flat, RandomOrientation };

template<typename Scalar, InitialOrientation INITIAL_ORIENTATION>
static void BM_plane( benchmark::State &state )
{
  const double resolution = state.range( 0 ) * 0.001;
  Eigen::Index size = std::ceil( 4 / resolution );
  map_bag::MapBag::SharedPtr map = std::make_shared<map_bag::MapBag>( resolution, "map" );
  {
    auto entry = std::make_shared<map_bag::Map>(
        hector_math::GridMap<float>::Zero( size, size ), Vector3d::Zero(), resolution, "map",
        0.0, 0.0 );
    map->lockForWrite()->addMap( entry );
  }
  typename UrdfRobotHeightmapProvider<Scalar>::Ptr robot_model =
      loadRobotModel<Scalar>( static_cast<Scalar>( resolution ) );
  std::default_random_engine engine( 42 );
  std::uniform_real_distribution<Scalar> angle_distribution( 0, 30 * M_PI / 180 );
  hector_math::PoseList<Scalar> poses;
  poses.reserve( 20000 );
  for ( int i = 0; i < 20000; ++i ) {
    hector_math::Pose<Scalar> pose = hector_math::Pose<Scalar>::Identity();
    if ( INITIAL_ORIENTATION == RandomOrientation ) {
      pose.rotate( Eigen::AngleAxis<Scalar>( angle_distribution( engine ),
                                             hector_math::Vector3<Scalar>::UnitX() ) );
      pose.rotate( Eigen::AngleAxis<Scalar>( angle_distribution( engine ),
                                             hector_math::Vector3<Scalar>::UnitY() ) );
    }
    poses.push_back( pose );
  }
  HeightmapPosePredictor<Scalar> predictor( map, robot_model );
  int index = 0;
  for ( auto _ : state ) {
    hector_math::Pose<Scalar> pose = poses[index];
    SupportPolygon<Scalar> sp;
    Scalar stability = predictor.predictPoseAndSupportPolygon( pose, sp );
    benchmark::DoNotOptimize( pose );
    benchmark::DoNotOptimize( sp );
    benchmark::DoNotOptimize( stability );
    if ( ++index == 20000 )
      index = 0;
  }
}

template<typename Scalar, InitialOrientation INITIAL_ORIENTATION>
static void BM_map( benchmark::State &state )
{
  std::string base_path =
      ament_index_cpp::get_package_share_directory( "hector_heightmap_pose_prediction" ) +
      "/test/maps";
  std::ifstream map_stream( base_path + "/lab.whm" );
  map_bag::MapBag::SharedPtr map = map_bag::io::loadFromStream( map_stream );
  typename UrdfRobotHeightmapProvider<Scalar>::Ptr robot_model =
      loadRobotModel<Scalar>( static_cast<Scalar>( map->resolution() ) );

  std::default_random_engine engine( 1337 );
  std::uniform_real_distribution<Scalar> angle_distribution( 0, 30 * M_PI / 180 );
  std::uniform_real_distribution<Scalar> location_distribution( -3, 3 );
  hector_math::PoseList<Scalar> poses;
  poses.reserve( 20000 );
  for ( int i = 0; i < 20000; ++i ) {
    hector_math::Pose<Scalar> pose = hector_math::Pose<Scalar>::Identity();
    pose.translate( hector_math::Vector3<Scalar>( location_distribution( engine ),
                                                  location_distribution( engine ), 0 ) );
    if ( INITIAL_ORIENTATION == RandomOrientation ) {
      pose.rotate( Eigen::AngleAxis<Scalar>( angle_distribution( engine ),
                                             hector_math::Vector3<Scalar>::UnitX() ) );
      pose.rotate( Eigen::AngleAxis<Scalar>( angle_distribution( engine ),
                                             hector_math::Vector3<Scalar>::UnitY() ) );
    }
    poses.push_back( pose );
  }

  HeightmapPosePredictor<Scalar> predictor( map, robot_model );
  int index = 0;
  for ( auto _ : state ) {
    hector_math::Pose<Scalar> pose = poses[index];
    SupportPolygon<Scalar> sp;
    Scalar stability = predictor.predictPoseAndSupportPolygon( pose, sp );
    benchmark::DoNotOptimize( pose );
    benchmark::DoNotOptimize( sp );
    benchmark::DoNotOptimize( stability );
    if ( ++index == 20000 )
      index = 0;
  }
}

BENCHMARK_TEMPLATE( BM_plane, float, Flat )->Unit( kMicrosecond )->Arg( 20 )->Arg( 50 )->Arg( 100 );
BENCHMARK_TEMPLATE( BM_plane, float, RandomOrientation )
    ->Unit( kMicrosecond )
    ->Arg( 20 )
    ->Arg( 50 )
    ->Arg( 100 );
BENCHMARK_TEMPLATE( BM_map, float, Flat )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_map, float, RandomOrientation )->Unit( kMicrosecond );

BENCHMARK_TEMPLATE( BM_plane, double, Flat )->Unit( kMicrosecond )->Arg( 20 )->Arg( 50 )->Arg( 100 );
BENCHMARK_TEMPLATE( BM_plane, double, RandomOrientation )
    ->Unit( kMicrosecond )
    ->Arg( 20 )
    ->Arg( 50 )
    ->Arg( 100 );
BENCHMARK_TEMPLATE( BM_map, double, Flat )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_map, double, RandomOrientation )->Unit( kMicrosecond );

BENCHMARK_MAIN();
