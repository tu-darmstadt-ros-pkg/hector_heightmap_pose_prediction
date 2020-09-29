/*
 * Copyright (C) 2021  Stefan Fabian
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
#include <hector_heightmap_pose_prediction/heightmap_math/geometries.h>
#include <hector_heightmap_pose_prediction/robot_heightmap_providers/urdf_robot_heightmap_provider.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <benchmark/benchmark.h>
#include <fstream>
#include <random>

using namespace hector_heightmap_pose_prediction;
using namespace hector_math;
using benchmark::kMicrosecond;

template<typename Scalar>
static void BM_insertBoxFlat( benchmark::State &state )
{
  std::default_random_engine engine;
  std::uniform_real_distribution<Scalar> angle_distribution( 0, 2 * M_PI );
  std::vector<hector_math::Isometry3<Scalar>, Eigen::aligned_allocator<hector_math::Isometry3<Scalar>>> transforms;
  transforms.reserve( 20000 );
  hector_math::Vector3<Scalar> dims = { 6.0, 4.0, 3.0 };
  urdf::Box box;
  box.dim.x = dims.x();
  box.dim.y = dims.y();
  box.dim.z = dims.z();
  for ( int i = 0; i < 20000; ++i )
  {
    hector_math::Isometry3<Scalar> transform = hector_math::Isometry3<Scalar>::Identity();
    transform.rotate( Eigen::AngleAxis<Scalar>( angle_distribution( engine ), hector_math::Vector3<Scalar>::UnitZ()));
    transform.translate( hector_math::Vector3<Scalar>{ 3.0, 2.0, 0 } );
    transforms.push_back( transform );
  }
  int index = 0;
  GridMap<Scalar> map = GridMap<Scalar>::Constant( 400, 400, std::numeric_limits<Scalar>::quiet_NaN());
  for ( auto _ : state )
  {
    state.PauseTiming();
    map.fill(std::numeric_limits<Scalar>::quiet_NaN());
    state.ResumeTiming();
    heightmap_math::insertBoxIntoHeightmap<Scalar>( map, 0.01, dims, transforms[index], 0.1 );
    if ( ++index == transforms.size()) index = 0;
  }
}

template<typename Scalar>
static void BM_insertBox( benchmark::State &state )
{
  std::default_random_engine engine;
  std::uniform_real_distribution<Scalar> angle_distribution( 0, 2 * M_PI );
  std::vector<hector_math::Isometry3<Scalar>, Eigen::aligned_allocator<hector_math::Isometry3<Scalar>>> transforms;
  transforms.reserve( 20000 );
  hector_math::Vector3<Scalar> dims = { 6.0, 4.0, 3.0 };
  urdf::Box box;
  box.dim.x = dims.x();
  box.dim.y = dims.y();
  box.dim.z = dims.z();
  for ( int i = 0; i < 20000; ++i )
  {
    hector_math::Isometry3<Scalar> transform = hector_math::Isometry3<Scalar>::Identity();
    hector_math::Vector3<Scalar> axis;
    while ((axis = hector_math::Vector3<Scalar>::Random()).isApprox( hector_math::Vector3<Scalar>::Zero(), 1E-6 ));
    axis.normalize();
    transform.rotate( Eigen::AngleAxis<Scalar>( angle_distribution( engine ), axis ));
    transform.translate( hector_math::Vector3<Scalar>{ 3.0, 2.0, 0 } );
    transforms.push_back( transform );
  }
  int index = 0;
  GridMap<Scalar> map = GridMap<Scalar>::Constant( 400, 400, std::numeric_limits<Scalar>::quiet_NaN());
  for ( auto _ : state )
  {
    state.PauseTiming();
    map.fill(std::numeric_limits<Scalar>::quiet_NaN());
    state.ResumeTiming();
    heightmap_math::insertBoxIntoHeightmap<Scalar>( map, 0.01, dims, transforms[index], 0.1 );
    if ( ++index == transforms.size()) index = 0;
  }
}

template<typename Scalar>
static void BM_insertCylinder( benchmark::State &state )
{
  using BoundingBox = Eigen::AlignedBox<Scalar, 3>;
  std::default_random_engine engine;
  std::uniform_real_distribution<Scalar> angle_distribution( 0, 2 * M_PI );
  std::vector<hector_math::Isometry3<Scalar>, Eigen::aligned_allocator<hector_math::Isometry3<Scalar>>> transforms;
  transforms.reserve( 20000 );
  Scalar radius = 3;
  Scalar length = 4;
  urdf::Cylinder cylinder;
  cylinder.radius = radius;
  cylinder.length = length;
  for ( int i = 0; i < 20000; ++i )
  {
    hector_math::Isometry3<Scalar> transform = hector_math::Isometry3<Scalar>::Identity();
    hector_math::Vector3<Scalar> axis;
    while ((axis = hector_math::Vector3<Scalar>::Random()).isApprox( hector_math::Vector3<Scalar>::Zero(), 1E-6 ));
    axis.normalize();
    transform.rotate( Eigen::AngleAxis<Scalar>( angle_distribution( engine ), axis ));
    transform.translate( hector_math::Vector3<Scalar>{ 3.0, 2.0, 0 } );
    transforms.push_back( transform );
  }
  int index = 0;
  GridMap<Scalar> map = GridMap<Scalar>::Constant( 400, 400, std::numeric_limits<Scalar>::quiet_NaN());
  for ( auto _ : state )
  {
    state.PauseTiming();
    map.fill(std::numeric_limits<Scalar>::quiet_NaN());
    state.ResumeTiming();
    heightmap_math::insertCylinderIntoHeightmap<Scalar>( map, 0.01, radius, length, transforms[index], 0.1 );
    if ( ++index == transforms.size()) index = 0;
  }
}

template<typename Scalar, ComputationMode MODE>
static void BM_insertSphere( benchmark::State &state )
{
  std::default_random_engine engine;
  std::uniform_real_distribution<Scalar> angle_distribution( 0, 2 * M_PI );
  std::vector<hector_math::Isometry3<Scalar>, Eigen::aligned_allocator<hector_math::Isometry3<Scalar>>> transforms;
  transforms.reserve( 20000 );
  Scalar radius = 3;
  urdf::Sphere cylinder;
  cylinder.radius = radius;
  for ( int i = 0; i < 20000; ++i )
  {
    hector_math::Isometry3<Scalar> transform = hector_math::Isometry3<Scalar>::Identity();
    hector_math::Vector3<Scalar> axis;
    while ((axis = hector_math::Vector3<Scalar>::Random()).isApprox( hector_math::Vector3<Scalar>::Zero(), 1E-6 ));
    axis.normalize();
    transform.rotate( Eigen::AngleAxis<Scalar>( angle_distribution( engine ), axis ));
    transform.translate( hector_math::Vector3<Scalar>{ 3.0, 2.0, 0 } );
    transforms.push_back( transform );
  }
  int index = 0;
  GridMap<Scalar> map = GridMap<Scalar>::Constant( 400, 400, std::numeric_limits<Scalar>::quiet_NaN());
  for ( auto _ : state )
  {
    state.PauseTiming();
    map.fill(std::numeric_limits<Scalar>::quiet_NaN());
    state.ResumeTiming();
    heightmap_math::insertSphereIntoHeightmap<Scalar, MODE>( map, 0.01, radius, transforms[index], 0.1 );
    if ( ++index == transforms.size()) index = 0;
  }
}

// Jasmine consists of 19 cylinders (27,54%), 1 sphere (1,45%) and 49 boxes (71,01%)
template<typename Scalar>
static void BM_computeJasmine2018( benchmark::State &state )
{
  std::string package_path =
      ament_index_cpp::get_package_share_directory( "hector_heightmap_pose_prediction" );
  // Inefficient, doesn't matter here but don't copy this approach
  std::ifstream urdf_stream( package_path + "/test/urdf/jasmine_2018_ugv.urdf" );
  std::string urdf((std::istreambuf_iterator<char>( urdf_stream )), std::istreambuf_iterator<char>());

  auto model = std::make_shared<urdf::Model>();
  if ( !model->initString( urdf ) )
  {
    throw std::runtime_error( "Failed to load robot description!" );
  }

  std::unordered_map<std::string, Scalar> joint_states = {{ "arm_yaw_joint",           1.57 },
                                                          { "arm_pitch_joint_0",       1.57079 },
                                                          { "arm_pitch_joint_1",       -1.50765 },
                                                          { "arm_pitch_joint_2",       0.0912959 },
                                                          { "arm_roll_joint",          -1.56992 },
                                                          { "gripper_servo_joint",     -0.00030924 },
                                                          { "gripper_finger_joint_0",  0 },
                                                          { "gripper_finger_joint_1",  0 },
                                                          { "sensor_head_pitch_joint", 4.34193e-05 },
                                                          { "sensor_head_yaw_joint",   0.000121365 },
                                                          { "spin_lidar_spin_joint",   -4.23135e-05 }};
  auto robot_model = std::make_shared<UrdfRobotHeightmapProvider<Scalar>>(
      static_cast<Scalar>( 0.001 * state.range() ), model, joint_states );
  std::vector<Eigen::Quaternion<Scalar>, Eigen::aligned_allocator<Eigen::Quaternion<Scalar>>> orientations;
  orientations.reserve( 20000 );
  for ( int i = 0; i < 20000; ++i )
  {
    orientations.push_back( Eigen::Quaternion<Scalar>::UnitRandom());
  }
  int index = 0;
  robot_model->disableHeightmapCache();
  for ( auto _ : state )
  {
    robot_model->computeHeightmap( orientations[index] );
    if ( ++index == orientations.size()) index = 0;
  }
}


BENCHMARK_TEMPLATE( BM_insertBoxFlat, float )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_insertBox, float )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_insertCylinder, float )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_insertSphere, float, computation_modes::Exact )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_insertSphere, float, computation_modes::Fast )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_computeJasmine2018, float )->Unit( kMicrosecond )
  ->Arg( 2 )->Arg( 5 )->Arg( 10 )->Arg( 20 )->Arg( 50 );

BENCHMARK_TEMPLATE( BM_insertBoxFlat, double )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_insertBox, double )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_insertCylinder, double )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_insertSphere, double, computation_modes::Exact )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_insertSphere, double, computation_modes::Fast )->Unit( kMicrosecond );
BENCHMARK_TEMPLATE( BM_computeJasmine2018, double )->Unit( kMicrosecond )
  ->Arg( 2 )->Arg( 5 )->Arg( 10 )->Arg( 20 )->Arg( 50 );

BENCHMARK_MAIN();
