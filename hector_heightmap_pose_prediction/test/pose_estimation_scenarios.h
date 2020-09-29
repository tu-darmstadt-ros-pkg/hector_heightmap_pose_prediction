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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_POSE_ESTIMATION_SCENARIOS_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_POSE_ESTIMATION_SCENARIOS_H

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <hector_heightmap_pose_prediction/robot_heightmap_providers/urdf_robot_heightmap_provider.h>
#include <hector_pose_prediction_interface/types.h>
#include <map_bag/io.hpp>
#include <map_bag/map_bag.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <fstream>

using hector_math::GridMap;
using hector_math::Pose;
using hector_math::Vector2;
using hector_math::Vector3;
using map_bag::Map;
using map_bag::MapBag;
// This file isn't meant to be included anywhere outside this folder anyway, so using namespace is okay
using namespace hector_heightmap_pose_prediction;

template<typename Scalar>
MapBag::SharedPtr createRampX( double resolution, Scalar slope, Eigen::Index rows,
                               Eigen::Index cols )
{
  GridMap<float> map( rows, cols );
  for ( Eigen::Index col = 0; col < cols; ++col ) {
    for ( Eigen::Index row = 0; row < rows; ++row ) {
      map( row, col ) =
          static_cast<float>( std::tan( slope ) * ( col - cols / 2.f ) * resolution );
    }
  }
  MapBag::SharedPtr whm = std::make_shared<MapBag>( resolution, "world" );
  auto entry = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), resolution, "world",
                                      std::tan( slope ), 0.0 );
  whm->lockForWrite()->addMap( entry );
  return whm;
}

template<typename Scalar>
MapBag::SharedPtr createRampY( double resolution, Scalar slope, Eigen::Index rows,
                               Eigen::Index cols )
{
  GridMap<float> map( rows, cols );
  for ( Eigen::Index col = 0; col < cols; ++col ) {
    for ( Eigen::Index row = 0; row < rows; ++row ) {
      map( row, col ) =
          static_cast<float>( std::tan( slope ) * ( row - rows / 2.f ) * resolution );
    }
  }
  MapBag::SharedPtr whm = std::make_shared<MapBag>( resolution, "world" );
  auto entry = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), resolution, "world", 0.0,
                                      std::tan( slope ) );
  whm->lockForWrite()->addMap( entry );
  return whm;
}

template<typename Scalar>
struct PoseEstimationScenario {
  std::string name;
  Pose<Scalar> initial_pose;
  MapBag::SharedPtr map;
  Pose<Scalar> true_pose;
  bool stable;
};

template<typename Scalar>
class PoseEstimationScenarios
{
  const double resolution = 0.025;

public:
  PoseEstimationScenarios()
  {
    std::string package_path =
        ament_index_cpp::get_package_share_directory( "hector_heightmap_pose_prediction" );
    std::ifstream model_file( package_path + "/test/urdf/jasmine_2018_ugv.urdf" );
    model_string_ = std::string( std::istreambuf_iterator<char>( model_file ),
                                 std::istreambuf_iterator<char>() );
    auto urdf_model = std::make_shared<urdf::Model>();
    urdf_model->initString( model_string_ );
    auto model =
        std::make_shared<UrdfRobotHeightmapProvider<Scalar>>( static_cast<Scalar>( resolution ),
                                                              urdf_model );
    rows_ = static_cast<Eigen::Index>(
                std::ceil( model->model()->axisAlignedBoundingBox().sizes()[0] / resolution ) ) *
            4;
    cols_ = static_cast<Eigen::Index>(
                std::ceil( model->model()->axisAlignedBoundingBox().sizes()[1] / resolution ) ) *
            4;
  }

  std::vector<PoseEstimationScenario<Scalar>> flatMapScenarios() const
  {
    std::vector<PoseEstimationScenario<Scalar>> result;
    // Generate a flat map
    GridMap<float> map = GridMap<float>::Zero( 2 * rows_, 2 * cols_ );
    GridMap<float> elevated = GridMap<float>::Constant( 2 * rows_, 2 * cols_, 10.0f );
    hector_math::Vector2<Eigen::Index> size;
    size << map.rows(), map.cols();
    {
      MapBag::SharedPtr whm = std::make_shared<MapBag>( resolution, "world" );
      auto entry = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), resolution, "world",
                                          0.0, 0.0 );
      whm->lockForWrite()->addMap( entry );
      result.push_back( { .name = "flat",
                          .initial_pose = Pose<Scalar>::Origin(),
                          .map = whm,
                          .true_pose = Pose<Scalar>::Translation( 0, 0, 0.078975 ),
                          .stable = true } );
    }
    {
      MapBag::SharedPtr whm = std::make_shared<MapBag>( resolution, "world" );
      auto entry = std::make_shared<Map>( elevated, hector_math::Vector3d::Zero(), resolution,
                                          "world", 0.0, 0.0 );
      whm->lockForWrite()->addMap( entry );
      result.push_back( { .name = "flat_elevated",
                          .initial_pose = Pose<Scalar>::Origin(),
                          .map = whm,
                          .true_pose = Pose<Scalar>::Translation( 0, 0, 10.078975 ),
                          .stable = true } );
    }
    {
      MapBag::SharedPtr whm = std::make_shared<MapBag>( resolution, "world" );
      auto entry = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), resolution, "world",
                                          0.0, 0.0 );
      whm->lockForWrite()->addMap( entry );
      result.push_back( { .name = "flat_45",
                          .initial_pose = { hector_math::Vector3<Scalar>::Zero(),
                                            Eigen::Quaternion<Scalar>( 0.924, 0, 0, 0.383 ).normalized() },
                          .map = whm,
                          .true_pose = { hector_math::Vector3<Scalar>( 0, 0, 0.078975 ),
                                         Eigen::Quaternion<Scalar>( 0.924, 0, 0, 0.383 ).normalized() },
                          .stable = true } );
    }
    return result;
  }

  std::vector<PoseEstimationScenario<Scalar>> rampScenarios() const
  {
    std::vector<PoseEstimationScenario<Scalar>> result;

    {
      Scalar slope = 10 * M_PI / 180.0f;
      MapBag::SharedPtr whm = createRampY<Scalar>( resolution, slope, rows_, cols_ );
      result.push_back(
          { .name = "ramp_10_degree_y_up",
            .initial_pose = Pose<Scalar>::Origin(),
            .map = whm,
            .true_pose = { hector_math::Vector3<Scalar>{ -0.0146297283644, 0, 0.0776234421399 },
                           Eigen::Quaternion<Scalar>( Eigen::AngleAxis<Scalar>(
                               -slope, hector_math::Vector3<Scalar>::UnitY() ) ) },
            .stable = true } );
    }

    {
      Scalar slope = -10 * M_PI / 180.0f;
      MapBag::SharedPtr whm = createRampY<Scalar>( resolution, slope, rows_, cols_ );
      result.push_back(
          { .name = "ramp_10_degree_y_down",
            .initial_pose = Pose<Scalar>::Origin(),
            .map = whm,
            .true_pose = { hector_math::Vector3<Scalar>{ 0.0119850962384, 0, 0.0780781034548 },
                           Eigen::Quaternion<Scalar>( Eigen::AngleAxis<Scalar>(
                               -slope, hector_math::Vector3<Scalar>::UnitY() ) ) },
            .stable = true } );
    }

    {
      Scalar slope = 40 * M_PI / 180.0f;
      MapBag::SharedPtr whm = createRampY<Scalar>( resolution, slope, rows_, cols_ );
      result.push_back( { .name = "ramp_40_degree_y_up",
                          .initial_pose = Pose<Scalar>::Origin(),
                          .map = whm,
                          .true_pose = { hector_math::Vector3<Scalar>{ 0.019087344408035278, 0,
                                                                       0.13389313220977783 },
                                         Eigen::Quaternion<Scalar>( Eigen::AngleAxis<Scalar>(
                                             -slope, hector_math::Vector3<Scalar>::UnitY() ) ) },
                          .stable = true } );
    }

    {
      Scalar slope = 40 * M_PI / 180.0f;
      MapBag::SharedPtr whm = createRampY<Scalar>( resolution, slope, rows_, cols_ );
      result.push_back( { .name = "ramp_40_degree_y_up_robot_40_degree_y_up",
                          .initial_pose = Pose<Scalar>::Origin().rotate(
                              Eigen::AngleAxis<Scalar>( slope, Vector3<Scalar>::UnitY() ) ),
                          .map = whm,
                          .true_pose = { hector_math::Vector3<Scalar>{ -0.06, 0, 0.056 },
                                         Eigen::Quaternion<Scalar>( Eigen::AngleAxis<Scalar>(
                                             -slope, hector_math::Vector3<Scalar>::UnitY() ) ) },
                          .stable = true } );
    }

    {
      Scalar slope = 10 * M_PI / 180.0f;
      MapBag::SharedPtr whm = createRampX<Scalar>( resolution, slope, rows_, cols_ );
      result.push_back(
          { .name = "ramp_10_degree_x_down",
            .initial_pose = Pose<Scalar>::Origin(),
            .map = whm,
            .true_pose = { hector_math::Vector3<Scalar>{ 0.001292, -0.014577, 0.077658 },
                           Eigen::Quaternion<Scalar>( Eigen::AngleAxis<Scalar>(
                               slope, hector_math::Vector3<Scalar>::UnitX() ) ) },
            .stable = true } );
    }

    {
      Scalar slope = 10 * M_PI / 180.0f;
      MapBag::SharedPtr whm = createRampY<Scalar>( resolution, slope, rows_, cols_ );
      result.push_back(
          { .name = "ramp_10_degree_y_up_90",
            .initial_pose = { hector_math::Vector3<Scalar>{ 0, 0, 0 },
                              Eigen::Quaternion<Scalar>( Eigen::AngleAxis<Scalar>(
                                  M_PI_2, hector_math::Vector3<Scalar>::UnitZ() ) ) },
            .map = whm,
            .true_pose =
                Eigen::AngleAxis<Scalar>( M_PI_2, hector_math::Vector3<Scalar>::UnitZ() ) *
                Pose<Scalar>{ hector_math::Vector3<Scalar>{ -0.0146297283644, 0, 0.0776234421399 },
                              Eigen::Quaternion<Scalar>( Eigen::AngleAxis<Scalar>(
                                  -slope, hector_math::Vector3<Scalar>::UnitX() ) ) },
            .stable = true } );
    }

    return result;
  }

  std::vector<PoseEstimationScenario<Scalar>> realScenarios() const
  {
    std::vector<PoseEstimationScenario<Scalar>> result;
    std::string base_path =
        ament_index_cpp::get_package_share_directory( "hector_heightmap_pose_prediction" ) +
        "/test/maps";

    {
      std::ifstream stream( base_path + "/lab.whm" );
      MapBag::SharedPtr whm = map_bag::io::loadFromStream( stream );
      result.push_back(
          { .name = "lab:mid_ramp",
            .initial_pose = Pose<Scalar>::Translation( -1.21, -0.45, 0 ),
            .map = whm,
            .true_pose = { hector_math::Vector3<Scalar>{ -1.204, -0.473, 0.172 },
                           Eigen::Quaternion<Scalar>( 0.9967, 0.0504, 0, 0.0025 ) },
            .stable = true } );
    }

    return result;
  }

  const std::string &modelString() const { return model_string_; }

  typename UrdfRobotHeightmapProvider<Scalar>::Ptr modelFor( double map_resolution ) const
  {
    auto urdf_model = std::make_shared<urdf::Model>();
    urdf_model->initString( model_string_ );
    return std::make_shared<UrdfRobotHeightmapProvider<Scalar>>(
        static_cast<Scalar>( map_resolution ), urdf_model );
  }

  typename UrdfRobotHeightmapProvider<Scalar>::Ptr model() const { return modelFor( resolution ); }

private:
  Eigen::Index rows_;
  Eigen::Index cols_;
  std::string model_string_;
};

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_POSE_ESTIMATION_SCENARIOS_H
