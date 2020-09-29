/*
 * Copyright (C) 2020  Stefan Fabian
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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_DEBUG_INFORMATION_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_DEBUG_INFORMATION_H

#include "hector_heightmap_pose_prediction/heightmap_math/types.h"
#include <map_bag/_internal/heightmap_interface.hpp>
#include <map_bag/map.hpp>

namespace hector_heightmap_pose_prediction
{

//! Adapts a map_bag::SubMap to the map_bag::HeightmapRef interface so the
//! ground submap can be stored alongside robot heightmaps in debug output.
class SubMapHeightmapAdapter final : public map_bag::HeightmapRef
{
public:
  explicit SubMapHeightmapAdapter( map_bag::SubMap::ConstSharedPtr submap )
      : submap_( std::move( submap ) )
  {
  }

  Eigen::Ref<const hector_math::GridMap<float>> elevation() const override
  {
    return submap_->data();
  }

  hector_math::Vector2d origin2D() const override { return submap_->origin2D(); }

  std::string frame() const override { return submap_->frame(); }

  double resolution() const override { return submap_->resolution(); }

  map_bag::clock::time_point timestamp() const override { return submap_->map()->timestamp(); }

private:
  map_bag::SubMap::ConstSharedPtr submap_;
};

template<typename Scalar>
struct DebugInformationIteration {
  map_bag::HeightmapRef::ConstSharedPtr robot_heightmap;
  map_bag::HeightmapRef::ConstSharedPtr world_heightmap;
  hector_math::PointList<Eigen::Index> hull_candidates;
  hector_math::PointList<Eigen::Index> hull;
  hector_pose_prediction_interface::SupportPolygon<Scalar> support_polygon;
  hector_math::Vector3<Scalar> gravity_direction;
  hector_math::Point<Scalar> com_in_heightmap;
  Scalar min_value;
  hector_math::Pose<Scalar> pose;
  // Rotation part if not stable
  Scalar min_beta;
  hector_math::Point<Scalar> origin;
  hector_math::Vector2<Scalar> rotation_axis;
  hector_math::GridMap<Scalar> rotation_angles;
  Scalar min_angle;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

template<typename Scalar, bool DEBUG = true>
struct DebugInformation {
  std::vector<DebugInformationIteration<Scalar>,
              Eigen::aligned_allocator<DebugInformationIteration<Scalar>>>
      iterations;

  void clear() { iterations.clear(); }

  void addIteration() { iterations.emplace_back(); }

  void setRobotHeightmap( const map_bag::HeightmapRef::ConstSharedPtr &value )
  {
    iterations[iterations.size() - 1].robot_heightmap = value;
  }

  void setWorldHeightmap( const map_bag::HeightmapRef::ConstSharedPtr &value )
  {
    iterations[iterations.size() - 1].world_heightmap = value;
  }

  void setGravityDirection( const hector_math::Vector3<Scalar> &value )
  {
    iterations[iterations.size() - 1].gravity_direction = value;
  }

  void setHullCandidates( const hector_math::PointList<Eigen::Index> &value )
  {
    iterations[iterations.size() - 1].hull_candidates = value;
  }

  void setHull( const hector_math::PointList<Eigen::Index> &value )
  {
    iterations[iterations.size() - 1].hull = value;
  }

  void setMinValue( Scalar value ) { iterations[iterations.size() - 1].min_value = value; }

  void setPose( const hector_math::Pose<Scalar> &value )
  {
    iterations[iterations.size() - 1].pose = value;
  }

  void setSupportPolygon( const SupportPolygon<Scalar> &value )
  {
    iterations[iterations.size() - 1].support_polygon = value;
  }

  void setMinBeta( Scalar value ) { iterations[iterations.size() - 1].min_beta = value; }

  void setComInHeightmap( const hector_math::Point<Scalar> &value )
  {
    iterations[iterations.size() - 1].com_in_heightmap = value;
  }

  void setOrigin( const hector_math::Point<Scalar> &value )
  {
    iterations[iterations.size() - 1].origin = value;
  }

  void setRotationAxis( const hector_math::Vector2<Scalar> &value )
  {
    iterations[iterations.size() - 1].rotation_axis = value;
  }

  void setMinAngle( Scalar value ) { iterations[iterations.size() - 1].min_angle = value; }
};

template<typename Scalar>
struct DebugInformation<Scalar, false> {
  void clear() { }

  void addIteration() { }

  void setRobotHeightmap( const map_bag::HeightmapRef::ConstSharedPtr & ) { }

  void setWorldHeightmap( const map_bag::HeightmapRef::ConstSharedPtr & ) { }

  void setGravityDirection( const hector_math::Vector3<Scalar> & ) { }

  void setHullCandidates( const hector_math::PointList<Eigen::Index> & ) { }

  void setHull( const hector_math::PointList<Eigen::Index> & ) { }

  void setMinValue( Scalar ) { }

  void setPose( const hector_math::Pose<Scalar> & ) { }

  void setSupportPolygon( const SupportPolygon<Scalar> & ) { }

  void setMinBeta( Scalar ) { }

  void setComInHeightmap( const hector_math::Point<Scalar> & ) { }

  void setOrigin( const hector_math::Point<Scalar> & ) { }

  void setRotationAxis( const hector_math::Vector2<Scalar> & ) { }

  void setMinAngle( Scalar ) { }
};
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_DEBUG_INFORMATION_H
