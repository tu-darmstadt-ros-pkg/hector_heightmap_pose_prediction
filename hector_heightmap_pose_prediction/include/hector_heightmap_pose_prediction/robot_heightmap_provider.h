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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_ROBOT_HEIGHTMAP_PROVIDER_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_ROBOT_HEIGHTMAP_PROVIDER_H

#include <hector_math/containers/quaternion_cache.h>
#include <hector_math/robot/robot_model.h>
#include <map_bag/_internal/heightmap_interface.hpp>

namespace hector_heightmap_pose_prediction
{

template<typename Scalar>
struct RobotHeightmap {
  typedef std::shared_ptr<RobotHeightmap<Scalar>> Ptr;
  typedef std::shared_ptr<const RobotHeightmap<Scalar>> ConstPtr;

  map_bag::HeightmapRef::ConstSharedPtr heightmap;
  map_bag::HeightmapRef::ConstSharedPtr joint_map;
};

template<typename Scalar>
class RobotHeightmapProvider
{
public:
  using Ptr = std::shared_ptr<RobotHeightmapProvider<Scalar>>;
  using ConstPtr = std::shared_ptr<const RobotHeightmapProvider<Scalar>>;

  RobotHeightmapProvider( Scalar resolution, typename hector_math::RobotModel<Scalar>::Ptr model,
                          bool cache_enabled = true )
      : model_( std::move( model ) ), resolution_( resolution ), cache_enabled_( cache_enabled )
  {
  }

  virtual ~RobotHeightmapProvider() = default;

  void enableHeightmapCache() { cache_enabled_ = true; }

  void disableHeightmapCache() { cache_enabled_ = false; }

  bool heightmapCacheEnabled() const { return cache_enabled_; }

  map_bag::HeightmapRef::ConstSharedPtr computeHeightmap(
      const Eigen::Quaternion<Scalar> &orientation = Eigen::Quaternion<Scalar>::Identity() ) const
  {
    if ( cache_enabled_ ) {
      auto it = heightmap_cache_.find( orientation );
      if ( it != heightmap_cache_.end() )
        return it->second;
    }
    map_bag::HeightmapRef::ConstSharedPtr result = doComputeHeightmap( resolution_, orientation );
    if ( cache_enabled_ )
      heightmap_cache_.insert( orientation, result );
    return result;
  }

  typename RobotHeightmap<Scalar>::ConstPtr computeRobotHeightmap(
      const Eigen::Quaternion<Scalar> &orientation = Eigen::Quaternion<Scalar>::Identity() ) const
  {
    if ( cache_enabled_ ) {
      auto it = robot_heightmap_cache_.find( orientation );
      if ( it != robot_heightmap_cache_.end() )
        return it->second;
    }
    typename RobotHeightmap<Scalar>::ConstPtr result =
        doComputeRobotHeightmap( resolution_, orientation );
    if ( cache_enabled_ )
      robot_heightmap_cache_.insert( orientation, result );
    return result;
  }

  Scalar resolution() const { return resolution_; }

  hector_math::Vector3<Scalar> centerOfMass() const { return model_->centerOfMass(); }

  typename hector_math::RobotModel<Scalar>::Ptr model() { return model_; }

  typename hector_math::RobotModel<Scalar>::ConstPtr model() const { return model_; }

protected:
  void invalidateHeightmapCache() { heightmap_cache_.clear(); }

private:
  virtual map_bag::HeightmapRef::ConstSharedPtr
  doComputeHeightmap( Scalar resolution, const Eigen::Quaternion<Scalar> &orientation ) const = 0;

  virtual typename RobotHeightmap<Scalar>::ConstPtr
  doComputeRobotHeightmap( Scalar resolution, const Eigen::Quaternion<Scalar> &orientation ) const = 0;

  mutable hector_math::QuaternionCache<Scalar, map_bag::HeightmapRef::ConstSharedPtr>
      heightmap_cache_;
  mutable hector_math::QuaternionCache<Scalar, typename RobotHeightmap<Scalar>::ConstPtr>
      robot_heightmap_cache_;
  typename hector_math::RobotModel<Scalar>::Ptr model_;
  Scalar resolution_;
  bool cache_enabled_ = true;
};
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_ROBOT_HEIGHTMAP_PROVIDER_H
