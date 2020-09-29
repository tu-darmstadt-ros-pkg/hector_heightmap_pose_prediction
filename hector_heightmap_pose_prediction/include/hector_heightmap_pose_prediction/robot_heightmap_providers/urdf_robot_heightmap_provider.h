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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_URDF_ROBOT_HEIGHTMAP_PROVIDER_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_URDF_ROBOT_HEIGHTMAP_PROVIDER_H

#include "hector_heightmap_pose_prediction/heightmap_math/types.h"
#include "hector_heightmap_pose_prediction/robot_heightmap_provider.h"
#include <hector_math_ros/urdf/robot_model.hpp>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <urdf/model.h>

namespace hector_heightmap_pose_prediction
{

template<typename Scalar>
struct UrdfRobotHeightmapGenerationSettings {
  std::vector<std::string> link_whitelist;
  std::vector<std::string> link_blacklist;
  //! Fall back on visual elements if link has no collision elements
  bool fallback_on_visual = false;
  //! How much a link has to overlap with a heightmap cell to be considered in % (0.1 is 10% of the cell size)
  Scalar min_overlap = 0.1;
};

template<typename Scalar>
class UrdfRobotHeightmapProvider : public RobotHeightmapProvider<Scalar>
{
public:
  typedef std::shared_ptr<UrdfRobotHeightmapProvider<Scalar>> Ptr;
  typedef std::shared_ptr<const UrdfRobotHeightmapProvider<Scalar>> ConstPtr;

  explicit UrdfRobotHeightmapProvider( Scalar resolution, urdf::ModelConstSharedPtr model,
                                       std::unordered_map<std::string, Scalar> joint_states = {} )
      : RobotHeightmapProvider<Scalar>( resolution,
                                        std::make_shared<hector_math::UrdfRobotModel<Scalar>>(
                                            std::move( model ), std::move( joint_states ) ) )
  {
  }

  explicit UrdfRobotHeightmapProvider( Scalar resolution,
                                       typename hector_math::UrdfRobotModel<Scalar>::Ptr model )
      : RobotHeightmapProvider<Scalar>( resolution, std::move( model ) )
  {
  }

  typename hector_math::UrdfRobotModel<Scalar>::Ptr urdfModel()
  {
    return std::static_pointer_cast<hector_math::UrdfRobotModel<Scalar>>(
        RobotHeightmapProvider<Scalar>::model() );
  }

  typename hector_math::UrdfRobotModel<Scalar>::ConstPtr urdfModel() const
  {
    return std::static_pointer_cast<const hector_math::UrdfRobotModel<Scalar>>(
        RobotHeightmapProvider<Scalar>::model() );
  }

  //! Replaces the heightmap generation settings and clears the cached heightmaps (which were
  //! built under the old settings). With a non-empty link_whitelist only the listed links
  //! contribute their collision geometry to the robot heightmap; an empty whitelist keeps all
  //! links. Mass and center of mass are unaffected (they come from the model's inertials).
  void setHeightmapGenerationSettings( UrdfRobotHeightmapGenerationSettings<Scalar> settings )
  {
    heightmap_generation_settings_ = std::move( settings );
    link_whitelist_ =
        std::unordered_set<std::string>( heightmap_generation_settings_.link_whitelist.begin(),
                                         heightmap_generation_settings_.link_whitelist.end() );
    this->invalidateHeightmapCache();
  }

  const UrdfRobotHeightmapGenerationSettings<Scalar> &heightmapGenerationSettings() const
  {
    return heightmap_generation_settings_;
  }

private:
  map_bag::HeightmapRef::ConstSharedPtr
  doComputeHeightmap( Scalar resolution, const Eigen::Quaternion<Scalar> &orientation ) const final;

  typename RobotHeightmap<Scalar>::ConstPtr
  doComputeRobotHeightmap( Scalar, const Eigen::Quaternion<Scalar> & ) const final
  {
    return nullptr; // TODO
  }

private:
  UrdfRobotHeightmapGenerationSettings<Scalar> heightmap_generation_settings_;
  //! link_whitelist resolved to a set for O(1) per-link lookup during rasterization. Empty means
  //! "all links" (see doComputeHeightmap). Kept in sync with the settings by the setter.
  std::unordered_set<std::string> link_whitelist_;
};
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_URDF_ROBOT_HEIGHTMAP_PROVIDER_H

#include "hector_heightmap_pose_prediction/robot_heightmap_providers/urdf_robot_heightmap_provider_impl.hpp"
