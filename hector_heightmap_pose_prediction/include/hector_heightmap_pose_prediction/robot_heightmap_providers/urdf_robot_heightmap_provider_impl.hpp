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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_URDF_ROBOT_HEIGHTMAP_PROVIDER_IMPL_HPP
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_URDF_ROBOT_HEIGHTMAP_PROVIDER_IMPL_HPP

#include "hector_heightmap_pose_prediction/heightmap_math/geometries.h"
#include "hector_heightmap_pose_prediction/robot_heightmap_providers/urdf_robot_heightmap_provider.h"
#include <hector_math/shapes/bounding_box.h>
#include <hector_math_ros/urdf/conversions.hpp>
#include <string>
#include <unordered_set>

namespace hector_heightmap_pose_prediction
{

namespace impl
{
template<typename Scalar>
void insertLinkInHeightmap( const typename hector_math::UrdfRobotModel<Scalar>::LinkTree &root,
                            const std::vector<Scalar> &joint_positions,
                            const hector_math::Isometry3<Scalar> &transform,
                            Eigen::Ref<hector_math::GridMap<float>> height_map, float resolution,
                            const std::unordered_set<std::string> *link_whitelist = nullptr )
{
  // A null whitelist means "all links". Otherwise only links named in the whitelist contribute
  // their geometry, but children are always recursed so a whitelisted link below a non-whitelisted
  // one is still inserted (the whitelist filters geometry, not the kinematic tree).
  if ( link_whitelist == nullptr || link_whitelist->count( root.name ) != 0 ) {
    for ( const typename hector_math::UrdfRobotModel<Scalar>::LinkGeometry &geometry :
          root.geometries ) {
      const hector_math::Isometry3<float> geometry_transform =
          ( transform * geometry.origin ).template cast<float>();
      const hector_math::Vector3<float> dims = geometry.dims.template cast<float>();
      switch ( geometry.type ) {
      case urdf::Geometry::BOX:
        heightmap_math::insertBoxIntoHeightmap<float>( height_map, resolution, dims,
                                                       geometry_transform, 0.1f );
        break;
      case urdf::Geometry::CYLINDER:
        heightmap_math::insertCylinderIntoHeightmap<float>( height_map, resolution, dims.x(),
                                                            dims.z(), geometry_transform, 0.1f );
        break;
      case urdf::Geometry::SPHERE:
        heightmap_math::insertSphereIntoHeightmap<float>( height_map, resolution, dims.x(),
                                                          geometry_transform, 0.1f );
        break;
      }
    }
  }
  for ( const typename hector_math::UrdfRobotModel<Scalar>::Joint &child : root.children ) {
    insertLinkInHeightmap<Scalar>( child.child_link, joint_positions,
                                   transform * child.getTransform( joint_positions ), height_map,
                                   resolution, link_whitelist );
  }
}
} // namespace impl

template<typename Scalar>
map_bag::HeightmapRef::ConstSharedPtr UrdfRobotHeightmapProvider<Scalar>::doComputeHeightmap(
    Scalar resolution, const Eigen::Quaternion<Scalar> &orientation ) const
{
  using namespace hector_math;
  // Get bounding box for dimension
  hector_math::Isometry3<Scalar> transform = hector_math::Isometry3<Scalar>::Identity();
  transform.rotate( orientation );
  Eigen::AlignedBox<Scalar, 3> bb =
      transformBoundingBox<Scalar>( this->model()->axisAlignedBoundingBox(), transform );
  const Scalar height = bb.sizes().x();
  const auto rows = static_cast<Eigen::Index>( std::ceil( height / resolution ) );
  const Scalar width = bb.sizes().y();
  const auto cols = static_cast<Eigen::Index>( std::ceil( width / resolution ) );

  // Offset is the offset from the heightmaps origin (center) to the origin of the URDF (0, 0, 0)
  // Center of heightmap = Center of URDF + offset in x/y to put robot in center of heightmap
  hector_math::Vector3<Scalar> center_bb = bb.center();
  center_bb.z() = 0;
  const float resolution_f = static_cast<float>( resolution );
  GridMap<float> map_data =
      GridMap<float>::Constant( rows, cols, std::numeric_limits<float>::quiet_NaN() );
  auto result =
      std::make_shared<map_bag::Heightmap>( map_data, static_cast<double>( resolution ),
                                            center_bb.template topRows<2>().template cast<double>(),
                                            urdfModel()->urdfModel().getRoot()->name );
#ifdef EIGEN_RUNTIME_NO_MALLOC
  // There shouldn't be any allocs in this code
  bool malloc_was_allowed = Eigen::internal::is_malloc_allowed();
  Eigen::internal::set_is_malloc_allowed( false );
#endif
  transform.translation() =
      hector_math::Vector3<Scalar>( rows * resolution / 2.f, cols * resolution / 2.f, 0 ) - center_bb;

  // Empty whitelist => nullptr => every link contributes (previous behavior). The set was resolved
  // from the settings by setHeightmapGenerationSettings, so no allocation happens here.
  const std::unordered_set<std::string> *link_whitelist =
      link_whitelist_.empty() ? nullptr : &link_whitelist_;
  impl::insertLinkInHeightmap<Scalar>( urdfModel()->linkTree(), urdfModel()->jointPositions(),
                                       transform, result->map(), resolution_f, link_whitelist );

#ifdef EIGEN_RUNTIME_NO_MALLOC
  Eigen::internal::set_is_malloc_allowed( malloc_was_allowed );
#endif
  return result;
}

} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_URDF_ROBOT_HEIGHTMAP_PROVIDER_IMPL_HPP
