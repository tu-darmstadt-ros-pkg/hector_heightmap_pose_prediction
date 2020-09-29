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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_GEOMETRIES_IMPL_HPP
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_GEOMETRIES_IMPL_HPP

#include "hector_heightmap_pose_prediction/heightmap_math/cylinder.h"
#include "hector_heightmap_pose_prediction/heightmap_math/geometries.h"
#include "hector_heightmap_pose_prediction/heightmap_math/helpers.h"
#include "hector_heightmap_pose_prediction/heightmap_math/rectangle.h"
#include <hector_math/iterators/circle_iterator.h>

namespace hector_heightmap_pose_prediction
{
namespace heightmap_math
{

// Please note that all ifs comparing to the value in the heightmap are deliberately flipped because
// comparisons with nan are always false which is the initial value for each entry in the heightmap
template<typename Scalar>
inline bool insertGeometryIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                         const Scalar resolution, const urdf::Geometry &geometry,
                                         const hector_math::Isometry3<Scalar> &transform,
                                         Scalar min_overlap )
{
  switch ( geometry.type ) {
  case urdf::Geometry::BOX: {
    assert( dynamic_cast<const urdf::Box *>( &geometry ) != nullptr &&
            "Box geometry could not be cast to urdf::Box!" );
    auto box = static_cast<const urdf::Box *>( &geometry );
    insertBoxIntoHeightmap<Scalar>(
        heightmap, resolution, hector_math::Vector3<Scalar>( box->dim.x, box->dim.y, box->dim.z ),
        transform, min_overlap );
    return true;
  }
  case urdf::Geometry::CYLINDER: {
    assert( dynamic_cast<const urdf::Cylinder *>( &geometry ) != nullptr &&
            "Cylinder geometry could not be cast to urdf::Cylinder!" );
    auto cylinder = static_cast<const urdf::Cylinder *>( &geometry );
    insertCylinderIntoHeightmap<Scalar>( heightmap, resolution, cylinder->radius, cylinder->length,
                                         transform, min_overlap );
    return true;
  }
  case urdf::Geometry::SPHERE: {
    assert( dynamic_cast<const urdf::Sphere *>( &geometry ) != nullptr &&
            "Sphere geometry could not be cast to urdf::Sphere!" );
    auto sphere = static_cast<const urdf::Sphere *>( &geometry );
    insertSphereIntoHeightmap<Scalar>( heightmap, resolution, sphere->radius, transform, min_overlap );
    return true;
  }
  case urdf::Geometry::MESH:
    return false;
    auto mesh = dynamic_cast<const urdf::Mesh *>( &geometry );
    if ( mesh == nullptr )
      return false;
    // TODO Adding support for meshes would be cool I guess
  }
  return false;
}

template<typename Scalar>
inline void insertBoxIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                    Scalar resolution, const hector_math::Vector3<Scalar> &dimensions,
                                    const hector_math::Isometry3<Scalar> &transform,
                                    Scalar min_overlap )
{
  hector_math::Vector3<Scalar> dim_2 = dimensions / 2;
  // We store the corners of the rectangle such that
  //   3,-----------, 5
  //   /           /|
  // 1/__________7/ |
  //  |           | / 4
  // 0|__________6|/
  // The advantage of this storage order is that every three numbers in a row (n, n+1, n+2) form a side
  // and every three even or odd numbers in a row (n, n+2, n+4) form a side.
  // That means if 2 numbers in a row (n, n+1) are the lowest corners after the transformation, we get the two downward
  // facing sides as (n-1, n, n+1) and (n, n+1, n+2).
  Eigen::Matrix<Scalar, 3, 8> corners;
  // @formatter:off
  corners << dim_2.x(), dim_2.x(), -dim_2.x(), -dim_2.x(), -dim_2.x(), -dim_2.x(), dim_2.x(),
      dim_2.x(), dim_2.y(), -dim_2.y(), dim_2.y(), -dim_2.y(), dim_2.y(), -dim_2.y(), dim_2.y(),
      -dim_2.y(), -dim_2.z(), -dim_2.z(), -dim_2.z(), -dim_2.z(), dim_2.z(), dim_2.z(), dim_2.z(),
      dim_2.z();
  // @formatter:on
  Eigen::Matrix<Scalar, 3, 8> transformed_corners =
      transform * corners; // TODO Maybe directly storing only z is faster
  Eigen::Index lowest_corner_indices[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
  std::sort( lowest_corner_indices, lowest_corner_indices + 8,
             [&transformed_corners]( Eigen::Index a, Eigen::Index b ) {
               return transformed_corners( 2, a ) < transformed_corners( 2, b );
             } );
  const Scalar min_z = transformed_corners( 2, lowest_corner_indices[0] );
  if ( transformed_corners( 2, lowest_corner_indices[2] ) - min_z <
       1E-3 ) { // z difference of 3 lowest corners less than 1 mm
    // 3 corners have approx same z value -> one side relevant only
    // Now, we need to get the basis for this side with a, b and c such that any x = a + k1 * (b -
    // a) + k2 * (c - a) with k1 and k2 between 0 and 1 is inside the rectangle.
    std::sort( lowest_corner_indices, lowest_corner_indices + 4 );
    if ( isOdd( lowest_corner_indices[0] ) == isOdd( lowest_corner_indices[3] ) ) {
      // highest and lowest index are both odd or even, top or bottom side
      insertConstantRectangleIntoHeightmap<Scalar>(
          heightmap, resolution, transformed_corners.col( lowest_corner_indices[1] ),
          transformed_corners.col( lowest_corner_indices[0] ),
          transformed_corners.col( lowest_corner_indices[2] ), min_overlap );
    } else {
      // One of the other sides
      insertConstantRectangleIntoHeightmap<Scalar>(
          heightmap, resolution, transformed_corners.col( lowest_corner_indices[2] ),
          transformed_corners.col( lowest_corner_indices[0] ),
          transformed_corners.col( lowest_corner_indices[3] ), min_overlap );
    }
    return;
  }
  if ( transformed_corners( 2, lowest_corner_indices[1] ) - min_z < 1E-3 ) {
    // 2 corners have approx same z value -> two sides relevant
    Eigen::Index high_index = lowest_corner_indices[0], low_index = lowest_corner_indices[1];
    Eigen::Index side_index_0, side_index_1;
    if ( isOdd( high_index - low_index ) ) // corner indices are one apart
    {
      // In theory, we would have to make sure that high index = low index + 1 mod 8 but with our numeration, the
      // combination 7, 0, can not happen in the two low corner case, hence a simple comparison is enough
      if ( high_index < low_index )
        std::swap( high_index, low_index );
      assert( ( ( low_index + 1 ) & 0x7 ) ==
              high_index ); // since 8 is a power of 2 we can do modulo using a bit mask
      side_index_0 = ( high_index + 6 ) & 0x7; // +6 = -2 mod 8
      side_index_1 = ( high_index + 2 ) & 0x7;
    } else // corner indices are two apart
    {
      if ( ( ( low_index + 2 ) & 0x7 ) != high_index )
        std::swap( high_index, low_index );
      assert( ( ( low_index + 2 ) & 0x7 ) == high_index );
      side_index_0 = ( high_index + 2 ) & 0x7;
      side_index_1 = isOdd( high_index ) ? ( high_index + 7 ) & 0x7
                                         : ( high_index + 1 ) & 0x7; // +7 = -1 mod 8
    }
    insertRectangleIntoHeightmap<Scalar>( heightmap, resolution,
                                          transformed_corners.col( high_index ),
                                          transformed_corners.col( low_index ),
                                          transformed_corners.col( side_index_0 ), min_overlap );
    insertRectangleIntoHeightmap<Scalar>( heightmap, resolution,
                                          transformed_corners.col( high_index ),
                                          transformed_corners.col( low_index ),
                                          transformed_corners.col( side_index_1 ), min_overlap );
    return;
  }
  // We have 3 relevant sides
  // For clarity, any +x where x is greater than 4 is a -(8-x) in our modulo 8 space
  const Eigen::Index lowest_corner_index = lowest_corner_indices[0];
  insertRectangleIntoHeightmap<Scalar>(
      heightmap, resolution, transformed_corners.col( lowest_corner_index ),
      transformed_corners.col( ( lowest_corner_index + 6 ) & 0x7 ),
      transformed_corners.col( ( lowest_corner_index + 2 ) & 0x7 ), min_overlap );
  if ( isOdd( lowest_corner_index ) ) {
    insertRectangleIntoHeightmap<Scalar>(
        heightmap, resolution, transformed_corners.col( lowest_corner_index ),
        transformed_corners.col( ( lowest_corner_index + 6 ) & 0x7 ),
        transformed_corners.col( ( lowest_corner_index + 7 ) & 0x7 ), min_overlap );
    insertRectangleIntoHeightmap<Scalar>(
        heightmap, resolution, transformed_corners.col( lowest_corner_index ),
        transformed_corners.col( ( lowest_corner_index + 7 ) & 0x7 ),
        transformed_corners.col( ( lowest_corner_index + 2 ) & 0x7 ), min_overlap );
  } else {
    insertRectangleIntoHeightmap<Scalar>(
        heightmap, resolution, transformed_corners.col( lowest_corner_index ),
        transformed_corners.col( ( lowest_corner_index + 6 ) & 0x7 ),
        transformed_corners.col( ( lowest_corner_index + 1 ) & 0x7 ), min_overlap );
    insertRectangleIntoHeightmap<Scalar>(
        heightmap, resolution, transformed_corners.col( lowest_corner_index ),
        transformed_corners.col( ( lowest_corner_index + 1 ) & 0x7 ),
        transformed_corners.col( ( lowest_corner_index + 2 ) & 0x7 ), min_overlap );
  }
}

template<typename Scalar, ComputationMode MODE>
inline void insertSphereIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                       Scalar resolution, Scalar radius,
                                       const hector_math::Isometry3<Scalar> &transform,
                                       Scalar min_overlap )
{
  using namespace hector_math;
  if ( MODE == computation_modes::Exact ) {
    const Scalar overlap_r = min_overlap * resolution;
    const Scalar resolution_2 = resolution / 2.0f;
    const hector_math::Vector3<Scalar> &center = transform.translation();
    const Scalar min_z = center.z() - radius;
    const Eigen::Index min_y =
        std::max<Eigen::Index>( 0, std::floor( ( center.y() - radius ) / resolution + min_overlap ) );
    const Eigen::Index max_y = std::min<Eigen::Index>(
        heightmap.cols() - 1, std::floor( ( center.y() + radius ) / resolution - min_overlap ) );
    const Scalar radius_squared = square( radius );
    for ( Eigen::Index y = min_y; y <= max_y; ++y ) {
      // Find y closest to center in cell
      Scalar yr = y * resolution + resolution_2;
      Scalar yr_ind = yr;
      if ( yr <= center.y() - resolution_2 ) {
        yr += resolution_2;
        yr_ind = yr - overlap_r;
      } else if ( yr >= center.y() + resolution_2 ) {
        yr -= resolution_2;
        yr_ind = yr + overlap_r;
      } else {
        yr = center.y();
        const Scalar pos_in_cell = yr / resolution - y;
        if ( pos_in_cell < min_overlap )
          yr_ind = y * resolution + overlap_r;
        else if ( pos_in_cell > min_overlap )
          yr_ind = ( y + 1 ) * resolution - overlap_r;
        else
          yr_ind = yr;
      }
      // Formula of a circle is: r^2 = x^2 + y^2 ==> x = +/- sqrt(r^2 - y^2) which we can use to get min x and max x
      const Scalar r_y = radius_squared - square( yr - center.y() );
      const Scalar width =
          std::sqrt( radius_squared - square( yr_ind - center.y() ) ); // Includes overlap reduction
      const Eigen::Index min_x = std::max<Eigen::Index>(
          0, std::floor( ( center.x() - width ) / resolution + min_overlap ) );
      const Eigen::Index max_x = std::min<Eigen::Index>(
          heightmap.rows() - 1, std::floor( ( center.x() + width ) / resolution - min_overlap ) );
      for ( Eigen::Index x = min_x; x <= max_x; ++x ) {
        Scalar &val = heightmap( x, y );
        if ( val <= min_z )
          continue;
        // Find x closest to center in cell
        Scalar xr = x * resolution + resolution_2;
        if ( xr <= center.x() - resolution_2 )
          xr += resolution_2;
        else if ( xr >= center.x() + resolution_2 )
          xr -= resolution_2;
        else
          xr = center.x();
        // In 3D formula of sphere is r^2 = x^2 + y^2 + z^2, we're interested in z^2 so ==> z = +/- sqrt(r^2 - x^2 - y^2)
        const Scalar z = center.z() - std::sqrt( r_y - square( xr - center.x() ) );
        if ( val <= z )
          continue;
        val = z;
      }
    }
  } else {
    const Scalar resolution_2 = resolution / 2.0f;
    const hector_math::Vector3<Scalar> &center = transform.translation();
    const Scalar min_z = center.z() - radius;
    const Eigen::Index min_y =
        std::max<Eigen::Index>( 0, std::floor( ( center.y() - radius ) / resolution + min_overlap ) );
    const Eigen::Index max_y = std::min<Eigen::Index>(
        heightmap.cols() - 1, std::floor( ( center.y() + radius ) / resolution - min_overlap ) );
    const Scalar radius_squared = square( radius );
    for ( Eigen::Index y = min_y; y <= max_y; ++y ) {
      // Find y closest to center in cell
      Scalar yr = y * resolution + resolution_2;
      // Formula of a circle is: r^2 = x^2 + y^2 ==> x = +/- sqrt(r^2 - y^2) which we can use to get min x and max x
      const Scalar r_y = radius_squared - square( yr - center.y() );
      const Scalar width = std::sqrt( r_y ); // Includes overlap reduction
      const Eigen::Index min_x = std::max<Eigen::Index>(
          0, std::floor( ( center.x() - width ) / resolution + min_overlap ) );
      const Eigen::Index max_x = std::min<Eigen::Index>(
          heightmap.rows() - 1, std::floor( ( center.x() + width ) / resolution - min_overlap ) );
      for ( Eigen::Index x = min_x; x <= max_x; ++x ) {
        Scalar &val = heightmap( x, y );
        if ( val <= min_z )
          continue;
        // Find x closest to center in cell
        Scalar xr = x * resolution + resolution_2;
        // In 3D formula of sphere is r^2 = x^2 + y^2 + z^2, we're interested in z^2 so ==> z = +/- sqrt(r^2 - x^2 - y^2)
        const Scalar z = center.z() - std::sqrt( r_y - square( xr - center.x() ) );
        if ( val <= z )
          continue;
        val = z;
      }
    }
  }
}

template<typename Scalar>
inline void insertCylinderIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                         Scalar resolution, Scalar radius, Scalar length,
                                         const hector_math::Isometry3<Scalar> &transform,
                                         Scalar min_overlap )
{
  using namespace hector_math;
  const Scalar projected_z_length = transform.linear()( 2, 2 );
  if ( std::abs( projected_z_length ) > 1 - 1E-6 ) {
    // Projection is a circle
    Vector3<Scalar> bottom = transform.translation();
    bottom.z() -= length / 2;
    insertCylinderCircleProjectionIntoHeightmap<Scalar>( heightmap, resolution, bottom, radius,
                                                         min_overlap );
    return;
  }

  Vector3<Scalar> bottom = -length / 2 * transform.linear().col( 2 ) + transform.translation();
  Vector3<Scalar> top = length / 2 * transform.linear().col( 2 ) + transform.translation();
  if ( std::abs( projected_z_length ) < 1E-6 ) {
    // Projection is rectangle
    insertCylinderRectangleProjectionIntoHeightmap<Scalar>( heightmap, resolution, bottom, top,
                                                            radius, min_overlap );
  } else {
    insertCylinderIntoHeightmap<Scalar>( heightmap, resolution, bottom, top, radius, min_overlap );
  }
}
} // namespace heightmap_math
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_GEOMETRIES_IMPL_HPP
