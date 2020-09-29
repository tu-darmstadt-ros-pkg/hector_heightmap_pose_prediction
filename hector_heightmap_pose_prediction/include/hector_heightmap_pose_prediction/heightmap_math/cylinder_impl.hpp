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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_CYLINDER_IMPL_HPP
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_CYLINDER_IMPL_HPP

#include "hector_heightmap_pose_prediction/heightmap_math/cylinder.h"
#include "hector_heightmap_pose_prediction/heightmap_math/helpers.h"
#include "hector_heightmap_pose_prediction/heightmap_math/rectangle_scanline_iterator.h"

namespace hector_heightmap_pose_prediction
{
namespace heightmap_math
{

template<typename Scalar>
inline void insertCylinderCircleProjectionIntoHeightmap(
    Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, Scalar resolution,
    const hector_math::Vector3<Scalar> &bottom, Scalar radius, Scalar min_overlap )
{
  const Scalar z = bottom.z();
  const Scalar resolution_2 = resolution / 2.0f;
  const Eigen::Index min_y =
      std::max<Eigen::Index>( 0, std::floor( ( bottom.y() - radius ) / resolution + min_overlap ) );
  const Eigen::Index max_y = std::min<Eigen::Index>(
      heightmap.cols() - 1, std::floor( ( bottom.y() + radius ) / resolution - min_overlap ) );
  const Scalar radius_squared = square( radius );
  for ( Eigen::Index y = min_y; y <= max_y; ++y ) {
    // Find y closest to center in cell
    Scalar yr = y * resolution + resolution_2;
    if ( yr <= bottom.y() - resolution_2 )
      yr += resolution_2;
    else if ( yr >= bottom.y() + resolution_2 )
      yr -= resolution_2;
    else
      yr = bottom.y();
    // Formula of a circle is: r^2 = x^2 + y^2 ==> x = +/- sqrt(r^2 - y^2) which we can use to get min x and max x
    const Scalar r_y = radius_squared - square( yr - bottom.y() );
    const Scalar width = std::sqrt( r_y );
    const Eigen::Index min_x =
        std::max<Eigen::Index>( 0, std::floor( ( bottom.x() - width ) / resolution + min_overlap ) );
    const Eigen::Index max_x = std::min<Eigen::Index>(
        heightmap.rows() - 1, std::floor( ( bottom.x() + width ) / resolution - min_overlap ) );
    for ( Eigen::Index x = min_x; x <= max_x; ++x ) {
      Scalar val = heightmap( x, y );
      if ( val <= z )
        continue;
      heightmap( x, y ) = z;
    }
  }
}

template<typename Scalar>
inline void processScanlineLine( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, Eigen::Index y,
                                 Eigen::Index min_x_index, Eigen::Index max_x_index,
                                 const Scalar &bottom_z, Scalar radius )
{
  Scalar val = bottom_z - radius;
  for ( Eigen::Index x = min_x_index; x <= max_x_index; ++x ) {
    if ( heightmap( x, y ) <= val )
      continue;
    heightmap( x, y ) = val;
  }
}

template<typename Scalar>
inline void processScanLine( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                             const Scalar resolution, Eigen::Index y, Eigen::Index min_x_index,
                             Eigen::Index max_x_index, Eigen::Index min_center_axis_x,
                             Eigen::Index max_center_axis_x, const Scalar bottom_z, Scalar radius,
                             bool positive_x,
                             const NormalizedLineEquation<Scalar> &central_line_equation )
{
  if ( radius < 1E-3 ) {
    // Degenerate case where we essentially have a line
    processScanlineLine( heightmap, y, min_x_index, max_x_index, bottom_z, radius );
    return;
  }
  if ( min_center_axis_x < min_x_index )
    min_center_axis_x = min_x_index;
  if ( min_center_axis_x > max_x_index )
    min_center_axis_x = max_x_index + 1;
  if ( max_center_axis_x > max_x_index )
    max_center_axis_x = max_x_index;
  const Scalar radius2 = radius * radius;

  // We use the distance to line formula |a*x_0+b*y_0+c|/sqrt(a^2+b^2) which given our normalized line equation
  // simplifies to |a*x_0+b*y_0+c|, if the line goes in positive x direction, the minimal distance will be at
  // the bottom right corner for the left of the line indices, otherwise it will be the top right corner
  Scalar d = central_line_equation.a * ( min_x_index + 1 ) * resolution +
             central_line_equation.b * ( positive_x ? y : y + 1 ) * resolution +
             central_line_equation.c;
  Eigen::Index x = min_x_index;
  for ( ; x < min_center_axis_x; ++x ) {
    const Scalar d2 = std::max<Scalar>( d * d, 0 );
    Scalar val = bottom_z - ( d2 > radius2 ? 0 : std::sqrt( radius2 - d2 ) );
    d += central_line_equation.a * resolution;
    if ( heightmap( x, y ) < val )
      continue;
    heightmap( x, y ) = val;
  }
  {
    Scalar val = bottom_z - radius;
    for ( ; x <= max_center_axis_x; ++x ) {
      if ( heightmap( x, y ) < val )
        continue;
      heightmap( x, y ) = val;
    }
  }
  d = -( central_line_equation.a * x * resolution +
         central_line_equation.b * ( positive_x ? y + 1 : y ) * resolution + central_line_equation.c );
  for ( ; x <= max_x_index; ++x ) {
    const Scalar d2 = std::max<Scalar>( d * d, 0 );
    Scalar val = bottom_z - ( d2 > radius2 ? 0 : std::sqrt( radius2 - d2 ) );
    d -= central_line_equation.a * resolution;
    if ( heightmap( x, y ) < val )
      continue;
    heightmap( x, y ) = val;
  }
}

template<typename Scalar>
inline void insertCylinderRectangleProjectionIntoHeightmap(
    Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, Scalar resolution,
    const hector_math::Vector3<Scalar> &bottom_in, const hector_math::Vector3<Scalar> &top_in,
    Scalar radius, Scalar min_overlap )
{
  const hector_math::Vector3<Scalar> &top = top_in.y() > bottom_in.y() ? top_in : bottom_in;
  const hector_math::Vector3<Scalar> &bottom = top_in.y() > bottom_in.y() ? bottom_in : top_in;
  assert( std::abs( top.z() - bottom.z() ) < 1E-3 &&
          "This method is only valid if the central axis is parallel to the X-Y-plane." );
  assert( bottom.y() <= top.y() );
  // We'll use the rectangle representation: p = p0 + a * u + b * v with a,b in [0.0,1.0]
  const hector_math::Vector3<Scalar> &v = top - bottom;
  const hector_math::Vector3<Scalar> u =
      hector_math::Vector3<Scalar>( v.x() < 0 ? v.y() : -v.y(), v.x() < 0 ? -v.x() : v.x(), 0 )
          .normalized();
  assert( v.y() >= 0 );
  assert( u.y() >= 0 );

  using RectangleIterator = RectangleScanlineIterator<hector_math::Vector2<Scalar>>;
  RectangleIterator rectangle_iterator(
      ( bottom.template topRows<2>() - radius * u.template topRows<2>() ) / resolution,
      ( bottom.template topRows<2>() + radius * u.template topRows<2>() ) / resolution,
      ( top.template topRows<2>() - radius * u.template topRows<2>() ) / resolution, min_overlap );

  // Determine y indices for iteration and return if rectangle is entirely out of the heightmap
  Eigen::Index bottom_y = std::floor( rectangle_iterator.lowest().y() + min_overlap );
  if ( bottom_y >= heightmap.cols() )
    return;
  Eigen::Index top_y = std::floor( rectangle_iterator.highest().y() - min_overlap );
  if ( top_y < 0 )
    return;

  const NormalizedLineEquation<Scalar> central_line_equation( bottom.template topRows<2>(),
                                                              top.template topRows<2>() );
  // The central axis of the cylinder used to obtain the distance to the central axis
  typename RectangleIterator::Line central_axis_line( bottom.template topRows<2>(),
                                                      top.template topRows<2>(), 0 );

  rectangle_iterator.init( bottom_y < 0 ? 0 : bottom_y );
  typename RectangleIterator::LineState center_state(
      central_axis_line, bottom.template topRows<2>() / resolution, rectangle_iterator.y() );

  const Eigen::Index max_y = top_y >= heightmap.cols() ? heightmap.cols() - 1 : top_y;
  while ( rectangle_iterator.hasNext() && rectangle_iterator.y() < max_y ) {
    rectangle_iterator.next();
    ++center_state;
    processScanLine( heightmap, resolution, rectangle_iterator.y(),
                     std::max<Eigen::Index>( 0, rectangle_iterator.minX() ),
                     std::min<Eigen::Index>( rectangle_iterator.maxX(), heightmap.rows() - 1 ),
                     center_state.x - central_axis_line.offset,
                     center_state.x + central_axis_line.offset, bottom.z(), radius,
                     central_axis_line.increment > 0, central_line_equation );
  }
}

template<typename Scalar>
inline void processScanlineLine( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                 Scalar resolution, Eigen::Index y, Eigen::Index min_x_index,
                                 Eigen::Index max_x_index, const hector_math::Vector3<Scalar> &bottom,
                                 const hector_math::Vector3<Scalar> &central_axis, Scalar radius )
{
  Scalar d_line = central_axis.x() * ( min_x_index + 0.5 ) * resolution +
                  central_axis.y() * ( y + 0.5 ) * resolution;
  for ( Eigen::Index x = min_x_index; x <= max_x_index; ++x ) {
    Scalar val = bottom.z() - radius +
                 std::min<Scalar>( 1, std::max<Scalar>( 0, d_line ) ) * central_axis.z();
    d_line += central_axis.x() * resolution;
    if ( heightmap( x, y ) <= val )
      continue;
    heightmap( x, y ) = val;
  }
}

template<typename Scalar>
inline void processScanLine( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                             const Scalar resolution, const Eigen::Index y,
                             const Eigen::Index min_x_index, const Eigen::Index max_x_index,
                             Eigen::Index min_center_axis_x, Eigen::Index max_center_axis_x,
                             const hector_math::Vector3<Scalar> &bottom,
                             const hector_math::Vector3<Scalar> &central_axis, const Scalar radius,
                             const Scalar inv_sin_gamma, const Scalar inv_tan_gamma_norm,
                             const NormalizedLineEquation<Scalar> &central_line_equation )
{
  if ( radius < 1E-3 ) {
    // Degenerate case where we essentially have a line
    processScanlineLine( heightmap, resolution, y, min_x_index, max_x_index, bottom, central_axis,
                         radius );
    return;
  }
  if ( min_center_axis_x < min_x_index )
    min_center_axis_x = min_x_index;
  else if ( min_center_axis_x > max_x_index )
    min_center_axis_x = max_x_index + 1; // For the condition of the first loop
  if ( max_center_axis_x > max_x_index )
    max_center_axis_x = max_x_index;
  const Scalar radius2 = radius * radius;

  // We use the distance to line formula |a*x_0+b*y_0+c|/sqrt(a^2+b^2) which given our normalized line equation
  // simplifies to |a*x_0+b*y_0+c|, if the line goes in positive x direction, the minimal distance will be at
  // the bottom right corner for the left of the line indices, otherwise it will be the top right corner
  Scalar d_center = central_line_equation.a * ( min_x_index + 0.5 ) * resolution +
                    central_line_equation.b * ( y + 0.5 ) * resolution + central_line_equation.c;
  Eigen::Index x = min_x_index;
  // Additionally we project the cell location on the central axis to obtain the z-difference
  const Scalar xy_norm = central_axis.template topRows<2>().squaredNorm();
  Scalar d_line = ( central_axis.x() * ( ( x + 0.5 ) * resolution - bottom.x() ) +
                    central_axis.y() * ( ( y + 0.5 ) * resolution - bottom.y() ) ) /
                  xy_norm;
  Scalar d_line_inc = central_axis.x() * resolution / xy_norm;
  for ( ; x < min_center_axis_x; ++x ) {
    const Scalar d_center2 = d_center * d_center;
    const Scalar r = d_center2 > radius2 ? 0 : std::sqrt( radius2 - d_center2 );
    Scalar val = bottom.z() +
                 std::max( r * inv_tan_gamma_norm, std::min( 1 + r * inv_tan_gamma_norm, d_line ) ) *
                     central_axis.z() -
                 inv_sin_gamma * r;
    d_center += central_line_equation.a * resolution;
    d_line += d_line_inc;
    if ( heightmap( x, y ) <= val )
      continue;
    heightmap( x, y ) = val;
  }
  {
    const Scalar d_line_min = radius * inv_tan_gamma_norm;
    const Scalar d_line_max = 1 + d_line_min;
    for ( ; x <= max_center_axis_x; ++x ) {
      Scalar val = bottom.z() - inv_sin_gamma * radius +
                   std::max( d_line_min, std::min( d_line_max, d_line ) ) * central_axis.z();
      d_line += d_line_inc;
      if ( heightmap( x, y ) <= val )
        continue;
      heightmap( x, y ) = val;
    }
  }
  d_center = -( central_line_equation.a * ( x + 0.5 ) * resolution +
                central_line_equation.b * ( y + 0.5 ) * resolution + central_line_equation.c );
  for ( ; x <= max_x_index; ++x ) {
    const Scalar d_center2 = d_center * d_center;
    const Scalar r = d_center2 > radius2 ? 0 : std::sqrt( radius2 - d_center2 );
    Scalar val = bottom.z() +
                 std::max( r * inv_tan_gamma_norm, std::min( 1 + r * inv_tan_gamma_norm, d_line ) ) *
                     central_axis.z() -
                 inv_sin_gamma * r;
    d_center -= central_line_equation.a * resolution;
    d_line += d_line_inc;
    if ( heightmap( x, y ) <= val )
      continue;
    heightmap( x, y ) = val;
  }
}

template<typename Scalar>
inline void
processScanLineBottom( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, const Scalar resolution,
                       const Scalar radius, const Scalar cos_gamma,
                       const NormalizedLineEquation<Scalar> &height_axis_equation,
                       const Eigen::Index y, const Eigen::Index min_x_index,
                       const Eigen::Index max_x_index, const hector_math::Vector3<Scalar> &bottom,
                       const hector_math::Vector3<Scalar> &ellipse_height_axis )
{
  Scalar norm = square( ellipse_height_axis.x() ) + square( ellipse_height_axis.y() );
  Scalar k = ( ( min_x_index * resolution - bottom.x() ) * ellipse_height_axis.x() +
               ( y * resolution - bottom.y() ) * ellipse_height_axis.y() ) /
             norm;
  const Scalar inc = resolution * ellipse_height_axis.x() / norm;
  // We need to find the actual max y position for each x starting with y0 for min x, we can use the formula
  // for the non-rotated ellipse here using the distance to the height axis line as x => x^2/a^2+y^2/b^2=1
  // with a = radius and b = cos(gamma) * radius, therefore
  // y = +/- sqrt(b^2 - x^2 * b^2 / a^2) = sqrt(b^2 - x^2 * cos^2(gamma))
  Scalar d_line = height_axis_equation.a * min_x_index * resolution +
                  height_axis_equation.b * y * resolution + height_axis_equation.c;
  if ( std::signbit( ellipse_height_axis.x() ) != std::signbit( ellipse_height_axis.z() ) ) {
    k += inc;
    d_line += height_axis_equation.a * resolution;
  }
  if ( std::signbit( ellipse_height_axis.y() ) != std::signbit( ellipse_height_axis.z() ) ) {
    k += resolution * ellipse_height_axis.y() / norm;
    d_line += height_axis_equation.b * resolution;
  }
  const Scalar rc = std::abs( radius * cos_gamma );
  const Scalar rc2 = square( rc );
  for ( Eigen::Index x = min_x_index; x <= max_x_index; ++x ) {
    Scalar max_k = std::sqrt( rc2 - std::min( rc2, square( d_line * cos_gamma ) ) ) / rc;
    Scalar val =
        bottom.z() + ( k < 0 ? std::max<Scalar>( k, -max_k ) : std::min<Scalar>( k, max_k ) ) *
                         ellipse_height_axis.z();
    k += inc;
    d_line += height_axis_equation.a * resolution;
    if ( heightmap( x, y ) <= val )
      continue;
    heightmap( x, y ) = val;
  }
}

template<typename Scalar>
inline void insertCylinderIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                         Scalar resolution,
                                         const hector_math::Vector3<Scalar> &bottom_in,
                                         const hector_math::Vector3<Scalar> &top_in, Scalar radius,
                                         Scalar min_overlap )
{
  const hector_math::Vector3<Scalar> &ytop = top_in.y() > bottom_in.y() ? top_in : bottom_in;
  const hector_math::Vector3<Scalar> &ybottom = top_in.y() > bottom_in.y() ? bottom_in : top_in;
  assert( ybottom.y() <= ytop.y() );
  // We'll use the rectangle representation: p = p0 + a * u + b * v with a,b in [0.0,1.0]
  const hector_math::Vector3<Scalar> &v = ytop - ybottom;
  const hector_math::Vector3<Scalar> u =
      hector_math::Vector3<Scalar>( v.x() < 0 ? v.y() : -v.y(), v.x() < 0 ? -v.x() : v.x(), 0 )
          .normalized();
  assert( v.y() >= 0 );
  assert( u.y() >= 0 );

  using RectangleIterator = RectangleScanlineIterator<hector_math::Vector2<Scalar>>;
  RectangleIterator rectangle_iterator(
      ( ybottom.template topRows<2>() - radius * u.template topRows<2>() ) / resolution,
      ( ybottom.template topRows<2>() + radius * u.template topRows<2>() ) / resolution,
      ( ytop.template topRows<2>() - radius * u.template topRows<2>() ) / resolution, min_overlap );

  // Angle between unit z-vector and central axis of cylinder
  const Scalar gamma = std::acos( std::abs( v.z() ) / v.norm() );
  const Scalar cos_gamma = std::cos( gamma );
  // Compute top and bottom ellipses
  const Scalar a = radius;
  const Scalar b = cos_gamma * radius;
  // Angle between x axis and ellipse projection of top and bottom's major axis.
  const Scalar alpha = std::acos( u.x() ); // u is normalized so no need to divide by norm
  const Scalar sin_alpha = std::sin( alpha );
  const Scalar cos_alpha = std::cos( alpha );
  const Scalar t_y = std::atan( 1 / std::tan( alpha ) * b / a ); // Min / max for y
  const Scalar ellipse_height =
      std::abs( ( b * std::sin( t_y ) * u.x() + a * std::cos( t_y ) * sin_alpha ) ) / resolution;

  // Determine y indices for iteration and return if rectangle is entirely out of the heightmap
  Eigen::Index bottom_y = std::floor( ybottom.y() / resolution - ellipse_height + min_overlap );
  if ( bottom_y >= heightmap.cols() )
    return;
  Eigen::Index top_y = std::floor( ytop.y() / resolution + ellipse_height - min_overlap );
  if ( top_y < 0 )
    return;

  // Precompute parameters for ellipse x-width
  const Scalar k =
      1 / ( square( cos_alpha ) / ( a * a ) + square( sin_alpha ) / ( b * b ) );   // 1 / A
  const Scalar p1 = cos_alpha * sin_alpha * ( 1 / ( a * a ) - 1 / ( b * b ) ) * k; // B / (2 * A)
  const Scalar p2 =
      ( square( sin_alpha ) / ( a * a ) + square( cos_alpha ) / ( b * b ) ) * k; // C / A
  // Compute the min and max locations on the x-axis
  const Scalar t_x = std::atan( -b / a * std::tan( alpha ) );
  const Scalar ellipse_x1 = a * cos_alpha * std::cos( t_x ) - b * sin_alpha * std::sin( t_x );
  const Scalar ellipse_y1 = a * sin_alpha * std::cos( t_x ) + b * cos_alpha * std::sin( t_x );

  const Eigen::Index rectangle_start =
      std::max<Eigen::Index>( rectangle_iterator.lowest().y() + min_overlap, 0 );
  const Eigen::Index rectangle_end = std::floor( rectangle_iterator.highest().y() - min_overlap );
  rectangle_iterator.init( rectangle_start );

  struct Ellipse {
    Ellipse( const hector_math::Vector3<Scalar> &center, const Scalar resolution,
             const Scalar min_overlap, const Scalar height, const Scalar minmax_x_x,
             const Scalar minmax_x_y )
    {
      y_start = std::floor( center.y() / resolution - height + min_overlap );
      y_end = std::floor( center.y() / resolution + height - min_overlap );
      if ( minmax_x_x < 0 ) {
        min_x = std::floor( ( center.x() + minmax_x_x ) / resolution + min_overlap );
        min_x_row = std::floor( ( center.y() + minmax_x_y ) / resolution );
        max_x = std::floor( ( center.x() - minmax_x_x ) / resolution - min_overlap );
        max_x_row = std::floor( ( center.y() - minmax_x_y ) / resolution );
      } else {
        min_x = std::floor( ( center.x() - minmax_x_x ) / resolution + min_overlap );
        min_x_row = std::floor( ( center.y() - minmax_x_y ) / resolution );
        max_x = std::floor( ( center.x() + minmax_x_x ) / resolution - min_overlap );
        max_x_row = std::floor( ( center.y() + minmax_x_y ) / resolution );
      }
    }

    Eigen::Index y_start;
    Eigen::Index y_end;
    Eigen::Index min_x;
    Eigen::Index min_x_row;
    Eigen::Index max_x;
    Eigen::Index max_x_row;
  };

  const hector_math::Vector3<Scalar> &bottom = ybottom.z() < ytop.z() ? ybottom : ytop;
  const hector_math::Vector3<Scalar> &top = ybottom.z() < ytop.z() ? ytop : ybottom;

  const hector_math::Vector3<Scalar> &central_axis = top - bottom;
  const NormalizedLineEquation<Scalar> central_line_equation( ybottom.template topRows<2>(),
                                                              ytop.template topRows<2>() );

  const hector_math::Vector3<Scalar> low_ellipse_height_axis =
      ( Eigen::AngleAxis<Scalar>( M_PI_2, u ) * central_axis ).normalized() * radius;
  const NormalizedLineEquation<Scalar> low_ellipse_height_axis_equation(
      bottom.template topRows<2>(), ( bottom + low_ellipse_height_axis ).template topRows<2>() );
  const Ellipse low_ellipse( bottom, resolution, min_overlap, ellipse_height, ellipse_x1, ellipse_y1 );
  const Ellipse high_ellipse( top, resolution, min_overlap, ellipse_height, ellipse_x1, ellipse_y1 );

  const Eigen::Index max_y = top_y >= heightmap.cols() ? heightmap.cols() - 1 : top_y;
  Eigen::Index y = std::max<Eigen::Index>( bottom_y, 0 );
  // Used to determine which cells the central axis line crosses
  typename RectangleIterator::Line central_axis_line( ybottom.template topRows<2>(),
                                                      ytop.template topRows<2>(), 0 );
  typename RectangleIterator::LineState center_state(
      central_axis_line, ybottom.template topRows<2>() / resolution, y );
  Eigen::Index previous_high_min_x_index = std::numeric_limits<Eigen::Index>::max(),
               previous_high_max_x_index = -1;
  Eigen::Index previous_low_min_x_index = std::numeric_limits<Eigen::Index>::max(),
               previous_low_max_x_index = -1;

  // Precompute loop values
  const Scalar inv_sin_gamma = 1 / std::sin( gamma );
  // The start and end are shifted due to the straight down height projection
  //     /|
  //  l /g|  tan(gamma) = r/l => l = r / tan(gamma)
  //   /  |
  //  /_r_|
  const Scalar inv_tan_gamma_norm = 1 / std::tan( gamma ) / central_axis.norm();
  while ( y <= max_y ) {
    Eigen::Index min_x_index, max_x_index;
    if ( rectangle_start <= y && y <= rectangle_end ) {
      assert( rectangle_iterator.hasNext() );
      rectangle_iterator.next();
      min_x_index = std::max<Eigen::Index>( 0, rectangle_iterator.minX() );
      max_x_index = std::min<Eigen::Index>( heightmap.rows() - 1, rectangle_iterator.maxX() );
    } else {
      max_x_index = -1;
      min_x_index = heightmap.rows();
    }
    if ( high_ellipse.y_start <= y && y <= high_ellipse.y_end ) {
      const Scalar dy = ( y + 1 ) * resolution - top.y();
      const Scalar p = p1 * dy;
      const Scalar width =
          std::sqrt( p * p - p2 * dy * dy + k + 1E-8 ); // + 1E-8 to increase numerical stability
      assert( std::isfinite( width ) || y == high_ellipse.y_end );
      const Eigen::Index ellipse_x_min =
          std::isnan( width )
              ? std::numeric_limits<Eigen::Index>::max()
              : Eigen::Index( std::floor( ( top.x() - p - width ) / resolution + min_overlap ) );
      Eigen::Index trunc_ellipse_x_min = ellipse_x_min;
      if ( y == high_ellipse.min_x_row )
        trunc_ellipse_x_min = high_ellipse.min_x;
      else if ( trunc_ellipse_x_min > previous_high_min_x_index )
        trunc_ellipse_x_min = previous_high_min_x_index;
      if ( trunc_ellipse_x_min < 0 )
        trunc_ellipse_x_min = 0;

      const Eigen::Index ellipse_x_max =
          std::isnan( width )
              ? -1
              : Eigen::Index( std::floor( ( top.x() - p + width ) / resolution - min_overlap ) );
      Eigen::Index trunc_ellipse_x_max = ellipse_x_max;
      if ( y == high_ellipse.max_x_row )
        trunc_ellipse_x_max = high_ellipse.max_x;
      else if ( trunc_ellipse_x_max < previous_high_max_x_index )
        trunc_ellipse_x_max = previous_high_max_x_index;
      if ( trunc_ellipse_x_max >= heightmap.rows() )
        trunc_ellipse_x_max = heightmap.rows() - 1;
      if ( min_x_index > trunc_ellipse_x_min )
        min_x_index = trunc_ellipse_x_min;
      if ( max_x_index < trunc_ellipse_x_max )
        max_x_index = trunc_ellipse_x_max;
      previous_high_min_x_index = ellipse_x_min;
      previous_high_max_x_index = ellipse_x_max;
    }

    if ( low_ellipse.y_start <= y && y <= low_ellipse.y_end ) {
      const Scalar dy = ( y + 1 ) * resolution - bottom.y();
      const Scalar p = p1 * dy;
      const Scalar width =
          std::sqrt( p * p - p2 * dy * dy + k + 1E-8 ); // + 1E-8 to increase numerical stability
      assert( std::isfinite( width ) || y == low_ellipse.y_end );
      const Eigen::Index ellipse_x_min =
          std::isnan( width )
              ? std::numeric_limits<Eigen::Index>::max()
              : Eigen::Index( std::floor( ( bottom.x() - p - width ) / resolution + min_overlap ) );
      Eigen::Index trunc_ellipse_x_min = ellipse_x_min;
      if ( y == low_ellipse.min_x_row )
        trunc_ellipse_x_min = low_ellipse.min_x;
      else if ( trunc_ellipse_x_min > previous_low_min_x_index )
        trunc_ellipse_x_min = previous_low_min_x_index;
      if ( trunc_ellipse_x_min < 0 )
        trunc_ellipse_x_min = 0;

      const Eigen::Index ellipse_x_max =
          std::isnan( width )
              ? -1
              : Eigen::Index( std::floor( ( bottom.x() - p + width ) / resolution - min_overlap ) );
      Eigen::Index trunc_ellipse_x_max = ellipse_x_max;
      if ( y == low_ellipse.max_x_row )
        trunc_ellipse_x_max = low_ellipse.max_x;
      else if ( trunc_ellipse_x_max < previous_low_max_x_index )
        trunc_ellipse_x_max = previous_low_max_x_index;
      if ( trunc_ellipse_x_max >= heightmap.rows() )
        trunc_ellipse_x_max = heightmap.rows() - 1;

      if ( trunc_ellipse_x_min > min_x_index )
        processScanLine( heightmap, resolution, y, min_x_index,
                         std::min( trunc_ellipse_x_min - 1, max_x_index ),
                         center_state.x - central_axis_line.offset,
                         center_state.x + central_axis_line.offset, bottom, central_axis, radius,
                         inv_sin_gamma, inv_tan_gamma_norm, central_line_equation );
      processScanLineBottom( heightmap, resolution, radius, cos_gamma,
                             low_ellipse_height_axis_equation, y, trunc_ellipse_x_min,
                             trunc_ellipse_x_max, bottom, low_ellipse_height_axis );
      if ( trunc_ellipse_x_max < max_x_index )
        processScanLine( heightmap, resolution, y,
                         std::max<Eigen::Index>( trunc_ellipse_x_max + 1, min_x_index ),
                         max_x_index, center_state.x - central_axis_line.offset,
                         center_state.x + central_axis_line.offset, bottom, central_axis, radius,
                         inv_sin_gamma, inv_tan_gamma_norm, central_line_equation );
      previous_low_min_x_index = ellipse_x_min;
      previous_low_max_x_index = ellipse_x_max;
    } else {
      processScanLine( heightmap, resolution, y, min_x_index, max_x_index,
                       center_state.x - central_axis_line.offset,
                       center_state.x + central_axis_line.offset, bottom, central_axis, radius,
                       inv_sin_gamma, inv_tan_gamma_norm, central_line_equation );
    }
    ++center_state;
    ++y;
  }
}
} // namespace heightmap_math
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_CYLINDER_IMPL_HPP
