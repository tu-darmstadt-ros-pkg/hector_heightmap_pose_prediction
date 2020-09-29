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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_RECTANGLE_IMPL_HPP
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_RECTANGLE_IMPL_HPP

#include "hector_heightmap_pose_prediction/heightmap_math/rectangle.h"
#include "hector_heightmap_pose_prediction/heightmap_math/rectangle_scanline_iterator.h"

namespace hector_heightmap_pose_prediction
{
namespace heightmap_math
{

namespace corners
{
//! Positive Y is up and Positive X is right
enum Corner : uint8_t {
  Invalid = 0,
  TopLeft = 0x1,
  TopRight = 0x2,
  BottomRight = 0x4,
  BottomLeft = 0x8
};
} // namespace corners
typedef corners::Corner Corner;

template<typename Scalar>
inline void processScanLine( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, Eigen::Index y,
                             Eigen::Index min_x_index, Eigen::Index max_x_index, const Scalar &z )
{
  for ( Eigen::Index x = min_x_index; x <= max_x_index; ++x ) {
    if ( heightmap( x, y ) <= z )
      continue;
    heightmap( x, y ) = z;
  }
}

template<typename Scalar>
inline void computeAlphaBetaOffset( const hector_math::Vector3<Scalar> &u,
                                    const hector_math::Vector3<Scalar> &v,
                                    hector_math::Vector2<Scalar> &offset, Corner &corner,
                                    hector_math::Vector2<Scalar> &dx,
                                    hector_math::Vector2<Scalar> &dy )
{
  // Since it's a linear objective function and a rectangular constraint space, the solution has to be on one of the
  // corners (or the solution is the entire edge or the entire rectangle in all cases one of the edges is part of the
  // solution space)
  // The corners are in order: (0.5,0.5), (0.5,-0.5), (-0.5,-0.5), (-0.5,0.5)
  // Since we are on a plane we can expect the corners to be symmetric coming from the center and only have to compute 2.
  Scalar alpha1, alpha2;
  Scalar beta1, beta2;
  Scalar z1, z2;
  if ( std::abs( v.x() ) >= std::abs( v.y() ) ) {
    // For [x,y]: a * u_x + b * v_x = x   ===>   b = (x - a * u_x) / v_x put in y
    // a * u_y + (x - a * u_x) / v_x * v_y = y   ===>   a * (u_y - u_x * v_y / v_x) = y - x * v_y / v_x
    const Scalar vy_vx = v.y() / v.x();
    const Scalar vy_vx_2 = vy_vx / 2;
    const Scalar k = u.y() - u.x() * vy_vx;
    if ( std::abs( k ) < 1E-6 ) {
      offset << 0, 0;
      corner = corners::Invalid;
      return;
    }
    alpha1 = ( 0.5 - vy_vx_2 ) / k;
    alpha2 = ( -0.5 - vy_vx_2 ) / k;
    beta1 = ( 0.5 - alpha1 * u.x() ) / v.x();
    beta2 = ( 0.5 - alpha2 * u.x() ) / v.x();
    z1 = alpha1 * u.z() + beta1 * v.z();
    z2 = alpha2 * u.z() + beta2 * v.z();
  } else {
    // For [x,y]: a * u_y + b * v_y = y   ==>   b = (y - a * u_y) / v_y put in x
    // a * u_x + (y - a * u_y) / v_y * v_x = x   ==>   a * (u_x - u_y * v_x / v_y) = x - y * v_x / v_y
    const Scalar vx_vy = v.x() / v.y();
    const Scalar vx_vy_2 = vx_vy / 2; // for y * v.x() / v.y()
    const Scalar k = u.x() - u.y() * vx_vy;
    if ( std::abs( k ) < 1E-6 ) {
      offset << 0, 0;
      corner = corners::Invalid;
      return;
    }
    alpha1 = ( 0.5 - vx_vy_2 ) / k;
    alpha2 = ( 0.5 + vx_vy_2 ) / k;
    beta1 = ( 0.5 - alpha1 * u.y() ) / v.y();
    beta2 = ( -0.5 - alpha2 * u.y() ) / v.y();
    z1 = alpha1 * u.z() + beta1 * v.z();
    z2 = alpha2 * u.z() + beta2 * v.z();
  }
  // dx = (alpha1 - alpha4, beta1 - beta4) but alpha4 = -alpha2 and beta4 = -beta4 due to symmetry
  dx << alpha1 + alpha2, beta1 + beta2;
  dy << alpha1 - alpha2, beta1 - beta2;
  if ( z1 <= z2 ) {
    if ( z1 <= -z2 ) {
      if ( z1 < 0 ) {
        corner = corners::TopRight;
        offset << alpha1, beta1;
      } else {
        corner = corners::BottomLeft;
        offset << -alpha1, -beta1;
      }
    } else {
      corner = corners::TopLeft;
      offset << -alpha2, -beta2;
    }
  } else if ( z2 <= -z1 ) {
    corner = corners::BottomRight;
    offset << alpha2, beta2;
  } else {
    corner = corners::BottomLeft;
    offset << -alpha1, -beta1;
  }
}

template<typename Scalar>
inline bool findIntersection( Scalar &alpha, Scalar &beta, const hector_math::Vector2<Scalar> &dxy )
{
  Scalar k = 0;
  // How far do we have to go along the edge for alpha to become in range ([0,1])
  if ( std::abs( dxy.x() ) > 1E-5 ) {
    if ( alpha < 0 )
      k = -alpha / dxy.x();
    else if ( alpha > 1 )
      k = ( 1 - alpha ) / dxy.x();
  } else if ( alpha < 0 || alpha > 1 ) {
    return false;
  }
  const Scalar beta_k = beta + k * dxy.y();
  if ( -1E-9 > k || k > 1 + 1E-9 || -1E-9 > beta_k || beta_k > 1 + 1E-9 ) {
    // We need to go far enough for both alpha and beta to be in range
    // How far for beta
    if ( std::abs( dxy.y() ) > 1E-5 ) {
      if ( beta < 0 )
        k = -beta / dxy.y();
      else if ( beta > 1 )
        k = ( 1 - beta ) / dxy.y();
    } else if ( beta < 0 || beta > 1 ) {
      return false;
    }
    const Scalar alpha_k = alpha + k * dxy.x();
    if ( -1E-9 > k || k > 1 + 1E-9 || -1E-9 > alpha_k || alpha_k > 1 + 1E-9 )
      return false;
  }
  // Inaccuracies may lead to them being slightly out of range
  alpha = std::max<Scalar>( std::min<Scalar>( alpha + k * dxy.x(), 1 ), 0 );
  beta = std::max<Scalar>( std::min<Scalar>( beta + k * dxy.y(), 1 ), 0 );
  return true;
}

template<typename Scalar, Corner corner>
inline void findAlphaBetaIntersection( const hector_math::Vector3<Scalar> &u,
                                       const hector_math::Vector3<Scalar> &v,
                                       const hector_math::Vector2<Scalar> &dx,
                                       const hector_math::Vector2<Scalar> &dy, Scalar &alpha,
                                       Scalar &beta )
{
  using limits = std::numeric_limits<Scalar>;
  const hector_math::Vector2<Scalar> &edx =
      ( corner & ( corners::TopRight | corners::BottomRight ) ) ? -dx : dx;
  const hector_math::Vector2<Scalar> &edy =
      ( corner & ( corners::TopLeft | corners::TopRight ) ) ? -dy : dy;
  // alpha and beta for the two intersections and the corner
  Scalar alpha1 = alpha, beta1 = beta, alpha2 = alpha, beta2 = beta;
  Scalar z1 = limits::quiet_NaN(), z2 = limits::quiet_NaN();
  // Walk along the edges to find the two closest intersections with the cell. One of them is the minimum of the cell
  // unless the minimum is at the corner and the corner is inside the cell, which
  if ( findIntersection( alpha1, beta1, edx ) ) {
    z1 = alpha1 * u.z() + beta1 * v.z();
  } else {
    alpha1 = alpha + edx.x();
    beta1 = beta + edx.y();
    if ( findIntersection( alpha1, beta1, edy ) )
      z1 = alpha1 * u.z() + beta1 * v.z();
  }
  if ( findIntersection( alpha2, beta2, edy ) ) {
    z2 = alpha2 * u.z() + beta2 * v.z();
  } else {
    alpha2 = alpha + edy.x();
    beta2 = beta + edy.y();
    if ( findIntersection( alpha2, beta2, edx ) )
      z2 = alpha2 * u.z() + beta2 * v.z();
  }
  if ( ( std::isnan( z1 ) && !std::isnan( z2 ) ) || z2 < z1 ) {
    alpha = alpha2;
    beta = beta2;
    return;
  }
  if ( !std::isnan( z1 ) ) {
    alpha = alpha1;
    beta = beta1;
    return;
  }
  assert( false && "We shouldn't get here. This means the rectangle is entirely outside of the "
                   "cell which can only happen if the overlap is negative." );
  if ( alpha < 0 )
    alpha = 0;
  if ( alpha > 1 )
    alpha = 1;
  if ( beta < 0 )
    beta = 0;
  if ( beta > 1 )
    beta = 1;
}

template<typename Scalar>
inline Scalar obtainHeight( Scalar lowest_z, Scalar alpha, const hector_math::Vector3<Scalar> &u,
                            Scalar beta, const hector_math::Vector3<Scalar> &v, Corner corner,
                            const hector_math::Vector2<Scalar> &dx,
                            const hector_math::Vector2<Scalar> &dy, const Eigen::Index x,
                            const Eigen::Index y, const Eigen::Index min_z_x,
                            const Eigen::Index min_z_y, const Scalar min_z )
{
  if ( alpha < 0 || alpha > 1 || beta < 0 || beta > 1 ) {
    // Simple handling of minimal corner.
    if ( min_z_y == y && min_z_x == x )
      return min_z;
    switch ( corner ) {
    case corners::TopLeft:
      findAlphaBetaIntersection<Scalar, corners::TopLeft>( u, v, dx, dy, alpha, beta );
      break;
    case corners::TopRight:
      findAlphaBetaIntersection<Scalar, corners::TopRight>( u, v, dx, dy, alpha, beta );
      break;
    case corners::BottomRight:
      findAlphaBetaIntersection<Scalar, corners::BottomRight>( u, v, dx, dy, alpha, beta );
      break;
    case corners::BottomLeft:
      findAlphaBetaIntersection<Scalar, corners::BottomLeft>( u, v, dx, dy, alpha, beta );
      break;
    case corners::Invalid:
      assert( false && "Shouldn't be able to end up here. Debug me." );
    }
    if ( alpha < 0 )
      alpha = 0;
    else if ( alpha > 1 )
      alpha = 1;
    if ( beta < 0 )
      beta = 0;
    else if ( beta > 1 )
      beta = 1;
  }
  assert( alpha >= -1E-3 && alpha <= 1 + 1E-3 && beta >= -1E-3 && beta <= 1 + 1E-3 );
  return lowest_z + alpha * u.z() + beta * v.z();
}

template<typename Scalar>
inline void processScanlineLine( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, Eigen::Index y,
                                 Eigen::Index min_x_index, Eigen::Index max_x_index,
                                 const hector_math::Vector3<Scalar> &lowest,
                                 const hector_math::Vector3<Scalar> &u )
{
  Scalar k, inc;
  if ( std::abs( u.x() ) > 1E-3 ) {
    // c_x = p_x + (a+b) * u_x => a = b, a+b = k, c_x = p_x + k * u_x => k = (c_x - p_x) / u_x
    inc = 1 / u.x();
    Scalar k1 = ( min_x_index - lowest.x() ) * inc;
    Scalar k2 = k1 + inc; // (min_x_index + 1 - lowest.x()) / u.x()
    if ( k1 * u.z() < k2 * u.z() )
      k = k1;
    else
      k = k2;
  } else {
    Scalar k1 = ( y - lowest.y() ) / u.y();
    Scalar k2 = k1 + 1 / u.y();
    if ( k1 * u.z() < k2 * u.z() )
      k = k1;
    else
      k = k2;
    inc = 0;
  }
  for ( Eigen::Index x = min_x_index; x <= max_x_index; ++x ) {
    Scalar val = lowest.z() + std::min<Scalar>( 2, std::max<Scalar>( 0, k ) ) * u.z();
    k += inc;
    if ( heightmap( x, y ) <= val )
      continue;
    heightmap( x, y ) = val;
  }
}

template<typename Scalar>
inline void processScanLine( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, Eigen::Index y,
                             Eigen::Index min_x_index, Eigen::Index max_x_index,
                             const hector_math::Vector3<Scalar> &lowest,
                             const hector_math::Vector3<Scalar> &u,
                             const hector_math::Vector3<Scalar> &v,
                             const hector_math::Vector2<Scalar> &cell_offset, Corner offset_corner,
                             const hector_math::Vector2<Scalar> &ab_dx,
                             const hector_math::Vector2<Scalar> &ab_dy, const Eigen::Index min_z_x,
                             const Eigen::Index min_z_y, const Scalar min_z )
{
  Scalar alpha_min, beta_min, alpha_max, beta_max;
  const Scalar c_x_min = min_x_index + 0.5, c_x_max = max_x_index + 0.5, c_y = y + 0.5;
  if ( offset_corner == corners::Invalid ) {
    // Degenerate case where we lost a degree of freedom and essentially have a line, i.e., u = v
    processScanlineLine( heightmap, y, min_x_index, max_x_index, lowest, u );
    return;
  } else if ( std::abs( v.y() ) > std::abs( v.x() ) ) {
    // c_y = p_y + a * u_y + b * v_y => b = (c_y - p_y - a * u_y) / v_y
    // c_x = p_x + a * u_x + (c_y - p_y - a * u_y) * v_x / v_y => a * (u_x - u_y * v_x / v_y) = c_x - p_x - (c_y - p_y) * v_x / v_y
    alpha_min = ( c_x_min - lowest.x() - ( c_y - lowest.y() ) * v.x() / v.y() ) /
                ( u.x() - u.y() * v.x() / v.y() );
    alpha_max = ( c_x_max - lowest.x() - ( c_y - lowest.y() ) * v.x() / v.y() ) /
                ( u.x() - u.y() * v.x() / v.y() );
    beta_min = ( c_y - lowest.y() - alpha_min * u.y() ) / v.y();
    beta_max = ( c_y - lowest.y() - alpha_max * u.y() ) / v.y();
  } else {
    // c_x = p_x + a * u_x + b * v_x => b = (c_x - p_x - a * u_x) / v_x
    // c_y = p_y + a * u_y + (c_x - p_x - a * u_x) * v_y / v_x => a * (u_y - u_x * v_y / v_x) = c_y - p_y - (c_x - p_x) * v_y / v_x
    alpha_min = ( c_y - lowest.y() - ( c_x_min - lowest.x() ) * v.y() / v.x() ) /
                ( u.y() - u.x() * v.y() / v.x() );
    alpha_max = ( c_y - lowest.y() - ( c_x_max - lowest.x() ) * v.y() / v.x() ) /
                ( u.y() - u.x() * v.y() / v.x() );
    beta_min = ( c_x_min - lowest.x() - alpha_min * u.x() ) / v.x();
    beta_max = ( c_x_max - lowest.x() - alpha_max * u.x() ) / v.x();
  }
  Scalar alpha = alpha_min + cell_offset.x(), beta = beta_min + cell_offset.y();
  Scalar alpha_inc =
      max_x_index == min_x_index ? 0 : ( alpha_max - alpha_min ) / ( max_x_index - min_x_index );
  Scalar beta_inc =
      max_x_index == min_x_index ? 0 : ( beta_max - beta_min ) / ( max_x_index - min_x_index );
  for ( Eigen::Index x = min_x_index; x <= max_x_index; ++x ) {
    Scalar val = obtainHeight( lowest.z(), alpha, u, beta, v, offset_corner, ab_dx, ab_dy, x, y,
                               min_z_x, min_z_y, min_z );
    alpha += alpha_inc;
    beta += beta_inc;
    if ( heightmap( x, y ) < val )
      continue;
    heightmap( x, y ) = val;
  }
}

template<typename Scalar>
inline void
insertConstantRectangleIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                      Scalar resolution, const hector_math::Vector3<Scalar> &a,
                                      const hector_math::Vector3<Scalar> &b,
                                      const hector_math::Vector3<Scalar> &c, Scalar min_overlap )
{
  if ( !std::isfinite( a.z() ) )
    return;
  const Scalar z = a.z();
  RectangleScanlineIterator<hector_math::Vector3<Scalar>> scanline_iterator(
      { a.x() / resolution, a.y() / resolution, a.z() },
      { b.x() / resolution, b.y() / resolution, b.z() },
      { c.x() / resolution, c.y() / resolution, c.z() }, min_overlap );

  // Determine y indices for iteration and return if rectangle is entirely out of the heightmap
  Eigen::Index bottom_y = std::floor( scanline_iterator.lowest().y() + min_overlap );
  if ( bottom_y >= heightmap.cols() )
    return;
  Eigen::Index top_y = std::floor( scanline_iterator.highest().y() - min_overlap );
  if ( top_y < 0 )
    return;

  Eigen::Index y = bottom_y < 0 ? 0 : bottom_y;
  scanline_iterator.init( y );
  const Eigen::Index max_y = top_y >= heightmap.cols() ? heightmap.cols() - 1 : top_y;
  Eigen::Index min_x_index, max_x_index;
  // First condition is not necessary but should allow compiler to unroll the loop
  while ( scanline_iterator.hasNext() && scanline_iterator.y() < max_y ) {
    scanline_iterator.next();
    min_x_index = std::max<Eigen::Index>( 0, scanline_iterator.minX() );
    max_x_index = std::min<Eigen::Index>( heightmap.rows() - 1, scanline_iterator.maxX() );
    processScanLine( heightmap, scanline_iterator.y(), min_x_index, max_x_index, z );
  }
}

template<typename Scalar>
inline void insertRectangleIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                          Scalar resolution, const hector_math::Vector3<Scalar> &a,
                                          const hector_math::Vector3<Scalar> &b,
                                          const hector_math::Vector3<Scalar> &c, Scalar min_overlap )
{
  if ( !std::isfinite( a.z() ) )
    return;
  RectangleScanlineIterator<hector_math::Vector3<Scalar>> scanline_iterator(
      { a.x() / resolution, a.y() / resolution, a.z() },
      { b.x() / resolution, b.y() / resolution, b.z() },
      { c.x() / resolution, c.y() / resolution, c.z() }, min_overlap );

  // Determine y indices for iteration and return if rectangle is entirely out of the heightmap
  Eigen::Index bottom_y = std::floor( scanline_iterator.lowest().y() + min_overlap );
  if ( bottom_y >= heightmap.cols() )
    return;
  Eigen::Index top_y = std::floor( scanline_iterator.highest().y() - min_overlap );
  if ( top_y < 0 )
    return;

  // We'll use the rectangle representation: p = p0 + a * u + b * v with a,b in [0.0,1.0]
  const hector_math::Vector3<Scalar> &u = scanline_iterator.left() - scanline_iterator.lowest();
  const hector_math::Vector3<Scalar> &v = scanline_iterator.right() - scanline_iterator.lowest();
  // To obtain the minimum z we compute the alpha and beta for the center of the cell and add the offset to the minimum
  // Minimum in a cell is: min a * u_z + b * v_z  -- s.t. --  |a * u_x + b * v_x| <= 0.5 and |a * u_y + b * v_y| <= 0.5
  hector_math::Vector2<Scalar> cell_offset, ab_dx, ab_dy;
  Corner offset_corner;
  computeAlphaBetaOffset( u, v, cell_offset, offset_corner, ab_dx, ab_dy );
  // We find the lowest corner in terms of z by going along the edges that go towards negative z
  const hector_math::Vector3<Scalar> &min_z_corner =
      scanline_iterator.lowest() + std::signbit( u.z() ) * u + std::signbit( v.z() ) * v;
  const Eigen::Index min_z_x = std::floor( min_z_corner.x() ),
                     min_z_y = std::floor( min_z_corner.y() );

  scanline_iterator.init( bottom_y < 0 ? 0 : bottom_y );
  const Eigen::Index max_y = top_y >= heightmap.cols() ? heightmap.cols() - 1 : top_y;
  while ( scanline_iterator.hasNext() && scanline_iterator.y() < max_y ) {
    scanline_iterator.next();
    const Eigen::Index min_x_index = std::max<Eigen::Index>( 0, scanline_iterator.minX() );
    const Eigen::Index max_x_index =
        std::min<Eigen::Index>( heightmap.rows() - 1, scanline_iterator.maxX() );
    processScanLine( heightmap, scanline_iterator.y(), min_x_index, max_x_index,
                     scanline_iterator.lowest(), u, v, cell_offset, offset_corner, ab_dx, ab_dy,
                     min_z_x, min_z_y, min_z_corner.z() );
  }
}
} // namespace heightmap_math
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_RECTANGLE_IMPL_HPP
