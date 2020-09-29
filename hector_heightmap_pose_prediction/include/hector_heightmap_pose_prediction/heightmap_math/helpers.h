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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_HELPERS_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_HELPERS_H

#include "hector_heightmap_pose_prediction/heightmap_math/types.h"

namespace hector_heightmap_pose_prediction
{
namespace heightmap_math
{
template<typename Scalar>
inline Scalar square( const Scalar &x )
{
  return x * x;
}

template<typename Scalar>
inline constexpr typename std::enable_if<std::is_integral<Scalar>::value, bool>::type
isOdd( const Scalar &x )
{
  return x & 0b1;
}

//! In contrast to distanceToLine this method expects the line direction to be normalized.
template<typename Scalar>
inline Scalar distanceToLineNormalized( const hector_math::Point<Scalar> &origin,
                                        const hector_math::Vector2<Scalar> &direction,
                                        const hector_math::Point<Scalar> &pt )
{
  assert( std::abs( direction.norm() - 1 ) <
          1E-4 ); // When NDEBUG is not defined make sure direction is normalized
  return ( direction.x() * ( origin.y() - pt.y() ) - direction.y() * ( origin.x() - pt.x() ) );
}

template<typename Scalar>
inline Scalar distanceToLine( const hector_math::Point<Scalar> &origin,
                              const hector_math::Vector2<Scalar> &direction,
                              const hector_math::Point<Scalar> &pt )
{
  return ( direction.x() * ( origin.y() - pt.y() ) - direction.y() * ( origin.x() - pt.x() ) ) /
         direction.norm();
}

template<typename Scalar>
struct NormalizedLineEquation {
  NormalizedLineEquation( const hector_math::Vector2<Scalar> &p1,
                          const hector_math::Vector2<Scalar> &p2 )
  {
    // We use the line formula ax+by+c=0 and the distance to line formula |a*x_0+b*y_0+c|/sqrt(a^2+b^2)
    // A simple method to obtain the parameters from two points can be found here:
    // https://math.stackexchange.com/questions/422602/convert-two-points-to-line-eq-ax-by-c-0
    Scalar a0 = p1.y() - p2.y();
    Scalar b0 = p2.x() - p1.x();
    Scalar c0 = p1.x() * p2.y() - p1.y() * p2.x();
    // Normalize the parameters such that sqrt(a^2+b^2) = 1
    Scalar normalization_factor = 1.0 / std::sqrt( a0 * a0 + b0 * b0 );
    a = a0 * normalization_factor;
    b = b0 * normalization_factor;
    c = c0 * normalization_factor;
  }

  Scalar a, b, c;
};
} // namespace heightmap_math
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_HELPERS_H
