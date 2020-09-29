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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_CYLINDER_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_CYLINDER_H

#include "hector_heightmap_pose_prediction/heightmap_math/types.h"

namespace hector_heightmap_pose_prediction
{
namespace heightmap_math
{

/*!
 * Inserts a cylinder that is straight up (length in z-direction) in 3D space into a 2D heightmap
 * from (0,0) to (w*r,h*r) where w and h are the width and height, and r is the resolution of the
 * heightmap. The width is in x-direction and height in y-direction.
 * @param heightmap The heightmap where the rectangle is inserted.
 * @param resolution The heightmaps resolution.
 * @param bottom The bottom center of the cylinder.
 * @param radius The radius of the cylinder.
 * @param min_overlap The minimum overlap the cylinder needs to have with a cell. This essentially
 * shrinks a cell, e.g. if min_overlap is 0.1, the line needs to be within a box of [-0.4,-0.4] to
 * [0.4,0.4] around the center of a cell. A value of 0 would mean just touching the cell would be
 * sufficient but it would also cause problems with numeric instabilities. It does not, however,
 * influence the value of the minimum for a cell if it is counted.
 */
template<typename Scalar>
inline void insertCylinderCircleProjectionIntoHeightmap(
    Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, Scalar resolution,
    const hector_math::Vector3<Scalar> &bottom, Scalar radius, Scalar min_overlap = 0.1 );

/*!
 * Inserts a cylinder whose central axis is parallel to the X-Y plane in 3D space into a 2D heightmap from (0,0) to
 * (w*r,h*r) where w and h are the width and height, and r is the resolution of the heightmap.
 * The width is in x-direction and height in y-direction.
 * The fourth corner is automatically computed as it is given by the relation d = a + b - c in a rectangle.
 * @param heightmap The heightmap where the rectangle is inserted.
 * @param resolution The heightmaps resolution.
 * @param bottom The bottom center of the cylinder.
 * @param top The top center of the cylinder.
 * @param radius The radius of the cylinder.
 * @param min_overlap The minimum overlap the cylinder needs to have with a cell. This essentially shrinks a cell, e.g.
 *   if min_overlap is 0.1, the line needs to be within a box of [-0.4,-0.4] to [0.4,0.4] around the center of a cell.
 *   A value of 0 would mean just touching the cell would be sufficient but it would also cause problems with numeric
 *   instabilities. It does not, however, influence the value of the minimum for a cell if it is counted.
 */
template<typename Scalar>
inline void insertCylinderRectangleProjectionIntoHeightmap(
    Eigen::Ref<hector_math::GridMap<Scalar>> heightmap, Scalar resolution,
    const hector_math::Vector3<Scalar> &bottom, const hector_math::Vector3<Scalar> &top,
    Scalar radius, Scalar min_overlap = 0.1 );

/*!
 * Inserts an arbitrarily rotated cylinder in 3D space into a 2D heightmap from (0,0) to (w*r,h*r) where w and h are
 * the width and height, and r is the resolution of the heightmap. The width is in x-direction and height in y-direction.
 * The fourth corner is automatically computed as it is given by the relation d = a + b - c in a rectangle.
 * @param heightmap The heightmap where the rectangle is inserted.
 * @param resolution The heightmaps resolution.
 * @param a A corner of the rectangle.
 * @param b A different corner of the rectangle that is connected directly to a with an edge.
 * @param c The other corner connected directly to a with a single edge.
 */
template<typename Scalar>
inline void insertCylinderIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                         Scalar resolution,
                                         const hector_math::Vector3<Scalar> &bottom,
                                         const hector_math::Vector3<Scalar> &top, Scalar radius,
                                         Scalar min_overlap = 0.1 );
} // namespace heightmap_math
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_CYLINDER_H

#include "hector_heightmap_pose_prediction/heightmap_math/cylinder_impl.hpp"
