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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_GEOMETRIES_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_GEOMETRIES_H

#include "hector_heightmap_pose_prediction/heightmap_math/types.h"
#include <urdf/model.h>

namespace hector_heightmap_pose_prediction
{
namespace heightmap_math
{
// Please note that all ifs comparing to the value in the heightmap are deliberately flipped because
// comparisons with nan are always false which is the initial value for each entry in the heightmap
template<typename Scalar>
inline bool insertGeometryIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                         Scalar resolution, const urdf::Geometry &geometry,
                                         const hector_math::Isometry3<Scalar> &transform,
                                         Scalar min_overlap );

template<typename Scalar>
inline void insertBoxIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                    Scalar resolution, const hector_math::Vector3<Scalar> &dimensions,
                                    const hector_math::Isometry3<Scalar> &transform,
                                    Scalar min_overlap );

template<typename Scalar, ComputationMode MODE = computation_modes::Exact>
inline void insertSphereIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                       Scalar resolution, Scalar radius,
                                       const hector_math::Isometry3<Scalar> &transform,
                                       Scalar min_overlap );

template<typename Scalar>
inline void insertCylinderIntoHeightmap( Eigen::Ref<hector_math::GridMap<Scalar>> heightmap,
                                         Scalar resolution, Scalar radius, Scalar length,
                                         const hector_math::Isometry3<Scalar> &transform,
                                         Scalar min_overlap );
} // namespace heightmap_math
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_GEOMETRIES_H

#include "hector_heightmap_pose_prediction/heightmap_math/geometries_impl.hpp"
