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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_TYPES_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_TYPES_H

#include <Eigen/StdVector>
#include <hector_math/types.h>
#include <hector_pose_prediction_interface/types.h>

namespace hector_heightmap_pose_prediction
{
using hector_pose_prediction_interface::SupportPolygon;

namespace computation_modes
{
enum ComputationMode { Exact, Fast };
}
using ComputationMode = computation_modes::ComputationMode;
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_TYPES_H
