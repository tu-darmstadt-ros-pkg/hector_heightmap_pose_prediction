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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_HEIGHTMAP_POSE_PREDICTOR_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_HEIGHTMAP_POSE_PREDICTOR_H

#include "hector_heightmap_pose_prediction/debug_information.h"
#include "hector_heightmap_pose_prediction/robot_heightmap_provider.h"

#include <hector_pose_prediction_interface/pose_predictor.h>
#include <map_bag/map_bag.hpp>

namespace hector_heightmap_pose_prediction
{

template<typename Scalar>
struct HeightmapPosePredictorSettings
    : public hector_pose_prediction_interface::PosePredictorSettings<Scalar> {
  HeightmapPosePredictorSettings( int maximum_iterations, Scalar contact_threshold,
                                  Scalar tip_over_threshold, bool fix_xy_coordinates,
                                  Scalar rotation_contact_threshold )
      : hector_pose_prediction_interface::PosePredictorSettings<Scalar>(
            maximum_iterations, contact_threshold, tip_over_threshold, fix_xy_coordinates ),
        rotation_contact_threshold( rotation_contact_threshold )
  {
  }

  //! Contact threshold for convex hull used for rotation estimation. Should be smaller than contact_threshold for output
  //! stability and contact points as too high thresholds result in inaccurate rotation estimates.
  Scalar rotation_contact_threshold;

  //! Setting this >0 enables tipping over axes with stability < min_stability_threshold to check if
  //! the resulting poses would be stable.
  Scalar min_stability_threshold = 2;

  using hector_pose_prediction_interface::PosePredictorSettings<Scalar>::operator=;
};

/*!
 * Difference of heightmaps based implementation of the hector_pose_prediction_interface interface.
 * @tparam Scalar The floating point type used for computations.
 * @tparam DEBUG If true collects debug information for the last predicted pose. WARNING: Makes this class non-threadsafe!
 */
template<typename Scalar = float, bool DEBUG = false>
class HeightmapPosePredictor final : public hector_pose_prediction_interface::PosePredictor<Scalar>
{
  struct empty { };

public:
  using ContactInformation = hector_pose_prediction_interface::ContactInformation<Scalar>;
  using ContactInformationFlags = hector_pose_prediction_interface::ContactInformationFlags;
  using Settings = HeightmapPosePredictorSettings<Scalar>;
  using Wrench = hector_pose_prediction_interface::Wrench<Scalar>;

  HeightmapPosePredictor( map_bag::MapBag::ConstSharedPtr map,
                          typename RobotHeightmapProvider<Scalar>::Ptr robot )
      : settings_( 10, 0.03, 0.4, false, 0.005 ), map_( std::move( map ) ),
        robot_( std::move( robot ) )
  {
    if ( std::abs( map_->resolution() - static_cast<double>( robot_->resolution() ) ) > 1E-4 )
      throw std::runtime_error(
          "Resolution of RobotHeightmapProvider and map should be the same!" );
  }

  typename hector_math::RobotModel<Scalar>::Ptr robotModel() final { return robot_->model(); }

  typename hector_math::RobotModel<Scalar>::ConstPtr robotModel() const final
  {
    return robot_->model();
  }

  void updateSettings( const HeightmapPosePredictorSettings<Scalar> &settings )
  {
    settings_ = settings;
  }

  void updateSettings(
      const hector_pose_prediction_interface::PosePredictorSettings<Scalar> &settings ) final
  {
    settings_ = settings;
  }

  HeightmapPosePredictorSettings<Scalar> &settings() { return settings_; }

  const HeightmapPosePredictorSettings<Scalar> &settings() const final { return settings_; }

  DebugInformation<Scalar, DEBUG> debugInformation() const
  {
    static_assert( DEBUG, "Debug information is only collected if template parameter is true!" );
    return debug_information_;
  }

private:
  Scalar doPredictPoseAndContactInformation( hector_math::Pose<Scalar> &pose,
                                             SupportPolygon<Scalar> &support_polygon,
                                             ContactInformation &contact_information,
                                             ContactInformationFlags requested_contact_information,
                                             const Wrench &wrench ) const final;

  Scalar doPredictPoseAndSupportPolygon( hector_math::Pose<Scalar> &pose,
                                         SupportPolygon<Scalar> &support_polygon,
                                         const Wrench &wrench ) const final;

  Scalar doPredictPose( hector_math::Pose<Scalar> &pose, const Wrench &wrench ) const final;

  Scalar doTipOverAxis( hector_math::Pose<Scalar> &pose, SupportPolygon<Scalar> &support_polygon,
                        size_t axis, const Wrench &wrench ) const final;

  bool doEstimateSupportPolygon( const hector_math::Pose<Scalar> &pose,
                                 SupportPolygon<Scalar> &support_polygon ) const final;

  bool doEstimateContactInformation( const hector_math::Pose<Scalar> &pose,
                                     SupportPolygon<Scalar> &support_polygon,
                                     ContactInformation &contact_information,
                                     ContactInformationFlags requested_contact_information ) const final;

  mutable DebugInformation<Scalar, DEBUG> debug_information_;
  Settings settings_;
  map_bag::MapBag::ConstSharedPtr map_;
  typename RobotHeightmapProvider<Scalar>::Ptr robot_;
};
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_HEIGHTMAP_POSE_PREDICTOR_H

#include "hector_heightmap_pose_prediction/_impl/heightmap_pose_predictor_impl.hpp"
