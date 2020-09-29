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

#include "eigen_tests.h"
#include "pose_estimation_scenarios.h"
#include <hector_heightmap_pose_prediction/heightmap_pose_predictor.h>

using namespace hector_pose_prediction_interface;
using namespace hector_heightmap_pose_prediction;

template<typename Scalar>
::testing::AssertionResult posesAreNear( const Pose<Scalar> &a, const Pose<Scalar> &b, Scalar precision )
{
  ::testing::AssertionResult result = EIGEN_MATRIX_NEAR( a.translation(), b.translation(), precision );
  if ( !result ) return result;
  result = EIGEN_QUATERNIONS_NEAR( a.orientation(), b.orientation(), precision );
  return result;
}

template<typename T>
class PoseTest : public ::testing::Test
{
public:
  static T shared_;
  T value_;
};

static const double MAX_ANGLE_ERROR = 3.0f;
static const double MAX_POSITION_ERROR_SIMPLE = 0.02f; // Max position error for simple test cases in m

typedef ::testing::Types<double, float> MyTypes;
TYPED_TEST_CASE( PoseTest, MyTypes );

TYPED_TEST( PoseTest, settings )
{
  using Scalar = TypeParam;
  // Makes sure partial and full overwrite of settings works as expected
  HeightmapPosePredictorSettings<Scalar> settings(20, 0.05, 0.3, false, 0.03);
  ASSERT_EQ(settings.maximum_iterations, 20);
  ASSERT_NEAR(settings.contact_threshold, 0.05, 1E-6);
  ASSERT_NEAR(settings.tip_over_threshold, 0.3, 1E-6);
  ASSERT_EQ(settings.fix_xy_coordinates, false);
  ASSERT_NEAR(settings.rotation_contact_threshold, 0.03, 1E-6);
  hector_pose_prediction_interface::PosePredictorSettings<Scalar> base_settings(10, 0.1, 0.5, true);
  settings = base_settings;
  ASSERT_EQ(settings.maximum_iterations, 10);
  ASSERT_NEAR(settings.contact_threshold, 0.1, 1E-6);
  ASSERT_NEAR(settings.tip_over_threshold, 0.5, 1E-6);
  ASSERT_EQ(settings.fix_xy_coordinates, true);
  ASSERT_NEAR(settings.rotation_contact_threshold, 0.03, 1E-6);
  HeightmapPosePredictorSettings<Scalar> other_settings(20, 0.05, 0.3, false, 0.02);
  settings = other_settings;
  ASSERT_EQ(settings.maximum_iterations, 20);
  ASSERT_NEAR(settings.contact_threshold, 0.05, 1E-6);
  ASSERT_NEAR(settings.tip_over_threshold, 0.3, 1E-6);
  ASSERT_EQ(settings.fix_xy_coordinates, false);
  ASSERT_NEAR(settings.rotation_contact_threshold, 0.02, 1E-6);
}

TYPED_TEST( PoseTest, flatScenarios )
{
  using Scalar = TypeParam;
  PoseEstimationScenarios<Scalar> scenarios;

  for ( PoseEstimationScenario<Scalar> &scenario : scenarios.flatMapScenarios())
  {
    SCOPED_TRACE( scenario.name );
    HeightmapPosePredictor<Scalar> pose_predictor( scenario.map, scenarios.modelFor( scenario.map->resolution() ));
    Pose<Scalar> pose = scenario.initial_pose;
    SupportPolygon<Scalar> support_polygon;
    TypeParam stability = pose_predictor.predictPoseAndSupportPolygon( pose, support_polygon );
    EXPECT_EQ( stability > 0, scenario.stable ) << "Scenario should be stable but pose estimation said it isn't";
    EXPECT_TRUE( EIGEN_VECTOR_NEAR( pose.translation(), scenario.true_pose.translation(), MAX_POSITION_ERROR_SIMPLE ));
    EXPECT_TRUE( EIGEN_QUATERNIONS_NEAR( pose.orientation(), scenario.true_pose.orientation(), MAX_ANGLE_ERROR ));
  }
}

TYPED_TEST( PoseTest, rampScenarios )
{
  using Scalar = TypeParam;
  PoseEstimationScenarios<Scalar> scenarios;
  Scalar sum_squared_error = 0;

  for ( PoseEstimationScenario<Scalar> &scenario : scenarios.rampScenarios())
  {
    SCOPED_TRACE( scenario.name );
    HeightmapPosePredictor<Scalar> pose_predictor( scenario.map, scenarios.modelFor( scenario.map->resolution() ));
    Pose<Scalar> pose = scenario.initial_pose;
    SupportPolygon<Scalar> support_polygon;
    Scalar stability = pose_predictor.predictPoseAndSupportPolygon( pose, support_polygon );
    sum_squared_error += (pose.translation() - scenario.true_pose.translation()).squaredNorm();
    EXPECT_EQ(stability > 0, scenario.stable) << "Scenario should be stable but pose estimation said it isn't. Stability: " << stability;
    EXPECT_TRUE( EIGEN_VECTOR_NEAR( pose.translation(), scenario.true_pose.translation(), MAX_POSITION_ERROR_SIMPLE ));
    EXPECT_TRUE( EIGEN_QUATERNIONS_NEAR( pose.orientation(), scenario.true_pose.orientation(), MAX_ANGLE_ERROR ));
  }
}

TYPED_TEST( PoseTest, realScenarios )
{
  using Scalar = TypeParam;
  PoseEstimationScenarios<Scalar> scenarios;
  Scalar sum_squared_error = 0;

  for ( PoseEstimationScenario<Scalar> &scenario : scenarios.realScenarios())
  {
    SCOPED_TRACE( scenario.name );
    HeightmapPosePredictor<Scalar> pose_predictor( scenario.map, scenarios.modelFor( scenario.map->resolution() ));
    Pose<Scalar> pose = scenario.initial_pose;
    SupportPolygon<Scalar> support_polygon;
    Scalar stability = pose_predictor.predictPoseAndSupportPolygon( pose, support_polygon );
    sum_squared_error += (pose.translation() - scenario.true_pose.translation()).squaredNorm();
    EXPECT_EQ(stability > 0, scenario.stable) << "Scenario should be stable but pose estimation said it isn't. Stability: " << stability;
    EXPECT_TRUE( EIGEN_VECTOR_NEAR( pose.translation(), scenario.true_pose.translation(), MAX_POSITION_ERROR_SIMPLE ));
    EXPECT_TRUE( EIGEN_QUATERNIONS_NEAR( pose.orientation(), scenario.true_pose.orientation(), MAX_ANGLE_ERROR ));
  }
}


//! Flat platform of the given half width (in cells) along x with drops of the given height on both
//! sides, so the robot overhangs edges and tipping over them is evaluated.
template<typename Scalar>
MapBag::SharedPtr createPlatform( double resolution, int half_width, float drop,
                                  const hector_math::Vector3d &origin )
{
  GridMap<float> map = GridMap<float>::Zero( 200, 200 );
  for ( Eigen::Index row = 0; row < map.rows(); ++row ) {
    if ( std::abs( row - map.rows() / 2 ) > half_width )
      map.row( row ).setConstant( -drop );
  }
  MapBag::SharedPtr bag = std::make_shared<MapBag>( resolution, "world" );
  bag->lockForWrite()->addMap( std::make_shared<Map>( map, origin, resolution, "world", 0.0, 0.0 ) );
  return bag;
}

template<typename Scalar>
bool sameStability( Scalar a, Scalar b )
{
  return ( std::isnan( a ) && std::isnan( b ) ) || std::abs( a - b ) < 1E-3;
}

TYPED_TEST( PoseTest, resultsIndependentOfWorldPosition )
{
  using Scalar = TypeParam;
  PoseEstimationScenarios<Scalar> scenarios;
  const double resolution = 0.025;
  // Whole number of cells, map_bag snaps map origins to the global cell grid.
  const hector_math::Vector3d offset( 5.0, -3.0, 0.0 );
  int tip_overs = 0;
  for ( int half_width : { 3, 4, 5, 7 } ) {
    for ( float drop : { 0.05f, 0.1f } ) {
      SCOPED_TRACE( "half_width " + std::to_string( half_width ) + " drop " + std::to_string( drop ) );
      HeightmapPosePredictor<Scalar> at_origin(
          createPlatform<Scalar>( resolution, half_width, drop, hector_math::Vector3d::Zero() ),
          scenarios.modelFor( resolution ) );
      HeightmapPosePredictor<Scalar> shifted(
          createPlatform<Scalar>( resolution, half_width, drop, offset ),
          scenarios.modelFor( resolution ) );
      const Vector3<Scalar> shift = offset.cast<Scalar>();

      Pose<Scalar> pose_origin = Pose<Scalar>::Origin();
      Pose<Scalar> pose_shifted = Pose<Scalar>::Translation( shift.x(), shift.y(), shift.z() );
      SupportPolygon<Scalar> polygon_origin, polygon_shifted;
      Scalar stability_origin = at_origin.predictPoseAndSupportPolygon( pose_origin, polygon_origin );
      Scalar stability_shifted = shifted.predictPoseAndSupportPolygon( pose_shifted, polygon_shifted );
      ASSERT_TRUE( sameStability( stability_origin, stability_shifted ) )
          << stability_origin << " vs " << stability_shifted;
      ASSERT_TRUE( EIGEN_VECTOR_NEAR( pose_origin.translation(),
                                      Vector3<Scalar>( pose_shifted.translation() - shift ), 1E-3 ) );
      ASSERT_EQ( polygon_origin.contact_hull_points.size(), polygon_shifted.contact_hull_points.size() );

      for ( size_t axis = 0; axis < polygon_origin.contact_hull_points.size(); ++axis ) {
        SCOPED_TRACE( "axis " + std::to_string( axis ) );
        Pose<Scalar> tipped_origin = pose_origin, tipped_shifted = pose_shifted;
        SupportPolygon<Scalar> tip_polygon_origin = polygon_origin,
                               tip_polygon_shifted = polygon_shifted;
        Scalar tip_origin = at_origin.tipOverAxis( tipped_origin, tip_polygon_origin, axis );
        Scalar tip_shifted = shifted.tipOverAxis( tipped_shifted, tip_polygon_shifted, axis );
        EXPECT_TRUE( sameStability( tip_origin, tip_shifted ) ) << tip_origin << " vs " << tip_shifted;
        if ( std::isnan( tip_origin ) )
          continue;
        ++tip_overs;
        EXPECT_TRUE( EIGEN_VECTOR_NEAR( tipped_origin.translation(),
                                        Vector3<Scalar>( tipped_shifted.translation() - shift ), 1E-3 ) );
      }
    }
  }
  EXPECT_GT( tip_overs, 0 ) << "No tip-over was evaluated, the test terrain is too benign.";
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
