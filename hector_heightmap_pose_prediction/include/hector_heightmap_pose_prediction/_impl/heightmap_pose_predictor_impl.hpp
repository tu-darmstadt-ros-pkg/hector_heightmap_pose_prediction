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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_HEIGHTMAP_POSE_PREDICTOR_IMPL_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_HEIGHTMAP_POSE_PREDICTOR_IMPL_H

#include "hector_heightmap_pose_prediction/heightmap_math/helpers.h"
#include "hector_heightmap_pose_prediction/heightmap_math/types.h"
#include "hector_heightmap_pose_prediction/heightmap_pose_predictor.h"
#include <hector_math/map_operations/find_minmax.h>
#include <hector_math/math/operations.h>
#include <hector_stability_metrics/metrics/force_angle_stability_measure.h>

#include <cassert>
#include <exception>

namespace hector_heightmap_pose_prediction
{

namespace impl
{
//! Tolerance in cells for distances to a rotation axis. Axes run through cell centers, so cells at
//! exactly 1 cell (or half a diagonal) distance are common and must not depend on rounding noise.
constexpr double CELL_DISTANCE_TOLERANCE = 1E-4;
} // namespace impl

template<typename Scalar>
inline void hullToSupportPolygon( const hector_math::PointList<Eigen::Index> &hull,
                                  SupportPolygon<Scalar> &support_polygon,
                                  const Eigen::Quaternion<Scalar> &robot_orientation_inverse,
                                  const map_bag::HeightmapRef::ConstSharedPtr &robot_heightmap,
                                  Scalar resolution )
{
  using namespace hector_math;
  support_polygon.contact_hull_points.clear();
  support_polygon.contact_hull_points.reserve( hull.size() );
  support_polygon.edge_stabilities.clear();
  support_polygon.edge_stabilities.reserve( hull.size() );
  const auto robot_map = robot_heightmap->elevation();
  Scalar rows_2 =
      ( robot_map.rows() - 1 ) / 2.f; // The - 1 moves the query point to the center of the cell
  Scalar cols_2 = ( robot_map.cols() - 1 ) / 2.f;
  const Vector2<Scalar> offset = robot_heightmap->origin2D().template cast<Scalar>();
  const Eigen::Matrix<Scalar, 3, 3> &rot = robot_orientation_inverse.toRotationMatrix();
  for ( const auto &point : hull ) {
    Scalar height = static_cast<Scalar>( robot_map( point.x(), point.y() ) );
    Vector3<Scalar> p_hm( ( static_cast<Scalar>( point.x() ) - rows_2 ) * resolution,
                          ( static_cast<Scalar>( point.y() ) - cols_2 ) * resolution, height );
    const Vector3<Scalar> pos( p_hm.x() + offset.x(), p_hm.y() + offset.y(), p_hm.z() );
    support_polygon.contact_hull_points.push_back( rot * pos );
    support_polygon.edge_stabilities.push_back( std::numeric_limits<Scalar>::quiet_NaN() );
  }
}

template<typename Scalar>
hector_math::Point<Eigen::Index> closestIndexInMap( const hector_math::Vector2<Scalar> &position,
                                                    const hector_math::Vector2<Scalar> &origin,
                                                    Scalar resolution,
                                                    const Eigen::Ref<const hector_math::GridMap<float>> &map )
{
  using hector_math::Point;
  Point<Eigen::Index> index =
      Eigen::round( ( position - origin ).array() / resolution +
                    Point<Scalar>( ( map.rows() - 1 ) / 2.f, ( map.cols() - 1 ) / 2.f ) )
          .template cast<Eigen::Index>();
  index.x() = hector_math::clamp<Eigen::Index>( index.x(), 0, map.rows() - 1 );
  index.y() = hector_math::clamp<Eigen::Index>( index.y(), 0, map.cols() - 1 );
  return index;
}

template<typename Scalar>
inline size_t findWeakestAxisExceptTipOverAxis( SupportPolygon<Scalar> &support_polygon,
                                                const hector_math::Vector3<Scalar> &start,
                                                const hector_math::Vector3<Scalar> &end )
{
  size_t index = 0;
  Scalar min_distance = std::numeric_limits<Scalar>::infinity();
  Scalar stability = std::numeric_limits<Scalar>::infinity();
  Scalar min_stability = std::numeric_limits<Scalar>::infinity();
  size_t index_min = 0;
  for ( size_t i = 0; i < support_polygon.contact_hull_points.size(); ++i ) {
    size_t b = i + 1;
    if ( b == support_polygon.contact_hull_points.size() )
      b = 0;
    Scalar distance = ( support_polygon.contact_hull_points[i] - start ).squaredNorm() +
                      ( support_polygon.contact_hull_points[b] - end ).squaredNorm();
    if ( distance > min_distance ) {
      if ( min_stability > support_polygon.edge_stabilities[i] ) {
        min_stability = support_polygon.edge_stabilities[i];
        index_min = i;
      }
      continue;
    }
    if ( min_stability > stability ) {
      min_stability = stability;
      index_min = index;
    }
    stability = support_polygon.edge_stabilities[i];
    index = i;
    min_distance = distance;
  }
  return index_min;
}

template<typename Scalar>
inline void collectHullCandidates( const hector_math::GridMap<Scalar> &contact, Scalar threshold,
                                   hector_math::PointList<Eigen::Index> &hull_candidates )
{
  // Find all contact points
  hull_candidates.clear();
  for ( Eigen::Index y = 0; y < contact.cols(); ++y ) {
    for ( Eigen::Index x = 0; x < contact.rows(); ++x ) {
      Scalar val = contact( x, y );
      if ( val <= threshold ) {
        hull_candidates.emplace_back( x, y );
      }
    }
  }
}

template<typename Scalar>
inline void collectHullCandidates( const hector_math::GridMap<Scalar> &contact,
                                   Scalar strong_threshold, Scalar weak_threshold,
                                   hector_math::PointList<Eigen::Index> &hull_candidates,
                                   hector_math::PointList<Eigen::Index> &weak_hull_candidates )
{
  // Find all contact points
  hull_candidates.clear();
  weak_hull_candidates.clear();
  for ( Eigen::Index y = 0; y < contact.cols(); ++y ) {
    for ( Eigen::Index x = 0; x < contact.rows(); ++x ) {
      Scalar val = contact( x, y );
      if ( val <= strong_threshold ) {
        hull_candidates.emplace_back( x, y );
        weak_hull_candidates.emplace_back( x, y );
      } else if ( val <= weak_threshold ) {
        weak_hull_candidates.emplace_back( x, y );
      }
    }
  }
}

template<typename Scalar, bool DEBUG>
inline bool rotateAxis( const hector_math::GridMap<Scalar> &contact,
                        const hector_math::GridMap<Scalar> & /*robot*/,
                        const hector_math::Vector3<Scalar> &origin_rotation_axis,
                        const hector_math::Vector3<Scalar> &r_rotation_axis_3d,
                        const hector_math::Point<Scalar> &origin,
                        const hector_math::Vector2<Scalar> &v,
                        const hector_math::Point<Eigen::Index> & /*index_min_value*/,
                        const Scalar min_value, const Scalar min_distance, const Scalar resolution,
                        hector_math::Pose<Scalar> &pose, bool fix_xy_position,
                        DebugInformation<Scalar, DEBUG> &debug_information )
{
  // Find rotation amount by projecting the contact map onto a line orthogonal to the rotation axis
  // using the minimum of all points projected onto the same increment of line Since the x component
  // of atan2 is always positive (we only look at the side of the rotation axis where the com is) and
  // for positive x, atan2 is strictly growing, we don't have to calculate the actual angle here but
  // can use the fact that atan2 for x > 0 equals arctan( y / x ) and simply find the smallest y / x
  // According to a quick benchmark I did using quick-bench.com
  // (http://quick-bench.com/4JL7CUq9PDRxwejRy7smj-nOIs0) this should be roughly 120 times faster
  Scalar min_angle = std::numeric_limits<Scalar>::infinity();
  for ( Eigen::Index y = 0; y < contact.cols(); ++y ) {
    for ( Eigen::Index x = 0; x < contact.rows(); ++x ) {
      Scalar d =
          heightmap_math::distanceToLineNormalized( origin, v, { static_cast<Scalar>( x ), y } );
      if ( d > min_distance + Scalar( impl::CELL_DISTANCE_TOLERANCE ) )
        continue;
      float angle = ( contact( x, y ) - min_value ) / -d;
      if ( angle < min_angle )
        min_angle = angle;
    }
  }
  if ( !std::isfinite( min_angle ) ) {
    return false;
  }
  min_angle = std::atan( min_angle / resolution );
  Scalar effective_angle = min_angle;
  if ( effective_angle == 0.0 )
    effective_angle = ( std::signbit( min_angle ) ? -1.f : 1.f );
  if ( DEBUG ) {
    debug_information.setOrigin( origin );
    debug_information.setRotationAxis( v );
    debug_information.setMinAngle( min_angle );
  }
  // Obtain new origin position by rotating around rotation axis transformed into frame where
  // rotation axis passes through the origin
  hector_math::Vector3<Scalar> s_p_origin = -origin_rotation_axis;
  s_p_origin = Eigen::AngleAxis<Scalar>( -effective_angle, r_rotation_axis_3d ) * s_p_origin;
  hector_math::Vector3<Scalar> u_p_origin = s_p_origin + origin_rotation_axis;

  if ( !fix_xy_position )
    pose.translation() = pose * u_p_origin;
  // For the rotation, the rotation axis has to be transformed to the world frame
  pose.orientation() =
      ( Eigen::AngleAxis<Scalar>( -effective_angle, pose.orientation() * r_rotation_axis_3d ) *
        pose.orientation() )
          .normalized();
  return true;
}

template<typename Scalar>
inline void getRotationAxis( const hector_math::PointList<Eigen::Index> &convex_hull,
                             const hector_math::Vector3<Scalar> &com,
                             const hector_math::Point<Scalar> &heightmap_com,
                             const hector_math::Vector3<Scalar> &gravity,
                             SupportPolygon<Scalar> &support_polygon, size_t &index_origin_3d,
                             hector_math::Vector3<Scalar> &r_rotation_axis_3d,
                             hector_math::Point<Scalar> &origin, hector_math::Vector2<Scalar> &v )
{
  using hector_stability_metrics::non_differentiable::computeForceAngleStabilityMeasureLeastStableEdgeIndex;
  size_t hull_size = convex_hull.size();
  if ( hull_size > 2 ) {
    // Compute Force Angle Stability measure to obtain the rotation axis
    index_origin_3d = computeForceAngleStabilityMeasureLeastStableEdgeIndex(
        support_polygon.contact_hull_points, support_polygon.edge_stabilities, com, gravity );
    size_t rotation_axis_start = index_origin_3d;
    size_t rotation_axis_end = index_origin_3d + 1;
    if ( rotation_axis_end == hull_size )
      rotation_axis_end = 0;

    v = ( convex_hull[rotation_axis_end] - convex_hull[rotation_axis_start] )
            .cast<Scalar>()
            .matrix()
            .normalized();
    origin = convex_hull[rotation_axis_start].cast<Scalar>();
    r_rotation_axis_3d = ( support_polygon.contact_hull_points[rotation_axis_end] -
                           support_polygon.contact_hull_points[rotation_axis_start] )
                             .normalized();
  } else if ( hull_size == 2 ) {
    index_origin_3d = 0;
    origin = convex_hull[0].cast<Scalar>();
    v = ( convex_hull[1] - convex_hull[0] ).cast<Scalar>().matrix().normalized();
    if ( heightmap_math::distanceToLineNormalized( origin, v, heightmap_com ) > 0 ) {
      v = -v;
      r_rotation_axis_3d =
          ( support_polygon.contact_hull_points[0] - support_polygon.contact_hull_points[1] )
              .normalized();
    } else {
      r_rotation_axis_3d =
          ( support_polygon.contact_hull_points[1] - support_polygon.contact_hull_points[0] )
              .normalized();
    }
  } else {
    v = { heightmap_com.y() - convex_hull[0].y(), convex_hull[0].x() - heightmap_com.x() };
    v.normalize();
    origin = convex_hull[0].cast<Scalar>().matrix();

    index_origin_3d = 0;
    r_rotation_axis_3d = -( com - support_polygon.contact_hull_points[0] );
    r_rotation_axis_3d = { -r_rotation_axis_3d.y(), r_rotation_axis_3d.x(), 0 };
    r_rotation_axis_3d.normalize();
  }
}

template<typename Scalar, bool DEBUG>
Scalar HeightmapPosePredictor<Scalar, DEBUG>::doPredictPoseAndContactInformation(
    hector_math::Pose<Scalar> &pose, SupportPolygon<Scalar> &support_polygon,
    HeightmapPosePredictor::ContactInformation &, ContactInformationFlags,
    const Wrench &wrench ) const
{
  return doPredictPoseAndSupportPolygon( pose, support_polygon, wrench );
}

template<typename Scalar, bool DEBUG>
Scalar HeightmapPosePredictor<Scalar, DEBUG>::doPredictPoseAndSupportPolygon(
    hector_math::Pose<Scalar> &pose, SupportPolygon<Scalar> &support_polygon,
    const Wrench &wrench ) const
{
  using namespace hector_math;
  using hector_stability_metrics::math::convexHull;
  using hector_stability_metrics::non_differentiable::computeForceAngleStabilityMeasureLeastStableEdgeIndex;
  const Scalar resolution = static_cast<Scalar>( map_->resolution() );
  const Vector3<Scalar> com = robot_->model()->centerOfMass();
  PointList<Eigen::Index> hull_candidates;
  PointList<Eigen::Index> weak_hull_candidates;
  PointList<Eigen::Index> convex_hull;
  hull_candidates.reserve( 64 );
  weak_hull_candidates.reserve( 64 );
  convex_hull.reserve( 64 );
  debug_information_.clear();

  for ( int iteration = 0; iteration < settings_.maximum_iterations; ++iteration ) {
    const auto &robot_orientation = pose.orientation();
    const Eigen::Quaternion<Scalar> &orientation_inverse = robot_orientation.conjugate();
    map_bag::HeightmapRef::ConstSharedPtr robot_heightmap =
        robot_->computeHeightmap( robot_orientation );
    Vector3<Scalar> acting_force = orientation_inverse * wrench.force;
    const auto robot_map = robot_heightmap->elevation();
    const Vector2<Scalar> robot_origin = robot_heightmap->origin2D().template cast<Scalar>();
    const hector_math::Vector3d query_location(
        static_cast<double>( pose.translation().x() ) + robot_heightmap->origin2D().x(),
        static_cast<double>( pose.translation().y() ) + robot_heightmap->origin2D().y(),
        static_cast<double>( pose.translation().z() ) );
    map_bag::SubMap::ConstSharedPtr ground_submap =
        map_->getSubMap( query_location, robot_map.rows(), robot_map.cols() );
    if ( ground_submap == nullptr ) {
      return std::numeric_limits<Scalar>::quiet_NaN();
    }
    const auto ground_map = ground_submap->data();

    const GridMap<Scalar> contact = ( robot_map - ground_map ).template cast<Scalar>();
    // Get the minimum value in the contact map to get the contact points
    Point<Eigen::Index> contact_index;
    Scalar contact_value =
        hector_math::findMinimumAndIndex( contact, contact_index.x(), contact_index.y() );
    if ( !std::isfinite( contact_value ) ) {
      return std::numeric_limits<Scalar>::quiet_NaN(); // No valid value in contact map
    }

    // Update pose Z
    pose.translation().z() = -contact_value;

    // Get convex hull of contact points
    collectHullCandidates( contact, contact_value + settings_.rotation_contact_threshold,
                           contact_value + settings_.contact_threshold, hull_candidates,
                           weak_hull_candidates );

    bool may_be_done = true;
    if ( iteration == 1 && settings_.contact_threshold != settings_.rotation_contact_threshold ) {
      // In first iteration, strong convex hull should be stable before finishing
      // Get the convex hull of all contact points
      convex_hull.clear();
      convexHull( hull_candidates, convex_hull );

      may_be_done = false;
      if ( convex_hull.size() >= 3 ) {
        // Transform 2D hull to 3D support polygon
        hullToSupportPolygon<Scalar>( convex_hull, support_polygon, orientation_inverse,
                                      robot_heightmap, resolution );
        // Compute Force Angle Stability measure to determine whether the robot is stable
        size_t index_origin_3d = computeForceAngleStabilityMeasureLeastStableEdgeIndex(
            support_polygon.contact_hull_points, support_polygon.edge_stabilities, com,
            acting_force );
        Scalar min_beta = support_polygon.edge_stabilities[index_origin_3d];
        may_be_done = min_beta > 0;
      }
    }

    if ( DEBUG ) {
      debug_information_.addIteration();
      debug_information_.setRobotHeightmap( robot_heightmap );
      debug_information_.setWorldHeightmap(
          std::make_shared<SubMapHeightmapAdapter>( ground_submap ) );
      debug_information_.setGravityDirection( acting_force );
      debug_information_.setHullCandidates( hull_candidates );
      debug_information_.setHull( convex_hull );
      debug_information_.setMinValue( contact_value );
      debug_information_.setPose( pose );
    }

    if ( may_be_done ) {
      // First check if stable with weak hull
      convex_hull.clear();
      convexHull( weak_hull_candidates, convex_hull );

      if ( convex_hull.size() >= 3 ) {
        hullToSupportPolygon<Scalar>( convex_hull, support_polygon, orientation_inverse,
                                      robot_heightmap, resolution );
        // Compute Force Angle Stability measure to determine whether the robot is stable
        size_t index_origin_3d = computeForceAngleStabilityMeasureLeastStableEdgeIndex(
            support_polygon.contact_hull_points, support_polygon.edge_stabilities, com,
            acting_force );
        Scalar min_beta = support_polygon.edge_stabilities[index_origin_3d];
        // TODO: Compute directly in world
        for ( auto &point : support_polygon.contact_hull_points ) {
          point = robot_orientation * point + pose.translation();
        }

        if ( DEBUG ) {
          debug_information_.setSupportPolygon( support_polygon );
          debug_information_.setMinBeta( min_beta );
        }

        if ( min_beta > 0 ) {
          if ( min_beta > settings_.min_stability_threshold )
            return min_beta;
          Scalar betas[support_polygon.edge_stabilities.size()];
          SupportPolygon<Scalar> tip_over_sp[support_polygon.edge_stabilities.size()];
          Pose<Scalar> tip_over_poses[support_polygon.edge_stabilities.size()];
          Scalar tip_over_stabilities[support_polygon.edge_stabilities.size()];
          for ( size_t i = 0; i < support_polygon.edge_stabilities.size(); ++i ) {
            betas[i] = support_polygon.edge_stabilities[i];
            tip_over_stabilities[i] = 0;
            if ( support_polygon.edge_stabilities[i] >= settings_.min_stability_threshold )
              continue;
            size_t axis_end = i + 1;
            if ( axis_end == support_polygon.edge_stabilities.size() )
              axis_end = 0;
            tip_over_sp[i] = support_polygon;
            tip_over_poses[i] = pose;
            tip_over_stabilities[i] = doTipOverAxis( tip_over_poses[i], tip_over_sp[i], i, wrench );
            if ( std::isnan( tip_over_stabilities[i] ) )
              continue;
            size_t weakest = findWeakestAxisExceptTipOverAxis(
                tip_over_sp[i], support_polygon.contact_hull_points[axis_end],
                support_polygon.contact_hull_points[i] );
            if ( tip_over_sp[i].edge_stabilities[weakest] > betas[i] )
              betas[i] = tip_over_sp[i].edge_stabilities[weakest];
          }
          size_t min_index =
              std::min_element( betas, betas + support_polygon.edge_stabilities.size() ) - betas;
          return betas[min_index];
        }
      }
    }

    // Get the convex hull of rotation contact points
    convex_hull.clear();
    convexHull( hull_candidates, convex_hull );

    // Transform 2D hull to 3D support polygon
    hullToSupportPolygon<Scalar>( convex_hull, support_polygon, orientation_inverse, robot_heightmap,
                                  resolution );

    // Project COM onto heightmap
    Vector2<Scalar> h_com = ( robot_orientation * com ).template topRows<2>() - robot_origin;
    Point<Scalar> heightmap_com =
        h_com.topRows( 2 ).array() / resolution +
        Point<Scalar>( ( robot_map.rows() - 1 ) / 2.f, ( robot_map.cols() - 1 ) / 2.f );

    if ( DEBUG ) {
      debug_information_.setComInHeightmap( heightmap_com );
      debug_information_.setHull( convex_hull );
    }

    size_t index_origin_3d;
    Vector3<Scalar> r_rotation_axis_3d; //! The rotation axis in 3D, the r_ denotes that the axis is
                                        //! in the robot coordinate frame
    Point<Scalar> origin;               //! point on rotation axis
    Vector2<Scalar> v;                  //! rotation axis
    getRotationAxis<Scalar>( convex_hull, com, heightmap_com, acting_force, support_polygon,
                             index_origin_3d, r_rotation_axis_3d, origin, v );
    const Vector3<Scalar> &origin_rotation_axis =
        support_polygon.contact_hull_points[index_origin_3d];

    const Scalar com_distance = heightmap_math::distanceToLineNormalized( origin, v, heightmap_com );
    assert( com_distance <= 1E-2 && "COM on wrong side of rotation axis: error in pose prediction" );
    if ( com_distance > 1E-2 ) {
      return std::numeric_limits<Scalar>::quiet_NaN();
    }

    GridMap<Scalar> robot_map_scalar = robot_map.template cast<Scalar>();
    if ( !rotateAxis<Scalar, DEBUG>( contact, robot_map_scalar, origin_rotation_axis,
                                     r_rotation_axis_3d, origin, v, contact_index, contact_value,
                                     std::min<Scalar>( -1, com_distance ), resolution, pose,
                                     settings_.fix_xy_coordinates, debug_information_ ) ) {
      return std::numeric_limits<Scalar>::quiet_NaN();
    }

    if ( pose.orientation().toRotationMatrix()( 2, 2 ) <
         0.3 ) // Projected UnitZ z component smaller than 0.3 = stop
    {
      return std::numeric_limits<Scalar>::quiet_NaN();
    }
  }
  return std::numeric_limits<Scalar>::quiet_NaN();
}

template<typename Scalar, bool DEBUG>
Scalar HeightmapPosePredictor<Scalar, DEBUG>::doPredictPose( hector_math::Pose<Scalar> &pose,
                                                             const Wrench &wrench ) const
{
  SupportPolygon<Scalar> support_polygon;
  return doPredictPoseAndSupportPolygon( pose, support_polygon, wrench );
}

template<typename Scalar, bool DEBUG>
Scalar HeightmapPosePredictor<Scalar, DEBUG>::doTipOverAxis(
    hector_math::Pose<Scalar> &pose, SupportPolygon<Scalar> &support_polygon, size_t axis_index,
    const HeightmapPosePredictor::Wrench &wrench ) const
{
  using namespace hector_math;
  using hector_stability_metrics::math::convexHull;
  using hector_stability_metrics::non_differentiable::computeForceAngleStabilityMeasureLeastStableEdgeIndex;
  // The support polygon is in world frame, the computations below are in the robot frame.
  const Eigen::Quaternion<Scalar> world_to_robot = pose.orientation().conjugate();
  const Vector3<Scalar> origin =
      world_to_robot * ( support_polygon.contact_hull_points[axis_index] - pose.translation() );
  size_t axis_end_index = axis_index + 1;
  if ( axis_end_index == support_polygon.contact_hull_points.size() )
    axis_end_index = 0;
  const Vector3<Scalar> axis_end =
      world_to_robot * ( support_polygon.contact_hull_points[axis_end_index] - pose.translation() );
  const Vector3<Scalar> axis = ( axis_end - origin ).normalized();

  Scalar resolution = static_cast<Scalar>( map_->resolution() );
  const Vector3<Scalar> &com = robot_->centerOfMass();
  PointList<Eigen::Index> hull_candidates;
  PointList<Eigen::Index> convex_hull;
  hull_candidates.reserve( 64 );
  convex_hull.reserve( 64 );
  {
    const Eigen::Quaternion<Scalar> &robot_orientation = pose.orientation();
    map_bag::HeightmapRef::ConstSharedPtr robot_heightmap =
        robot_->computeHeightmap( robot_orientation );
    const auto robot_map = robot_heightmap->elevation();
    const Vector2<Scalar> robot_origin = robot_heightmap->origin2D().template cast<Scalar>();
    const hector_math::Vector3d query_location(
        static_cast<double>( pose.translation().x() ) + robot_heightmap->origin2D().x(),
        static_cast<double>( pose.translation().y() ) + robot_heightmap->origin2D().y(),
        static_cast<double>( pose.translation().z() ) );

    map_bag::SubMap::ConstSharedPtr ground_submap =
        map_->getSubMap( query_location, robot_map.rows(), robot_map.cols() );
    if ( ground_submap == nullptr ) {
      return std::numeric_limits<Scalar>::quiet_NaN();
    }

    GridMap<Scalar> contact = ( robot_map - ground_submap->data() ).template cast<Scalar>();

    const Point<Scalar> hm_origin = ( ( robot_orientation * origin ).topRows( 2 ) - robot_origin )
                                            .array() /
                                        resolution +
                                    Point<Scalar>( ( robot_map.rows() - 1 ) / 2.f,
                                                   ( robot_map.cols() - 1 ) / 2.f );
    const Vector2<Scalar> hm_axis = ( robot_orientation * axis ).topRows( 2 ).normalized();

    Scalar rotation_axis_min_value = std::numeric_limits<Scalar>::infinity();

    struct {
      Scalar angle = std::numeric_limits<Scalar>::infinity();
      Scalar distance = 0;
      Eigen::Index x = 0;
      Eigen::Index y = 0;
    } min_angle_result;
    const Scalar min_distance = -1.f;
    for ( Eigen::Index y = 0; y < contact.cols(); ++y ) {
      for ( Eigen::Index x = 0; x < contact.rows(); ++x ) {
        Scalar d = heightmap_math::distanceToLineNormalized( hm_origin, hm_axis,
                                                             { static_cast<Scalar>( x ), y } );
        Scalar val = contact( x, y );
        if ( std::abs( d ) <= M_SQRT1_2 + impl::CELL_DISTANCE_TOLERANCE &&
             val < rotation_axis_min_value ) {
          rotation_axis_min_value = val;
        }
        if ( d > min_distance + Scalar( impl::CELL_DISTANCE_TOLERANCE ) )
          continue;
        float angle = val / -d;
        if ( angle < min_angle_result.angle ) {
          min_angle_result.angle = angle;
          min_angle_result.distance = d;
          min_angle_result.x = x;
          min_angle_result.y = y;
        }
      }
    }

    if ( !std::isfinite( min_angle_result.angle ) )
      return std::numeric_limits<Scalar>::quiet_NaN();
    Scalar min_angle = min_angle_result.angle / resolution -
                       rotation_axis_min_value / ( -min_angle_result.distance * resolution );
    min_angle = std::atan( min_angle );
    Scalar effective_angle = min_angle;

    // Obtain new origin position by rotating around rotation axis transformed into frame where rotation axis passes through the origin
    const Vector3<Scalar> &p_rotation = origin;
    Vector3<Scalar> s_p_origin = -p_rotation;
    s_p_origin = Eigen::AngleAxis<Scalar>( -effective_angle, axis ) * s_p_origin;
    Vector3<Scalar> u_p_origin = s_p_origin + p_rotation;

    pose.translation() = pose.asTransform() * u_p_origin;
    // For the rotation, the rotation axis has to be transformed to the world frame
    pose.orientation() = ( Eigen::AngleAxis<Scalar>( -effective_angle, pose.orientation() * axis ) *
                           pose.orientation() )
                             .normalized();
    if ( ( pose.orientation() * Vector3<Scalar>::UnitZ() ).z() < 0.3 ) {
      support_polygon.edge_stabilities.clear();
      support_polygon.contact_hull_points.clear();
      return std::numeric_limits<Scalar>::quiet_NaN();
    }
  }

  // Compute contact points to obtain new support polygon
  {
    const Eigen::Quaternion<Scalar> &robot_orientation = pose.orientation();
    Eigen::Quaternion<Scalar> robot_orientation_inverse = robot_orientation.inverse();
    map_bag::HeightmapRef::ConstSharedPtr robot_heightmap =
        robot_->computeHeightmap( robot_orientation );
    Vector3<Scalar> acting_force = robot_orientation_inverse * wrench.force;
    const auto robot_map = robot_heightmap->elevation();
    const Vector2<Scalar> robot_origin = robot_heightmap->origin2D().template cast<Scalar>();
    const hector_math::Vector3d query_location(
        static_cast<double>( pose.translation().x() ) + robot_heightmap->origin2D().x(),
        static_cast<double>( pose.translation().y() ) + robot_heightmap->origin2D().y(),
        static_cast<double>( pose.translation().z() ) );

    map_bag::SubMap::ConstSharedPtr ground_submap =
        map_->getSubMap( query_location, robot_map.rows(), robot_map.cols() );
    if ( ground_submap == nullptr ) {
      return std::numeric_limits<Scalar>::quiet_NaN();
    }
    const Point<Eigen::Index> hm_origin = closestIndexInMap<Scalar>(
        ( robot_orientation * origin ).topRows( 2 ), robot_origin, resolution, robot_map );
    const Point<Eigen::Index> hm_axis_end = closestIndexInMap<Scalar>(
        ( robot_orientation * axis_end ).topRows( 2 ), robot_origin, resolution, robot_map );

    GridMap<Scalar> contact = ( robot_map - ground_submap->data() ).template cast<Scalar>();
    // Get the minimum value in the contact map to get the contact points
    Scalar min_value = std::numeric_limits<float>::infinity();
    for ( Eigen::Index y = 0; y < contact.cols(); ++y ) {
      for ( Eigen::Index x = 0; x < contact.rows(); ++x ) {
        if ( contact( x, y ) < min_value )
          min_value = contact( x, y ); // Comparisons for nans is always false
      }
    }
    if ( std::isinf( min_value ) )
      return std::numeric_limits<Scalar>::quiet_NaN(); // No valid value in contact map

    // Update pose Z
    pose.translation().z() = -min_value;

    // Find all contact points
    hull_candidates.clear();
    Scalar contact_threshold = min_value + settings_.rotation_contact_threshold;
    for ( Eigen::Index y = 0; y < contact.cols(); ++y ) {
      for ( Eigen::Index x = 0; x < contact.rows(); ++x ) {
        Scalar val = contact( x, y );
        if ( val <= contact_threshold ) {
          hull_candidates.emplace_back( x, y );
        }
      }
    }
    // Insert axis start and end if not in contact map already since them not being in the contact
    // map will always be due to errors in the angle estimation, when rotating around the axis these points should obviously stay contact points
    {
      size_t i;
      for ( i = 0; i < hull_candidates.size(); ++i ) {
        if ( hull_candidates[i].y() < hm_origin.y() ||
             ( hull_candidates[i].y() == hm_origin.y() && hull_candidates[i].x() < hm_origin.x() ) )
          continue;
        if ( hull_candidates[i].x() == hm_origin.x() && hull_candidates[i].y() == hm_origin.y() )
          break;
        hull_candidates.insert( hull_candidates.begin() + i, hm_origin );
        break;
      }
      if ( i == hull_candidates.size() )
        hull_candidates.push_back( hm_origin );
      for ( i = 0; i < hull_candidates.size(); ++i ) {
        if ( hull_candidates[i].y() < hm_axis_end.y() ||
             ( hull_candidates[i].y() == hm_axis_end.y() &&
               hull_candidates[i].x() < hm_axis_end.x() ) )
          continue;
        if ( hull_candidates[i].x() == hm_axis_end.x() && hull_candidates[i].y() == hm_axis_end.y() )
          break;
        hull_candidates.insert( hull_candidates.begin() + i, hm_axis_end );
        break;
      }
      if ( i == hull_candidates.size() )
        hull_candidates.push_back( hm_axis_end );
    }
    // Get the convex hull of all contact points
    convex_hull.clear();
    convexHull( hull_candidates, convex_hull );

    size_t hull_size = convex_hull.size();
    // Transform 2D hull to 3D support polygon
    hullToSupportPolygon( convex_hull, support_polygon, pose.orientation().inverse(),
                          robot_heightmap, resolution );

    if ( hull_size <= 2 )
      return std::numeric_limits<Scalar>::quiet_NaN();
    // Compute Force Angle Stability measure to determine whether the robot is stable, otherwise we get the rotation axis
    size_t weak_axis = computeForceAngleStabilityMeasureLeastStableEdgeIndex(
        support_polygon.contact_hull_points, support_polygon.edge_stabilities, com, acting_force );

    // TODO: Compute directly in world
    for ( auto &point : support_polygon.contact_hull_points ) {
      point = robot_orientation * point + pose.translation();
    }
    return support_polygon.edge_stabilities[weak_axis];
  }
}

template<typename Scalar, bool DEBUG>
bool HeightmapPosePredictor<Scalar, DEBUG>::doEstimateSupportPolygon(
    const hector_math::Pose<Scalar> &pose, SupportPolygon<Scalar> &support_polygon ) const
{
  using namespace hector_math;
  using hector_stability_metrics::math::convexHull;
  using hector_stability_metrics::non_differentiable::computeForceAngleStabilityMeasureLeastStableEdgeIndex;
  const Scalar resolution = static_cast<Scalar>( map_->resolution() );
  const Vector3<Scalar> com = robot_->centerOfMass();
  PointList<Eigen::Index> hull_candidates;
  PointList<Eigen::Index> convex_hull;
  hull_candidates.reserve( 64 );
  convex_hull.reserve( 64 );
  debug_information_.clear();

  const auto &robot_orientation = pose.orientation();
  Eigen::Quaternion<Scalar> orientation_inverse = robot_orientation.conjugate();
  map_bag::HeightmapRef::ConstSharedPtr robot_heightmap =
      robot_->computeHeightmap( robot_orientation );
  Vector3<Scalar> gravity = orientation_inverse * Vector3<Scalar>( 0, 0, -9.81 );
  const auto robot_map = robot_heightmap->elevation();
  const hector_math::Vector3d query_location(
      static_cast<double>( pose.translation().x() ) + robot_heightmap->origin2D().x(),
      static_cast<double>( pose.translation().y() ) + robot_heightmap->origin2D().y(),
      static_cast<double>( pose.translation().z() ) );
  map_bag::SubMap::ConstSharedPtr ground_submap =
      map_->getSubMap( query_location, robot_map.rows(), robot_map.cols() );
  if ( ground_submap == nullptr ) {
    return false;
  }
  const auto ground_map = ground_submap->data();

  GridMap<Scalar> contact = ( robot_map - ground_map ).template cast<Scalar>();
  // Get the minimum value in the contact map to get the contact points
  Scalar min_value = std::numeric_limits<Scalar>::infinity();
  for ( Eigen::Index y = 0; y < contact.cols(); ++y ) {
    for ( Eigen::Index x = 0; x < contact.rows(); ++x ) {
      if ( contact( x, y ) < min_value )
        min_value = contact( x, y ); // Comparisons for nans is always false
    }
  }
  if ( !std::isfinite( min_value ) ) {
    return false; // No valid value in contact map
  }

  // Get convex hull of contact points
  collectHullCandidates( contact, min_value + settings_.contact_threshold, hull_candidates );

  if ( DEBUG ) {
    debug_information_.addIteration();
    debug_information_.setRobotHeightmap( robot_heightmap );
    debug_information_.setWorldHeightmap(
        std::make_shared<SubMapHeightmapAdapter>( ground_submap ) );
    debug_information_.setGravityDirection( gravity );
    debug_information_.setHullCandidates( hull_candidates );
    debug_information_.setHull( convex_hull );
    debug_information_.setMinValue( min_value );
    debug_information_.setPose( pose );
  }

  convex_hull.clear();
  convexHull( hull_candidates, convex_hull );

  if ( convex_hull.size() < 3 )
    return false;

  hullToSupportPolygon<Scalar>( convex_hull, support_polygon, orientation_inverse, robot_heightmap,
                                resolution );
  // Compute Force Angle Stability measure to determine whether the robot is stable
  size_t index_origin_3d = computeForceAngleStabilityMeasureLeastStableEdgeIndex(
      support_polygon.contact_hull_points, support_polygon.edge_stabilities, com, gravity );
  Scalar min_beta = support_polygon.edge_stabilities[index_origin_3d];
  if ( DEBUG ) {
    debug_information_.setSupportPolygon( support_polygon );
    debug_information_.setMinBeta( min_beta );
  }
  // TODO: Compute directly in world
  for ( auto &point : support_polygon.contact_hull_points ) {
    point = robot_orientation * point + pose.translation();
  }
  return true;
}

template<typename Scalar, bool DEBUG>
bool HeightmapPosePredictor<Scalar, DEBUG>::doEstimateContactInformation(
    const hector_math::Pose<Scalar> &, SupportPolygon<Scalar> &,
    HeightmapPosePredictor::ContactInformation &, ContactInformationFlags ) const
{
  return false; /* TODO */
}
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_HEIGHTMAP_POSE_PREDICTOR_IMPL_H
