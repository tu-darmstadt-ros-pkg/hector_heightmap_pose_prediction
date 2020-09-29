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

#ifndef HECTOR_HEIGHTMAP_POSE_PREDICTION_RECTANGLE_SCANLINE_ITERATOR_H
#define HECTOR_HEIGHTMAP_POSE_PREDICTION_RECTANGLE_SCANLINE_ITERATOR_H

#include "hector_heightmap_pose_prediction/heightmap_math/types.h"
#include <vector>

namespace hector_heightmap_pose_prediction
{
namespace heightmap_math
{
// Seems to be faster not to outsource this into a separate class but that should be investigated further
template<typename MatrixType>
class RectangleScanlineIterator
{
public:
  using Scalar = typename Eigen::DenseBase<MatrixType>::Scalar;

  struct Line {
    Line() : increment( std::numeric_limits<Scalar>::quiet_NaN() ), offset( 0 ) { }

    Line( const MatrixType &a, const MatrixType &b, Scalar min_overlap )
    {
      const Scalar delta_y = b.y() - a.y();
      // This is okay because b.y() is always greater than a.y()
      if ( delta_y < 1E-9 ) {
        increment = std::signbit( b.x() - a.x() ) != std::signbit( delta_y )
                        ? -std::numeric_limits<Scalar>::infinity()
                        : std::numeric_limits<Scalar>::infinity();
        offset = 0 - min_overlap;
        return;
      }
      increment = ( b.x() - a.x() ) / delta_y;
      // How much the x value differs at 1 - min_overlap or 0 + min_overlap from it at 0.5
      // The min overlap is subtracted here to avoid having to subtract it every time the offset is applied
      offset = std::abs( increment ) * ( 0.5 - min_overlap ) - min_overlap;
    }

    Scalar increment;
    Scalar offset;
  };

  struct LineState {
    LineState() : x( std::numeric_limits<Scalar>::quiet_NaN() ), line_( nullptr ) { }

    LineState( const Line &l, const MatrixType &start, Eigen::Index y ) : line_( &l )
    {
      if ( !std::isfinite( l.increment ) ) {
        x = start.x();
        return;
      }
      Scalar center_offset = ( 0.5 - ( start.y() - y ) );
      x = start.x() + l.increment * center_offset;
    }

    LineState &operator++()
    {
      x += line_->increment;
      return *this;
    }

    Scalar x;

  private:
    const Line *line_;
  };

  RectangleScanlineIterator( const MatrixType &a, const MatrixType &b, const MatrixType &c,
                             Scalar min_overlap )
  {
    min_overlap_ = min_overlap;
    const auto &d = b + c - a;

    std::array<MatrixType, 4> points = { a, b, d, c };
    // Find the corner with the lowest_ y_ value
    size_t smallest_index = std::min_element( points.begin(), points.end(),
                                              []( const MatrixType &a, const MatrixType &b ) {
                                                if ( std::abs( a.y() - b.y() ) < 1E-9 )
                                                  return a.x() < b.x();
                                                return a.y() < b.y();
                                              } ) -
                            points.begin();
    // Given the structure we can directly determine the highest_ y_-corner and by comparing the
    // other two corners obtain the left_ and rightmost corner
    lowest_ = points[smallest_index];
    highest_ = points[smallest_index >= 2 ? smallest_index - 2 : smallest_index + 2];
    size_t index_left = smallest_index == 0 ? smallest_index + 3 : smallest_index - 1;
    size_t index_right = smallest_index == 3 ? 0 : smallest_index + 1;
    // The sign of the determinant of the vectors (lowest_,highest_) and (lowest_,left_) is negative if left_ is on the right_ of the line from lowest_ to highest_
    if ( ( highest_.x() - lowest_.x() ) * ( points[index_left].y() - lowest_.y() ) <
         ( highest_.y() - lowest_.y() ) * ( points[index_left].x() - lowest_.x() ) )
      std::swap( index_left, index_right );

    left_ = points[index_left];
    right_ = points[index_right];

    // Build the lines from lowest_ to left_ and right_ and from left_/right_ to highest_ which we
    // use to efficiently iterate the rectangle.
    l0_ = Line( lowest_, left_, min_overlap );
    l1_ = Line( left_, highest_, min_overlap );
    r0_ = Line( lowest_, right_, min_overlap );
    r1_ = Line( right_, highest_, min_overlap );
    l_ = &l0_;
    r_ = &r0_;

    l0_end_ = std::floor( left_.y() );
    r0_end_ = std::floor( right_.y() );

    switch_points_[0] = std::floor( lowest_.y() + min_overlap_ );
    switch_points_[1] = l0_end_;
    switch_points_[2] = r0_end_;
    switch_points_[3] = std::floor( highest_.y() - min_overlap_ );
    std::sort( switch_points_, switch_points_ + 4 );
  }

  void init( Eigen::Index y )
  {
    y_ = y - 1;
    switch_index_ = 0;

    left_state_ = LineState( l0_, lowest_, y );
    right_state_ = LineState( r0_, lowest_, y );

    if ( l0_end_ < y ) {
      l_ = &l1_;
      left_state_ = LineState( l1_, left_, y );
      ;
    }
    if ( r0_end_ < y ) {
      r_ = &r1_;
      right_state_ = LineState( r1_, right_, y );
    }
    while ( switch_points_[switch_index_] < y && switch_index_ < 4 )
      ++switch_index_; // Skip switch points below y_
  }

  bool hasNext() { return switch_index_ < 4; }

  const MatrixType &lowest() const { return lowest_; }

  const MatrixType &highest() const { return highest_; }

  const MatrixType &left() const { return left_; }

  const MatrixType &right() const { return right_; }

  Eigen::Index y() const { return y_; }

  Eigen::Index minX() const { return min_x_index_; }

  Eigen::Index maxX() const { return max_x_index_; }

  void next()
  {
    ++y_;
    if ( y_ != switch_points_[switch_index_] ) {
      assert( std::isfinite( left_state_.x ) && "Line states have to be finite!" );
      assert( std::isfinite( right_state_.x ) && "Line states have to be finite!" );
      min_x_index_ = std::floor( left_state_.x - l_->offset );
      max_x_index_ = std::floor( right_state_.x + r_->offset );
      ++left_state_;
      ++right_state_;
      return;
    }

    // left_ line switch (when left_ corner is passed)
    if ( y_ == l0_end_ ) {
      LineState new_left_state( l1_, left_, y_ );
      assert( std::isfinite( new_left_state.x ) && "Line states have to be finite!" );
      // We have 2 cases, if l0_ goes in negative direction and l1_ in positive, the corner is the
      // leftmost, otherwise the minimum is on one of the lines
      if ( l0_.increment >= 0 || l1_.increment <= 0 ) {
        Eigen::Index min_x_index_l1 = std::numeric_limits<Eigen::Index>::max();
        min_x_index_ = std::numeric_limits<Eigen::Index>::max();
        // If the end of l0_ is also in this row, only move until the end or min_overlap, the offset
        // is only applicable if we can move to the next cell
        if ( l0_.increment >= 0 ) {
          if ( !std::isfinite( l0_.increment ) ) {
            min_x_index_ = std::floor( left_.x() + min_overlap_ );
          } else if ( lowest_.y() > y_ ) {
            const Scalar diffY = std::max<Scalar>( min_overlap_, lowest_.y() - y_ ) - 0.5;
            min_x_index_ = std::floor( left_state_.x + l0_.increment * diffY + min_overlap_ );
          } else
            min_x_index_ = std::floor( left_state_.x - l0_.offset );
        }
        if ( l1_.increment <= 0 ) {
          if ( !std::isfinite( l1_.increment ) ) {
            min_x_index_l1 = std::floor( highest_.x() + min_overlap_ );
          } else if ( highest_.y() < y_ + 1 ) {
            const Scalar diffY = std::min<Scalar>( 1 - min_overlap_, highest_.y() - y_ ) - 0.5;
            min_x_index_l1 = std::floor( new_left_state.x + l1_.increment * diffY + min_overlap_ );
          } else
            min_x_index_l1 = std::floor( new_left_state.x - l1_.offset );
        }
        if ( min_x_index_l1 < min_x_index_ )
          min_x_index_ = min_x_index_l1;
      } else {
        // The fourth case is if both lines go in positive x-direction in which case we would use
        // the corner point unless it is in the min_overlap area around the border in which case we
        // have to move along the line until we cross the min_overlap border
        const Scalar pos_in_cell = left_.y() - y_;
        if ( pos_in_cell < min_overlap_ && std::isfinite( l1_.increment ) ) {
          // We are in the lower overlap zone and have to move to the lower min_overlap border
          min_x_index_ =
              std::floor( new_left_state.x + l1_.increment * ( min_overlap_ - 0.5 ) + min_overlap_ );
        } else if ( pos_in_cell > 1 - min_overlap_ && std::isfinite( l0_.increment ) ) {
          // We are in the upper overlap zone and have to move to the upper min_overlap border
          min_x_index_ =
              std::floor( left_state_.x + l0_.increment * ( 0.5 - min_overlap_ ) + min_overlap_ );
        } else
          min_x_index_ = std::floor( left_.x() + min_overlap_ );
      }
      left_state_ = new_left_state;
      l_ = &l1_;
    } else {
      assert( std::isfinite( left_state_.x ) && "Line states have to be finite!" );
      min_x_index_ = std::floor( left_state_.x - l_->offset );
    }
    // right_ line switch (when right_ corner is passed)
    if ( y_ == r0_end_ ) {
      LineState new_right_state( r1_, right_, y_ );
      assert( std::isfinite( new_right_state.x ) && "Line states have to be finite!" );
      if ( r0_.increment <= 0 || r1_.increment >= 0 ) {
        Eigen::Index max_x_index_r1 = -1;
        max_x_index_ = -1;
        if ( r0_.increment <= 0 ) {
          if ( !std::isfinite( r0_.increment ) ) {
            max_x_index_ = std::floor( right_.x() - min_overlap_ );
          } else if ( lowest_.y() > y_ ) {
            const Scalar diffY = std::max<Scalar>( min_overlap_, lowest_.y() - y_ ) - 0.5;
            max_x_index_ = std::floor( right_state_.x + r0_.increment * diffY - min_overlap_ );
          } else
            max_x_index_ = std::floor( right_state_.x + r0_.offset );
        }
        if ( r1_.increment >= 0 ) {
          if ( !std::isfinite( r1_.increment ) ) {
            max_x_index_r1 = std::floor( highest_.x() - min_overlap_ );
          } else if ( highest_.y() < y_ + 1 ) {
            const Scalar diffY = std::min<Scalar>( 1 - min_overlap_, highest_.y() - y_ ) - 0.5;
            max_x_index_r1 = std::floor( new_right_state.x + r1_.increment * diffY - min_overlap_ );
          } else
            max_x_index_r1 = std::floor( new_right_state.x + r1_.offset );
        }
        if ( max_x_index_r1 > max_x_index_ )
          max_x_index_ = max_x_index_r1;
      } else {
        const Scalar pos_in_cell = right_.y() - y_;
        if ( pos_in_cell < min_overlap_ && std::isfinite( r1_.increment ) ) {
          max_x_index_ =
              std::floor( new_right_state.x + r1_.increment * ( min_overlap_ - 0.5 ) - min_overlap_ );
        } else if ( pos_in_cell > 1 - min_overlap_ && std::isfinite( r0_.increment ) ) {
          max_x_index_ =
              std::floor( right_state_.x + r0_.increment * ( 0.5 - min_overlap_ ) - min_overlap_ );
        } else
          max_x_index_ = std::floor( right_.x() - min_overlap_ );
      }
      right_state_ = new_right_state;
      r_ = &r1_;
    } else {
      assert( std::isfinite( right_state_.x ) && "Line states have to be finite!" );
      max_x_index_ = std::floor( right_state_.x + r_->offset );
    }

    if ( lowest_.y() + min_overlap_ > y_ ) // We are at the start of the rectangle
    {
      const Scalar pos_in_cell = lowest_.y() - y_;
      if ( l_->increment > 0 && y_ != l0_end_ ) {
        // pos_in_cell can't be in upper min_overlap zone by definition: bottom_y = floor(lowest_.y() + min_overlap)
        if ( pos_in_cell < min_overlap_ )
          min_x_index_ =
              std::floor( left_state_.x + l_->increment * ( min_overlap_ - 0.5 ) + min_overlap_ );
        else
          min_x_index_ = std::floor( lowest_.x() + min_overlap_ );
      }
      if ( r_->increment < 0 && y_ != r0_end_ ) {
        if ( pos_in_cell < min_overlap_ )
          max_x_index_ =
              std::floor( right_state_.x + r_->increment * ( min_overlap_ - 0.5 ) - min_overlap_ );
        else
          max_x_index_ = std::floor( lowest_.x() - min_overlap_ );
      }
    }
    if ( std::floor( highest_.y() - min_overlap_ ) == y_ ) {
      // We are at the end of the rectangle. This is not an else if because both may be true.
      const Scalar pos_in_cell = highest_.y() - y_;
      if ( l_->increment < 0 && y_ != l0_end_ ) {
        if ( pos_in_cell > 1 - min_overlap_ )
          min_x_index_ =
              std::floor( left_state_.x + l_->increment * ( 0.5 - min_overlap_ ) + min_overlap_ );
        else
          min_x_index_ = std::floor( highest_.x() + min_overlap_ );
      }
      if ( r_->increment > 0 && y_ != r0_end_ ) {
        if ( pos_in_cell > 1 - min_overlap_ )
          max_x_index_ =
              std::floor( right_state_.x + r_->increment * ( 0.5 - min_overlap_ ) - min_overlap_ );
        else
          max_x_index_ = std::floor( highest_.x() - min_overlap_ );
      }
    }

    while ( switch_points_[switch_index_] <= y_ && switch_index_ < 4 )
      ++switch_index_; // Skip equal switch points
    ++left_state_;
    ++right_state_;
  }

private:
  MatrixType lowest_, highest_, left_, right_;
  Line l0_, l1_, r0_, r1_;
  Eigen::Index l0_end_, r0_end_;
  Eigen::Index switch_points_[4];
  size_t switch_index_ = 0;
  LineState left_state_, right_state_;
  const Line *l_, *r_;
  Scalar min_overlap_;
  Eigen::Index y_;
  Eigen::Index min_x_index_, max_x_index_;
};
} // namespace heightmap_math
} // namespace hector_heightmap_pose_prediction

#endif // HECTOR_HEIGHTMAP_POSE_PREDICTION_RECTANGLE_SCANLINE_ITERATOR_H
