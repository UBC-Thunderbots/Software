#include "software/ai/navigator/trajectory/test_trajectories/square_trajectory.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "proto/message_translation/tbots_geometry.h"
#include "software/ai/navigator/trajectory/bang_bang_trajectory_1d_angular.h"
#include "software/ai/navigator/trajectory/test_trajectories/test_trajectory_angular.h"

namespace
{
unsigned int nearestCornerIndex(const Point& center, double side_length,
                                const Point& position)
{
    const double half = std::abs(side_length) / 2.0;
    const Point corners[] = {
        Point(center.x() - half, center.y() - half),
        Point(center.x() + half, center.y() - half),
        Point(center.x() + half, center.y() + half),
        Point(center.x() - half, center.y() + half),
    };

    unsigned int nearest_index    = 0;
    double nearest_distance_sq    = std::numeric_limits<double>::infinity();
    for (unsigned int i = 0; i < 4; ++i)
    {
        const Vector delta = corners[i] - position;
        const double distance_sq = delta.x() * delta.x() + delta.y() * delta.y();
        if (distance_sq < nearest_distance_sq)
        {
            nearest_distance_sq = distance_sq;
            nearest_index       = i;
        }
    }
    return nearest_index;
}
}  // namespace

SquareTrajectory::SquareTrajectory(
    const Point& center, double side_length, const Point& start_position,
    const KinematicConstraints& constraints,
    TbotsProto::SquareTrajectory::OrientationMode orientation_mode)
    : SquareTrajectory(center, side_length,
                       nearestCornerIndex(center, side_length, start_position),
                       constraints, orientation_mode)
{
}

SquareTrajectory::SquareTrajectory(
    const Point& center, double side_length, unsigned int start_corner,
    const KinematicConstraints& constraints,
    TbotsProto::SquareTrajectory::OrientationMode orientation_mode)
    : SquareTrajectory(center, side_length, start_corner, constraints.getMaxVelocity(),
                       constraints.getMaxAcceleration(),
                       constraints.getMaxDeceleration(), orientation_mode)
{
}

SquareTrajectory::SquareTrajectory(
    const Point& center, double side_length, unsigned int start_corner,
    double max_velocity, double max_acceleration, double max_deceleration,
    TbotsProto::SquareTrajectory::OrientationMode orientation_mode)
    : center_(center),
      side_length_(std::abs(side_length)),
      start_corner_(start_corner % 4),
      max_velocity_(std::abs(max_velocity)),
      max_acceleration_(std::abs(max_acceleration)),
      max_deceleration_(std::abs(max_deceleration)),
      orientation_mode_(orientation_mode)
{
    if (side_length_ <= 0.0 || max_velocity_ <= 0.0 || max_acceleration_ <= 0.0 ||
        max_deceleration_ <= 0.0)
    {
        return;
    }

    edge_trajectory_.generate(0.0, side_length_, 0.0, max_velocity_, max_acceleration_,
                              max_deceleration_);
    edge_time_  = edge_trajectory_.getTotalTime();
    total_time_ = 4.0 * edge_time_;
}

Point SquareTrajectory::getCorner(unsigned int corner) const
{
    const double half = side_length_ / 2.0;
    switch (corner % 4)
    {
        case 0:
            return Point(center_.x() - half, center_.y() - half);
        case 1:
            return Point(center_.x() + half, center_.y() - half);
        case 2:
            return Point(center_.x() + half, center_.y() + half);
        default:
            return Point(center_.x() - half, center_.y() + half);
    }
}

Vector SquareTrajectory::getEdgeDirection(unsigned int corner) const
{
    switch (corner % 4)
    {
        case 0:
            return Vector(1.0, 0.0);
        case 1:
            return Vector(0.0, 1.0);
        case 2:
            return Vector(-1.0, 0.0);
        default:
            return Vector(0.0, -1.0);
    }
}

Point SquareTrajectory::getPosition(double t_sec) const
{
    if (total_time_ <= 0.0)
    {
        return getCorner(start_corner_);
    }

    const double t = std::clamp(t_sec, 0.0, total_time_);
    unsigned int edge = static_cast<unsigned int>(std::floor(t / edge_time_));
    edge              = std::min(edge, 3u);
    const double local_t = t - static_cast<double>(edge) * edge_time_;
    const unsigned int corner = (start_corner_ + edge) % 4;
    return getCorner(corner) +
           getEdgeDirection(corner) * edge_trajectory_.getPosition(local_t);
}

Vector SquareTrajectory::getVelocity(double t_sec) const
{
    if (total_time_ <= 0.0 || t_sec >= total_time_)
    {
        return Vector();
    }

    const double t = std::clamp(t_sec, 0.0, total_time_);
    unsigned int edge = static_cast<unsigned int>(std::floor(t / edge_time_));
    edge              = std::min(edge, 3u);
    const double local_t = t - static_cast<double>(edge) * edge_time_;
    const unsigned int corner = (start_corner_ + edge) % 4;
    return getEdgeDirection(corner) * edge_trajectory_.getVelocity(local_t);
}

Vector SquareTrajectory::getAcceleration(double t_sec) const
{
    if (total_time_ <= 0.0 || t_sec >= total_time_)
    {
        return Vector();
    }

    const double t = std::clamp(t_sec, 0.0, total_time_);
    unsigned int edge = static_cast<unsigned int>(std::floor(t / edge_time_));
    edge              = std::min(edge, 3u);
    const double local_t = t - static_cast<double>(edge) * edge_time_;
    const unsigned int corner = (start_corner_ + edge) % 4;
    return getEdgeDirection(corner) * edge_trajectory_.getAcceleration(local_t);
}

double SquareTrajectory::getTotalTime() const
{
    return total_time_;
}

std::vector<Rectangle> SquareTrajectory::getBoundingBoxes() const
{
    const double half = side_length_ / 2.0;
    return {Rectangle(Point(center_.x() - half, center_.y() - half),
                      Point(center_.x() + half, center_.y() + half))};
}

void SquareTrajectory::populateProto(TbotsProto::TestTrajectoryPrimitive& proto) const
{
    auto* square_proto = proto.mutable_square();
    *(square_proto->mutable_center()) = *createPointProto(center_);
    square_proto->set_side_length_meters(side_length_);
    square_proto->set_start_corner(start_corner_);
    square_proto->set_max_velocity_m_per_s(max_velocity_);
    square_proto->set_max_acceleration_m_per_s_2(max_acceleration_);
    square_proto->set_max_deceleration_m_per_s_2(max_deceleration_);
    square_proto->set_orientation_mode(orientation_mode_);
}

const Point& SquareTrajectory::getCenter() const
{
    return center_;
}

double SquareTrajectory::getSideLength() const
{
    return side_length_;
}

unsigned int SquareTrajectory::getStartCorner() const
{
    return start_corner_;
}

double SquareTrajectory::getMaxVelocity() const
{
    return max_velocity_;
}

double SquareTrajectory::getMaxAcceleration() const
{
    return max_acceleration_;
}

double SquareTrajectory::getMaxDeceleration() const
{
    return max_deceleration_;
}

namespace
{
/**
 * Angular trajectory that keeps the robot aligned with the current square edge and
 * turns 90 degrees counter-clockwise at every corner.
 */
class SquareCornerTurningTrajectory : public AngularTrajectory
{
   public:
    SquareCornerTurningTrajectory(const Angle& start_heading, double edge_time,
                                  const AngularVelocity& max_angular_velocity,
                                  const AngularAcceleration& max_angular_acceleration,
                                  const AngularAcceleration& max_angular_deceleration)
        : start_heading_(start_heading),
          edge_time_(edge_time),
          turn_trajectory_(Angle::zero(), Angle::quarter(), AngularVelocity(),
                           max_angular_velocity, max_angular_acceleration,
                           max_angular_deceleration),
          turn_duration_(turn_trajectory_.getTotalTime())
    {
        double previous_turn_end = 0.0;
        for (unsigned int i = 0; i < 4; ++i)
        {
            const double corner_time = static_cast<double>(i + 1) * edge_time_;
            const double desired_start = corner_time - turn_duration_;
            turn_start_times_[i]       = std::max(desired_start, previous_turn_end);
            previous_turn_end          = turn_start_times_[i] + turn_duration_;
        }
        total_time_ = std::max(4.0 * edge_time_, previous_turn_end);
    }

    Angle getPosition(double t_sec) const override
    {
        const double t = std::clamp(t_sec, 0.0, total_time_);
        for (unsigned int i = 0; i < 4; ++i)
        {
            if (t < turn_start_times_[i])
            {
                return start_heading_ +
                       Angle::quarter() * static_cast<double>(i);
            }
            if (t <= turn_start_times_[i] + turn_duration_)
            {
                const double local_t = t - turn_start_times_[i];
                return start_heading_ +
                       Angle::quarter() * static_cast<double>(i) +
                       turn_trajectory_.getPosition(local_t);
            }
        }
        return start_heading_ + Angle::quarter() * 4.0;
    }

    AngularVelocity getVelocity(double t_sec) const override
    {
        if (t_sec <= 0.0 || t_sec >= total_time_)
        {
            return AngularVelocity();
        }
        for (unsigned int i = 0; i < 4; ++i)
        {
            if (t_sec >= turn_start_times_[i] &&
                t_sec < turn_start_times_[i] + turn_duration_)
            {
                return turn_trajectory_.getVelocity(t_sec - turn_start_times_[i]);
            }
        }
        return AngularVelocity();
    }

    AngularAcceleration getAcceleration(double t_sec) const override
    {
        if (t_sec <= 0.0 || t_sec >= total_time_)
        {
            return AngularAcceleration();
        }
        for (unsigned int i = 0; i < 4; ++i)
        {
            if (t_sec >= turn_start_times_[i] &&
                t_sec < turn_start_times_[i] + turn_duration_)
            {
                return turn_trajectory_.getAcceleration(t_sec - turn_start_times_[i]);
            }
        }
        return AngularAcceleration();
    }

    double getTotalTime() const override
    {
        return total_time_;
    }

   private:
    Angle start_heading_;
    double edge_time_;
    BangBangTrajectory1DAngular turn_trajectory_;
    double turn_duration_;
    double total_time_ = 0.0;
    double turn_start_times_[4] = {0.0, 0.0, 0.0, 0.0};
};
}  // namespace

std::shared_ptr<AngularTrajectory> SquareTrajectory::createAngularTrajectory(
    const Angle& initial_orientation, const AngularVelocity& max_angular_velocity,
    const AngularAcceleration& max_angular_acceleration,
    const AngularAcceleration& max_angular_deceleration) const
{
    if (orientation_mode_ == TbotsProto::SquareTrajectory::FIXED_ORIENTATION)
    {
        return std::make_shared<ConstantAngularTrajectory>(initial_orientation,
                                                           total_time_);
    }

    const double max_vel = std::abs(max_angular_velocity.toRadians());
    const double max_acc = std::abs(max_angular_acceleration.toRadians());
    const double max_dec = std::abs(max_angular_deceleration.toRadians());
    if (edge_time_ <= 0.0 || max_vel <= 1e-9 || max_acc <= 1e-9 || max_dec <= 1e-9)
    {
        return std::make_shared<ConstantAngularTrajectory>(initial_orientation,
                                                           total_time_);
    }

    // Edge directions are 0, 90, 180, and 270 degrees for corners 0..3.
    const Angle start_heading =
        Angle::fromRadians(static_cast<double>(start_corner_) * M_PI / 2.0);
    return std::make_shared<SquareCornerTurningTrajectory>(
        start_heading, edge_time_, AngularVelocity::fromRadians(max_vel),
        AngularAcceleration::fromRadians(max_acc),
        AngularAcceleration::fromRadians(max_dec));
}
