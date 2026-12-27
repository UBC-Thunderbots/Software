#include "software/ai/navigator/trajectory/test_trajectories/circle_trajectory.h"

#include <algorithm>

#include "proto/message_translation/tbots_geometry.h"
#include "software/ai/navigator/trajectory/test_trajectories/test_trajectory_angular.h"

CircleTrajectory::CircleTrajectory(
    const Point& center, double radius, const Angle& start_angle,
    double angular_speed_rad_per_s, double angular_acceleration_rad_per_s_2,
    TbotsProto::CircleTrajectory::OrientationMode orientation_mode)
    : center_(center),
      radius_(radius),
      start_angle_(start_angle),
      angular_speed_(angular_speed_rad_per_s),
      angular_acceleration_(std::abs(angular_acceleration_rad_per_s_2)),
      orientation_mode_(orientation_mode)
{
    const double abs_angular_speed = std::abs(angular_speed_);

    if (abs_angular_speed <= 1e-9)
    {
        cruise_speed_ = 0.0;
        total_time_   = 0.0;
        return;
    }

    if (angular_acceleration_ <= 1e-9)
    {
        // Constant angular speed: no ramp phases.
        cruise_speed_ = angular_speed_;
        total_time_   = 2.0 * M_PI / abs_angular_speed;
        return;
    }

    const double full_angle = 2.0 * M_PI;

    // Ramp up to the cruise speed, cruise, then ramp down to zero. If the requested
    // cruise speed is too high to reach without exceeding a single revolution, use a
    // triangular profile with a lower peak speed.
    const double angle_needed_to_ramp =
        abs_angular_speed * abs_angular_speed / angular_acceleration_;
    if (angle_needed_to_ramp >= full_angle)
    {
        const double peak_angular_speed =
            std::sqrt(full_angle * angular_acceleration_);
        cruise_speed_       = std::copysign(peak_angular_speed, angular_speed_);
        ramp_time_          = peak_angular_speed / angular_acceleration_;
        cruise_time_        = 0.0;
        cruise_angle_       = 0.0;
        total_time_         = 2.0 * ramp_time_;
        return;
    }

    const double abs_cruise_speed = abs_angular_speed;
    cruise_speed_                 = angular_speed_;
    ramp_time_                    = abs_cruise_speed / angular_acceleration_;
    const double ramp_angle       = 0.5 * abs_cruise_speed * ramp_time_;
    cruise_angle_                 = full_angle - 2.0 * ramp_angle;
    cruise_time_                  = cruise_angle_ / abs_cruise_speed;
    total_time_                   = 2.0 * ramp_time_ + cruise_time_;
}

CircleTrajectory::CircleTrajectory(const Point& center, double radius,
                                   const Angle& start_angle,
                                   double angular_speed_rad_per_s)
    : CircleTrajectory(center, radius, start_angle, angular_speed_rad_per_s, 0.0)
{
}

CircleTrajectory::CircleTrajectory(const Point& center, double radius,
                                   double angular_speed_rad_per_s)
    : CircleTrajectory(center, radius, Angle::zero(), angular_speed_rad_per_s, 0.0)
{
}

CircleTrajectory::CircleTrajectory(
    const Point& center, double radius, const Point& start_position,
    const KinematicConstraints& constraints,
    TbotsProto::CircleTrajectory::OrientationMode orientation_mode)
    : CircleTrajectory(
          center, radius, (start_position - center).orientation(),
          maxAngularSpeed(radius, constraints.getMaxVelocity(),
                          constraints.getMaxAcceleration() / std::sqrt(2.0)),
          radius > 0.0 ? constraints.getMaxAcceleration() / (2.0 * radius) : 0.0,
          orientation_mode)
{
}

double CircleTrajectory::maxAngularSpeed(double radius, double max_velocity,
                                         double max_acceleration)
{
    if (radius <= 0.0)
    {
        return 0.0;
    }

    // Constant speed motion around a circle has centripetal acceleration
    // a = omega^2 * r and linear speed v = omega * r.
    const double max_omega_from_velocity = max_velocity / radius;
    const double max_omega_from_acceleration =
        std::sqrt(std::max(0.0, max_acceleration / radius));
    return std::min(max_omega_from_velocity, max_omega_from_acceleration);
}

void CircleTrajectory::getAngularState(double t_sec, double& angle_rad,
                                       double& angular_velocity,
                                       double& angular_acceleration) const
{
    const double t = std::clamp(t_sec, 0.0, total_time_);
    angle_rad      = start_angle_.toRadians();
    const double sign = std::copysign(1.0, angular_speed_);

    if (angular_acceleration_ <= 1e-9)
    {
        // Constant angular speed.
        angle_rad += angular_speed_ * t;
        angular_velocity    = angular_speed_;
        angular_acceleration = 0.0;
        return;
    }

    if (t < ramp_time_)
    {
        // Ramp up phase.
        const double a = sign * angular_acceleration_;
        angle_rad += 0.5 * a * t * t;
        angular_velocity    = a * t;
        angular_acceleration = a;
        return;
    }

    const double ramp_speed = cruise_speed_;
    const double ramp_angle = 0.5 * std::abs(ramp_speed) * ramp_time_;
    if (t < ramp_time_ + cruise_time_)
    {
        // Cruise phase.
        const double u = t - ramp_time_;
        angle_rad += sign * ramp_angle + ramp_speed * u;
        angular_velocity    = ramp_speed;
        angular_acceleration = 0.0;
        return;
    }

    // Ramp down phase.
    const double u = t - ramp_time_ - cruise_time_;
    angle_rad += sign * (ramp_angle + cruise_angle_) + ramp_speed * u -
                 0.5 * sign * angular_acceleration_ * u * u;
    angular_velocity    = ramp_speed - sign * angular_acceleration_ * u;
    angular_acceleration = -sign * angular_acceleration_;
}

Point CircleTrajectory::getPosition(double t_sec) const
{
    double angle_rad, angular_velocity, angular_acceleration;
    getAngularState(t_sec, angle_rad, angular_velocity, angular_acceleration);
    return center_ +
           Vector(radius_ * std::cos(angle_rad), radius_ * std::sin(angle_rad));
}

Vector CircleTrajectory::getVelocity(double t_sec) const
{
    if (total_time_ <= 0.0 || t_sec >= total_time_)
    {
        return Vector();
    }

    double angle_rad, angular_velocity, angular_acceleration;
    getAngularState(t_sec, angle_rad, angular_velocity, angular_acceleration);
    const double tangential_speed = angular_velocity * radius_;
    return Vector(-tangential_speed * std::sin(angle_rad),
                  tangential_speed * std::cos(angle_rad));
}

Vector CircleTrajectory::getAcceleration(double t_sec) const
{
    if (total_time_ <= 0.0 || t_sec >= total_time_)
    {
        return Vector();
    }

    double angle_rad, angular_velocity, angular_acceleration;
    getAngularState(t_sec, angle_rad, angular_velocity, angular_acceleration);

    const Vector radial(std::cos(angle_rad), std::sin(angle_rad));
    const Vector tangent(-std::sin(angle_rad), std::cos(angle_rad));
    const double centripetal_acceleration =
        angular_velocity * angular_velocity * radius_;
    const double tangential_acceleration = angular_acceleration * radius_;
    return -centripetal_acceleration * radial +
           tangential_acceleration * tangent;
}

double CircleTrajectory::getTotalTime() const
{
    return total_time_;
}

std::vector<Rectangle> CircleTrajectory::getBoundingBoxes() const
{
    return {Rectangle(Point(center_.x() - radius_, center_.y() - radius_),
                      Point(center_.x() + radius_, center_.y() + radius_))};
}

const Point& CircleTrajectory::getCenter() const
{
    return center_;
}

double CircleTrajectory::getRadius() const
{
    return radius_;
}

const Angle& CircleTrajectory::getStartAngle() const
{
    return start_angle_;
}

double CircleTrajectory::getAngularSpeed() const
{
    return angular_speed_;
}

double CircleTrajectory::getAngularAcceleration() const
{
    return angular_acceleration_;
}

void CircleTrajectory::populateProto(TbotsProto::TestTrajectoryPrimitive& proto) const
{
    auto* circle_proto = proto.mutable_circle();
    *(circle_proto->mutable_center()) = *createPointProto(center_);
    circle_proto->set_radius_meters(radius_);
    *(circle_proto->mutable_start_angle()) = *createAngleProto(start_angle_);
    circle_proto->set_angular_speed_rad_per_s(angular_speed_);
    circle_proto->set_angular_acceleration_rad_per_s_2(angular_acceleration_);
    circle_proto->set_orientation_mode(orientation_mode_);
}

std::shared_ptr<AngularTrajectory> CircleTrajectory::createAngularTrajectory(
    const Angle& initial_orientation, const AngularVelocity& max_angular_velocity,
    const AngularAcceleration& max_angular_acceleration,
    const AngularAcceleration& max_angular_deceleration) const
{
    if (orientation_mode_ == TbotsProto::CircleTrajectory::FIXED_ORIENTATION)
    {
        return std::make_shared<ConstantAngularTrajectory>(initial_orientation,
                                                           total_time_);
    }

    // Face the driving direction (tangent to the circle). For counter-clockwise
    // motion the tangent is 90 degrees ahead of the radial angle, and for clockwise
    // motion it is 90 degrees behind.
    const double sign = angular_speed_ >= 0.0 ? 1.0 : -1.0;
    const Angle start_orientation =
        start_angle_ + Angle::fromRadians(sign * M_PI / 2.0);
    const TrapezoidalAngularProfile profile(angular_speed_, angular_acceleration_);
    return std::make_shared<OffsetTrapezoidalAngularTrajectory>(start_orientation,
                                                                profile);
}
