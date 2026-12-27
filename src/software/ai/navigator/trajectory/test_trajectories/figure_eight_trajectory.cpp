#include "software/ai/navigator/trajectory/test_trajectories/figure_eight_trajectory.h"

#include <algorithm>
#include <cmath>

#include "proto/message_translation/tbots_geometry.h"
#include "software/ai/navigator/trajectory/test_trajectories/test_trajectory_angular.h"

FigureEightTrajectory::FigureEightTrajectory(
    const Point& center, double radius, const Angle& start_angle,
    double angular_speed_rad_per_s, double angular_acceleration_rad_per_s_2,
    TbotsProto::FigureEightTrajectory::OrientationMode orientation_mode)
    : center_(center),
      radius_(std::abs(radius)),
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
    // cruise speed is too high to reach without exceeding a single traversal, use a
    // triangular profile with a lower peak speed.
    const double angle_needed_to_ramp =
        abs_angular_speed * abs_angular_speed / angular_acceleration_;
    if (angle_needed_to_ramp >= full_angle)
    {
        const double peak_angular_speed =
            std::sqrt(full_angle * angular_acceleration_);
        cruise_speed_ = std::copysign(peak_angular_speed, angular_speed_);
        ramp_time_    = peak_angular_speed / angular_acceleration_;
        cruise_time_  = 0.0;
        cruise_angle_ = 0.0;
        total_time_   = 2.0 * ramp_time_;
        return;
    }

    cruise_speed_ = angular_speed_;
    ramp_time_    = abs_angular_speed / angular_acceleration_;
    const double ramp_angle = 0.5 * abs_angular_speed * ramp_time_;
    cruise_angle_           = full_angle - 2.0 * ramp_angle;
    cruise_time_            = cruise_angle_ / abs_angular_speed;
    total_time_             = 2.0 * ramp_time_ + cruise_time_;
}

FigureEightTrajectory::FigureEightTrajectory(const Point& center, double radius,
                                             const Angle& start_angle,
                                             double angular_speed_rad_per_s)
    : FigureEightTrajectory(center, radius, start_angle, angular_speed_rad_per_s, 0.0)
{
}

FigureEightTrajectory::FigureEightTrajectory(const Point& center, double radius,
                                             double angular_speed_rad_per_s)
    : FigureEightTrajectory(center, radius, Angle::zero(), angular_speed_rad_per_s, 0.0)
{
}

FigureEightTrajectory::FigureEightTrajectory(
    const Point& center, double radius, const Point& start_position,
    const KinematicConstraints& constraints,
    TbotsProto::FigureEightTrajectory::OrientationMode orientation_mode)
    : FigureEightTrajectory(
          center, radius, (start_position - center).orientation(),
          maxAngularSpeed(radius, constraints.getMaxVelocity(),
                          constraints.getMaxAcceleration()),
          radius > 0.0 ? constraints.getMaxAcceleration() /
                             (2.0 * std::sqrt(2.0) * radius)
                       : 0.0,
          orientation_mode)
{
}

double FigureEightTrajectory::maxAngularSpeed(double radius, double max_velocity,
                                              double max_acceleration)
{
    if (radius <= 0.0)
    {
        return 0.0;
    }

    // For the lemniscate of Gerono, the largest position derivative magnitude is
    // sqrt(2) * radius and the largest second derivative magnitude is (17 / 8) * radius.
    // Reserve sqrt(2) / 2 of the acceleration budget for the curvature term and 1 / 2
    // for the ramp term so the combined acceleration stays within the limit.
    const double max_position_derivative_norm = std::sqrt(2.0) * radius;
    const double max_second_derivative_norm   = (17.0 / 8.0) * radius;
    const double max_curve_acceleration       = max_acceleration / std::sqrt(2.0);

    const double max_omega_from_velocity = max_velocity / max_position_derivative_norm;
    const double max_omega_from_acceleration =
        std::sqrt(std::max(0.0, max_curve_acceleration / max_second_derivative_norm));
    return std::min(max_omega_from_velocity, max_omega_from_acceleration);
}

void FigureEightTrajectory::getAngularState(double t_sec, double& angle_rad,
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
        angular_velocity     = angular_speed_;
        angular_acceleration = 0.0;
        return;
    }

    if (t < ramp_time_)
    {
        // Ramp up phase.
        const double a = sign * angular_acceleration_;
        angle_rad += 0.5 * a * t * t;
        angular_velocity     = a * t;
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
        angular_velocity     = ramp_speed;
        angular_acceleration = 0.0;
        return;
    }

    // Ramp down phase.
    const double u = t - ramp_time_ - cruise_time_;
    angle_rad += sign * (ramp_angle + cruise_angle_) + ramp_speed * u -
                 0.5 * sign * angular_acceleration_ * u * u;
    angular_velocity     = ramp_speed - sign * angular_acceleration_ * u;
    angular_acceleration = -sign * angular_acceleration_;
}

Point FigureEightTrajectory::getPosition(double t_sec) const
{
    double angle_rad, angular_velocity, angular_acceleration;
    getAngularState(t_sec, angle_rad, angular_velocity, angular_acceleration);
    const double cos_angle = std::cos(angle_rad);
    const double sin_angle = std::sin(angle_rad);
    return center_ + Vector(radius_ * cos_angle, radius_ * sin_angle * cos_angle);
}

Vector FigureEightTrajectory::getVelocity(double t_sec) const
{
    if (total_time_ <= 0.0 || t_sec >= total_time_)
    {
        return Vector();
    }

    double angle_rad, angular_velocity, angular_acceleration;
    getAngularState(t_sec, angle_rad, angular_velocity, angular_acceleration);
    const double cos_angle = std::cos(angle_rad);
    const double sin_angle = std::sin(angle_rad);
    const double dx_dtheta = -radius_ * sin_angle;
    const double dy_dtheta = radius_ * (cos_angle * cos_angle - sin_angle * sin_angle);
    return Vector(dx_dtheta * angular_velocity, dy_dtheta * angular_velocity);
}

Vector FigureEightTrajectory::getAcceleration(double t_sec) const
{
    if (total_time_ <= 0.0 || t_sec >= total_time_)
    {
        return Vector();
    }

    double angle_rad, angular_velocity, angular_acceleration;
    getAngularState(t_sec, angle_rad, angular_velocity, angular_acceleration);
    const double cos_angle = std::cos(angle_rad);
    const double sin_angle = std::sin(angle_rad);
    const double dx_dtheta  = -radius_ * sin_angle;
    const double dy_dtheta  = radius_ * (cos_angle * cos_angle - sin_angle * sin_angle);
    const double d2x_dtheta2 = -radius_ * cos_angle;
    const double d2y_dtheta2 = -4.0 * radius_ * sin_angle * cos_angle;
    return Vector(d2x_dtheta2 * angular_velocity * angular_velocity +
                      dx_dtheta * angular_acceleration,
                  d2y_dtheta2 * angular_velocity * angular_velocity +
                      dy_dtheta * angular_acceleration);
}

double FigureEightTrajectory::getTotalTime() const
{
    return total_time_;
}

std::vector<Rectangle> FigureEightTrajectory::getBoundingBoxes() const
{
    const double half_height = radius_ / 2.0;
    return {Rectangle(Point(center_.x() - radius_, center_.y() - half_height),
                      Point(center_.x() + radius_, center_.y() + half_height))};
}

void FigureEightTrajectory::populateProto(
    TbotsProto::TestTrajectoryPrimitive& proto) const
{
    auto* figure_eight_proto = proto.mutable_figure_eight();
    *(figure_eight_proto->mutable_center()) = *createPointProto(center_);
    figure_eight_proto->set_radius_meters(radius_);
    *(figure_eight_proto->mutable_start_angle()) = *createAngleProto(start_angle_);
    figure_eight_proto->set_angular_speed_rad_per_s(angular_speed_);
    figure_eight_proto->set_angular_acceleration_rad_per_s_2(angular_acceleration_);
    figure_eight_proto->set_orientation_mode(orientation_mode_);
}

const Point& FigureEightTrajectory::getCenter() const
{
    return center_;
}

double FigureEightTrajectory::getRadius() const
{
    return radius_;
}

const Angle& FigureEightTrajectory::getStartAngle() const
{
    return start_angle_;
}

double FigureEightTrajectory::getAngularSpeed() const
{
    return angular_speed_;
}

double FigureEightTrajectory::getAngularAcceleration() const
{
    return angular_acceleration_;
}

namespace
{
/**
 * Angular trajectory that follows the tangent (driving direction) of the figure
 * eight as the lemniscate parameter advances.
 */
class FigureEightDrivingDirectionTrajectory : public AngularTrajectory
{
   public:
    FigureEightDrivingDirectionTrajectory(const Angle& start_angle,
                                          double angular_speed,
                                          double angular_acceleration)
        : start_angle_(start_angle),
          profile_(angular_speed, angular_acceleration),
          direction_sign_(std::copysign(1.0, angular_speed))
    {
    }

    Angle getPosition(double t_sec) const override
    {
        const AngularState state = profile_.getState(t_sec);
        const double theta = start_angle_.toRadians() + state.angle_rad;
        double heading     = std::atan2(std::cos(2.0 * theta), -std::sin(theta));
        if (direction_sign_ < 0.0)
        {
            heading += M_PI;
        }
        return Angle::fromRadians(heading);
    }

    AngularVelocity getVelocity(double t_sec) const override
    {
        if (profile_.getTotalTime() <= 0.0 || t_sec >= profile_.getTotalTime())
        {
            return AngularVelocity();
        }
        const AngularState state = profile_.getState(t_sec);
        const double theta       = start_angle_.toRadians() + state.angle_rad;
        const double sin_theta   = std::sin(theta);
        const double cos_theta   = std::cos(theta);
        const double cos_2theta  = std::cos(2.0 * theta);
        const double denominator = sin_theta * sin_theta + cos_2theta * cos_2theta;
        const double d_heading_d_theta =
            cos_theta * (1.0 + 2.0 * sin_theta * sin_theta) / denominator;
        return AngularVelocity::fromRadians(d_heading_d_theta *
                                            state.velocity_rad_per_s);
    }

    AngularAcceleration getAcceleration(double t_sec) const override
    {
        if (profile_.getTotalTime() <= 0.0 || t_sec >= profile_.getTotalTime())
        {
            return AngularAcceleration();
        }
        const AngularState state = profile_.getState(t_sec);
        const double theta       = start_angle_.toRadians() + state.angle_rad;
        const double sin_theta   = std::sin(theta);
        const double cos_theta   = std::cos(theta);
        const double cos_2theta  = std::cos(2.0 * theta);
        const double denominator = sin_theta * sin_theta + cos_2theta * cos_2theta;
        const double d_heading_d_theta =
            cos_theta * (1.0 + 2.0 * sin_theta * sin_theta) / denominator;

        // Let c = cos(theta). The heading derivative simplifies to
        //   d_heading/d_theta = N / D
        // with N = c(3 - 2c^2) and D = 4c^4 - 5c^2 + 2.
        const double c_squared = cos_theta * cos_theta;
        const double numerator = cos_theta * (3.0 - 2.0 * c_squared);
        const double d_denominator = 4.0 * c_squared * c_squared -
                                     5.0 * c_squared + 2.0;
        const double d_numerator_d_theta =
            3.0 * sin_theta * (2.0 * c_squared - 1.0);
        const double d_denominator_d_theta =
            2.0 * sin_theta * cos_theta * (5.0 - 8.0 * c_squared);
        const double d2_heading_d_theta2 =
            (d_numerator_d_theta * d_denominator -
             numerator * d_denominator_d_theta) /
            (d_denominator * d_denominator);

        const double angular_velocity_rad_per_s = state.velocity_rad_per_s;
        const double angular_acceleration_rad_per_s_2 =
            d2_heading_d_theta2 * angular_velocity_rad_per_s *
                angular_velocity_rad_per_s +
            d_heading_d_theta * state.acceleration_rad_per_s_2;
        return AngularAcceleration::fromRadians(angular_acceleration_rad_per_s_2);
    }

    double getTotalTime() const override
    {
        return profile_.getTotalTime();
    }

   private:
    Angle start_angle_;
    TrapezoidalAngularProfile profile_;
    double direction_sign_;
};
}  // namespace

std::shared_ptr<AngularTrajectory> FigureEightTrajectory::createAngularTrajectory(
    const Angle& initial_orientation, const AngularVelocity& max_angular_velocity,
    const AngularAcceleration& max_angular_acceleration,
    const AngularAcceleration& max_angular_deceleration) const
{
    if (orientation_mode_ == TbotsProto::FigureEightTrajectory::FIXED_ORIENTATION)
    {
        return std::make_shared<ConstantAngularTrajectory>(initial_orientation,
                                                           total_time_);
    }

    return std::make_shared<FigureEightDrivingDirectionTrajectory>(
        start_angle_, angular_speed_, angular_acceleration_);
}
