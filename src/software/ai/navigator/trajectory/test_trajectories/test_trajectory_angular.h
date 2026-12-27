#pragma once

#include <algorithm>
#include <cmath>

#include "software/ai/navigator/trajectory/trajectory_angular.h"
#include "software/geom/angle.h"
#include "software/geom/angular_acceleration.h"
#include "software/geom/angular_velocity.h"

/**
 * State of an angular trajectory at a point in time.
 */
struct AngularState
{
    double angle_rad          = 0.0;
    double velocity_rad_per_s = 0.0;
    double acceleration_rad_per_s_2 = 0.0;
};

/**
 * A trapezoidal (or triangular) angular velocity profile over a fixed angle.
 *
 * The profile accelerates from rest to a cruise angular speed, cruises, and decelerates
 * back to rest. If the requested cruise speed cannot be reached, it uses a triangular
 * profile with a lower peak speed.
 */
class TrapezoidalAngularProfile
{
   public:
    TrapezoidalAngularProfile(double angular_speed_rad_per_s,
                              double angular_acceleration_rad_per_s_2)
        : angular_speed_(angular_speed_rad_per_s),
          angular_acceleration_(std::abs(angular_acceleration_rad_per_s_2))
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

    AngularState getState(double t_sec) const
    {
        AngularState state;
        const double t = std::clamp(t_sec, 0.0, total_time_);
        const double sign = std::copysign(1.0, angular_speed_);

        if (angular_acceleration_ <= 1e-9)
        {
            state.angle_rad           = angular_speed_ * t;
            state.velocity_rad_per_s  = angular_speed_;
            state.acceleration_rad_per_s_2 = 0.0;
            return state;
        }

        if (t < ramp_time_)
        {
            const double a                 = sign * angular_acceleration_;
            state.angle_rad                = 0.5 * a * t * t;
            state.velocity_rad_per_s       = a * t;
            state.acceleration_rad_per_s_2 = a;
            return state;
        }

        const double ramp_speed = cruise_speed_;
        const double ramp_angle = 0.5 * std::abs(ramp_speed) * ramp_time_;
        if (t < ramp_time_ + cruise_time_)
        {
            const double u                 = t - ramp_time_;
            state.angle_rad                = sign * ramp_angle + ramp_speed * u;
            state.velocity_rad_per_s       = ramp_speed;
            state.acceleration_rad_per_s_2 = 0.0;
            return state;
        }

        const double u                     = t - ramp_time_ - cruise_time_;
        state.angle_rad = sign * (ramp_angle + cruise_angle_) + ramp_speed * u -
                          0.5 * sign * angular_acceleration_ * u * u;
        state.velocity_rad_per_s       = ramp_speed - sign * angular_acceleration_ * u;
        state.acceleration_rad_per_s_2 = -sign * angular_acceleration_;
        return state;
    }

    double getTotalTime() const
    {
        return total_time_;
    }

   private:
    double angular_speed_;
    double angular_acceleration_;
    double cruise_speed_ = 0.0;
    double ramp_time_    = 0.0;
    double cruise_time_  = 0.0;
    double cruise_angle_ = 0.0;
    double total_time_   = 0.0;
};

/**
 * An angular trajectory that holds a fixed orientation for the duration of a linear
 * trajectory.
 */
class ConstantAngularTrajectory : public AngularTrajectory
{
   public:
    ConstantAngularTrajectory(const Angle& orientation, double total_time_sec)
        : orientation_(orientation), total_time_(total_time_sec)
    {
    }

    Angle getPosition(double) const override
    {
        return orientation_;
    }

    AngularVelocity getVelocity(double) const override
    {
        return AngularVelocity();
    }

    AngularAcceleration getAcceleration(double) const override
    {
        return AngularAcceleration();
    }

    double getTotalTime() const override
    {
        return total_time_;
    }

   private:
    Angle orientation_;
    double total_time_;
};

/**
 * An angular trajectory that follows a trapezoidal angular velocity profile from a given
 * starting orientation.
 */
class OffsetTrapezoidalAngularTrajectory : public AngularTrajectory
{
   public:
    OffsetTrapezoidalAngularTrajectory(const Angle& start_orientation,
                                       const TrapezoidalAngularProfile& profile)
        : start_orientation_(start_orientation), profile_(profile)
    {
    }

    Angle getPosition(double t_sec) const override
    {
        return start_orientation_ +
               Angle::fromRadians(profile_.getState(t_sec).angle_rad);
    }

    AngularVelocity getVelocity(double t_sec) const override
    {
        if (profile_.getTotalTime() <= 0.0 || t_sec >= profile_.getTotalTime())
        {
            return AngularVelocity();
        }
        return AngularVelocity::fromRadians(
            profile_.getState(t_sec).velocity_rad_per_s);
    }

    AngularAcceleration getAcceleration(double t_sec) const override
    {
        if (profile_.getTotalTime() <= 0.0 || t_sec >= profile_.getTotalTime())
        {
            return AngularAcceleration();
        }
        return AngularAcceleration::fromRadians(
            profile_.getState(t_sec).acceleration_rad_per_s_2);
    }

    double getTotalTime() const override
    {
        return profile_.getTotalTime();
    }

   private:
    Angle start_orientation_;
    TrapezoidalAngularProfile profile_;
};
