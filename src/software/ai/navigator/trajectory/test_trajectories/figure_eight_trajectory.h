#pragma once

#include <vector>

#include "software/ai/navigator/trajectory/kinematic_constraints.h"
#include "software/ai/navigator/trajectory/test_trajectories/test_trajectory.h"
#include "software/geom/angle.h"
#include "software/geom/point.h"
#include "software/geom/rectangle.h"
#include "software/geom/vector.h"

/**
 * A trajectory that traces a figure eight (a lemniscate of Gerono) parametrized by an
 * angle theta:
 *
 *   x(theta) = center.x + radius * cos(theta)
 *   y(theta) = center.y + radius * sin(theta) * cos(theta)
 *
 * Position, velocity, and acceleration are computed analytically from time. If an
 * angular acceleration is provided, the angular speed along theta ramps up from zero,
 * cruises at the configured angular speed, then ramps down to zero at the end of the
 * figure eight so the trajectory starts and finishes at rest.
 */
class FigureEightTrajectory : public TestTrajectory
{
   public:
    /**
     * Construct a figure eight trajectory with constant angular speed.
     *
     * @param center The center of the figure eight
     * @param radius The horizontal half-width of the figure eight in meters
     * @param start_angle The angle parameter at which the trajectory starts
     * @param angular_speed_rad_per_s The constant angular speed in radians per second
     */
    FigureEightTrajectory(const Point& center, double radius, const Angle& start_angle,
                          double angular_speed_rad_per_s);

    /**
     * Construct a figure eight trajectory with a trapezoidal angular velocity profile.
     *
     * @param center The center of the figure eight
     * @param radius The horizontal half-width of the figure eight in meters
     * @param start_angle The angle parameter at which the trajectory starts
     * @param angular_speed_rad_per_s The cruise angular speed in radians per second
     * @param angular_acceleration_rad_per_s_2 The magnitude of the angular acceleration
     *                                         used to ramp the angular speed up and down.
     *                                         A value of zero means constant angular
     *                                         speed.
     */
    FigureEightTrajectory(
        const Point& center, double radius, const Angle& start_angle,
        double angular_speed_rad_per_s, double angular_acceleration_rad_per_s_2,
        TbotsProto::FigureEightTrajectory::OrientationMode orientation_mode =
            TbotsProto::FigureEightTrajectory::FIXED_ORIENTATION);

    /**
     * Construct a figure eight trajectory starting with angle parameter zero.
     *
     * @param center The center of the figure eight
     * @param radius The horizontal half-width of the figure eight in meters
     * @param angular_speed_rad_per_s The constant angular speed in radians per second
     */
    FigureEightTrajectory(const Point& center, double radius,
                          double angular_speed_rad_per_s);

    /**
     * Construct a figure eight trajectory starting at the angle parameter obtained from
     * start_position around the center, using the fastest angular speed and acceleration
     * allowed by the constraints. The angular speed ramps up from rest and back down to
     * rest.
     *
     * @param center The center of the figure eight
     * @param radius The horizontal half-width of the figure eight in meters
     * @param start_position A position used to determine the starting angle
     * @param constraints The kinematic constraints to respect
     */
    FigureEightTrajectory(
        const Point& center, double radius, const Point& start_position,
        const KinematicConstraints& constraints,
        TbotsProto::FigureEightTrajectory::OrientationMode orientation_mode =
            TbotsProto::FigureEightTrajectory::FIXED_ORIENTATION);

    Point getPosition(double t_sec) const override;
    Vector getVelocity(double t_sec) const override;
    Vector getAcceleration(double t_sec) const override;
    double getTotalTime() const override;
    std::vector<Rectangle> getBoundingBoxes() const override;
    void populateProto(TbotsProto::TestTrajectoryPrimitive& proto) const override;
    std::shared_ptr<AngularTrajectory> createAngularTrajectory(
        const Angle& initial_orientation,
        const AngularVelocity& max_angular_velocity,
        const AngularAcceleration& max_angular_acceleration,
        const AngularAcceleration& max_angular_deceleration) const override;

    /**
     * Get the maximum constant angular speed that keeps the figure eight motion within
     * the given kinematic constraints.
     *
     * @param radius The horizontal half-width in meters
     * @param max_velocity The maximum linear speed in m/s
     * @param max_acceleration The maximum linear acceleration in m/s^2
     *
     * @return The maximum angular speed in radians per second
     */
    static double maxAngularSpeed(double radius, double max_velocity,
                                  double max_acceleration);

    const Point& getCenter() const;
    double getRadius() const;
    const Angle& getStartAngle() const;
    double getAngularSpeed() const;
    double getAngularAcceleration() const;

   private:
    /**
     * Compute the angle state at time t.
     */
    void getAngularState(double t_sec, double& angle_rad, double& angular_velocity,
                         double& angular_acceleration) const;

    Point center_;
    double radius_;
    Angle start_angle_;
    double angular_speed_;
    double angular_acceleration_;
    double ramp_time_    = 0.0;
    double cruise_time_  = 0.0;
    double cruise_angle_ = 0.0;
    double total_time_   = 0.0;
    double cruise_speed_ = 0.0;
    TbotsProto::FigureEightTrajectory::OrientationMode orientation_mode_ =
        TbotsProto::FigureEightTrajectory::FIXED_ORIENTATION;
};
