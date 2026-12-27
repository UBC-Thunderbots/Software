#pragma once

#include <vector>

#include "software/ai/navigator/trajectory/bang_bang_trajectory_1d.h"
#include "software/ai/navigator/trajectory/kinematic_constraints.h"
#include "software/ai/navigator/trajectory/test_trajectories/test_trajectory.h"
#include "software/geom/point.h"
#include "software/geom/rectangle.h"
#include "software/geom/vector.h"

/**
 * A trajectory that traces the perimeter of a square. The robot starts at one corner,
 * drives to each of the next corners in counter-clockwise order, and returns to the
 * starting corner.
 *
 * Each edge is traversed with a trapezoidal/triangular speed profile that starts and
 * ends at rest, so the robot comes to a full stop at every corner before accelerating
 * along the next edge.
 */
class SquareTrajectory : public TestTrajectory
{
   public:
    /**
     * Construct a square trajectory starting at the corner closest to start_position.
     *
     * @param center The center of the square
     * @param side_length The length of each side in meters
     * @param start_position A position used to choose the starting corner
     * @param constraints Kinematic constraints to respect along each edge
     */
    SquareTrajectory(
        const Point& center, double side_length, const Point& start_position,
        const KinematicConstraints& constraints,
        TbotsProto::SquareTrajectory::OrientationMode orientation_mode =
            TbotsProto::SquareTrajectory::FIXED_ORIENTATION);

    /**
     * Construct a square trajectory starting at the given corner.
     *
     * @param center The center of the square
     * @param side_length The length of each side in meters
     * @param start_corner The corner to start at, numbered counter-clockwise starting
     *                     from the bottom-left corner (0 = bottom-left, 1 = bottom-right,
     *                     2 = top-right, 3 = top-left)
     * @param constraints Kinematic constraints to respect along each edge
     */
    SquareTrajectory(
        const Point& center, double side_length, unsigned int start_corner,
        const KinematicConstraints& constraints,
        TbotsProto::SquareTrajectory::OrientationMode orientation_mode =
            TbotsProto::SquareTrajectory::FIXED_ORIENTATION);

    /**
     * Construct a square trajectory starting at the given corner with explicit speed
     * limits.
     *
     * @param center The center of the square
     * @param side_length The length of each side in meters
     * @param start_corner The corner to start at, numbered counter-clockwise starting
     *                     from the bottom-left corner
     * @param max_velocity The maximum speed along an edge in m/s
     * @param max_acceleration The maximum acceleration while ramping up in m/s^2
     * @param max_deceleration The maximum deceleration while ramping down in m/s^2
     */
    SquareTrajectory(
        const Point& center, double side_length, unsigned int start_corner,
        double max_velocity, double max_acceleration, double max_deceleration,
        TbotsProto::SquareTrajectory::OrientationMode orientation_mode =
            TbotsProto::SquareTrajectory::FIXED_ORIENTATION);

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

    const Point& getCenter() const;
    double getSideLength() const;
    unsigned int getStartCorner() const;
    double getMaxVelocity() const;
    double getMaxAcceleration() const;
    double getMaxDeceleration() const;

    /**
     * Get the position of a corner of the square.
     *
     * @param corner The corner index (wraps modulo 4)
     * @return The corner position
     */
    Point getCorner(unsigned int corner) const;

   private:
    Point center_;
    double side_length_;
    unsigned int start_corner_;
    double max_velocity_;
    double max_acceleration_;
    double max_deceleration_;

    BangBangTrajectory1D edge_trajectory_;
    double edge_time_  = 0.0;
    double total_time_ = 0.0;

    Vector getEdgeDirection(unsigned int corner) const;

    TbotsProto::SquareTrajectory::OrientationMode orientation_mode_ =
        TbotsProto::SquareTrajectory::FIXED_ORIENTATION;
};
