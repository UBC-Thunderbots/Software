#pragma once

#include <memory>

#include "proto/primitive.pb.h"
#include "software/ai/navigator/trajectory/trajectory_2d.h"
#include "software/ai/navigator/trajectory/trajectory_angular.h"
#include "software/geom/angle.h"
#include "software/geom/angular_acceleration.h"
#include "software/geom/angular_velocity.h"

/**
 * Interface for predetermined test trajectories that can be sent to a robot as a
 * TestTrajectoryPrimitive.
 *
 * Subclasses describe their shape analytically (or as a composition of analytic
 * trajectories) and serialize the parameters needed to reconstruct themselves into the
 * TestTrajectoryPrimitive proto. Adding a new test trajectory only requires implementing
 * this interface and adding a new field to the TestTrajectoryPrimitive proto.
 */
class TestTrajectory : public Trajectory2D
{
   public:
    ~TestTrajectory() override = default;

    /**
     * Populate the test trajectory shape parameters in the given proto.
     *
     * @param proto The TestTrajectoryPrimitive proto to populate.
     */
    virtual void populateProto(TbotsProto::TestTrajectoryPrimitive& proto) const = 0;

    /**
     * Create the angular trajectory that accompanies this linear trajectory.
     *
     * @param initial_orientation The robot's orientation when the trajectory begins.
     *                            Used by fixed-orientation trajectories.
     * @param max_angular_velocity Maximum angular speed allowed
     * @param max_angular_acceleration Maximum angular acceleration allowed
     * @param max_angular_deceleration Maximum angular deceleration allowed
     * @return The angular trajectory corresponding to the configured orientation mode
     */
    virtual std::shared_ptr<AngularTrajectory> createAngularTrajectory(
        const Angle& initial_orientation,
        const AngularVelocity& max_angular_velocity,
        const AngularAcceleration& max_angular_acceleration,
        const AngularAcceleration& max_angular_deceleration) const = 0;

};
