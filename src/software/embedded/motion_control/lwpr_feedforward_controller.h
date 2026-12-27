#pragma once

#include <Eigen/Dense>
#include <lwpr.hh>
#include <memory>
#include <optional>

#include "shared/robot_constants.h"
#include "software/physics/euclidean_to_wheel.h"

/**
 * State vector s(t) fed to the adaptive compensation model:
 *
 *   s(t) = [ vx_des, vy_des, w_des, ax_des, ay_des, alpha_des ]
 *
 * i.e. the desired velocity followed by the desired acceleration
 */
using FeedforwardState_t = Eigen::Matrix<double, 6, 1>;

/**
 * Online adaptive compensation feedforward velocity controller using
 * Locally Weighted Projection Regression (LWPR).
 *
 * Original paper:
 *
 *   Ommer, N., Stumpf, A., von Stryk, O. (2018).
 *   Real-Time Online Adaptive Feedforward Velocity Control
 *   for Unmanned Ground Vehicles.
 *   https://doi.org/10.1007/978-3-030-00308-1_1
 *
 * Learns a compensation policy that predicts a compensating velocity
 * added to the desired robot velocity so unmodeled disturbances are
 * cancelled a priori.
 */
class LwprFeedforwardVelocityController
{
   public:
    /**
     * Constructs the controller with an empty LWPR model.
     *
     * @param robot_constants Used to derive the input normalization and
     *                        output compensation bounds.
     */
    explicit LwprFeedforwardVelocityController(
        const robot_constants::RobotConstants& robot_constants);

    /**
     * Predicts the compensating velocity to add to the given desired velocity.
     *
     * @param desired_velocity The desired robot velocity
     * @param time_step_s      The time since the previous predict call, used to
                               estimate the desired acceleration
     * @return The compensating velocity to add to the desired velocity
     */
    EuclideanSpace_t predictCompensation(const EuclideanSpace_t& desired_velocity,
                                         double time_step_s);

    /**
     * Updates the compensation model using the measured robot velocity.
     *
     * @param measured_velocity The velocity the robot actually achieved after
     *                          commanding the last desired velocity
     */
    void updateModel(const EuclideanSpace_t& measured_velocity);

    /**
     * Clears the LWPR model and all internal state.
     */
    void reset();

   private:
    // Adaptation rate k used in the compensation update step
    static constexpr double ADAPTATION_RATE = 1.0;

    // Minimum number of training samples before predictions are allowed
    static constexpr int MIN_TRAINING_SAMPLES = 800;

    static constexpr double MAX_COMPENSATION_FACTOR = 0.5;

    // LWPR tuning parameters.
    // See https://homepages.inf.ed.ac.uk/svijayak/publications/klanke-JMLR2008-supp.pdf
    static constexpr double INIT_DISTANCE_METRIC = 50.0;
    static constexpr double INIT_ALPHA           = 250.0;
    static constexpr double META_RATE            = 250.0;
    static constexpr double PENALTY              = 1e-6;
    static constexpr double INIT_LAMBDA          = 0.999;
    static constexpr double FINAL_LAMBDA         = 0.9999;
    static constexpr double TAU_LAMBDA           = 0.9999;
    static constexpr double W_GEN                = 0.1;
    static constexpr double CUTOFF               = 0.001;
    static constexpr double MAX_W_MAX            = 0.0;

    /**
     * Applies the input/output normalization and tuning parameters to the
     * LWPR model.
     */
    void configureModel();

    /**
     * Runs the LWPR model on the given state, returning the predicted
     * velocity compensation.
     */
    EuclideanSpace_t predict(const FeedforwardState_t& state);

    FeedforwardState_t input_bounds_;
    EuclideanSpace_t output_bounds_;

    std::unique_ptr<LWPR_Object> model_;

    struct PreviousSample
    {
        FeedforwardState_t state;
        EuclideanSpace_t desired_velocity;
        EuclideanSpace_t compensation;
    };

    std::optional<PreviousSample> previous_sample_;
};
