#include "software/embedded/motion_control/lwpr_feedforward_controller.h"

#include <vector>

LwprFeedforwardVelocityController::LwprFeedforwardVelocityController(
    const robot_constants::RobotConstants& robot_constants)
    : model_(std::make_unique<LWPR_Object>(FeedforwardState_t::SizeAtCompileTime,
                                           EuclideanSpace_t::SizeAtCompileTime))
{
    // clang-format off
    input_bounds_ <<
        static_cast<double>(robot_constants.robot_max_speed_m_per_s),
        static_cast<double>(robot_constants.robot_max_speed_m_per_s),
        static_cast<double>(robot_constants.robot_max_ang_speed_rad_per_s),
        static_cast<double>(robot_constants.robot_max_acceleration_m_per_s_2),
        static_cast<double>(robot_constants.robot_max_acceleration_m_per_s_2),
        static_cast<double>(robot_constants.robot_max_ang_acceleration_rad_per_s_2);

    output_bounds_ <<
        static_cast<double>(robot_constants.robot_max_speed_m_per_s),
        static_cast<double>(robot_constants.robot_max_speed_m_per_s),
        static_cast<double>(robot_constants.robot_max_ang_speed_rad_per_s);
    // clang-format on

    output_bounds_ *= MAX_COMPENSATION_FACTOR;

    configureModel();
}

void LwprFeedforwardVelocityController::configureModel()
{
    model_->normIn(std::vector<double>(input_bounds_.data(),
                                       input_bounds_.data() + input_bounds_.size()));
    model_->normOut(std::vector<double>(output_bounds_.data(),
                                        output_bounds_.data() + output_bounds_.size()));

    model_->setInitD(INIT_DISTANCE_METRIC);
    model_->setInitAlpha(INIT_ALPHA);
    model_->updateD(true);
    model_->useMeta(true);
    model_->metaRate(META_RATE);
    model_->penalty(PENALTY);
    model_->initLambda(INIT_LAMBDA);
    model_->finalLambda(FINAL_LAMBDA);
    model_->tauLambda(TAU_LAMBDA);
    model_->wGen(W_GEN);
}

EuclideanSpace_t LwprFeedforwardVelocityController::predictCompensation(
    const EuclideanSpace_t& desired_velocity, double time_step_s)
{
    EuclideanSpace_t desired_acceleration = EuclideanSpace_t::Zero();
    if (previous_sample_.has_value())
    {
        desired_acceleration =
            (desired_velocity - previous_sample_->desired_velocity) / time_step_s;
    }

    FeedforwardState_t state;
    state.head<3>() = desired_velocity;
    state.tail<3>() = desired_acceleration;

    EuclideanSpace_t compensation = predict(state);

    // When commanding zero velocity, force the compensation to zero
    // so the robot does not drift while at rest
    if (desired_velocity.cwiseAbs().maxCoeff() <= 1e-4)
    {
        compensation = EuclideanSpace_t::Zero();
    }

    previous_sample_ = PreviousSample{state, desired_velocity, compensation};

    return compensation;
}

void LwprFeedforwardVelocityController::updateModel(
    const EuclideanSpace_t& measured_velocity)
{
    if (!previous_sample_.has_value())
    {
        return;
    }

    const PreviousSample& previous_sample = previous_sample_.value();

    // If we commanded zero velocity, do not update the model
    // (i.e. ignore any movement of the robot if we're not actively driving
    // the robot, so that we don't confuse the model if we pick up and move
    // the robot manually, or if the robot gets bumped around)
    if (previous_sample.desired_velocity.cwiseAbs().maxCoeff() <= 1e-4)
    {
        return;
    }

    EuclideanSpace_t error = previous_sample.desired_velocity - measured_velocity;
    error                  = error.cwiseMax(-1.0).cwiseMin(1.0);

    EuclideanSpace_t updated_compensation =
        previous_sample.compensation + ADAPTATION_RATE * error;
    updated_compensation =
        updated_compensation.cwiseMax(-output_bounds_).cwiseMin(output_bounds_);

    const std::vector<double> x(
        previous_sample.state.data(),
        previous_sample.state.data() + previous_sample.state.size());
    const std::vector<double> y(
        updated_compensation.data(),
        updated_compensation.data() + updated_compensation.size());

    model_->update(x, y);
}

void LwprFeedforwardVelocityController::reset()
{
    model_ = std::make_unique<LWPR_Object>(FeedforwardState_t::SizeAtCompileTime,
                                           EuclideanSpace_t::SizeAtCompileTime);
    configureModel();

    previous_sample_.reset();
}

EuclideanSpace_t LwprFeedforwardVelocityController::predict(
    const FeedforwardState_t& state)
{
    const std::vector<double> x(state.data(), state.data() + state.size());

    std::vector<double> confidence;
    std::vector<double> max_w;
    const std::vector<double> y = model_->predict(x, confidence, max_w, CUTOFF);

    EuclideanSpace_t compensation = EuclideanSpace_t::Zero();
    for (int i = 0; i < EuclideanSpace_t::SizeAtCompileTime; ++i)
    {
        // Do not predict until the model has seen enough data, and ignore
        // predictions from low-activation receptive fields
        if (model_->nData() < MIN_TRAINING_SAMPLES ||
            max_w[static_cast<std::size_t>(i)] < MAX_W_MAX)
        {
            compensation[i] = 0.0;
        }
        else
        {
            compensation[i] = y[static_cast<std::size_t>(i)];
        }
    }

    return compensation.cwiseMax(-output_bounds_).cwiseMin(output_bounds_);
}
