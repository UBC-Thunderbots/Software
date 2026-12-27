#include <boost/program_options.hpp>
#include <fstream>
#include <mutex>

#include "proto/message_translation/tbots_protobuf.h"
#include "proto/sensor_msg.pb.h"
#include "proto/tbots_software_msgs.pb.h"
#include "proto/world.pb.h"
#include "software/constants.h"
#include "software/logger/logger.h"
#include "software/networking/unix/threaded_proto_unix_listener.hpp"
#include "software/networking/unix/threaded_proto_unix_sender.hpp"
#include "software/simulation/er_force_simulator.h"

/**
 * Creates a ER force simulator and sets up the appropriate
 * communication channels (unix senders/listeners). All inputs (left) and
 * outputs (right) shown below are over unix sockets.
 *
 *                        ┌────────────────────────────┐
 *   SimulatorTick        │                            │
 *   ─────────────────────►                            │
 *                        │     ER Force Simulator     │
 *                        │            Main            │
 *   WorldState           │                            │
 *   ─────────────────────►                            │ SSL_WrapperPacket
 *                        │                            ├───────────────────►
 *   Blue Primitive Set   │                            │
 *   ─────────────────────►  ┌──────────────────────┐  │ Blue Robot Status
 *   Yellow Primitive Set │  │                      │  ├───────────────────►
 *                        │  │                      │  │ Yellow Robot Status
 *                        │  │  ER Force Simulator  │  │
 *   Blue World           │  │                      │  │
 *   ─────────────────────►  │                      │  │
 *   Yellow World         │  └──────────────────────┘  │
 *                        └────────────────────────────┘
 */

struct CommandLineArgs
{
    bool help               = false;
    std::string runtime_dir = "/tmp/tbots";
    std::string division    = "div_b";
    bool enable_realism     = false;  // realism flag

    boost::program_options::options_description desc{"Options"};

    CommandLineArgs(int argc, char** argv)
    {
        desc.add_options()("help,h", boost::program_options::bool_switch(&help),
                           "Help screen");
        desc.add_options()("runtime_dir",
                           boost::program_options::value<std::string>(&runtime_dir),
                           "The directory to output logs and setup unix sockets.");
        desc.add_options()("division",
                           boost::program_options::value<std::string>(&division),
                           "div_a or div_b");
        desc.add_options()("enable_realism",
                           boost::program_options::bool_switch(&enable_realism),
                           "realism simulator");  // install terminal flag

        boost::program_options::variables_map vm;
        boost::program_options::store(parse_command_line(argc, argv, desc), vm);
        boost::program_options::notify(vm);
    }
};


int main(int argc, char** argv)
{
    CommandLineArgs args{argc, argv};

    if (args.help)
    {
        std::cout << args.desc << std::endl;
        return 0;
    }

    std::string runtime_dir = args.runtime_dir;
    LoggerSingleton::initializeLogger(runtime_dir, nullptr);

    std::shared_ptr<ErForceSimulator> er_force_sim;
    std::unique_ptr<RealismConfigErForce> realism_config;

    if (args.enable_realism)
    {
        realism_config = ErForceSimulator::createRealisticRealismConfig();
    }
    else
    {
        std::string runtime_dir = args.runtime_dir;
        LoggerSingleton::initializeLogger(runtime_dir, nullptr);

        /**
         * Creates a ER force simulator and sets up the appropriate
         * communication channels (unix senders/listeners). All inputs (left) and
         * outputs (right) shown below are over unix sockets.
         *
         *
         *                        ┌────────────────────────────┐
         *   SimulatorTick        │                            │
         *   ─────────────────────►                            │
         *                        │     ER Force Simulator     │
         *                        │            Main            │
         *   WorldState           │                            │
         *   ─────────────────────►                            │ SSL_WrapperPacket
         *                        │                            ├───────────────────►
         *   Blue Primitive Set   │                            │
         *   ─────────────────────►  ┌──────────────────────┐  │ Blue Robot Status
         *   Yellow Primitive Set │  │                      │  ├───────────────────►
         *                        │  │                      │  │ Yellow Robot Status
         *                        │  │  ER Force Simulator  │  │
         *   Blue World           │  │                      │  │
         *   ─────────────────────►  │                      │  │
         *   Yellow World         │  └──────────────────────┘  │
         *                        └────────────────────────────┘
         */
        std::shared_ptr<ErForceSimulator> er_force_sim;
        std::unique_ptr<RealismConfigErForce> realism_config;

        if (args.enable_realism)
        {
            realism_config = ErForceSimulator::createRealisticRealismConfig();
        }
        else
        {
            realism_config = ErForceSimulator::createDefaultRealismConfig();
        }

        if (args.division == "div_a")
        {
            er_force_sim = std::make_shared<ErForceSimulator>(
                TbotsProto::FieldType::DIV_A, robot_constants::createRobotConstants(),
                realism_config);
        }
        else
        {
            er_force_sim = std::make_shared<ErForceSimulator>(
                TbotsProto::FieldType::DIV_B, robot_constants::createRobotConstants(),
                realism_config);
        }

        std::mutex simulator_mutex;

        // World Buffer
        TbotsProto::World blue_vision;
        TbotsProto::World yellow_vision;

        // Outputs
        // SSL Wrapper Output
        auto blue_ssl_wrapper_output =
            ThreadedProtoUnixSender<SSLProto::SSL_WrapperPacket>(runtime_dir +
                                                                 BLUE_SSL_WRAPPER_PATH);
        auto yellow_ssl_wrapper_output =
            ThreadedProtoUnixSender<SSLProto::SSL_WrapperPacket>(runtime_dir +
                                                                 YELLOW_SSL_WRAPPER_PATH);
        auto common_ssl_wrapper_output =
            ThreadedProtoUnixSender<SSLProto::SSL_WrapperPacket>(runtime_dir +
                                                                 SSL_WRAPPER_PATH);

        // Robot Status Outputs
        auto blue_robot_status_output = ThreadedProtoUnixSender<TbotsProto::RobotStatus>(
            runtime_dir + BLUE_ROBOT_STATUS_PATH);
        auto yellow_robot_status_output =
            ThreadedProtoUnixSender<TbotsProto::RobotStatus>(runtime_dir +
                                                             YELLOW_ROBOT_STATUS_PATH);

        // Simulator State as World State Output
        auto simulator_state_output = ThreadedProtoUnixSender<world::SimulatorState>(
            runtime_dir + SIMULATOR_STATE_PATH);


        // World State Received Trigger as Simulator Output
        auto world_state_received_trigger =
            ThreadedProtoUnixSender<TbotsProto::WorldStateReceivedTrigger>(
                runtime_dir + WORLD_STATE_RECEIVED_TRIGGER_PATH);

        // Inputs
        // World State Input: Configures the ERForceSimulator
        auto world_state_input = ThreadedProtoUnixListener<TbotsProto::WorldState>(
            runtime_dir + WORLD_STATE_PATH,
            [&](TbotsProto::WorldState input)
            {
                std::scoped_lock lock(simulator_mutex);
                er_force_sim->setWorldState(input);

                auto world_state_received_trigger_msg =
                    *createWorldStateReceivedTrigger();
                world_state_received_trigger.sendProto(world_state_received_trigger_msg);
            });

        // World Input: Buffer vision until we have primitives to tick
        // the simulator with
        auto blue_world_input = ThreadedProtoUnixListener<TbotsProto::World>(
            runtime_dir + BLUE_WORLD_PATH,
            [&](TbotsProto::World input)
            {
                std::scoped_lock lock(simulator_mutex);
                blue_vision = input;
            });

        auto yellow_world_input = ThreadedProtoUnixListener<TbotsProto::World>(
            runtime_dir + YELLOW_WORLD_PATH,
            [&](TbotsProto::World input)
            {
                std::scoped_lock lock(simulator_mutex);
                yellow_vision = input;
            });

        // PrimitiveSet Input: set the primitive set with cached vision
        auto yellow_primitive_set_input =
            ThreadedProtoUnixListener<TbotsProto::PrimitiveSet>(
                runtime_dir + YELLOW_PRIMITIVE_SET,
                [&](TbotsProto::PrimitiveSet input)
                {
                    std::scoped_lock lock(simulator_mutex);
                    er_force_sim->setYellowRobotPrimitiveSet(
                        input, std::make_unique<TbotsProto::World>(yellow_vision));
                });

        auto blue_primitive_set_input =
            ThreadedProtoUnixListener<TbotsProto::PrimitiveSet>(
                runtime_dir + BLUE_PRIMITIVE_SET,
                [&](TbotsProto::PrimitiveSet input)
                {
                    std::scoped_lock lock(simulator_mutex);
                    er_force_sim->setBlueRobotPrimitiveSet(
                        input, std::make_unique<TbotsProto::World>(blue_vision));
                });

        // Simulator Tick Input
        auto simulator_tick = ThreadedProtoUnixListener<TbotsProto::SimulatorTick>(
            runtime_dir + SIMULATION_TICK_PATH,
            [&](TbotsProto::SimulatorTick input)
            {
                std::scoped_lock lock(simulator_mutex);

                // Step the simulation and send back the wrapper packets and
                // the robot status msgs
                er_force_sim->stepSimulation(
                    Duration::fromMilliseconds(input.milliseconds()));

                for (const auto& packet : er_force_sim->getSSLWrapperPackets())
                {
                    blue_ssl_wrapper_output.sendProto(packet);
                    yellow_ssl_wrapper_output.sendProto(packet);
                    common_ssl_wrapper_output.sendProto(packet);
                }

                for (const auto& packet : er_force_sim->getBlueRobotStatuses())
                {
                    blue_robot_status_output.sendProto(packet);
                }

                for (const auto& packet : er_force_sim->getYellowRobotStatuses())
                {
                    yellow_robot_status_output.sendProto(packet);
                }

                simulator_state_output.sendProto(er_force_sim->getSimulatorState());
            });

        // This blocks forever without using the CPU
        std::promise<void>().get_future().wait();
    }

    if (args.division == "div_a")
    {
        er_force_sim = std::make_shared<ErForceSimulator>(
            TbotsProto::FieldType::DIV_A, robot_constants::createRobotConstants(),
            realism_config);
    }
    else
    {
        er_force_sim = std::make_shared<ErForceSimulator>(
            TbotsProto::FieldType::DIV_B, robot_constants::createRobotConstants(),
            realism_config);
    }

    std::mutex simulator_mutex;

    // World Buffer
    TbotsProto::World blue_vision;
    TbotsProto::World yellow_vision;

    // Outputs
    // Sensor Proto Output
    auto blue_sensor_proto_output =
        ThreadedProtoUnixSender<SensorProto>(runtime_dir + BLUE_SENSOR_PROTO_PATH);
    auto yellow_sensor_proto_output =
        ThreadedProtoUnixSender<SensorProto>(runtime_dir + YELLOW_SENSOR_PROTO_PATH);

    // SSL Wrapper Output
    auto autoref_ssl_wrapper_output =
        ThreadedProtoUnixSender<SSLProto::SSL_WrapperPacket>(runtime_dir +
                                                             SSL_WRAPPER_PATH);

    // Robot Status Outputs
    auto blue_robot_status_output = ThreadedProtoUnixSender<TbotsProto::RobotStatus>(
        runtime_dir + BLUE_ROBOT_STATUS_PATH);
    auto yellow_robot_status_output = ThreadedProtoUnixSender<TbotsProto::RobotStatus>(
        runtime_dir + YELLOW_ROBOT_STATUS_PATH);

    // Simulator State as World State Output
    auto simulator_state_output = ThreadedProtoUnixSender<world::SimulatorState>(
        runtime_dir + SIMULATOR_STATE_PATH);

    // World State Received Trigger as Simulator Output
    auto world_state_received_trigger =
        ThreadedProtoUnixSender<TbotsProto::WorldStateReceivedTrigger>(
            runtime_dir + WORLD_STATE_RECEIVED_TRIGGER_PATH);

    bool has_sent_world_state_trigger = false;

    struct SyncState
    {
        std::condition_variable cv;
        // Initialize all variables as true, so we can process the first simulator tick
        bool blue_world{true};
        bool blue_primitive{true};
        bool yellow_world{true};
        bool yellow_primitive{true};
    } sync_state;


    // Inputs
    // World State Input: Configures the ERForceSimulator
    const auto world_state_input = ThreadedProtoUnixListener<TbotsProto::WorldState>(
        runtime_dir + WORLD_STATE_PATH,
        [&](TbotsProto::WorldState input)
        {
            std::scoped_lock lock(simulator_mutex);
            er_force_sim->setWorldState(input);

            if (!has_sent_world_state_trigger)
            {
                auto world_state_received_trigger_msg =
                    *createWorldStateReceivedTrigger();
                world_state_received_trigger.sendProto(world_state_received_trigger_msg);
                has_sent_world_state_trigger = true;
            }
        });

    // World Input: Buffer vision until we have primitives to tick
    // the simulator with
    const auto blue_world_input = ThreadedProtoUnixListener<TbotsProto::World>(
        runtime_dir + BLUE_WORLD_PATH,
        [&](TbotsProto::World input)
        {
            std::scoped_lock lock(simulator_mutex);
            if (sync_state.blue_world)
            {
                LOG(WARNING) << "Received two blue worlds in one tick, race condition.";
            }
            sync_state.blue_world = true;
            sync_state.cv.notify_all();

            blue_vision = input;
        });

    const auto yellow_world_input = ThreadedProtoUnixListener<TbotsProto::World>(
        runtime_dir + YELLOW_WORLD_PATH,
        [&](TbotsProto::World input)
        {
            std::scoped_lock lock(simulator_mutex);
            if (sync_state.yellow_world)
            {
                LOG(WARNING) << "Received two yellow worlds in one tick, race condition.";
            }
            sync_state.yellow_world = true;
            sync_state.cv.notify_all();

            yellow_vision = input;
        });

    // PrimitiveSet Input: set the primitive set with cached vision
    const auto yellow_primitive_set_input = ThreadedProtoUnixListener<
        TbotsProto::PrimitiveSet>(
        runtime_dir + YELLOW_PRIMITIVE_SET,
        [&](TbotsProto::PrimitiveSet input)
        {
            std::unique_lock lock(simulator_mutex);
            sync_state.cv.wait(lock, [&sync_state] { return sync_state.yellow_world; });

            if (sync_state.yellow_primitive)
            {
                LOG(WARNING)
                    << "Received two yellow primitive sets in one tick, race condition.";
            }
            sync_state.yellow_primitive = true;
            sync_state.cv.notify_all();

            er_force_sim->setYellowRobotPrimitiveSet(
                input, std::make_unique<TbotsProto::World>(yellow_vision));
        });

    const auto blue_primitive_set_input = ThreadedProtoUnixListener<
        TbotsProto::PrimitiveSet>(
        runtime_dir + BLUE_PRIMITIVE_SET,
        [&](TbotsProto::PrimitiveSet input)
        {
            std::unique_lock lock(simulator_mutex);
            sync_state.cv.wait(lock, [&sync_state] { return sync_state.blue_world; });

            if (sync_state.blue_primitive)
            {
                LOG(WARNING)
                    << "Received two blue primitive sets in one tick, race condition.";
            }
            sync_state.blue_primitive = true;
            sync_state.cv.notify_all();

            er_force_sim->setBlueRobotPrimitiveSet(
                input, std::make_unique<TbotsProto::World>(blue_vision));
        });

    // Simulator Tick Input
    const auto simulator_tick = ThreadedProtoUnixListener<TbotsProto::SimulatorTick>(
        runtime_dir + SIMULATION_TICK_PATH,
        [&](TbotsProto::SimulatorTick input)
        {
            std::unique_lock lock(simulator_mutex);

            sync_state.cv.wait(lock,
                               [&sync_state]
                               {
                                   return sync_state.blue_world &&
                                          sync_state.blue_primitive &&
                                          sync_state.yellow_world &&
                                          sync_state.yellow_primitive;
                               });

            sync_state.blue_world       = false;
            sync_state.blue_primitive   = false;
            sync_state.yellow_world     = false;
            sync_state.yellow_primitive = false;

            // Step the simulation and send back the wrapper packets and
            // the robot status msgs
            er_force_sim->stepSimulation(
                Duration::fromMilliseconds(input.milliseconds()));

            for (const auto& packet : er_force_sim->getSSLWrapperPackets())
            {
                autoref_ssl_wrapper_output.sendProto(packet);

                const auto create_sensor_proto = [&](const auto& robot_statuses)
                {
                    auto sensor_proto                      = SensorProto();
                    *sensor_proto.mutable_ssl_vision_msg() = packet;
                    for (auto robot_status : robot_statuses)
                    {
                        robot_status.mutable_time_sent()->set_epoch_timestamp_seconds(
                            packet.detection().t_capture());
                        *sensor_proto.add_robot_status_msgs() = robot_status;
                    }
                    return sensor_proto;
                };

                blue_sensor_proto_output.sendProto(
                    create_sensor_proto(er_force_sim->getBlueRobotStatuses()));
                yellow_sensor_proto_output.sendProto(
                    create_sensor_proto(er_force_sim->getYellowRobotStatuses()));
            }

            simulator_state_output.sendProto(er_force_sim->getSimulatorState());
        });

    // All listeners are now bound, so it is safe for clients to start sending messages
    std::ofstream(runtime_dir + BINARY_READY_MARKER_PATH).close();

    // This blocks forever without using the CPU
    std::promise<void>().get_future().wait();
}
