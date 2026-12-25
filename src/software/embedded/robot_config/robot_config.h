#pragma once

#include <filesystem>
#include <string>
#include <toml++/toml.hpp>

#include "software/logger/logger.h"
#include "software/world/robot_state.h"

struct RobotConfig
{
    RobotId robot_id;
    int channel_id;
    std::string network_interface;
    double kick_coeff;
    int kick_constant;
    int chip_pulse_width;
};

/**
 * Loads a robot configuration from a TOML file.
 *
 * Missing or invalid fields use their default values. If the file does not
 * exist, a default configuration file is created.
 *
 * @param config_file_path Path to the config file
 * @return The loaded robot config
 */
RobotConfig loadRobotConfig(const std::filesystem::path& config_file_path);

/**
 * Writes a robot configuration to a TOML file.
 *
 * @param config_file_path Path to the output config file
 * @param robot_config The robot config to write
 */
void writeRobotConfig(const std::filesystem::path& config_file_path,
                      const RobotConfig& robot_config);

/**
 * Gets the default robot configuration file path.
 *
 * @return Path to the default location of the robot config file
 */
std::filesystem::path getDefaultRobotConfigFilePath();

/**
 * Gets the default robot configuration.
 *
 * @return The default robot config
 */
RobotConfig getDefaultRobotConfig();
