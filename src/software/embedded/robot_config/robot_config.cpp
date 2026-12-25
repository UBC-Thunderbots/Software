#include "software/embedded/robot_config/robot_config.h"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <tuple>
#include <utility>

template <typename T>
struct RobotConfigField
{
    std::string key;
    T RobotConfig::* member;
    T default_value;
};

// clang-format off
static constexpr auto ROBOT_CONFIG_FIELDS = std::tuple
{
    RobotConfigField<RobotId>{"robot_id", &RobotConfig::robot_id, 1},
    RobotConfigField<int>{"channel_id", &RobotConfig::channel_id, 0},
    RobotConfigField<std::string>{"network_interface", &RobotConfig::network_interface, "tbotswifi5"},
    RobotConfigField<double>{"kick_coeff", &RobotConfig::kick_coeff, 0.0},
    RobotConfigField<int>{"kick_constant", &RobotConfig::kick_constant, 0},
    RobotConfigField<int>{"chip_pulse_width", &RobotConfig::chip_pulse_width, 0},
};
// clang-format on

static const std::string ROBOT_CONFIG_FILE_NAME = "robot_config.toml";

template <typename T>
static T getRobotConfigValue(const toml::table& config, const RobotConfigField<T>& field)
{
    if (std::optional<T> value = config[field.key].template value<T>())
    {
        return *value;
    }

    LOG(WARNING) << "Missing or invalid robot config key '" << field.key
                 << "', using default value: " << field.default_value;

    return field.default_value;
}

RobotConfig loadRobotConfig(const std::filesystem::path& config_file_path)
{
    if (!std::filesystem::exists(config_file_path))
    {
        LOG(INFO) << "Robot config file does not exist, creating default: "
                  << config_file_path.string();

        writeRobotConfig(config_file_path, getDefaultRobotConfig());
    }

    try
    {
        toml::table toml_table = toml::parse_file(config_file_path.string());

        RobotConfig robot_config;
        std::apply(
            [&](const auto&... fields)
            {
                ((robot_config.*(fields.member) =
                      getRobotConfigValue(toml_table, fields)),
                 ...);
            },
            ROBOT_CONFIG_FIELDS);

        LOG(INFO) << "Successfully loaded robot config from: "
                  << config_file_path.string();

        return robot_config;
    }
    catch (const toml::parse_error& err)
    {
        LOG(WARNING) << "Failed to parse robot config file: " << config_file_path.string()
                     << ", using default. Error: " << err.description();

        return getDefaultRobotConfig();
    }
}

void writeRobotConfig(const std::filesystem::path& config_file_path,
                      const RobotConfig& robot_config)
{
    toml::table toml_table = std::apply(
        [&](const auto&... fields)
        { return toml::table{{fields.key, robot_config.*(fields.member)}...}; },
        ROBOT_CONFIG_FIELDS);

    std::ofstream file(config_file_path);
    if (file.is_open())
    {
        file << toml_table;
        file.close();
    }
    else
    {
        LOG(WARNING) << "Failed to open robot config file for writing: "
                     << config_file_path.string();
    }
}

std::filesystem::path getDefaultRobotConfigFilePath()
{
    std::filesystem::path home_dir(std::getenv("HOME"));
    return home_dir / ROBOT_CONFIG_FILE_NAME;
}

RobotConfig getDefaultRobotConfig()
{
    RobotConfig robot_config;
    std::apply([&](const auto&... fields)
               { ((robot_config.*(fields.member) = fields.default_value), ...); },
               ROBOT_CONFIG_FIELDS);
    return robot_config;
}
