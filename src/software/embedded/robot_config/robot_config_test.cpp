#include "software/embedded/robot_config/robot_config.h"

#include <gtest/gtest.h>

class RobotConfigTest : public ::testing::Test
{
   protected:
    void SetUp() override
    {
        test_dir =
            std::filesystem::temp_directory_path() /
            ("robot_config_test_" +
             std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));

        std::filesystem::create_directories(test_dir);
        config_file_path = test_dir / "robot_config.toml";
    }

    void TearDown() override
    {
        std::filesystem::remove_all(test_dir);
    }

    void writeFile(const std::string& contents)
    {
        std::ofstream file(config_file_path);
        ASSERT_TRUE(file.is_open());
        file << contents;
    }

    std::filesystem::path test_dir;
    std::filesystem::path config_file_path;
};

TEST_F(RobotConfigTest, load_valid_config)
{
    writeFile(R"(
        robot_id = 6
        channel_id = 7
        network_interface = "test_wifi"
        kick_coeff = 1.5
        kick_constant = 10
        chip_pulse_width = 20
    )");

    RobotConfig config = loadRobotConfig(config_file_path);

    EXPECT_EQ(config.robot_id, 6);
    EXPECT_EQ(config.channel_id, 7);
    EXPECT_EQ(config.network_interface, "test_wifi");
    EXPECT_DOUBLE_EQ(config.kick_coeff, 1.5);
    EXPECT_EQ(config.kick_constant, 10);
    EXPECT_EQ(config.chip_pulse_width, 20);
}

TEST_F(RobotConfigTest, missing_file_creates_default_config)
{
    ASSERT_FALSE(std::filesystem::exists(config_file_path));

    RobotConfig config = loadRobotConfig(config_file_path);

    EXPECT_TRUE(std::filesystem::exists(config_file_path));

    RobotConfig default_config = getDefaultRobotConfig();

    EXPECT_EQ(config.robot_id, default_config.robot_id);
    EXPECT_EQ(config.channel_id, default_config.channel_id);
    EXPECT_EQ(config.network_interface, default_config.network_interface);
    EXPECT_DOUBLE_EQ(config.kick_coeff, default_config.kick_coeff);
    EXPECT_EQ(config.kick_constant, default_config.kick_constant);
    EXPECT_EQ(config.chip_pulse_width, default_config.chip_pulse_width);
}

TEST_F(RobotConfigTest, missing_keys_use_default_values)
{
    writeFile(R"(
        robot_id = 5
        channel_id = 2
    )");

    RobotConfig config = loadRobotConfig(config_file_path);

    RobotConfig default_config = getDefaultRobotConfig();

    EXPECT_EQ(config.robot_id, 5);
    EXPECT_EQ(config.channel_id, 2);
    EXPECT_EQ(config.network_interface, default_config.network_interface);
    EXPECT_DOUBLE_EQ(config.kick_coeff, default_config.kick_coeff);
    EXPECT_EQ(config.kick_constant, default_config.kick_constant);
    EXPECT_EQ(config.chip_pulse_width, default_config.chip_pulse_width);
}

TEST_F(RobotConfigTest, invalid_field_types_use_default_values)
{
    writeFile(R"(
        robot_id = "invalid"
        channel_id = "invalid"
        network_interface = 123
        kick_coeff = "invalid"
        kick_constant = "invalid"
        chip_pulse_width = "invalid"
    )");

    RobotConfig config = loadRobotConfig(config_file_path);

    RobotConfig default_config = getDefaultRobotConfig();

    EXPECT_EQ(config.robot_id, default_config.robot_id);
    EXPECT_EQ(config.channel_id, default_config.channel_id);
    EXPECT_EQ(config.network_interface, default_config.network_interface);
    EXPECT_DOUBLE_EQ(config.kick_coeff, default_config.kick_coeff);
    EXPECT_EQ(config.kick_constant, default_config.kick_constant);
    EXPECT_EQ(config.chip_pulse_width, default_config.chip_pulse_width);
}

TEST_F(RobotConfigTest, malformed_toml_returns_default_config)
{
    writeFile(R"(
        robot_id = [
        channel_id = 2
    )");

    RobotConfig config = loadRobotConfig(config_file_path);

    RobotConfig default_config = getDefaultRobotConfig();

    EXPECT_EQ(config.robot_id, default_config.robot_id);
    EXPECT_EQ(config.channel_id, default_config.channel_id);
    EXPECT_EQ(config.network_interface, default_config.network_interface);
    EXPECT_DOUBLE_EQ(config.kick_coeff, default_config.kick_coeff);
    EXPECT_EQ(config.kick_constant, default_config.kick_constant);
    EXPECT_EQ(config.chip_pulse_width, default_config.chip_pulse_width);
}

TEST_F(RobotConfigTest, write_and_load_config)
{
    RobotConfig expected{.robot_id          = 4,
                         .channel_id        = 2,
                         .network_interface = "my_wifi",
                         .kick_coeff        = 3.14,
                         .kick_constant     = 25,
                         .chip_pulse_width  = 40};

    writeRobotConfig(config_file_path, expected);

    EXPECT_TRUE(std::filesystem::exists(config_file_path));

    RobotConfig actual = loadRobotConfig(config_file_path);

    EXPECT_EQ(actual.robot_id, expected.robot_id);
    EXPECT_EQ(actual.channel_id, expected.channel_id);
    EXPECT_EQ(actual.network_interface, expected.network_interface);
    EXPECT_DOUBLE_EQ(actual.kick_coeff, expected.kick_coeff);
    EXPECT_EQ(actual.kick_constant, expected.kick_constant);
    EXPECT_EQ(actual.chip_pulse_width, expected.chip_pulse_width);
}
