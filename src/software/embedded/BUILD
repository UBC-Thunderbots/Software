load("@bazel_skylib//rules:common_settings.bzl", "bool_flag", "string_flag")
load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_shell//shell:sh_binary.bzl", "sh_binary")

package(default_visibility = ["//visibility:public"])

bool_flag(
    name = "disable_power_service",
    build_setting_default = False,
)

config_setting(
    name = "disable_power_service_enabled",
    flag_values = {
        ":disable_power_service": "True",
    },
)

bool_flag(
    name = "disable_motor_service",
    build_setting_default = False,
)

config_setting(
    name = "disable_motor_service_enabled",
    flag_values = {
        ":disable_motor_service": "True",
    },
)

cc_library(
    name = "primitive_executor",
    srcs = ["primitive_executor.cpp"],
    hdrs = ["primitive_executor.h"],
    deps = [
        "//proto:tbots_cc_proto",
        "//proto/primitive:primitive_msg_factory",
        "//proto/message_translation:tbots_protobuf",
        "//software/ai/navigator/trajectory:bang_bang_trajectory_1d_angular",
        "//software/ai/navigator/trajectory:trajectory_2d",
        "//software/ai/navigator/trajectory:trajectory_angular",
        "//software/embedded/motion_control:open_loop_orientation_controller",
        "//software/embedded/motion_control:open_loop_position_controller",
        "//software/embedded/motion_control:pid_orientation_controller",
        "//software/embedded/motion_control:pid_position_controller",
        "//software/math:math_functions",
        "//software/physics:velocity_conversion_util",
        "//software/time:duration",
        "//software/world:robot_state",
        "@protobuf//:differencer",
        "@tracy",
    ],
)

cc_test(
    name = "primitive_executor_test",
    srcs = ["primitive_executor_test.cpp"],
    deps = [
        ":primitive_executor",
        "//proto/message_translation:tbots_geometry",
        "//shared/test_util:tbots_gtest_main",
        "//shared:robot_constants",
        "//software/geom:angle",
        "//software/geom:point",
        "//software/geom:vector",
        "//software/time:duration",
        "//software/world:robot_state",
    ],
)

cc_library(
    name = "spi_utils",
    hdrs = ["spi_utils.hpp"],
    deps = [
        "//software/logger",
    ],
)

cc_library(
    name = "thunderloop",
    srcs = ["thunderloop.cpp"],
    hdrs = ["thunderloop.h"],
    local_defines = select({
        ":disable_power_service_enabled": ["DISABLE_POWER_SERVICE"],
        "//conditions:default": [],
    }) + select({
        ":disable_motor_service_enabled": ["DISABLE_MOTOR_SERVICE"],
        "//conditions:default": [],
    }),
    deps = [
        ":primitive_executor",
        "//proto:tbots_cc_proto",
        "//software/embedded/robot_localizer",
        "//software/embedded/services:imu",
        "//software/embedded/services:motor",
        "//software/embedded/services:power",
        "//software/embedded/services/network",
        "//software/embedded/toml_config",
        "//software/logger:network_logger",
        "//software/physics:velocity_conversion_util",
        "//software/tracy:tracy_constants",
        "@tracy",
    ],
)

cc_binary(
    name = "thunderloop_main",
    srcs = ["thunderloop_main.cpp"],
    linkopts = [
        "-lpthread",
        "-lrt",
    ],
    deps = [
        ":thunderloop",
        "@boost//:program_options",
    ],
)

sh_binary(
    name = "setup_openocd_deps",
    srcs = ["setup_openocd_deps.sh"],
)

filegroup(
    name = "hash_thunderloop_binary",
    srcs = ["hash_thunderloop_binary.sh"],
)
