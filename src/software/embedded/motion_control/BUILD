load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "controller",
    hdrs = [
        "controller.h",
    ],
    deps = [
        "//software/ai/navigator/trajectory:bang_bang_trajectory_1d_angular",
        "//software/ai/navigator/trajectory:trajectory_path",
        "//software/geom:angle",
        "//software/geom:angular_velocity",
        "//software/geom:point",
        "//software/geom:vector",
        "//software/time:duration",
    ],
)

cc_library(
    name = "pid_position_controller",
    srcs = [
        "pid_position_controller.cpp",
    ],
    hdrs = [
        "pid_position_controller.h",
    ],
    deps = [
        ":controller",
        ":pid_controller",
        "//software/ai/navigator/trajectory:trajectory_2d",
        "//software/geom/algorithms",
    ],
)

cc_library(
    name = "pid_orientation_controller",
    srcs = [
        "pid_orientation_controller.cpp",
    ],
    hdrs = [
        "pid_orientation_controller.h",
    ],
    deps = [
        ":controller",
        ":pid_controller",
        "//software/ai/navigator/trajectory:trajectory_angular",
        "//software/geom:angle",
        "//software/geom:angular_velocity",
    ],
)

cc_library(
    name = "open_loop_position_controller",
    srcs = [
        "open_loop_position_controller.cpp",
    ],
    hdrs = [
        "open_loop_position_controller.h",
    ],
    deps = [
        ":controller",
        "//software/ai/navigator/trajectory:trajectory_path",
        "//software/geom:point",
        "//software/geom:vector",
    ],
)

cc_library(
    name = "open_loop_orientation_controller",
    srcs = [
        "open_loop_orientation_controller.cpp",
    ],
    hdrs = [
        "open_loop_orientation_controller.h",
    ],
    deps = [
        ":controller",
        "//software/ai/navigator/trajectory:bang_bang_trajectory_1d_angular",
        "//software/geom:angle",
        "//software/geom:angular_velocity",
    ],
)

cc_library(
    name = "pid_controller",
    hdrs = [
        "pid_controller.h",
    ],
)

cc_test(
    name = "pid_controller_test",
    srcs = [
        "pid_controller_test.cpp",
    ],
    deps = [
        ":pid_controller",
        "//shared/test_util:tbots_gtest_main",
    ],
)

cc_test(
    name = "pid_position_controller_test",
    srcs = [
        "pid_position_controller_test.cpp",
    ],
    deps = [
        ":pid_position_controller",
        "//shared/test_util:tbots_gtest_main",
        "//software/ai/navigator/trajectory:bang_bang_trajectory_2d",
        "//software/ai/navigator/trajectory:kinematic_constraints",
        "//software/ai/navigator/trajectory:trajectory_path",
    ],
)

cc_test(
    name = "pid_orientation_controller_test",
    srcs = [
        "pid_orientation_controller_test.cpp",
    ],
    deps = [
        ":pid_orientation_controller",
        "//shared/test_util:tbots_gtest_main",
        "//software/ai/navigator/trajectory:bang_bang_trajectory_1d_angular",
    ],
)

cc_library(
    name = "lwpr_feedforward_controller",
    srcs = [
        "lwpr_feedforward_controller.cpp",
    ],
    hdrs = [
        "lwpr_feedforward_controller.h",
    ],
    deps = [
        "//shared:robot_constants",
        "//software/physics:euclidean_to_wheel",
        "@eigen",
        "@lwpr",
    ],
)

cc_test(
    name = "lwpr_feedforward_controller_test",
    srcs = [
        "lwpr_feedforward_controller_test.cpp",
    ],
    deps = [
        ":lwpr_feedforward_controller",
        "//shared/test_util:tbots_gtest_main",
        "//software/test_util",
    ],
)
