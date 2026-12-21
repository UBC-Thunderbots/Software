load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "controller",
    hdrs = [
        "controller.h",
    ],
    deps = [
        "//software/time:duration",
    ],
)

cc_library(
    name = "position_controller",
    srcs = [
        "position_controller.cpp",
    ],
    hdrs = [
        "position_controller.h",
    ],
    deps = [
        ":controller",
        ":pid_controller",
        "//software/ai/navigator/trajectory:trajectory_path",
        "//software/geom/algorithms",
    ],
)

cc_library(
    name = "orientation_controller",
    srcs = [
        "orientation_controller.cpp",
    ],
    hdrs = [
        "orientation_controller.h",
    ],
    deps = [
        ":controller",
        ":pid_controller",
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
    name = "position_controller_test",
    srcs = [
        "position_controller_test.cpp",
    ],
    deps = [
        ":position_controller",
        "//shared/test_util:tbots_gtest_main",
    ],
)

cc_test(
    name = "orientation_controller_test",
    srcs = [
        "orientation_controller_test.cpp",
    ],
    deps = [
        ":orientation_controller",
        "//shared/test_util:tbots_gtest_main",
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
