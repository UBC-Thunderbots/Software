load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "test_trajectory",
    hdrs = [
        "test_trajectory.h",
        "test_trajectory_angular.h",
    ],
    deps = [
        "//proto:tbots_cc_proto",
        "//software/ai/navigator/trajectory:trajectory_2d",
        "//software/ai/navigator/trajectory:trajectory_angular",
        "//software/geom:angle",
        "//software/geom:angular_acceleration",
        "//software/geom:angular_velocity",
    ],
)

cc_library(
    name = "circle_trajectory",
    srcs = ["circle_trajectory.cpp"],
    hdrs = ["circle_trajectory.h"],
    deps = [
        ":test_trajectory",
        "//proto/message_translation:tbots_geometry",
        "//software/ai/navigator/trajectory:kinematic_constraints",
        "//software/geom:angle",
        "//software/geom:angular_acceleration",
        "//software/geom:angular_velocity",
        "//software/geom:point",
        "//software/geom:rectangle",
        "//software/geom:vector",
    ],
)

cc_test(
    name = "circle_trajectory_test",
    srcs = ["circle_trajectory_test.cpp"],
    deps = [
        ":circle_trajectory",
        "//shared/test_util:tbots_gtest_main",
        "//software/test_util",
    ],
)

cc_library(
    name = "square_trajectory",
    srcs = ["square_trajectory.cpp"],
    hdrs = ["square_trajectory.h"],
    deps = [
        ":test_trajectory",
        "//proto/message_translation:tbots_geometry",
        "//software/ai/navigator/trajectory:bang_bang_trajectory_1d",
        "//software/ai/navigator/trajectory:bang_bang_trajectory_1d_angular",
        "//software/ai/navigator/trajectory:kinematic_constraints",
        "//software/geom:angle",
        "//software/geom:angular_acceleration",
        "//software/geom:angular_velocity",
        "//software/geom:point",
        "//software/geom:rectangle",
        "//software/geom:vector",
    ],
)

cc_test(
    name = "square_trajectory_test",
    srcs = ["square_trajectory_test.cpp"],
    deps = [
        ":square_trajectory",
        "//shared/test_util:tbots_gtest_main",
        "//software/test_util",
    ],
)

cc_library(
    name = "figure_eight_trajectory",
    srcs = ["figure_eight_trajectory.cpp"],
    hdrs = ["figure_eight_trajectory.h"],
    deps = [
        ":test_trajectory",
        "//proto/message_translation:tbots_geometry",
        "//software/ai/navigator/trajectory:kinematic_constraints",
        "//software/geom:angle",
        "//software/geom:angular_acceleration",
        "//software/geom:angular_velocity",
        "//software/geom:point",
        "//software/geom:rectangle",
        "//software/geom:vector",
    ],
)

cc_test(
    name = "figure_eight_trajectory_test",
    srcs = ["figure_eight_trajectory_test.cpp"],
    deps = [
        ":figure_eight_trajectory",
        "//shared/test_util:tbots_gtest_main",
        "//software/test_util",
    ],
)
