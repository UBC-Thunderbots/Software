load("@gameplay_tests_deps//:requirements.bzl", "requirement")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_test")

package(default_visibility = ["//software/sensor_fusion:__subpackages__"])

cc_library(
    name = "vision_detection",
    hdrs = [
        "vision_detection.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//software/geom:angle",
        "//software/geom:point",
        "//software/time:timestamp",
    ],
)

cc_library(
    name = "ball_filter",
    srcs = ["ball_filter.cpp"],
    hdrs = ["ball_filter.h"],
    deps = [
        ":linear_kalman_filter",
        ":vision_detection",
        "//shared:constants",
        "//software/geom/algorithms",
        "//software/logger",
        "//software/world:ball",
        "//software/world:field",
        "//software/world:robot",
        "@eigen",
    ],
)

# Disable for kalman filter
#cc_test(
#    name = "ball_filter_test",
#    srcs = ["ball_filter_test.cpp"],
#    deps = [
#        ":ball_filter",
#        "//shared/test_util:tbots_gtest_main",
#        "//software/world:field",
#        "//shared/random:seeds_cc",
#    ],
#)

cc_library(
    name = "robot_filter",
    srcs = ["robot_filter.cpp"],
    hdrs = [
        "robot_filter.h",
        "robot_filter_constants.h",
    ],
    deps = [
        ":linear_kalman_filter",
        ":vision_detection",
        "//software/world:robot",
    ],
)

cc_test(
    name = "robot_filter_test",
    srcs = ["robot_filter_test.cpp"],
    deps = [
        ":robot_filter",
        "//shared/test_util:tbots_gtest_main",
        "//software/test_util",
    ],
)

cc_library(
    name = "robot_team_filter",
    srcs = ["robot_team_filter.cpp"],
    hdrs = ["robot_team_filter.h"],
    deps = [
        ":robot_filter",
        "//software:constants",
        "//software/world:team",
    ],
)

cc_test(
    name = "robot_team_filter_test",
    srcs = ["robot_team_filter_test.cpp"],
    deps = [
        ":robot_team_filter",
        "//shared/test_util:tbots_gtest_main",
    ],
)

cc_library(
    name = "sensor_fusion_filters",
    deps = [
        ":ball_filter",
        ":robot_team_filter",
    ],
)

py_test(
    name = "ball_occlusion_test",
    srcs = ["ball_occlusion_test.py"],
    deps = [
        "//software:conftest",
        "//software/gameplay_tests/validation:validations",
        requirement("pytest"),
    ],
)

cc_library(
    name = "kalman_filter_base",
    srcs = [],
    hdrs = ["kalman_filter_base.hpp"],
    visibility = [
        "//visibility:public",
    ],
    deps = [
        "@eigen",
    ],
)

cc_library(
    name = "linear_kalman_filter",
    srcs = [],
    hdrs = ["linear_kalman_filter.hpp"],
    visibility = [
        "//visibility:public",
    ],
    deps = [
        ":kalman_filter_base",
        "@eigen",
    ],
)

cc_library(
    name = "extended_kalman_filter",
    srcs = [],
    hdrs = ["extended_kalman_filter.hpp"],
    visibility = [
        "//visibility:public",
    ],
    deps = [
        ":kalman_filter_base",
        "@eigen",
    ],
)

cc_test(
    name = "kalman_filter_test",
    srcs = ["kalman_filter_test.cpp"],
    deps = [
        ":extended_kalman_filter",
        ":linear_kalman_filter",
        "//shared/test_util:tbots_gtest_main",
    ],
)
