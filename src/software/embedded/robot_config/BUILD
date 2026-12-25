load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "robot_config",
    srcs = ["robot_config.cpp"],
    hdrs = ["robot_config.h"],
    deps = [
        "//software/logger",
        "//software/world:robot_state",
        "@tomlplusplus",
    ],
)

cc_test(
    name = "robot_config_test",
    srcs = ["robot_config_test.cpp"],
    deps = [
        ":robot_config",
        "//shared/test_util:tbots_gtest_main",
    ],
)
