load("@gameplay_tests_deps//:requirements.bzl", "requirement")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_library", "py_test")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "goalie_tactic",
    srcs = [
        "goalie_fsm.cpp",
        "goalie_tactic.cpp",
    ],
    hdrs = [
        "goalie_fsm.h",
        "goalie_tactic.h",
    ],
    deps = [
        "//shared:constants",
        "//software/ai/evaluation:enemy_threat",
        "//software/ai/evaluation:find_open_areas",
        "//software/ai/stp/tactic",
        "//software/ai/stp/tactic/dribble:dribble_tactic",
        "//software/ai/stp/tactic/pivot_kick:pivot_kick_tactic",
        "//software/geom:line",
        "//software/geom/algorithms",
        "//software/logger",
        "//software/math:math_functions",
    ],
)

cc_test(
    name = "goalie_fsm_test",
    srcs = ["goalie_fsm_test.cpp"],
    deps = [
        ":goalie_tactic",
        "//shared/test_util:tbots_gtest_main",
        "//software/test_util",
    ],
)

cc_test(
    name = "goalie_tactic_chip_test",
    srcs = ["goalie_tactic_chip_test.cpp"],
    deps = [
        ":goalie_tactic",
        "//shared/test_util:tbots_gtest_main",
        "//software/test_util",
    ],
)

py_library(
    name = "goalie_tactic_test_lib",
    srcs = [
        "goalie_tactic_test.py",
    ],
    deps = [
        "//software:conftest",
        "//software/gameplay_tests/validation:validations",
        requirement("pytest"),
    ],
)

py_test(
    name = "goalie_tactic_test",
    srcs = ["goalie_tactic_test.py"],
    deps = [
        ":goalie_tactic_test_lib",
    ],
)
