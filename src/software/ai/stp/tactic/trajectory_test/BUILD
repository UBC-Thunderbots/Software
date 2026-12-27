load("@gameplay_tests_deps//:requirements.bzl", "requirement")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_python//python:defs.bzl", "py_test")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "trajectory_test_tactic",
    srcs = [
        "trajectory_test_tactic.cpp",
    ],
    hdrs = [
        "trajectory_test_fsm.h",
        "trajectory_test_tactic.h",
    ],
    deps = [
        "//software/ai/navigator/trajectory:kinematic_constraints",
        "//software/ai/navigator/trajectory/test_trajectories:circle_trajectory",
        "//software/ai/navigator/trajectory/test_trajectories:figure_eight_trajectory",
        "//software/ai/navigator/trajectory/test_trajectories:square_trajectory",
        "//software/ai/navigator/trajectory/test_trajectories:test_trajectory",
        "//software/ai/stp/tactic",
        "//software/ai/stp/tactic:test_trajectory_primitive",
    ],
)

py_test(
    name = "circle_trajectory_field_test",
    srcs = [
        "circle_trajectory_field_test.py",
    ],
    deps = [
        "//software:conftest",
        "//software/gameplay_tests/validation:validations",
        requirement("pytest"),
    ],
)

py_test(
    name = "square_trajectory_field_test",
    srcs = [
        "square_trajectory_field_test.py",
    ],
    deps = [
        "//software:conftest",
        "//software/gameplay_tests/validation:validations",
        requirement("pytest"),
    ],
)

py_test(
    name = "figure_eight_trajectory_field_test",
    srcs = [
        "figure_eight_trajectory_field_test.py",
    ],
    deps = [
        "//software:conftest",
        "//software/gameplay_tests/validation:validations",
        requirement("pytest"),
    ],
)
