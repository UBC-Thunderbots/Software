load("@gameplay_tests_deps//:requirements.bzl", "requirement")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_python//python:defs.bzl", "py_library", "py_test")

package(default_visibility = ["//visibility:public"])

# We force linking for all plays so that the static variables required for the
# "factory" design pattern to work are linked in
# https://www.bfilipek.com/2018/02/static-vars-static-lib.html

cc_library(
    name = "offense_play",
    srcs = [
        "offense_play.cpp",
        "offense_play_fsm.cpp",
    ],
    hdrs = [
        "offense_play.h",
        "offense_play_fsm.h",
    ],
    deps = [
        "//shared:constants",
        "//software/ai/stp/play",
        "//software/ai/stp/play/defense:defense_play",
        "//software/ai/stp/play/shoot_or_pass:shoot_or_pass_play",
        "//software/logger",
        "//software/util/generic_factory",
        "@sml",
    ],
    alwayslink = True,
)

py_library(
    name = "offense_play_test_lib",
    srcs = [
        "offense_play_test.py",
    ],
    deps = [
        "//software:conftest",
        "//software/gameplay_tests/validation:validations",
        requirement("pytest"),
    ],
)

py_test(
    name = "offense_play_test",
    srcs = [
        "offense_play_test.py",
    ],
    deps = [
        ":offense_play_test_lib",
    ],
)
