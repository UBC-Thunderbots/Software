load("@gameplay_tests_deps//:requirements.bzl", "requirement")
load("@rules_python//python:defs.bzl", "py_library", "py_test")
load("@rules_python//python:pip.bzl", "compile_pip_requirements")

package(default_visibility = ["//visibility:public"])

compile_pip_requirements(
    name = "requirements",
    src = "requirements.in",
    requirements_txt = "requirements_lock.txt",
)

py_library(
    name = "tbots_test_runner",
    srcs = [
        "tbots_test_runner.py",
    ],
    data = [
        "//software:py_constants.so",
    ],
    deps = [
        "//proto:import_all_protos",
        "//software/gameplay_tests/validation:validations",
        "//software/logger:py_logger",
        "//software/networking/unix:threaded_unix_listener_py",
        "//software/networking/unix:threaded_unix_sender_py",
        "//software/thunderscope",
        "//software/thunderscope:config",
        "//software/thunderscope:constants",
        "//software/thunderscope:time_provider",
        "//software/thunderscope/binary_context_managers:fullsystem",
        "//software/thunderscope/binary_context_managers:game_controller",
        "//software/thunderscope/binary_context_managers:simulator",
    ],
)

py_library(
    name = "field_test_runner",
    srcs = [
        "field_test_runner.py",
    ],
    data = [
        "//software:py_constants.so",
    ],
    deps = [
        ":tbots_test_runner",
        "//proto:import_all_protos",
        "//software/logger:py_logger",
        "//software/thunderscope",
        "//software/thunderscope/binary_context_managers:fullsystem",
        "//software/thunderscope/binary_context_managers:game_controller",
        "//software/thunderscope/binary_context_managers:simulator",
        requirement("pytest"),
    ],
)

py_library(
    name = "simulated_test_runner",
    srcs = [
        "simulated_test_runner.py",
    ],
    data = [
        "//software:py_constants.so",
    ],
    deps = [
        ":tbots_test_runner",
        "//proto:import_all_protos",
        "//software/logger:py_logger",
        "//software/thunderscope",
        requirement("pytest"),
    ],
)

py_library(
    name = "fixture",
    srcs = [
        "fixture.py",
    ],
    deps = [
        ":field_test_runner",
        ":simulated_test_runner",
        ":util",
        "//software/logger:py_logger",
        "//software/thunderscope",
        "//software/thunderscope:estop_helpers",
        "//software/thunderscope:robot_communication",
        "//software/thunderscope/binary_context_managers:fullsystem",
        "//software/thunderscope/binary_context_managers:game_controller",
        "//software/thunderscope/binary_context_managers:simulator",
        requirement("pytest"),
    ],
)

py_library(
    name = "test_mode",
    srcs = [
        "test_mode.py",
    ],
    deps = [
        ":fixture",
        ":util",
        "//software/logger:py_logger",
        "//software/thunderscope",
        "//software/thunderscope:config",
        "//software/thunderscope:test_runner_widget",
        "//software/thunderscope:thunderscope_types",
        requirement("pytest"),
    ],
)

py_library(
    name = "util",
    srcs = [
        "util.py",
    ],
    deps = [
        "//software/thunderscope:qt_dependency_bootstrap",
        requirement("pytest"),
    ],
)

py_test(
    name = "determinism_test",
    timeout = "long",
    srcs = ["determinism_test.py"],
    deps = [
        ":util",
        "//software:conftest",
        "//software/ai/stp/play/defense:defense_play_test_lib",
        "//software/ai/stp/play/offense:offense_play_test_lib",
        "//software/ai/stp/tactic/goalie:goalie_tactic_test_lib",
        requirement("pytest"),
    ],
)
