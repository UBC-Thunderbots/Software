load("@ansible_deps//:requirements.bzl", "requirement")
load("@bazel_lib//lib:transitions.bzl", "platform_transition_filegroup")
load("@rules_python//python:defs.bzl", "py_binary")
load("@rules_python//python:pip.bzl", "compile_pip_requirements")

package(default_visibility = ["//visibility:public"])

compile_pip_requirements(
    name = "requirements",
    src = ":requirements.in",
    requirements_txt = ":requirements_lock.txt",
)

platform_transition_filegroup(
    name = "robot_binaries",
    srcs = [
        "//software/embedded:hash_thunderloop_binary",
        "//software/embedded:setup_openocd_deps",
        "//software/embedded:setup_robot_software_deps",
        "//software/embedded:thunderloop_main",
        "//software/embedded/linux_configs/pi:pi_files",
        "//software/embedded/linux_configs/systemd:systemd_files",
        "//software/embedded/motor_controller:stspin_motor_controller_test",
        "//software/embedded/robot_diagnostics_cli:robot_diagnostics_cli_tar",
        "//software/power:powerloop_tar",
    ],
    target_platform = "//platforms:robot",
)

py_binary(
    name = "run_ansible",
    srcs = [
        "run_ansible.py",
    ],
    data = [
        ":playbooks",
        ":robot_binaries",
        ":tasks",
    ],
    deps = [
        requirement("ansible"),
    ],
)

filegroup(
    name = "playbooks",
    data = glob([
        "playbooks/**/*.yml",
    ]),
)

filegroup(
    name = "tasks",
    data = glob([
        "tasks/**/*.yml",
    ]),
)
