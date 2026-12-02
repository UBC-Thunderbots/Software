load("@rules_python//python:defs.bzl", "py_library")
load("@thunderscope_deps//:requirements.bzl", "requirement")

package(default_visibility = ["//visibility:public"])

py_library(
    name = "set_up_robot.py",
    srcs = ["set_up_robot.py"],
    deps = [
        requirement("paramiko"),
        requirement("tomlkit")
    ],
)
