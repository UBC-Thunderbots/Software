load("@rules_python//python:py_binary.bzl", "py_binary")

filegroup(
    name = "clang_tidy_config",
    srcs = [".clang-tidy"],
    visibility = ["//visibility:public"],
)

py_binary(
    name = "fsm_diagram_generator",
    srcs = ["fsm_diagram_generator.py"],
    main = "fsm_diagram_generator.py",
)
