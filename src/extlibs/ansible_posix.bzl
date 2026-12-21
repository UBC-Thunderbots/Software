load("@rules_python//python:defs.bzl", "py_library")

filegroup(
    name = "collection_files",
    srcs = glob(["ansible_collections/**"]),
    visibility = ["//visibility:public"],
)

py_library(
    name = "ansible_posix_collection",
    data = [":collection_files"],
    imports = ["."],
    visibility = ["//visibility:public"],
)
