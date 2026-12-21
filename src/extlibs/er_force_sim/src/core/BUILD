load("@rules_cc//cc:cc_library.bzl", "cc_library")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "core",
    srcs = glob(
        ["*.cpp"],
    ),
    hdrs = glob(["*.h"]),
    deps = [
        "//shared/random:seeds_cc",
    ],
)
