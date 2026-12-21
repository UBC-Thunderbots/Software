# Description:
#   LWPR (Locally Weighted Projection Regression) is an incremental algorithm
#   for online, real-time learning of non-linear function approximations.
#   https://github.com/ipab-slmc/lwpr

load("@rules_cc//cc:cc_library.bzl", "cc_library")

cc_library(
    name = "lwpr",
    srcs = [
        "src/lwpr.c",
        "src/lwpr_aux.c",
        "src/lwpr_binio.c",
        "src/lwpr_math.c",
        "src/lwpr_mem.c",
        "src/lwpr_xml.c",
    ],
    hdrs = glob(
        [
            "include/*.h",
            "include/*.hh",
        ],
    ),
    includes = ["include"],
    linkopts = ["-lm"],
    visibility = ["//visibility:public"],
)
