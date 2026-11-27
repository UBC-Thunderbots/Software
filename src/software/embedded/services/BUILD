load("@rules_cc//cc:cc_library.bzl", "cc_library")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "motor",
    srcs = ["motor.cpp"],
    hdrs = ["motor.h"],
    deps = [
        "//proto:tbots_cc_proto",
        "//proto/message_translation:tbots_protobuf",
        "//shared:constants",
        "//shared:robot_constants",
        "//software/embedded/gpio",
        "//software/embedded/motor_controller",
        "//software/embedded/motor_controller:motor_fault_indicator",
        "//software/logger",
        "//software/physics:euclidean_to_wheel",
        "@eigen",
        "@tracy",
    ],
)

cc_library(
    name = "power",
    srcs = ["power.cpp"],
    hdrs = ["power.h"],
    linkopts = ["-latomic"],  # Necessary due to <atomic> not containing load/store for all sizes
    deps = [
        "//shared/uart_framing",
        "//software/logger",
        "//software/uart:boost_uart_communication",
        "@boost//:asio",
        "@boost//:filesystem",
        "@tracy",
    ],
)

cc_library(
    name = "imu",
    srcs = ["imu.cpp"],
    hdrs = ["imu.h"],
    # Uses Linux kernel headers (linux/i2c-dev.h); robot-only.
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        "//proto:tbots_cc_proto",
        "//proto/message_translation:tbots_protobuf",
        "//shared:constants",
        "//software/geom:angular_acceleration",
        "//software/geom:angular_velocity",
        "//software/logger",
        "@eigen",
        "@tracy",
    ],
)
