# Standalone Thunderscope bundles.
#
# Build the bundle for the current host platform with:
#   bazel build //software/thunderscope/packaging:thunderscope_bundle
#
# The bundle is a gzip-compressed tar containing a self-contained runfiles tree
# and a launcher. The macOS archive expands to a double-clickable .app.

load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_shell//shell:sh_test.bzl", "sh_test")
load("//starlark:packaging.bzl", "thunderscope_bundle_files")
load("//starlark:platforms.bzl", "SUPPORTED_PLATFORMS", "platform_config_settings")

package(default_visibility = ["//visibility:public"])

platform_config_settings()

thunderscope_bundle_files(
    name = "bundle_files",
    app_icon = ":Thunderscope.icns",
    bin = "//software/thunderscope:thunderscope_main",
    desktop_icon = "//software/thunderscope:thunderscope-logo.png",
    macos_app = select({
        ":macos_arm64": True,
        "//conditions:default": False,
    }),
    python_path = select({
        ":linux_amd64": "rules_python++python+python_3_12_x86_64-unknown-linux-gnu/bin/python3",
        ":linux_arm64": "rules_python++python+python_3_12_aarch64-unknown-linux-gnu/bin/python3",
        ":macos_arm64": "rules_python++python+python_3_12_aarch64-apple-darwin/bin/python3",
    }),
)

pkg_tar(
    name = "thunderscope_macos_arm64",
    srcs = [":bundle_files"],
    out = "thunderscope_macos_arm64.app.tar.gz",
    extension = "tar.gz",
    target_compatible_with = SUPPORTED_PLATFORMS["macos_arm64"],
)

pkg_tar(
    name = "thunderscope_linux_amd64",
    srcs = [":bundle_files"],
    out = "thunderscope_linux_amd64.tar.gz",
    extension = "tar.gz",
    target_compatible_with = SUPPORTED_PLATFORMS["linux_amd64"],
)

pkg_tar(
    name = "thunderscope_linux_arm64",
    srcs = [":bundle_files"],
    out = "thunderscope_linux_arm64.tar.gz",
    extension = "tar.gz",
    target_compatible_with = SUPPORTED_PLATFORMS["linux_arm64"],
)

alias(
    name = "thunderscope_bundle",
    actual = select({
        ":linux_amd64": ":thunderscope_linux_amd64",
        ":linux_arm64": ":thunderscope_linux_arm64",
        ":macos_arm64": ":thunderscope_macos_arm64",
    }),
)

sh_test(
    name = "bundle_contents_test",
    srcs = ["bundle_contents_test.sh"],
    args = ["$(location :thunderscope_bundle)"],
    data = [":thunderscope_bundle"],
)
