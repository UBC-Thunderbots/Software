load("@rules_pkg//pkg:mappings.bzl", "pkg_attributes", "pkg_filegroup", "pkg_files", "pkg_mklink", "strip_prefix")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_shell//shell:sh_test.bzl", "sh_test")
load("//starlark:packaging.bzl", "thunderscope_runfiles")
load("//starlark:platforms.bzl", "SUPPORTED_PLATFORMS", "platform_config_settings")

package(default_visibility = ["//visibility:public"])

platform_config_settings()

_MACOS_CONTENTS = "Thunderscope.app/Contents"

_MACOS_RESOURCES = _MACOS_CONTENTS + "/Resources"

_LINUX_BUNDLE = "thunderscope"

_RUNFILES_PREFIX = select({
    ":macos_arm64": _MACOS_RESOURCES + "/Thunderscope.runfiles",
    "//conditions:default": _LINUX_BUNDLE + "/Thunderscope.runfiles",
})

thunderscope_runfiles(
    name = "staged_runfiles",
    bin = "//software/thunderscope:thunderscope_main",
    prefix = _RUNFILES_PREFIX,
)

# Bazel's generated _repo_mapping is a symlink into the output base; ship a real file.
pkg_files(
    name = "repo_mapping_file",
    srcs = ["repo_mapping"],
    prefix = _RUNFILES_PREFIX,
    renames = {":repo_mapping": "_repo_mapping"},
)

pkg_mklink(
    name = "python_link",
    link_name = select({
        ":macos_arm64": _MACOS_RESOURCES + "/python3",
        "//conditions:default": _LINUX_BUNDLE + "/python3",
    }),
    target = select({
        ":linux_amd64": "Thunderscope.runfiles/rules_python++python+python_3_12_x86_64-unknown-linux-gnu/bin/python3",
        ":linux_arm64": "Thunderscope.runfiles/rules_python++python+python_3_12_aarch64-unknown-linux-gnu/bin/python3",
        ":macos_arm64": "Thunderscope.runfiles/rules_python++python+python_3_12_aarch64-apple-darwin/bin/python3",
    }),
)

# Platform specific executable files
pkg_files(
    name = "macos_launcher",
    srcs = ["launcher.sh"],
    attributes = pkg_attributes(mode = "0755"),
    prefix = _MACOS_CONTENTS + "/MacOS",
    renames = {":launcher.sh": "Thunderscope"},
)

pkg_files(
    name = "linux_launcher",
    srcs = ["launcher.sh"],
    attributes = pkg_attributes(mode = "0755"),
    prefix = _LINUX_BUNDLE,
    renames = {":launcher.sh": "launcher"},
)

pkg_files(
    name = "linux_installer",
    srcs = ["install-linux.sh"],
    attributes = pkg_attributes(mode = "0755"),
    prefix = _LINUX_BUNDLE,
)

pkg_files(
    name = "macos_partial_bundle",
    srcs = glob(
        [_MACOS_CONTENTS + "/**/*"],
        exclude = [_MACOS_CONTENTS + "/MacOS/Thunderscope"],
    ),
    strip_prefix = strip_prefix.from_pkg(),
)

pkg_files(
    name = "linux_partial_bundle",
    srcs = glob([_LINUX_BUNDLE + "/**/*"]),
    strip_prefix = strip_prefix.from_pkg(),
)

pkg_filegroup(
    name = "bundle_contents",
    srcs = [
        ":python_link",
        ":repo_mapping_file",
        ":staged_runfiles",
    ] + select({
        ":macos_arm64": [
            ":macos_launcher",
            ":macos_partial_bundle",
        ],
        "//conditions:default": [
            ":linux_installer",
            ":linux_launcher",
            ":linux_partial_bundle",
        ],
    }),
)

_TARGETS = {
    "thunderscope_macos_arm64": ("macos_arm64", "thunderscope-mac-arm64.tar.gz"),
    "thunderscope_linux_amd64": ("linux_amd64", "thunderscope-ubuntu-x86.tar.gz"),
    "thunderscope_linux_arm64": ("linux_arm64", "thunderscope-ubuntu-arm64.tar.gz"),
}

[
    pkg_tar(
        name = name,
        srcs = [":bundle_contents"],
        out = output,
        extension = "tar.gz",
        target_compatible_with = SUPPORTED_PLATFORMS[platform],
    )
    for name, (platform, output) in _TARGETS.items()
]

alias(
    name = "thunderscope_bundle",
    actual = select({":" + platform: ":" + name for name, (platform, _) in _TARGETS.items()}),
)

sh_test(
    name = "thunderscope_bundle_test",
    srcs = ["thunderscope_bundle_test.sh"],
    args = ["$(location :thunderscope_bundle)"],
    data = [":thunderscope_bundle"],
)
