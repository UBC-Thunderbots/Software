# Standalone Thunderscope bundles.
#
# Build the bundle for the current host platform with:
#   bazel build //software/thunderscope/packaging:thunderscope_bundle
#
# The bundle is a gzip-compressed tar containing a self-contained runfiles tree
# and a launcher. The macOS archive expands to a double-clickable .app.

load(
    "@rules_pkg//pkg:mappings.bzl",
    "pkg_attributes",
    "pkg_filegroup",
    "pkg_files",
    "pkg_mklink",
)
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

# The runfiles tree is shared by both bundle layouts. Only its package prefix
# differs between the .app and the plain Linux directory.
thunderscope_runfiles(
    name = "staged_runfiles",
    bin = "//software/thunderscope:thunderscope_main",
    prefix = _RUNFILES_PREFIX,
)

# Bazel's generated _repo_mapping is a symlink into the output base. The only
# apparent-name mapping the application needs is safe to ship as a real file.
pkg_files(
    name = "repo_mapping_file",
    srcs = ["repo_mapping"],
    attributes = pkg_attributes(mode = "0644"),
    prefix = _RUNFILES_PREFIX,
    renames = {":repo_mapping": "_repo_mapping"},
)

pkg_filegroup(
    name = "bundle_payload",
    srcs = [
        ":repo_mapping_file",
        ":staged_runfiles",
    ],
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

pkg_files(
    name = "macos_launcher",
    srcs = ["launcher.sh"],
    attributes = pkg_attributes(mode = "0755"),
    prefix = _MACOS_CONTENTS + "/MacOS",
    renames = {":launcher.sh": "Thunderscope"},
)

pkg_files(
    name = "macos_info_plist",
    srcs = ["Info.plist"],
    attributes = pkg_attributes(mode = "0644"),
    prefix = _MACOS_CONTENTS,
)

pkg_files(
    name = "macos_icon",
    srcs = ["Thunderscope.icns"],
    attributes = pkg_attributes(mode = "0644"),
    prefix = _MACOS_RESOURCES,
)

pkg_filegroup(
    name = "macos_app",
    srcs = [
        ":bundle_payload",
        ":macos_icon",
        ":macos_info_plist",
        ":macos_launcher",
        ":python_link",
    ],
)

pkg_files(
    name = "linux_launcher",
    srcs = ["launcher.sh"],
    attributes = pkg_attributes(mode = "0755"),
    prefix = _LINUX_BUNDLE,
    renames = {":launcher.sh": "launcher"},
)

pkg_files(
    name = "linux_desktop_file",
    srcs = ["thunderscope.desktop"],
    attributes = pkg_attributes(mode = "0644"),
    prefix = _LINUX_BUNDLE + "/usr/share/applications",
)

pkg_files(
    name = "linux_icon",
    srcs = ["//software/thunderscope:thunderscope-logo.png"],
    attributes = pkg_attributes(mode = "0644"),
    prefix = _LINUX_BUNDLE + "/usr/share/icons/hicolor/256x256/apps",
    renames = {"//software/thunderscope:thunderscope-logo.png": "thunderscope.png"},
)

pkg_files(
    name = "linux_installer",
    srcs = ["install-linux.sh"],
    attributes = pkg_attributes(mode = "0755"),
    prefix = _LINUX_BUNDLE,
)

pkg_filegroup(
    name = "linux_bundle",
    srcs = [
        ":bundle_payload",
        ":linux_desktop_file",
        ":linux_icon",
        ":linux_installer",
        ":linux_launcher",
        ":python_link",
    ],
)

pkg_tar(
    name = "thunderscope_macos_arm64",
    srcs = [":macos_app"],
    out = "thunderscope-mac-arm64.tar.gz",
    extension = "tar.gz",
    target_compatible_with = SUPPORTED_PLATFORMS["macos_arm64"],
)

pkg_tar(
    name = "thunderscope_linux_amd64",
    srcs = [":linux_bundle"],
    out = "thunderscope-ubuntu-x86.tar.gz",
    extension = "tar.gz",
    target_compatible_with = SUPPORTED_PLATFORMS["linux_amd64"],
)

pkg_tar(
    name = "thunderscope_linux_arm64",
    srcs = [":linux_bundle"],
    out = "thunderscope-ubuntu-arm64.tar.gz",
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
