"""Rules for staging Bazel runfiles as package mappings.

The `py_binary` for Thunderscope already has every runtime artifact in its
runfiles: the hermetic Python interpreter and venv, PyQt6/Qt6, the pybind
extensions, the C++ binaries, the Game Controller binary, and the JDK/JARs
needed by AutoRef. Bazel's on-disk runfiles tree is made almost entirely of
symlinks into the output base, so it cannot be shipped as-is.

`thunderscope_runfiles` copies each runfile to its runfiles-relative
destination as a real file (via `PackageFilesInfo`), keeps only the relative
symlinks that Bazel declares explicitly (e.g. the venv's `python3` link). The
thunderscope launcher restores the runfiles environment before starting the
application.
"""

load("@rules_pkg//pkg:mappings.bzl", "pkg_attributes", "pkg_filegroup", "pkg_files")
load(
    "@rules_pkg//pkg:providers.bzl",
    "PackageFilegroupInfo",
    "PackageFilesInfo",
    "PackageSymlinkInfo",
)

def staged_files(name, srcs, prefix, mode = "0644", renames = None):
    pkg_files(
        name = name + "_files",
        srcs = srcs,
        attributes = pkg_attributes(mode = mode),
        prefix = prefix,
        renames = renames or {},
    )
    pkg_filegroup(
        name = name,
        srcs = [name + "_files"],
    )

def _runfile_path(workspace_name, file):
    """Return the runfiles-root-relative path of a file artifact."""
    path = file.short_path
    return path[len("../"):] if path.startswith("../") else "%s/%s" % (workspace_name, path)

def _relative_symlink_target(link_dir, target):
    """Make a runfiles-root-relative target relative to the link's directory."""
    for _ in range(16):
        if target.startswith("../"):
            target = target[len("../"):]
        else:
            break
    from_parts = link_dir.split("/") if link_dir else []
    to_parts = target.split("/")
    common = 0
    for _ in range(len(from_parts)):
        if common < len(to_parts) and from_parts[common] == to_parts[common]:
            common += 1
        else:
            break
    parts = [".."] * (len(from_parts) - common) + to_parts[common:]
    return "/".join(parts)

def _thunderscope_runfiles_impl(ctx):
    runfiles = ctx.attr.bin[DefaultInfo].default_runfiles
    workspace_name = ctx.workspace_name

    files = {}
    for file in runfiles.files.to_list():
        path = _runfile_path(workspace_name, file)
        files["%s/%s" % (ctx.attr.prefix, path)] = file

    symlinks = []
    for link in runfiles.symlinks.to_list():
        target = link.target_file

        # Absolute targets point into the build machine's output base and must
        # not end up in a relocatable bundle.
        if not target or target.startswith("/"):
            continue
        destination = "%s/%s" % (ctx.attr.prefix, link.path)
        link_dir = "/".join(link.path.split("/")[:-1])
        symlinks.append(PackageSymlinkInfo(
            attributes = {"mode": "0777"},
            destination = destination,
            target = _relative_symlink_target(link_dir, target),
        ))
        files.pop(destination, None)

    return [
        DefaultInfo(files = depset(files.values())),
        PackageFilegroupInfo(
            pkg_dirs = [],
            pkg_files = [(
                PackageFilesInfo(
                    dest_src_map = files,
                    # The runfiles contain executables (interpreters, JVM,
                    # native binaries); marking everything executable is
                    # harmless for data files and avoids brittle
                    # extension-based classification.
                    attributes = {"mode": "0755"},
                ),
                ctx.label,
            )],
            pkg_symlinks = [(symlink, ctx.label) for symlink in symlinks],
        ),
    ]

thunderscope_runfiles = rule(
    implementation = _thunderscope_runfiles_impl,
    doc = """Stage a target's runfiles under a package prefix.

    The resulting `PackageFilegroupInfo` can be combined with `pkg_files`,
    `pkg_mklink`, and `pkg_filegroup` targets to assemble a package layout.
    """,
    attrs = {
        "bin": attr.label(
            doc = "The executable whose runfiles should be staged.",
            executable = True,
            cfg = "target",
            mandatory = True,
        ),
        "prefix": attr.string(
            doc = "Package path under which the runfiles tree is staged.",
            mandatory = True,
        ),
    },
    provides = [PackageFilegroupInfo],
)
