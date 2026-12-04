# Standalone Thunderscope bundles

Thunderscope can be packaged as a self-contained directory (plus a launcher)
that needs no Bazel, no system Python, and no installed PyQt/Java. The bundle
is assembled entirely by Bazel from the runfiles of
`//software/thunderscope:thunderscope_main`, which already contain the hermetic
Python 3.12 interpreter and venv, PyQt6/Qt6, the pybind extensions, the C++
binaries, the SSL Game Controller, and a full JDK 21 with the AutoReferee
jars and configuration.

## Building

Build on the platform you are targeting (cross-compilation is not configured
for this bundle). From `src/`:

```bash
bazel build //software/thunderscope/packaging:thunderscope_bundle
bazel test //software/thunderscope/packaging:bundle_contents_test
```

The archive is written to `bazel-bin/software/thunderscope/packaging/`:

| Host platform | Archive | Expands to |
| --- | --- | --- |
| macOS arm64 | `thunderscope_macos_arm64.app.tar.gz` | `Thunderscope.app/` |
| Linux x86_64 | `thunderscope_linux_amd64.tar.gz` | `thunderscope/` |
| Linux arm64 | `thunderscope_linux_arm64.tar.gz` | `thunderscope/` |

Only one of the three `pkg_tar` targets is compatible with a given host, so
the aliased `thunderscope_bundle` target builds the right one automatically.

To install on macOS:

```bash
tar -xzf bazel-bin/software/thunderscope/packaging/thunderscope_macos_arm64.app.tar.gz
mv Thunderscope.app /Applications/
open /Applications/Thunderscope.app
```

On Linux, extract the archive anywhere, optionally register a desktop entry,
and run `thunderscope/launcher`:

```bash
tar -xzf bazel-bin/software/thunderscope/packaging/thunderscope_linux_amd64.tar.gz
cd thunderscope
./install-linux.sh
./launcher
```

`install-linux.sh` writes an XDG desktop entry to
`$XDG_DATA_HOME/applications` (default `~/.local/share/applications`) and
copies the application icon into the `hicolor` icon theme. Because the bundle
is relocatable, the generated `Exec=` line contains the absolute launcher path;
re-run the installer if you move the bundle.

## Bundle layout

```
Thunderscope.runfiles/
  _main/software/...          # Python sources, binaries, Game Controller, AutoRef wrapper
  rules_python++python+...    # interpreter + stdlib
  rules_python++pip+...       # pip wheels, including PyQt6/Qt6
  rules_java++toolchains+...  # JDK 21
  +http_archive+tigers_autoref/...
  _repo_mapping               # regenerated for runfiles.Rlocation()
launcher                      # macOS: Thunderscope.app/Contents/MacOS/Thunderscope
Thunderscope.icns             # macOS only, referenced by Info.plist
install-linux.sh              # Linux only
usr/share/applications/thunderscope.desktop
usr/share/icons/hicolor/256x256/apps/thunderscope.png
```

The macOS `.icns` and Linux `thunderscope.png` are built from
`src/software/thunderscope/thunderscope-logo.png`. The `.icns` is checked in
because `iconutil` is macOS-only; regenerate it with `iconutil` if the logo
changes.

The launcher sets `RUNFILES_DIR` and `JAVA_RUNFILES` to the bundled tree,
changes directory to `Thunderscope.runfiles/_main`, and starts the bundled
Python interpreter. This preserves the paths the existing code expects:
`software/unix_full_system`, `software/er_force_simulator_main`, the logo and
icon assets, and Bazel runfiles lookups for the Game Controller and AutoRef.
It also keeps the relative process command strings used to detect and kill
previously launched full systems/simulators.

## User state

Layouts, proto configuration, installed external runtimes, and the runtime
selector file live in a writable per-user directory instead of `/opt/tbots`:

* macOS: `~/Library/Application Support/Thunderscope`
* Linux: `$XDG_DATA_HOME/thunderscope` (default `~/.local/share/thunderscope`)
* overridden entirely by `TBOTS_DATA_DIR`

The `/tmp/tbots` directories used for Unix-domain sockets between Thunderscope
and its child processes are unchanged. The external runtime installer remains
available; it downloads into a temporary directory and installs into the
per-user directory. The bundled `unix_full_system` is always available as the
"Current Fullsystem" runtime, so no download is needed for normal use.

## Limitations / follow-ups

* Artifacts are gzip tarballs. `.dmg` (macOS) and AppImage/deb (Linux) can be
  layered on top of the same directory layout with external tools.
* The macOS `.app` is not code-signed or notarized. For distribution outside
  your own machine, sign it with an Apple Developer ID and notarize it, or
  users will need to remove the quarantine attribute (`xattr -d
  com.apple.quarantine Thunderscope.app`).
* The runfiles tree is copied with mode `0755` for every file (including data
  files) because Bazel does not expose per-file executable bits to Starlark.
* `rules_pkg` 1.1.0 is used; if a zip artifact is ever needed, upgrade to 1.2+
  so symlinks are preserved.
* Linux arm64 has not been verified on hardware yet; verify `ldd`/`readelf`
  output for the C++ binaries and Game Controller on a Linux arm64 host.
* External runtime downloads for Linux arm64 require an upstream
  `ubuntu-arm64` release asset; if none exists, the bundled full system is
  the only runtime available on that platform.
