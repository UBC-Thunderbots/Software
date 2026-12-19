# Packaging Thunderscope Binary

Thunderscope can be packaged as a self-contained directory (plus a launcher)
that needs no Bazel, no system Python, and no installed PyQt/Java. The bundle
is assembled entirely by Bazel from the runfiles of
`//software/thunderscope:thunderscope_main`, which already contain the hermetic
Python 3.12 interpreter and venv, PyQt6/Qt6, the pybind extensions, the C++
binaries, the SSL Game Controller, and a full JDK 21 with the AutoReferee jars
and configuration.

## Building

Build on the platform you are targeting (cross-compilation is not configured for this bundle). From `src/`:

```bash
bazel build //software/thunderscope/packaging:thunderscope_bundle
bazel test //software/thunderscope/packaging:bundle_contents_test
```

The archive is written to `bazel-bin/software/thunderscope/packaging/`:

| Host platform | Archive | Expands to |
| --- | --- | --- |
| macOS arm64 | `thunderscope-mac-arm64.tar.gz` | `Thunderscope.app/` |
| Linux x86_64 | `thunderscope-ubuntu-x86.tar.gz` | `thunderscope/` |
| Linux arm64 | `thunderscope-ubuntu-arm64.tar.gz` | `thunderscope/` |

Only one of the three `pkg_tar` targets is compatible with a given host, so the aliased `thunderscope_bundle` target builds the right one automatically.

To install on macOS:

```bash
tar -xzf bazel-bin/software/thunderscope/packaging/thunderscope-mac-arm64.tar.gz
mv Thunderscope.app /Applications/
# The .app is not code-signed or notarized; need to remove quarantine attribute
xattr -rd com.apple.quarantine Thunderscope.app
open /Applications/Thunderscope.app
```

On Linux, extract the archive anywhere, optionally register a desktop entry, and run `thunderscope/launcher`:

```bash
tar -xzf bazel-bin/software/thunderscope/packaging/thunderscope-ubuntu-x86.tar.gz
# or if you are on arm64:
# tar -xzf bazel-bin/software/thunderscope/packaging/thunderscope-ubuntu-arm64.tar.gz
cd thunderscope
./install-linux.sh
./launcher
```

`install-linux.sh` writes an XDG desktop entry to `$XDG_DATA_HOME/applications`
(default `~/.local/share/applications`) and copies the application icon into
the `hicolor` icon theme. Because the bundle is relocatable, the generated
`Exec=` line contains the absolute launcher path; re-run the installer if you
move the bundle.

## Bundle layout

```
Thunderscope.app/Contents/
  Info.plist
  MacOS/Thunderscope
  Resources/
    Thunderscope.icns
    python3 -> Thunderscope.runfiles/.../bin/python3
    Thunderscope.runfiles/
      _main/software/...          # Python sources, binaries, Game Controller
      rules_python++python+...    # interpreter + stdlib
      rules_python++pip+...       # pip wheels, including PyQt6/Qt6
      rules_java++toolchains+...  # JDK 21
      +http_archive+tigers_autoref/...
      _repo_mapping               # only the mapping used by Rlocation()
```

The Linux layout is the same payload under `thunderscope/`:

```
thunderscope/
  launcher
  python3 -> Thunderscope.runfiles/.../bin/python3
  Thunderscope.runfiles/...
  install-linux.sh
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
icon assets, and Bazel runfiles lookups for the Game Controller and AutoRef. It
also keeps the relative process command strings used to detect and kill
previously launched full systems/simulators.

## User state

Layouts, proto configuration, installed external runtimes, and the runtime
selector file live in a writable per-user directory:

* macOS: `~/Library/Application Support/Thunderscope`
* Linux: `$XDG_DATA_HOME/thunderscope` (default `~/.local/share/thunderscope`)
