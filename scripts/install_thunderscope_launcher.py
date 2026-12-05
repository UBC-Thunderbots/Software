#!/usr/bin/env python3
"""Install a desktop shortcut for the diagnostics launcher from this checkout."""

import os
import plistlib
import shlex
import shutil
import sys
from pathlib import Path

APP_NAME = "Thunderscope Diagnostics"
APP_ID = "org.ubcthunderbots.ThunderscopeDiagnostics"
REPO = Path(__file__).resolve().parents[1]
TARGET = "//software/thunderscope:diagnostics_launcher"


def xdg_directory(variable: str, fallback: Path) -> Path:
    value = Path(os.environ.get(variable, ""))
    return value if value.is_absolute() else fallback


def write_wrapper(path: Path, bazel: str, state_dir: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    log = state_dir / "launcher.log"
    message = f"Unable to open {APP_NAME}. See {log} for details."
    if sys.platform == "darwin":
        alert = (
            f'display alert "Unable to open {APP_NAME}" '
            f'message "See ~/Library/Logs/{APP_ID}/launcher.log."'
        )
        notify = shlex.join(["/usr/bin/osascript", "-e", alert])
    else:
        notify = shlex.join(["notify-send", APP_NAME, message])

    # A desktop session does not load shell startup files.
    launch_path = os.environ.get("PATH", os.defpath)
    command = shlex.join(
        ["env", f"PATH={launch_path}", bazel, "run", "--copt=-O3", TARGET]
    )
    path.write_text(
        "#!/bin/sh\n"
        "set -eu\n"
        f"mkdir -p {shlex.quote(str(state_dir))}\n"
        f"if (cd {shlex.quote(str(REPO / 'src'))} && {command}) "
        f"> {shlex.quote(str(log))} 2>&1; then\n"
        "    exit 0\n"
        "else\n"
        "    status=$?\n"
        f"    {notify} || true\n"
        "    exit \"$status\"\n"
        "fi\n"
    )
    path.chmod(0o755)


def install_linux(bazel: str) -> Path:
    data = xdg_directory("XDG_DATA_HOME", Path.home() / ".local/share")
    state = xdg_directory("XDG_STATE_HOME", Path.home() / ".local/state")
    wrapper = data / APP_ID / "launch"
    write_wrapper(wrapper, bazel, state / APP_ID)

    quoted = str(wrapper).replace("%", "%%")
    for char in ("\\", '"', "`", "$"):
        quoted = quoted.replace(char, "\\" + char)
    quoted = quoted.replace("\\", "\\\\")
    icon = str(REPO / "src/software/thunderscope/thunderscope-logo.png")
    icon = icon.replace("\\", "\\\\")
    desktop = data / "applications" / f"{APP_ID}.desktop"
    desktop.parent.mkdir(parents=True, exist_ok=True)
    desktop.write_text(
        "[Desktop Entry]\n"
        "Type=Application\n"
        f"Name={APP_NAME}\n"
        f'Exec="{quoted}"\n'
        f"Icon={icon}\n"
        "Terminal=false\n"
        "Categories=Development;\n"
    )
    return desktop


def install_macos(bazel: str) -> Path:
    bundle = Path.home() / "Applications" / f"{APP_NAME}.app"
    contents = bundle / "Contents"
    write_wrapper(
        contents / "MacOS/launch", bazel, Path.home() / "Library/Logs" / APP_ID
    )
    with (contents / "Info.plist").open("wb") as info:
        plistlib.dump(
            {
                "CFBundleExecutable": "launch",
                "CFBundleIdentifier": APP_ID,
                "CFBundleName": APP_NAME,
                "CFBundlePackageType": "APPL",
            },
            info,
        )
    return bundle


def main() -> None:
    bazel = shutil.which("bazel")
    if bazel is None:
        sys.exit("Bazel was not found. Run the Thunderbots development setup first.")

    if sys.platform == "linux":
        shortcut = install_linux(os.path.abspath(bazel))
    elif sys.platform == "darwin":
        shortcut = install_macos(os.path.abspath(bazel))
    else:
        sys.exit("The shortcut installer supports Linux and macOS.")
    print(f"Installed {APP_NAME} at {shortcut}")


if __name__ == "__main__":
    main()
