#!/usr/bin/env python3

"""Set up a Python environment that an LSP server can understand.

Pyright/Pylance cannot natively follow Bazel's hermetic Python layout.

- Imports are rooted at src/ (import software..., import proto...).
- Some modules are generated into src/bazel-bin (protobuf *_pb2.py
  files and pybind11 extension modules such as software.py_constants).
- Third-party packages live in @rules_python pip repositories under
  Bazel's external directory, not in a normal virtualenv.

This script builds the repo's Python targets and creates
.python-lsp/venv with a bazel.pth file that lists every pip
dependency's site-packages directory. The [tool.pyright] section in
pyproject.toml points at that venv, src/, and src/bazel-bin, so
imports resolve the same way they do when running under Bazel.

Re-run this script after changing requirements, adding new Python targets,
switching to a branch with different dependencies, or running bazel clean.
"""

from __future__ import annotations

import shutil
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = REPO_ROOT / "src"
LSP_DIR = REPO_ROOT / ".python-lsp"
VENV_DIR = LSP_DIR / "venv"
PYTHON_VERSION = "3.12"


def run_bazel(args: list[str], check: bool = True) -> subprocess.CompletedProcess[str]:
    """Wrapper function that calls bazel commands and returns output."""
    return subprocess.run(
        ["bazel", *args],
        cwd=SRC_DIR,
        check=check,
        capture_output=True,
        text=True,
    )


def build_python_targets() -> None:
    """Build all Python libraries/binaries so generated modules exist."""
    query = run_bazel(["query", 'kind("py_binary|py_library", //...)'])
    targets = [line for line in query.stdout.splitlines() if line.startswith("//")]
    if not targets:
        raise SystemExit("Bazel query returned no Python targets")

    print(f"Building {len(targets)} Python targets (this can take a while)...")
    build = run_bazel(
        [
            "build",
            "--noshow_progress",
            "--ui_event_filters=-info,-stdout,-stderr",
            *targets,
        ],
        check=False,
    )
    if build.returncode != 0:
        # Keep going: the external pip repositories may still have been
        # fetched, and the generated sources for the successful targets are
        # still useful to the LSP.
        print(build.stderr, file=sys.stderr)
        print(
            "Warning: some Python targets failed to build. The LSP setup will "
            "continue, but imports from those targets may be unresolved.",
            file=sys.stderr,
        )


def find_pip_site_packages() -> tuple[list[Path], list[Path]]:
    """Return import roots for Bazel's pip and rules_python repositories."""
    output_base = Path(run_bazel(["info", "output_base"]).stdout.strip())
    external_dir = output_base / "external"
    if not external_dir.is_dir():
        raise SystemExit(f"Bazel external directory not found: {external_dir}")

    site_packages = []
    extra_roots = []
    for candidate in external_dir.glob("*/site-packages"):
        # Pip repositories created by rules_python have "pip" in their canonical repository name
        # e.g. rules_python++pip+thunderscope_deps_312_numpy_...
        if "pip" in candidate.parent.name and candidate.is_dir():
            site_packages.append(candidate)

    # rules_python ships the runtime runfiles library as python.runfiles.
    # Add the repository root so "from python.runfiles import runfiles"
    # resolves just like it does in a Bazel-built binary.
    for repo in external_dir.iterdir():
        if (repo / "python" / "runfiles" / "__init__.py").is_file():
            extra_roots.append(repo)

    return sorted(set(site_packages)), sorted(set(extra_roots))


def write_venv(pip_site_packages: list[Path], extra_roots: list[Path]) -> None:
    """Create a minimal venv whose .pth file points at Bazel's pip repos."""
    site_dir = VENV_DIR / "lib" / f"python{PYTHON_VERSION}" / "site-packages"
    if site_dir.exists():
        shutil.rmtree(site_dir)
    site_dir.mkdir(parents=True)

    (VENV_DIR / "pyvenv.cfg").write_text(
        "\n".join(
            [
                "include-system-site-packages = false",
                f"version = {PYTHON_VERSION}",
                "",
            ]
        )
    )

    # Pyright/Pylance and basedpyright read path entries from .pth files in
    # the configured virtualenv's site-packages directory.
    import_roots = [*pip_site_packages, *extra_roots]
    (site_dir / "bazel.pth").write_text("".join(f"{path}\n" for path in import_roots))


def main() -> None:
    build_python_targets()

    site_packages, extra_roots = find_pip_site_packages()

    write_venv(site_packages, extra_roots)
    print(
        f"Python LSP environment ready: {VENV_DIR} "
        f"({len(site_packages)} pip repositories, Python {PYTHON_VERSION})"
    )
    print(
        "Pyright/Pylance/basedpyright read the [tool.pyright] config in pyproject.toml."
    )


if __name__ == "__main__":
    main()
