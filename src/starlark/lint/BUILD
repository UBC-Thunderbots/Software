load("@rules_python//python:pip.bzl", "compile_pip_requirements")
load("@rules_python//python:py_binary.bzl", "py_binary")
load("@rules_python//python/entry_points:py_console_script_binary.bzl", "py_console_script_binary")

package(default_visibility = ["//visibility:public"])

compile_pip_requirements(
    name = "requirements",
    src = "requirements.in",
    requirements_txt = "requirements_lock.txt",
)

py_console_script_binary(
    name = "ansible",
    pkg = "@lint_deps//ansible_core",
    script = "ansible",
)

py_console_script_binary(
    name = "ansible-config",
    pkg = "@lint_deps//ansible_core",
    script = "ansible-config",
)

py_binary(
    name = "ansible-doc",
    srcs = ["ansible_doc.py"],
    main = "ansible_doc.py",
    deps = ["@lint_deps//ansible_core"],
)

py_console_script_binary(
    name = "ansible-galaxy",
    pkg = "@lint_deps//ansible_core",
    script = "ansible-galaxy",
)

py_console_script_binary(
    name = "ansible-playbook",
    pkg = "@lint_deps//ansible_core",
    script = "ansible-playbook",
)

py_console_script_binary(
    name = "ansible_lint",
    pkg = "@lint_deps//ansible_lint",
    script = "ansible-lint",
    deps = ["@ansible_posix//:ansible_posix_collection"],
)

py_console_script_binary(
    name = "clang_format",
    pkg = "@lint_deps//clang_format",
    script = "clang-format",
)
py_console_script_binary(
    name = "clang_tidy",
    pkg = "@lint_deps//clang_tidy",
    script = "clang-tidy",
)

py_console_script_binary(
    name = "codespell",
    pkg = "@lint_deps//codespell",
    script = "codespell",
)

py_console_script_binary(
    name = "md_toc",
    pkg = "@lint_deps//md_toc",
    script = "md_toc",
)

py_binary(
    name = "ruff",
    srcs = ["run_ruff.py"],
    data = ["@lint_deps//ruff:data"],
    main = "run_ruff.py",
    deps = ["@lint_deps//ruff"],
)
