#!/bin/bash

#~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~#
# This script is used for running linting and formatting checks in CI
#~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~#

# The version of the clang executable to use
export CLANG_VERSION=10.0

# The directory this script is in
CURR_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# The root bazel directory
BAZEL_ROOT_DIR="$CURR_DIR/../src"

LINT_TOOLS=(
    ansible 
    ansible-config 
    ansible-doc 
    ansible-galaxy 
    ansible_lint 
    ansible-playbook 
    clang_format 
    clang_tidy
    codespell 
    md_toc 
    ruff
)
TARGETS=()

for tool in "${LINT_TOOLS[@]}"
    do
        TARGETS+=("//starlark/lint:$tool")
    done

printf "Building lint and format tools...\n\n"
(cd "$BAZEL_ROOT_DIR" && bazel build "${TARGETS[@]}")

if [[ "$?" != 0 ]]; then
    printf "\n***Failed to build lint and format tools!***\n\n"
    exit 1
fi

TOOLS_DIR="$(cd "$BAZEL_ROOT_DIR" && bazel info bazel-bin)/starlark/lint"

export CLANG_BIN="$TOOLS_DIR/clang_format"

# Extensions to check formatting for clang-format
CLANG_FORMAT_EXTENSIONS=(h cpp c cc hpp tpp proto)

function run_ansible_lint(){
    printf "Running ansible-lint...\n\n"

    "$TOOLS_DIR/ansible_lint" $CURR_DIR/../src/software/embedded/ansible/**/*.yml --fix

    if [[ "$?" != 0 ]]; then
        printf "\n***Failed to lint and format Ansible files!***\n\n"
        exit 1
    fi
}

# Function to run bazel formatting
function run_bazel_formatting () {
    printf "Running bazel buildifier to format all bazel BUILD files...\n\n"
    cd $BAZEL_ROOT_DIR
    bazel run //starlark/buildifier:buildifier.fix

    if [[ "$?" != 0 ]]; then
        printf "\n***Failed to format bazel BUILD files!***\n\n"
        exit 1
    else
        # extra new line to make it look nicer
        printf "\n"
    fi
}

# Function to run clang-format
function run_clang_format () {
    printf "Running clang-format over all files...\n\n"
    cd $BAZEL_ROOT_DIR

    # Generate extension string
    # Formatted as -name *.EXTENSION -o
    EXTENSION_STRING=""
    for value in "${CLANG_FORMAT_EXTENSIONS[@]}"
    do
        EXTENSION_STRING="$EXTENSION_STRING -name *.$value -o"
    done

    # Find all the files that we want to format, and pass them to
    # clang-format as arguments
    # We remove the last -o flag from the extension string
    find $CURR_DIR/../src ${EXTENSION_STRING% -o} \
        | xargs $CLANG_BIN -i -style=file:$CURR_DIR/../.clang-format

    if [[ "$?" != 0 ]]; then
        printf "\n***Failed to run clang-format over all files!***\n\n"
        exit 1
    fi
}

# Function to run clang-tidy, our C++ linter
function run_clang_tidy() {
    printf "Running clang-tidy over all files...\n\n"
    cd $BAZEL_ROOT_DIR

    bazel build --config=clang-tidy --keep_going \
        //software/... \
        //shared/...

    if [[ "$?" != 0 ]]; then
        printf "\n***Failed to run clang-tidy over all files!***\n\n"
        exit 1
    fi
}

function run_code_spell(){
    mkdir -p $CURR_DIR/dictionary
    http_code=$(curl -sw '%{http_code}' https://raw.githubusercontent.com/codespell-project/codespell/v1.14.0/codespell_lib/data/dictionary.txt --output $CURR_DIR/dictionary/dictionary.txt)

    if [[ "$http_code" != 200 ]]; then
        printf "\n***Failed to download codespell dictionary!***\n\n"
	    if [ ! -f $CURR_DIR/dictionary/edited_dictionary.txt ]; then 
	        printf "\n***Failed to load codespell dictonary from cache!***\n\n"
	        exit 1
	    fi
	    printf "Loading Codespell dictionary from cache!\n\n"
    else
        sed "/atleast/d" $CURR_DIR/dictionary/dictionary.txt > $CURR_DIR/dictionary/edited_dictionary.txt #removing spell fixes that include the word 'atleast' from codespell dictionary 
        rm $CURR_DIR/dictionary/dictionary.txt #remove the original dictionary.txt
    fi

    printf "Fixing spelling...\n\n"
    "$TOOLS_DIR/codespell" -w --skip="1,2,0" -D $CURR_DIR/dictionary/edited_dictionary.txt -I $CURR_DIR/codespell_ignored_words.txt "$CURR_DIR/../src/software" # Skip binaries
    "$TOOLS_DIR/codespell" -w -D $CURR_DIR/dictionary/edited_dictionary.txt "$CURR_DIR/../src/shared"
    "$TOOLS_DIR/codespell" -w --skip="*.png,*.svg" -D $CURR_DIR/dictionary/edited_dictionary.txt "$CURR_DIR/../docs" # Skip images
 
    if [[ "$?" != 0 ]]; then
        printf "\n***Failed to fix spelling!***\n\n"
        exit 1
    fi
}

function run_eof_new_line(){
    printf "Adding missing new lines to end of files...\n\n"

    # adds missing new lines to the end of non-binary files
    cd $CURR_DIR/../ && git grep -zIl '' | while IFS= read -rd '' f; do tail -c1 < "$f" | read -r _ || echo >> "$f"; done
    if [[ "$?" != 0 ]]; then
        printf "***Failed to add missing new lines!***\n\n"
        exit 1
    fi
}

function run_git_diff_check(){
    printf "Checking for merge conflict markers...\n\n"
    cd $CURR_DIR && git -c "core.whitespace=-trailing-space" --no-pager diff --check
    if [[ "$?" != 0 ]]; then
        printf "***Please fix merge conflict markers!***\n\n"
        exit 1
    fi
}

function run_md_toc() {
    printf "Adding table of contents to Markdown files...\n\n"
    for file in $CURR_DIR/../docs/*.md
    do
      "$TOOLS_DIR/md_toc" --in-place --no-list-coherence --skip-lines 1 github "$file"
    done
}

# Function to run ruff python linting and formatting
function run_ruff() {
    printf "Running ruff to lint and format Python files...\n\n"

    "$TOOLS_DIR/ruff" check "$BAZEL_ROOT_DIR" --fix && \
    "$TOOLS_DIR/ruff" format "$BAZEL_ROOT_DIR"

    if [[ "$?" != 0 ]]; then
        printf "\n***Failed to lint/format Python files!***\n\n"
        exit 1
    fi
}


# Run file fixers
run_ansible_lint
run_clang_tidy
run_code_spell
run_md_toc
run_ruff

# Run formatters
run_bazel_formatting
run_clang_format
run_eof_new_line

# Run final check
run_git_diff_check

# Update markers, telling Git hooks that formatting has been done
# (Per-branch, so switching branches doesn't confuse the hooks)
branch="$(git rev-parse --abbrev-ref HEAD)"
mkdir -p "$CURR_DIR/.format_markers/$(dirname "$branch")"
touch "$CURR_DIR/.format_markers/${branch}"

exit 0
