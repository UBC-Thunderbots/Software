import sys
from unittest.mock import patch

from ansible.cli.doc import main as ansible_doc_main

if __name__ == "__main__":
    """
    By default, ansible-doc ignores symlinked files during directory scans
    (e.g. `ansible-doc -l`) because Ansible treats symlinks as deprecated
    plugin aliases. This is a problem because Bazel's runfiles tree symlinks
    every data dependency. This patch makes ansible-doc treat the runfiles 
    symlinks as regular files so it can discover and parse them.
    """
    with patch("os.path.islink", return_value=False):
        sys.exit(ansible_doc_main())
