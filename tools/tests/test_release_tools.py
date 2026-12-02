"""Dependency-free release-tool regressions, with no CMake execution."""
import contextlib
import io
import sys
import unittest
from unittest.mock import patch

from support import scratch_directory

import package_checksums as CHECKSUMS


class ReleaseToolsTests(unittest.TestCase):
    def setUp(self):
        self.directory = scratch_directory(self, "release-tools-test-")

    def checksums(self, *options):
        with patch.object(sys, "argv", ["package_checksums.py", str(self.directory), *options]):
            with contextlib.redirect_stdout(io.StringIO()):
                CHECKSUMS.main()

    def test_final_artifacts_refresh_and_verify_after_mutation(self):
        artifacts = [self.directory / ("release" + suffix)
                     for suffix in (".exe", ".zip", ".AppImage")]
        for artifact in artifacts:
            artifact.write_bytes(b"pre-signing")
        self.checksums()
        self.checksums("--verify")
        for artifact in artifacts:
            artifact.write_bytes(b"final signed bytes")
        with self.assertRaisesRegex(SystemExit, "checksum mismatch"):
            self.checksums("--verify")
        self.checksums()
        self.checksums("--verify")
        for artifact in artifacts:
            sidecar = artifact.with_name(artifact.name + ".sha256")
            self.assertEqual(sidecar.read_bytes(),
                             f"{CHECKSUMS.digest(artifact)}  {artifact.name}\n".encode("utf-8"))


if __name__ == "__main__":
    unittest.main()
