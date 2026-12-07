#!/usr/bin/env python3
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from test_cpp_align import aligner, scenes

from race_node_real import RaceNodeReal
import scan_align_cpp as sac


class TestAutoBuild(unittest.TestCase):
    def setUp(self):
        cpp_dir = Path(sac.library_path()).parent
        temp = tempfile.TemporaryDirectory(dir=cpp_dir.parent)
        self.addCleanup(temp.cleanup)
        self.work = Path(temp.name)
        self.library = self.work / 'libscan_align.so'
        self.source = self.work / 'scan_align.cpp'
        shutil.copy2(cpp_dir / 'build.sh', self.work)
        shutil.copy2(cpp_dir / self.source.name, self.work)
        for target, value in (('LIB', str(self.library)), ('_state', {'lib': None, 'error': None})):
            patcher = patch.object(sac, target, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def test_missing_library_builds_once_and_reports_failure(self):
        field, cases = scenes()
        _, points, origin, _ = cases[0]
        missing_compiler = self.work / 'missing-g++'
        with patch.dict(os.environ, CXX=str(missing_compiler)), \
                patch.object(sac.subprocess, 'run', wraps=subprocess.run) as build:
            cc = aligner(field, True)
            self.assertEqual(sac.status(), ('python', cc.cpp_error))
            self.assertEqual(aligner(field, True).cpp_backend, 'python')
        build.assert_called_once()
        self.assertFalse(self.library.exists())
        self.assertEqual(cc.align(points, origin), aligner(field, False).align(points, origin))
        node = SimpleNamespace(cfg={'race': {'obs2': {'align': {'cpp': 1}}}}, aligner=cc)
        note = RaceNodeReal.align_backend_note(node)
        self.assertIn('WARNING scan alignment fell back to python', note)
        self.assertIn('missing-g++', note)
        self.assertIn('apt update && apt install -y g++', note)
        self.assertIn('bash real/race/cpp/build.sh', note)

    def test_build_timeout_falls_back(self):
        with patch.object(sac.subprocess, 'run', return_value=subprocess.CompletedProcess(
                args=[], returncode=124, stdout='')) as build:
            self.assertEqual(sac.status(), ('python', 'build.sh timed out after 60 s'))
            self.assertEqual(sac.status()[0], 'python')
        build.assert_called_once()
        self.assertIn('60s', build.call_args.args[0])

    @unittest.skipUnless(shutil.which('g++'), 'g++ unavailable')
    def test_real_build_for_missing_and_stale_library(self):
        field, _ = scenes()
        old = self.source.stat().st_mtime_ns - 1_000_000_000
        with patch.dict(os.environ, CXX=shutil.which('g++')):
            for initial in ('missing', 'stale', 'fresh'):
                with self.subTest(initial=initial), \
                        patch.object(sac, '_state', {'lib': None, 'error': None}), \
                        patch.object(sac.subprocess, 'run', wraps=subprocess.run) as build:
                    if initial == 'stale':
                        os.utime(self.library, ns=(old, old))
                    cc = aligner(field, True)
                    self.assertEqual((cc.cpp_backend, cc.cpp_error), ('cpp', None))
                    self.assertGreaterEqual(self.library.stat().st_mtime_ns,
                                            self.source.stat().st_mtime_ns)
                    self.assertEqual(build.call_count, 0 if initial == 'fresh' else 1)


if __name__ == '__main__':
    unittest.main()
