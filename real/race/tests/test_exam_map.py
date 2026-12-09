#!/usr/bin/env python3
"""mc: the provided exam map becomes maps/exam/map.yaml with a matching image."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import yaml

REPO = Path(__file__).resolve().parents[3]
TOOL = REPO / 'real/race/tools/exam_map.py'
sys.path[:0] = [str(REPO / 'real/race/tools'), str(REPO / 'real/race')]
import exam_map
import racelib

HEADER = 'P5\n4 4\n255\n'
PGM = HEADER.encode() + b'\xff' * 16
META = {'image': 'exam_track.pgm', 'resolution': 0.05, 'origin': [-3.1, -2.0, 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25, 'mode': 'trinary'}


def source_dir(tmp, meta=None, image='exam_track.pgm', write_image=True):
    src = Path(tmp) / 'usb'
    src.mkdir()
    (src / 'exam-2026.yaml').write_text(yaml.safe_dump(META if meta is None else meta))
    if write_image:
        (src / image).write_bytes(PGM)
    return src


def run(src, repo, *extra):
    return subprocess.run([sys.executable, str(TOOL), str(src), '--repo', str(repo)] + list(extra),
                          capture_output=True, text=True, timeout=60)


class Copy(unittest.TestCase):
    def test_the_map_lands_as_map_yaml_and_map_pgm(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp)
            res = run(src, tmp)
            self.assertEqual(res.returncode, 0, res.stderr)
            dest = Path(tmp) / 'real/race/maps/exam'
            self.assertTrue((dest / 'map.yaml').is_file())
            self.assertTrue((dest / 'map.pgm').is_file())
            self.assertEqual((dest / 'map.pgm').read_bytes(), PGM)

    def test_the_image_key_is_rewritten_and_the_rest_is_kept(self):
        with tempfile.TemporaryDirectory() as tmp:
            run(source_dir(tmp), tmp)
            out = yaml.safe_load((Path(tmp) / 'real/race/maps/exam/map.yaml').read_text())
            self.assertEqual(out['image'], 'map.pgm')
            for key in ('resolution', 'origin', 'negate', 'occupied_thresh',
                        'free_thresh', 'mode'):
                self.assertEqual(out[key], META[key], key)

    def test_a_png_is_refused_for_the_exam_path(self):
        with tempfile.TemporaryDirectory() as tmp:
            meta = dict(META, image='track.png')
            src = source_dir(tmp, meta=meta, image='track.png')
            res = run(src, tmp)
            self.assertNotEqual(res.returncode, 0)
            self.assertIn('PGM', res.stderr)
            dest = Path(tmp) / 'real/race/maps/exam'
            self.assertFalse((dest / 'map.yaml').exists())

    def test_a_yaml_file_can_be_named_directly(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp)
            res = run(src / 'exam-2026.yaml', tmp)
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertTrue((Path(tmp) / 'real/race/maps/exam/map.pgm').is_file())

    def test_a_wrong_image_name_still_finds_the_only_image(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp, meta=dict(META, image='not-here.pgm'))
            self.assertEqual(run(src, tmp).returncode, 0)
            self.assertEqual(
                yaml.safe_load((Path(tmp) / 'real/race/maps/exam/map.yaml').read_text())['image'],
                'map.pgm')

    def test_an_absolute_image_path_does_not_override_the_provided_pgm(self):
        with tempfile.TemporaryDirectory() as tmp:
            old = Path(tmp) / 'old.pgm'
            old.write_bytes(HEADER.encode() + b'\0' * 16)
            src = source_dir(tmp, meta=dict(META, image=str(old)))
            result = run(src, tmp)
            self.assertEqual(result.returncode, 0, result.stderr)
            dest = Path(tmp) / 'real/race/maps/exam'
            self.assertEqual((dest / 'map.pgm').read_bytes(), PGM)

    def test_another_map_name_is_possible(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(run(source_dir(tmp), tmp, '--map-name', 'track').returncode, 0)
            self.assertTrue((Path(tmp) / 'real/race/maps/track/map.yaml').is_file())

    def test_copying_twice_is_the_same_result(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp)
            run(src, tmp)
            first = (Path(tmp) / 'real/race/maps/exam/map.yaml').read_text()
            self.assertEqual(run(src, tmp).returncode, 0)
            self.assertEqual((Path(tmp) / 'real/race/maps/exam/map.yaml').read_text(), first)


class Refusals(unittest.TestCase):
    def message(self, src, tmp):
        res = run(src, tmp)
        self.assertNotEqual(res.returncode, 0)
        return res.stderr

    def test_a_missing_folder_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIn('그런 폴더가 없다', self.message(Path(tmp) / 'nope', tmp))

    def test_a_folder_without_a_yaml_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            empty = Path(tmp) / 'empty'
            empty.mkdir()
            self.assertIn('맵 YAML 이 없다', self.message(empty, tmp))

    def test_two_yaml_files_ask_which_one(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp)
            (src / 'other.yaml').write_text(yaml.safe_dump(META))
            self.assertIn('여러 개다', self.message(src, tmp))

    def test_a_missing_image_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp, write_image=False)
            self.assertIn('맵 이미지를 못 찾았다', self.message(src, tmp))

    def test_two_images_with_a_wrong_name_are_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp, meta=dict(META, image='not-here.pgm'))
            (src / 'second.pgm').write_text(HEADER)
            self.assertIn('이미지가 여러 개다', self.message(src, tmp))

    def test_a_yaml_without_the_geometry_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp, meta={'image': 'exam_track.pgm', 'negate': 0})
            self.assertIn('resolution 가 없다', self.message(src, tmp))

    def test_nothing_is_written_when_the_source_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp, write_image=False)
            run(src, tmp)
            self.assertFalse((Path(tmp) / 'real/race/maps/exam/map.yaml').exists())


class LoaderAgreement(unittest.TestCase):
    def test_the_written_yaml_is_what_the_map_loader_reads(self):
        with tempfile.TemporaryDirectory() as tmp:
            run(source_dir(tmp), tmp)
            dest = Path(tmp) / 'real/race/maps/exam'
            meta = yaml.safe_load((dest / 'map.yaml').read_text())
            self.assertTrue((dest / meta['image']).is_file())
            free, _, resolution, origin, _ = racelib.load_map(dest / 'map.yaml')
            self.assertTrue(free.all())
            self.assertEqual((resolution, origin), (.05, (-3.1, -2.0)))

    def test_the_helper_reports_both_source_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = source_dir(tmp)
            done = exam_map.copy_map(str(src), str(Path(tmp) / 'out'))
            self.assertTrue(done['yaml_in'].endswith('exam-2026.yaml'))
            self.assertTrue(done['image_in'].endswith('exam_track.pgm'))
            self.assertTrue(done['image_out'].endswith('map.pgm'))


if __name__ == '__main__':
    unittest.main()
