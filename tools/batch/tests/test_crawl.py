import os
import tempfile
import unittest

from librecam_batch.crawl import Sequence, find_sequences, unique_names


def touch(folder, names):
    os.makedirs(folder, exist_ok=True)
    for n in names:
        open(os.path.join(folder, n), "wb").close()


class CrawlTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.root = self._tmp.name
        # A plate with a stray slate frame far before the shot.
        touch(os.path.join(self.root, "shotA"), ["shotA.%04d.exr" % f for f in range(1001, 1021)] + ["shotA.0900.exr"])
        touch(os.path.join(self.root, "shotB"), ["shot_b_%04d.dpx" % f for f in range(1, 7)])
        touch(os.path.join(self.root, ".autotracking"), ["skip.%04d.exr" % f for f in range(1, 11)])
        touch(os.path.join(self.root, "shotC"), ["stray.0001.exr", "stray.0002.exr"])
        touch(os.path.join(self.root, "deep", "a", "b", "c"), ["shotD.%02d.png" % f for f in range(1, 6)])
        touch(os.path.join(self.root, "shotE"), ["e.%d.exr" % f for f in range(1, 13)])
        touch(os.path.join(self.root, "notes"), ["readme.txt", "frame.exr"])

    def tearDown(self):
        self._tmp.cleanup()

    def by_name(self, **kw):
        return {s.name: s for s in find_sequences(self.root, **kw)}

    def test_finds_sequences_and_leaves_out_hidden_folders_and_short_runs(self):
        found = self.by_name(min_frames=5)
        self.assertEqual(sorted(found), ["e", "shotA", "shotD", "shot_b"])
        self.assertNotIn("skip", found)   # inside a folder that starts with a dot
        self.assertNotIn("stray", found)  # only two frames

    def test_pattern_and_padding(self):
        found = self.by_name(min_frames=5)
        self.assertTrue(found["shotA"].pattern.endswith("/shotA/shotA.%04d.exr"))
        self.assertEqual(found["shotA"].padding, 4)
        self.assertTrue(found["shot_b"].pattern.endswith("/shot_b_%04d.dpx"))
        self.assertTrue(found["shotD"].pattern.endswith("shotD.%02d.png"))
        self.assertEqual(found["e"].padding, 0)  # numbers of different lengths are not padded
        self.assertTrue(found["e"].pattern.endswith("/e.%d.exr"))
        self.assertNotIn("\\", found["shotA"].pattern)

    def test_runs_leave_a_slate_frame_out(self):
        a = self.by_name()["shotA"]
        self.assertEqual((a.first, a.last, a.count), (900, 1020, 21))
        self.assertEqual(a.runs(), [(900, 900), (1001, 1020)])
        self.assertEqual(a.longest_run(), (1001, 1020))
        self.assertEqual(a.missing, 100)

    def test_depth_limits_the_walk(self):
        self.assertNotIn("shotD", self.by_name(max_depth=2))
        self.assertIn("shotD", self.by_name(max_depth=6))
        self.assertEqual(sorted(self.by_name(max_depth=0)), [])  # nothing in the root itself

    def test_progress_and_stop(self):
        seen = []
        find_sequences(self.root, on_folder=seen.append)
        self.assertIn(os.path.join(self.root, "shotA"), seen)
        self.assertEqual(find_sequences(self.root, should_stop=lambda: True), [])

    def test_names_are_made_unique(self):
        a = Sequence(os.path.join("x", "one"), "plate.", ".exr", 4, [1, 2, 3])
        b = Sequence(os.path.join("x", "two"), "plate.", ".exr", 4, [1, 2, 3])
        c = Sequence(os.path.join("x", "three"), "plate.", ".exr", 4, [1, 2, 3])
        names = unique_names([a, b, c])
        self.assertEqual(len(set(names)), 3)
        self.assertEqual(names[0], "plate")


if __name__ == "__main__":
    unittest.main()
