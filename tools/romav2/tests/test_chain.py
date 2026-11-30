"""The RoMaV2 bridge's chaining, with a fake matcher that knows the true motion (needs torch, not RoMaV2)."""

import io
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

try:
    import torch
except ImportError:  # pragma: no cover
    torch = None

import librecam_romav2 as bridge

W, H = 64, 48
GRID = (24, 32)  # matcher grid (h, w), coarser than the image as RoMaV2's is


def translation_matcher(dx, dy, overlap=None, fb_error=0.0):
    """Every pixel of A moves by (dx, dy) pixels in B."""

    def match(_a, _b):
        gh, gw = GRID
        ys = torch.linspace(-1 + 1 / gh, 1 - 1 / gh, gh)
        xs = torch.linspace(-1 + 1 / gw, 1 - 1 / gw, gw)
        gy, gx = torch.meshgrid(ys, xs, indexing="ij")
        base = torch.stack((gx, gy), dim=-1)
        shift = torch.tensor([2.0 * dx / W, 2.0 * dy / H])
        back = torch.tensor([2.0 * (dx + fb_error) / W, 2.0 * dy / H])
        ov = torch.ones(gh, gw) if overlap is None else overlap
        return bridge.PairMatch(warp_ab=base + shift, overlap_ab=ov, warp_ba=base - back, score_ab=None)

    return match


def request(**kw):
    data = {"version": 1, "width": W, "height": H, "frames": [10, 11, 12, 13], "target": 20,
            "min_distance_px": 6.0, "min_certainty": 0.5, "fb_px": 0.5, "setting": "fast", "min_track_length": 2}
    data.update(kw)
    return json.dumps(data)


def run(req_line, matcher, frames=4):
    stdin = io.BytesIO(req_line.encode() + b"\n" + bytes(W * H * frames))
    out = io.StringIO()
    code = bridge.run(stdin, out, lambda _s: (matcher, "cpu"))
    return code, [json.loads(line) for line in out.getvalue().splitlines()]


@unittest.skipIf(torch is None, "torch not installed")
class ChainTest(unittest.TestCase):
    def test_points_follow_a_translation_exactly(self):
        code, events = run(request(), translation_matcher(1.5, -0.75))
        self.assertEqual(code, 0)
        self.assertEqual(events[0], {"event": "ready", "device": "cpu"})
        tracks = events[-1]["tracks"]
        self.assertGreater(len(tracks), 5)
        for t in tracks:
            for (f0, x0, y0, _), (f1, x1, y1, c) in zip(t, t[1:]):
                self.assertEqual(f1, f0 + 1)
                self.assertAlmostEqual(x1 - x0, 1.5, places=4)
                self.assertAlmostEqual(y1 - y0, -0.75, places=4)
                self.assertAlmostEqual(c, 1.0, places=5)

    def test_points_keep_their_spacing(self):
        _, events = run(request(target=200), translation_matcher(0.0, 0.0))
        starts = [(t[0][1], t[0][2]) for t in events[-1]["tracks"] if t[0][0] == 10]
        for i, a in enumerate(starts):
            for b in starts[i + 1:]:
                self.assertGreaterEqual((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2, 36.0 - 1e-6)

    def test_seeding_reaches_the_target_when_the_best_cells_bunch_together(self):
        # A fine matcher grid (several cells per spacing) whose score peaks in one corner: the best cells sit side
        # by side, and taking them in score order alone starts only a handful of points.
        fine = (96, 128)
        ys, xs = torch.meshgrid(torch.arange(fine[0]), torch.arange(fine[1]), indexing="ij")
        score = 1.0 / (1.0 + (xs.float() - 10) ** 2 + (ys.float() - 10) ** 2)

        def match(_a, _b):
            gh, gw = fine
            gy, gx = torch.meshgrid(torch.linspace(-1 + 1 / gh, 1 - 1 / gh, gh),
                                    torch.linspace(-1 + 1 / gw, 1 - 1 / gw, gw), indexing="ij")
            base = torch.stack((gx, gy), dim=-1)
            return bridge.PairMatch(warp_ab=base, overlap_ab=torch.ones(gh, gw), warp_ba=base, score_ab=score)

        _, events = run(request(target=30, frames=[0, 1]), match, frames=2)
        self.assertEqual(len(events[-1]["tracks"]), 30)

    def test_pixel_convention_round_trips(self):
        xy = torch.tensor([[0.0, 0.0], [W - 1.0, H - 1.0], [10.25, 3.5]])
        back = bridge.to_pixels(bridge.to_normalised(xy, W, H), W, H)
        self.assertTrue(torch.allclose(back, xy, atol=1e-5))

    def test_forward_backward_disagreement_ends_tracks(self):
        _, events = run(request(), translation_matcher(1.0, 0.0, fb_error=2.0))
        self.assertEqual(events[-1]["tracks"], [])

    def test_low_certainty_starts_nothing(self):
        _, events = run(request(), translation_matcher(1.0, 0.0, overlap=torch.full(GRID, 0.2)))
        self.assertEqual(events[-1]["tracks"], [])

    def test_points_leaving_the_frame_end(self):
        _, events = run(request(frames=list(range(10))), translation_matcher(12.0, 0.0), frames=10)
        for t in events[-1]["tracks"]:
            self.assertTrue(all(0 <= p[1] <= W - 1 for p in t))

    def test_bad_request_is_reported_not_raised(self):
        code, events = run(request(version=7), translation_matcher(0, 0))
        self.assertEqual(code, 1)
        self.assertEqual(events[-1]["event"], "error")

    def test_short_input_is_reported(self):
        code, events = run(request(), translation_matcher(0, 0), frames=2)
        self.assertEqual(code, 1)
        self.assertIn("EOFError", events[-1]["message"])


if __name__ == "__main__":
    unittest.main()
