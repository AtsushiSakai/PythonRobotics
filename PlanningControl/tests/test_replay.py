from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from PIL import Image

from PlanningControl.replay import export, record
from PlanningControl.visualization.dashboard import SIZE


class TestReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dashboard = record("slow_car", "pp")

    def test_timeline(self):
        view = self.dashboard
        self.assertFalse(view.run.issues)
        self.assertEqual(len(view.plans)*2+1, len(view.samples))
        for j, (t, paths, best) in enumerate(view.plans):
            self.assertAlmostEqual(view.samples[2*j, 0], t)
            self.assertTrue(any(p is best for p in paths))
            self.assertAlmostEqual(best.x[0], view.run.x[4*j], places=4)
        self.assertEqual(view.frame(len(view.samples)-1).size, SIZE)
        with self.assertRaises(IndexError):
            view.frame(len(view.samples))

    def test_exports(self):
        class ShortReplay:
            samples = range(3)
            frame = self.dashboard.frame

        with TemporaryDirectory() as tmp:
            html = Path(tmp) / "demo.html"
            gif = Path(tmp) / "demo.gif"
            export(ShortReplay(), html, gif)
            text = html.read_text(encoding="utf8")
            self.assertEqual(text.count("data:image/png;base64,"), 3)
            self.assertNotIn("__FRAMES__", text)
            with Image.open(gif) as image:
                self.assertEqual(image.n_frames, 3)
                self.assertEqual(image.info["duration"], 100)
                self.assertEqual(image.size, SIZE)

    def test_other_scenes(self):
        for name in ("straight", "static", "s_curve"):
            view = record(name, "pp")
            self.assertEqual(view.frame(0).size, SIZE)
            self.assertEqual(view.frame(len(view.samples)//2).size, SIZE)
