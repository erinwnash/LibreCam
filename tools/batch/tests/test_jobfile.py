import json
import os
import tempfile
import unittest

from librecam_batch import jobfile
from librecam_batch.crawl import Sequence


def plate():
    return Sequence("D:/plates/shotA", "shotA.", ".exr", 4, list(range(1001, 1021)) + [900])


class JobFileTest(unittest.TestCase):
    def document(self):
        jobs = [jobfile.job_for(plate()),
                jobfile.job_for(plate(), name="0101", first=1005, last=1015,
                                tracking={"target_points": 250, "vet_px": "auto", "moving": False}, exports=["json"])]
        defaults = dict(jobfile.DEFAULT_SETTINGS, matte="D:/mattes/m.%04d.png", focal_px=35.5)
        return jobfile.build_document(jobs, defaults)

    def test_a_job_uses_the_longest_run_by_default(self):
        job = jobfile.job_for(plate())
        self.assertEqual((job["name"], job["first"], job["last"]), ("shotA", 1001, 1020))
        self.assertEqual(job["images"], "D:/plates/shotA/shotA.%04d.exr")

    def test_json_round_trip(self):
        doc = self.document()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "run.json")
            self.assertEqual(jobfile.write(path, doc), "json")
            self.assertEqual(jobfile.read(path), doc)

    def test_xml_round_trip_keeps_types(self):
        doc = self.document()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "run.xml")
            self.assertEqual(jobfile.write(path, doc), "xml")
            back = jobfile.read(path)
        self.assertEqual(back, doc)
        self.assertIs(back["defaults"]["fit_lens"], True)
        self.assertEqual(back["jobs"][1]["tracking"]["target_points"], 250)
        self.assertEqual(back["jobs"][1]["tracking"]["vet_px"], "auto")
        self.assertEqual(back["jobs"][1]["exports"], ["json"])
        self.assertEqual(back["defaults"]["focal_px"], 35.5)

    def test_names_that_look_like_numbers_stay_text(self):
        doc = jobfile.build_document([jobfile.job_for(plate(), name="0101")])
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "run.xml")
            jobfile.write(path, doc)
            self.assertEqual(jobfile.read(path)["jobs"][0]["name"], "0101")

    def test_format_comes_from_the_extension_or_the_argument(self):
        doc = self.document()
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(jobfile.write(os.path.join(d, "a.txt"), doc, "xml"), "xml")
            self.assertTrue(jobfile.read(os.path.join(d, "a.txt")) == doc)  # told apart by its first character
        self.assertTrue(jobfile.to_text(doc, "xml").startswith("<?xml"))
        self.assertEqual(json.loads(jobfile.to_text(doc, "json")), doc)

    def test_bad_xml_is_refused(self):
        with self.assertRaises(ValueError):
            jobfile.from_xml("<librecam_batch><surprise/></librecam_batch>")
        with self.assertRaises(ValueError):
            jobfile.from_xml("<other/>")

    def test_a_lone_job_is_accepted(self):
        self.assertEqual(jobfile.from_xml('<job images="a.%04d.exr"/>'), {"jobs": [{"images": "a.%04d.exr"}]})


class WizardSmokeTest(unittest.TestCase):
    def test_the_window_builds_and_makes_a_document(self):
        try:
            from librecam_batch.gui import Wizard
            window = Wizard()
        except Exception as e:  # no display
            self.skipTest("no display: {}".format(e))
        try:
            window.update()
            window._fill([plate()])
            doc = window._document()
            self.assertEqual(len(doc["jobs"]), 1)
            self.assertEqual(doc["jobs"][0]["first"], 1001)
            self.assertTrue(doc["defaults"]["tracking"]["robust"])
            window.v["backpass"].set(False)
            tracking = window._defaults()["tracking"]
            self.assertFalse(tracking["robust"])  # not all four steps: only the ticked ones are written
            self.assertTrue(tracking["reacquire"])
            self.assertFalse(tracking["back_pass"])
        finally:
            window.destroy()

    def test_known_camera_per_plate_and_as_a_default(self):
        try:
            from librecam_batch.gui import Wizard
            window = Wizard()
        except Exception as e:  # no display
            self.skipTest("no display: {}".format(e))
        try:
            window._fill([plate(), Sequence("D:/plates/shotB", "shotB.", ".exr", 4, list(range(1, 21)))])
            first, second = list(window.rows)
            window.rows[first]["camera"] = {"focal_mm": 35.0, "sensor_width_mm": 36.0}  # this plate's own
            window.v["focal"].set("2100")  # the default, for plates without their own
            doc = window._document()
            self.assertEqual(doc["jobs"][0]["focal_mm"], 35.0)
            self.assertEqual(doc["jobs"][0]["sensor_width_mm"], 36.0)
            self.assertNotIn("focal_px", doc["jobs"][0])  # never both
            self.assertEqual(doc["jobs"][1]["focal_px"], 2100.0)
            self.assertNotIn("focal_px", doc["defaults"])
            window.rows[second]["use"] = False  # only the ticked plates are written
            self.assertEqual(len(window._document()["jobs"]), 1)
        finally:
            window.destroy()


if __name__ == "__main__":
    unittest.main()
