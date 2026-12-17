import os
import unittest

import config


class TestPayloadVisualDims(unittest.TestCase):
    def test_no_payload_has_no_box(self):
        self.assertIsNone(config.payload_visual_dims(0.0))
        self.assertIsNone(config.payload_visual_dims(-0.5))

    def test_dimensions_grow_with_payload_mass(self):
        dims = [config.payload_visual_dims(m) for m in (0.5, 1.0, 1.5, 2.0)]
        for d in dims:
            self.assertIsNotNone(d)
            self.assertEqual(len(d), 3)
            self.assertTrue(all(v > 0.0 for v in d))
        for a, b in zip(dims, dims[1:]):
            for x, y in zip(a, b):
                self.assertGreater(y, x)

    def test_dimensions_are_capped_for_overload(self):
        self.assertEqual(
            config.payload_visual_dims(2.5),
            config.payload_visual_dims(3.0),
        )


class TestSimReadyAssetsPresent(unittest.TestCase):
    def test_downloaded_assets_complete(self):
        root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets", "simready")
        required = [
            "ATTRIBUTION.md",
            "safety_cone/simready_usd/safety_cone.usd",
            "safety_cone/simready_usd/materials/OmniPBR.mdl",
            "safety_cone/simready_usd/textures/M_safety_cone_BaseColor.png",
            "container_box/simready_usd/container_box.usd",
            "container_box/simready_usd/materials/OmniPBR.mdl",
            "container_box/simready_usd/textures/M_plastic_crate_yellow_BaseColor.png",
        ]
        for rel in required:
            path = os.path.join(root, *rel.split("/"))
            self.assertTrue(os.path.isfile(path), msg="missing " + rel)
            self.assertGreater(os.path.getsize(path), 0, msg="empty " + rel)


if __name__ == "__main__":
    unittest.main()
