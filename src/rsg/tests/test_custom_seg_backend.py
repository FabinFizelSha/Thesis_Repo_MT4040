"""Tests for the CustomSegBackend placeholder (phase1.sam.backend: custom).

The model itself is replaced by small subclasses that return fixed masks, so
these tests run without a GPU and without any segmentation package.
"""

from __future__ import annotations

import os
import tempfile
import unittest
from unittest import mock
from types import SimpleNamespace
from typing import Any, List

import numpy as np
import yaml

from nodes.support.phase1.backends import CustomSegBackend, DummySamBackend, make_sam_backend
from nodes.support.phase1.phase1_config import Phase1Config

try:
    import torch
except Exception:  # torch is optional for these tests
    torch = None

try:  # the pipeline package imports the ROS messages (source install/setup.bash)
    from nodes.phase1_pipeline.phase1_segmentation import Phase1SegmentationStage
except Exception:
    Phase1SegmentationStage = None

CONFIG_DIR = os.path.join(os.path.dirname(__file__), "..", "config")


class _Log:
    def __init__(self) -> None:
        self.messages: List[str] = []

    def info(self, msg: str) -> None:
        self.messages.append(msg)

    warn = warning = error = info


def make_config(**overrides: Any) -> SimpleNamespace:
    values = dict(
        sam_backend="custom",
        sam_custom_weights="",
        sam_custom_options={},
        sam_device="",
        sam_min_mask_pixels=10,
        sam_max_masks=8,
        sam_dummy_num_masks=1,
        sam_input_scale_ratio=1.0,
        allow_dummy_fallback=False,
    )
    values.update(overrides)
    return SimpleNamespace(**values)


def box_mask(h: int, w: int, y0: int, y1: int, x0: int, x1: int) -> np.ndarray:
    mask = np.zeros((h, w), dtype=bool)
    mask[y0:y1, x0:x1] = True
    return mask


class _Fixed(CustomSegBackend):
    """A filled-in backend whose model returns a fixed output."""

    output: Any = None

    def _load_model(self) -> Any:
        return "model"

    def _predict(self, rgb: np.ndarray) -> Any:
        out = type(self).output
        return out(rgb) if callable(out) else out


def run(output: Any, rgb_shape=(20, 20), log: _Log | None = None, **cfg: Any):
    cls = type("_T", (_Fixed,), {"output": staticmethod(output) if callable(output) else output})
    backend = cls(make_config(**cfg), log or _Log())
    return backend.segment(np.zeros(rgb_shape + (3,), dtype=np.uint8))


def _not_implemented(self: Any) -> Any:
    raise NotImplementedError("CustomSegBackend._load_model() has not been implemented yet (see docs/HOW_TO_USE.md 3.3)")


class PlaceholderTests(unittest.TestCase):
    """Factory wiring. _load_model is patched, so these tests pass both before
    and after the TODO methods are filled in."""

    def test_selecting_custom_creates_the_custom_backend(self) -> None:
        with mock.patch.object(CustomSegBackend, "_load_model", lambda self: "model"):
            for name in ("custom", " Custom ", "custom_seg"):
                self.assertIsInstance(make_sam_backend(make_config(sam_backend=name), _Log()), CustomSegBackend)

    def test_unimplemented_placeholder_raises_clear_error(self) -> None:
        with mock.patch.object(CustomSegBackend, "_load_model", _not_implemented):
            with self.assertRaises(NotImplementedError) as ctx:
                make_sam_backend(make_config(), _Log())
        self.assertIn("HOW_TO_USE", str(ctx.exception))

    def test_fallback_to_dummy_when_allowed(self) -> None:
        with mock.patch.object(CustomSegBackend, "_load_model", _not_implemented):
            self.assertIsInstance(make_sam_backend(make_config(allow_dummy_fallback=True), _Log()), DummySamBackend)

    def test_shipped_placeholder_message_points_to_docs(self) -> None:
        # Only meaningful while the placeholder is still empty.
        try:
            CustomSegBackend._load_model(SimpleNamespace())
        except NotImplementedError as exc:
            self.assertIn("HOW_TO_USE", str(exc))
        except Exception:
            self.skipTest("_load_model has been implemented")
        else:
            self.skipTest("_load_model has been implemented")

    def test_parameters(self) -> None:
        log = _Log()
        b = _Fixed(make_config(sam_custom_weights="~/no/such/model.pt", sam_custom_options={"variant": "s"}), log)
        self.assertNotIn("~", b.weights)
        self.assertEqual(b.options, {"variant": "s"})
        self.assertEqual(b.device, "cuda")
        self.assertEqual(b.model, "model")
        self.assertTrue(any("not found" in m for m in log.messages))  # warning, not an error

    def test_model_name_instead_of_path_gives_no_warning(self) -> None:
        log = _Log()
        _Fixed(make_config(sam_custom_weights="facebook-sam2-small"), log)
        self.assertEqual(log.messages, [])

    def test_bad_options_type(self) -> None:
        with self.assertRaises(TypeError):
            _Fixed(make_config(sam_custom_options=["a"]), _Log())


class OutputFormTests(unittest.TestCase):
    def test_pairs_are_filtered_ranked_and_capped(self) -> None:
        h = w = 20
        out = [
            (box_mask(h, w, 14, 19, 14, 19), 0.6),  # 25 px
            (box_mask(h, w, 0, 2, 0, 2), 0.99),  # 4 px, below min area
            (box_mask(h, w, 2, 12, 3, 13), 0.9),  # 100 px
            (box_mask(h, w, 0, 4, 15, 20), 0.3),  # 20 px
        ]
        masks = run(out, sam_max_masks=2)
        self.assertEqual([m.score for m in masks], [0.9, 0.6])
        self.assertEqual(masks[0].bbox_2d, [3, 2, 10, 10])
        self.assertEqual(masks[0].area_px, 100)
        self.assertEqual(masks[0].crop.shape, (10, 10, 3))
        self.assertEqual(masks[0].metadata, {"backend": "custom"})
        self.assertEqual(masks[0].mask.dtype, np.bool_)

    def test_masks_without_scores(self) -> None:
        masks = run([box_mask(20, 20, 0, 5, 0, 5)])
        self.assertEqual(len(masks), 1)
        self.assertEqual(masks[0].score, 1.0)

    def test_dicts(self) -> None:
        out = [{"segmentation": box_mask(20, 20, 0, 5, 0, 5), "predicted_iou": 0.7}, {"mask": box_mask(20, 20, 6, 10, 6, 10), "score": 0.8}]
        self.assertEqual([m.score for m in run(out)], [0.8, 0.7])

    def test_stacked_array(self) -> None:
        stack = np.stack([box_mask(20, 20, 0, 5, 0, 5), box_mask(20, 20, 6, 10, 6, 10)])
        self.assertEqual(len(run(stack)), 2)

    def test_none_and_empty(self) -> None:
        self.assertEqual(run(None), [])
        self.assertEqual(run([]), [])
        self.assertEqual(run(np.zeros((0, 20, 20), dtype=bool)), [])

    def test_float_uint8_and_singleton_masks(self) -> None:
        prob = np.zeros((20, 20), dtype=np.float32)
        prob[0:5, 0:5] = 0.9
        prob[10:15, 10:15] = 0.3  # below 0.5
        u8 = box_mask(20, 20, 6, 10, 6, 10).astype(np.uint8) * 255
        masks = run([(prob, 0.5), (u8[None, None], 0.4)])
        self.assertEqual([m.area_px for m in masks], [25, 16])

    def test_custom_probability_threshold(self) -> None:
        prob = np.full((20, 20), 0.3, dtype=np.float32)
        self.assertEqual(run([prob]), [])
        self.assertEqual(run([prob], sam_custom_options={"mask_threshold": 0.2})[0].area_px, 400)

    def test_scores_are_sanitised(self) -> None:
        out = [(box_mask(20, 20, 0, 5, 0, 5), float("nan")), (box_mask(20, 20, 6, 10, 6, 10), None), (box_mask(20, 20, 12, 16, 12, 16), np.array([0.4]))]
        scores = sorted(m.score for m in run(out))
        self.assertEqual(scores, [0.0, 0.0, 0.4])

    def test_wrong_size_mask_is_resized(self) -> None:
        log = _Log()
        masks = run([(box_mask(10, 10, 0, 5, 0, 5), 1.0)], log=log)
        self.assertEqual(masks[0].mask.shape, (20, 20))
        self.assertEqual(masks[0].area_px, 100)
        self.assertTrue(any("resized" in m for m in log.messages))

    def test_bad_entries_are_skipped_not_fatal(self) -> None:
        log = _Log()
        out = [("not a mask", 1.0), (np.zeros((2, 3, 4, 5)), 1.0), {"score": 1.0}, (box_mask(20, 20, 0, 5, 0, 5), 0.5)]
        masks = run(out, log=log)
        self.assertEqual(len(masks), 1)
        self.assertTrue(any("skipped" in m for m in log.messages))

    def test_warnings_are_logged_once(self) -> None:
        log = _Log()
        cls = type("_T", (_Fixed,), {"output": [(box_mask(10, 10, 0, 5, 0, 5), 1.0)]})
        b = cls(make_config(), log)
        for _ in range(5):
            b.segment(np.zeros((20, 20, 3), dtype=np.uint8))
        self.assertEqual(sum("resized" in m for m in log.messages), 1)

    @unittest.skipIf(torch is None, "torch not installed")
    def test_torch_tensors(self) -> None:
        masks_t = torch.zeros((2, 1, 20, 20))
        masks_t[0, 0, 0:5, 0:5] = 0.9
        masks_t[1, 0, 6:10, 6:10] = 0.8
        scores_t = torch.tensor([0.7, 0.8])
        out = list(zip(masks_t, scores_t))
        masks = run(out)
        self.assertEqual([m.score for m in masks], [0.800000011920929, 0.699999988079071])
        self.assertEqual(len(run(masks_t)), 2)  # stacked tensor, N x 1 x H x W
        self.assertEqual(len(run(masks_t.bool())), 2)


@unittest.skipIf(Phase1SegmentationStage is None, "rsg messages not available (source install/setup.bash)")
class PipelineIntegrationTests(unittest.TestCase):
    """The backend inside the real segmentation stage, as Phase 1 runs it."""

    def _stage_config(self, **overrides: Any) -> SimpleNamespace:
        cfg = make_config(
            sam_enabled=True,
            sam_min_mask_pixels=50,
            sam_input_scale_ratio=0.85,
            sam_resize_interpolation="area",
            sam_depth_filter_enabled=False,
            sam_depth_filter_min_m=0.3,
            sam_depth_filter_max_m=5.0,
            sam_depth_filter_min_valid_ratio=0.05,
            sam_depth_filter_crop_to_roi=True,
            sam_depth_filter_roi_margin_px=4,
            sam_depth_filter_background_value=(0, 0, 0),
        )
        for k, v in overrides.items():
            setattr(cfg, k, v)
        return cfg

    def _model_output(self, rgb: np.ndarray) -> Any:
        # a "model" that finds the bright square, wherever the stage puts it
        bright = rgb[..., 0] > 128
        return [(bright, 0.9), (~bright, 0.2)]

    def _run_stage(self, cfg: SimpleNamespace):
        cls = type("_T", (_Fixed,), {"output": staticmethod(self._model_output)})
        stage = Phase1SegmentationStage(cls(cfg, _Log()), cfg, _Log())
        rgb = np.zeros((48, 64, 3), dtype=np.uint8)
        rgb[10:30, 20:40] = 255
        depth = np.full((48, 64), 2.0, dtype=np.float32)
        depth[:, 56:] = 0.0  # invalid strip (matters only with the depth filter)
        return stage.run(rgb, depth)

    def test_scaled_input_is_restored_to_full_resolution(self) -> None:
        masks, prep, _ = self._run_stage(self._stage_config())
        self.assertEqual(prep["processed_shape_hw"], [41, 54])
        self.assertTrue(all(m.mask.shape == (48, 64) for m in masks))
        x, y, w, h = masks[0].bbox_2d
        self.assertLessEqual(abs(x - 20) + abs(y - 10) + abs(w - 20) + abs(h - 20), 6)

    def test_depth_filter_roi_crop(self) -> None:
        masks, prep, _ = self._run_stage(self._stage_config(sam_depth_filter_enabled=True))
        self.assertIsNotNone(prep["roi_xyxy"])
        self.assertTrue(all(m.mask.shape == (48, 64) for m in masks))
        self.assertFalse(masks[0].mask[:, 57:].any())


class ConfigTests(unittest.TestCase):
    def _load(self, sam_custom: Any) -> Phase1Config:
        with open(os.path.join(CONFIG_DIR, "rsg_pipeline.yaml")) as f:
            data = yaml.safe_load(f)
        sam = data["rsg_object_detection"]["ros__parameters"]["phase1"]["sam"] if "rsg_object_detection" in data else data["phase1"]["sam"]
        sam["backend"] = "custom"
        if sam_custom is not None:
            sam["custom"] = sam_custom
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
            yaml.safe_dump(data, tmp)
        try:
            return Phase1Config.from_yaml(tmp.name, node_key="rsg_object_detection")
        finally:
            os.unlink(tmp.name)

    def test_evaluated_config_is_unchanged(self) -> None:
        cfg = Phase1Config.from_yaml(os.path.join(CONFIG_DIR, "rsg_pipeline.yaml"), node_key="rsg_object_detection")
        self.assertEqual(cfg.sam_backend, "nanosam")
        self.assertEqual((cfg.sam_custom_weights, cfg.sam_custom_options), ("", {}))

    def test_custom_section_is_read(self) -> None:
        cfg = self._load({"weights": "~/m.pt", "options": {"variant": "s", "mask_threshold": 0.4}})
        self.assertEqual(cfg.sam_backend, "custom")
        self.assertEqual(cfg.sam_custom_weights, os.path.expanduser("~/m.pt"))
        self.assertEqual(cfg.sam_custom_options, {"variant": "s", "mask_threshold": 0.4})

    def test_missing_or_empty_custom_section(self) -> None:
        for section in (None, {}, {"weights": None, "options": None}):
            cfg = self._load(section)
            self.assertEqual((cfg.sam_custom_weights, cfg.sam_custom_options), ("", {}))

    def test_wrong_types_give_clear_errors(self) -> None:
        with self.assertRaisesRegex(ValueError, "phase1.sam.custom must be a mapping"):
            self._load("model.pt")
        with self.assertRaisesRegex(ValueError, "options must be a mapping"):
            self._load({"options": ["a", "b"]})

    def test_factory_with_real_config(self) -> None:
        cfg = self._load({"weights": "facebook-sam2-small", "options": {"variant": "s"}})
        with mock.patch.object(CustomSegBackend, "_load_model", lambda self: "model"):
            backend = make_sam_backend(cfg, _Log())
        self.assertIsInstance(backend, CustomSegBackend)
        self.assertEqual((backend.weights, backend.options, backend.device), ("facebook-sam2-small", {"variant": "s"}, "cuda"))


if __name__ == "__main__":
    unittest.main()
