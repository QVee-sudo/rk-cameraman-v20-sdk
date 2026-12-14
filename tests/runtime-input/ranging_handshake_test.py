"""Provider handshake and source checks. No ROS, CUDA or model weights needed."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
VISION = ROOT / 'src/adapters/vision/camp-ros'
with patch.object(sys, 'path', [str(VISION), str(ROOT / 'src/adapters/mujoco/camp'),
                                str(ROOT / 'src/adapters/ros2/unified_follow'), *sys.path]):
    import inference_startup as startup
    import metric_depth
    import model_relay
    with patch.object(sys, 'dont_write_bytecode', True):
        import provider

BACKENDS = ('native_depth', 'height_prior', 'learned_depth')
READY = dict(inferenceReady=True, trackingStateReset=True, checkCycleMs=31)


class Handshake(unittest.TestCase):
    def test_status_then_warmup_and_final_status(self):
        for backend in BACKENDS:
            cold = dict(op='status', ranging_backend=backend, readiness={'inferenceReady': False})
            hot = dict(op='warmup', ranging_backend=backend, readiness=READY)
            with self.subTest(backend=backend), patch.object(startup, 'model_rpc', side_effect=[cold, hot]) as rpc:
                self.assertEqual(startup.prepare_inference('socket', {}, ranging_backend=backend), READY)
                self.assertEqual([c.args[1]['op'] for c in rpc.call_args_list], ['status', 'warmup'])
                self.assertEqual(startup.require_ready(dict(hot, op='status'), ranging_backend=backend,
                                                       operation='status'), READY)

    def test_wrong_status_never_consumes_warmup_and_changed_warmup_fails(self):
        wrong = dict(op='status', ranging_backend='native_depth', readiness=READY)
        with patch.object(startup, 'model_rpc', return_value=wrong) as rpc:
            with self.assertRaisesRegex(RuntimeError, 'BACKEND_MISMATCH'):
                startup.prepare_inference('socket', {}, ranging_backend='height_prior')
            self.assertEqual(rpc.call_count, 1)
        changed = dict(op='warmup', ranging_backend='learned_depth', readiness=READY)
        with patch.object(startup, 'model_rpc', side_effect=[wrong, changed]):
            with self.assertRaisesRegex(RuntimeError, 'BACKEND_MISMATCH'):
                startup.prepare_inference('socket', {})

    def test_provider_and_application_reject_cross_backend_and_non_native_legacy_replies(self):
        for op in ('ready', 'status', 'warmup', 'frame'):
            for backend in BACKENDS:
                for actual in (*BACKENDS, None, 'unknown', 'omitted'):
                    row = dict(op=op, readiness=READY)
                    if actual != 'omitted':
                        row['ranging_backend'] = actual
                    valid = actual == backend or (actual == 'omitted' and backend == 'native_depth')
                    with self.subTest(op=op, backend=backend, actual=actual):
                        if valid:
                            model_relay.check_reply(row, op, backend)
                            startup.require_backend(row, backend, operation=op)
                        else:
                            with self.assertRaisesRegex(RuntimeError, 'BACKEND_MISMATCH'):
                                model_relay.check_reply(row, op, backend)
                            with self.assertRaisesRegex(RuntimeError, 'BACKEND_MISMATCH'):
                                startup.require_backend(row, backend, operation=op)

    def test_wrong_operation_or_unexpected_depth(self):
        with self.assertRaisesRegex(RuntimeError, 'INVALID_MODEL_REPLY'):
            startup.require_ready(dict(op='frame', readiness=READY), operation='status')
        for backend in ('height_prior', 'native_depth'):
            row = dict(op='frame', ranging_backend=backend, learnedDepth={'valid': False})
            with self.assertRaisesRegex(RuntimeError, 'UNEXPECTED_LEARNED_DEPTH'):
                startup.require_backend(row, backend, operation='frame')

    def test_non_learned_needs_no_extra_adapter_or_arguments(self):
        with patch('importlib.util.spec_from_file_location', side_effect=AssertionError('adapter loaded')):
            for backend in ('native_depth', 'height_prior'):
                self.assertIsNone(provider.metric_class(SimpleNamespace(ranging_backend=backend)))
            with self.assertRaisesRegex(ValueError, 'source and weights required'):
                provider.metric_class(SimpleNamespace(ranging_backend='learned_depth', metric_source=None,
                                                      metric_weights=None))

    def test_relay_keeps_legacy_cli_and_only_forwards_metric_paths_when_needed(self):
        args = SimpleNamespace(ranging_backend='native_depth', metric_source='bundle', metric_weights='weights')
        self.assertEqual(model_relay.backend_args(args), [])
        args.ranging_backend = 'height_prior'
        self.assertEqual(model_relay.backend_args(args), ['--ranging-backend', 'height_prior'])
        args.ranging_backend = 'learned_depth'
        self.assertEqual(model_relay.backend_args(args), ['--ranging-backend', 'learned_depth',
                         '--metric-source', 'bundle', '--metric-weights', 'weights'])
        args.metric_weights = None
        with self.assertRaisesRegex(ValueError, 'source and weights required'):
            model_relay.backend_args(args)

    def test_frozen_manifest_and_adapter_are_bound_to_known_files(self):
        ready = provider.read_model_ready(VISION / 'frozen/MODEL-READY.json')
        self.assertEqual(ready['schema'], 'v1-model-ready/0.1')
        with self.assertRaisesRegex(ValueError, 'Frozen model manifest mismatch'):
            provider.read_model_ready(VISION / 'frozen/config.json')
        args = SimpleNamespace(ranging_backend='learned_depth', metric_source='source', metric_weights='weights')
        with patch.dict(sys.modules, {'metric_depth': None}):
            cls = provider.metric_class(args)
        self.assertEqual(Path(cls.__init__.__code__.co_filename).resolve(), VISION / 'metric_depth.py')


class Bundle(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.package = self.root / 'official/metric_depth/depth_anything_v2'
        (self.package / 'util').mkdir(parents=True)
        self.helper = self.package / 'util/helper.py'
        self.helper.write_bytes(b'VALUE = 3\n')
        layers = self.package / 'dinov2_layers/__init__.py'
        layers.parent.mkdir()
        layers.write_bytes(b'from ..util.helper import VALUE\n')
        entry = self.package / 'dpt.py'
        entry.write_bytes(b'from .dinov2_layers import VALUE\nclass DepthAnythingV2: marker = VALUE\n')
        self.weights = self.root / 'weights'
        self.weights.write_bytes(b'1234')
        self.manifest = self.root / 'OFFICIAL-SOURCE.json'
        files = [dict(path=p.relative_to(self.root).as_posix(), size=p.stat().st_size,
                      sha256=metric_depth.file_sha(p)) for p in (entry, layers, self.helper)]
        self.manifest.write_bytes(json.dumps(dict(files=files, weightBytes=4)).encode())
        pins = patch.multiple(metric_depth, MANIFEST_SHA=metric_depth.file_sha(self.manifest),
                              WEIGHT_SHA=metric_depth.file_sha(self.weights))
        pins.start()
        self.addCleanup(pins.stop)

    def test_weight_code_and_manifest_rejected_independently(self):
        metric_depth.verify_bundle(self.root, self.weights)
        for path, message in ((self.weights, 'weight mismatch'), (self.helper, 'source mismatch'),
                              (self.manifest, 'manifest mismatch')):
            with self.subTest(file=path.name):
                original = path.read_bytes()
                path.write_bytes(b'!' + original[1:])
                with self.assertRaisesRegex(ValueError, message):
                    metric_depth.verify_bundle(self.root, self.weights)
                path.write_bytes(original)

    def test_namespace_shadow_cannot_replace_verified_class(self):
        shadow = self.root / 'shadow/depth_anything_v2'
        shadow.mkdir(parents=True)
        (shadow / '__init__.py').write_text('raise AssertionError("shadow import")\n')
        _, files = metric_depth.verify_bundle(self.root, self.weights)
        finders = list(sys.meta_path)
        with patch.dict(sys.modules), patch.object(sys, 'path', [str(shadow.parent), *sys.path]):
            cls = metric_depth.load_depth_class(self.root, files)
            self.assertEqual(cls.marker, 3)
        self.assertEqual(sys.meta_path, finders)
        del files[self.helper]
        with patch.dict(sys.modules), self.assertRaisesRegex(ImportError, 'Unverified metric module'):
            metric_depth.load_depth_class(self.root, files)
        self.assertEqual(sys.meta_path, finders)

    def test_optimised_python_rejects_untrusted_manifest_before_import(self):
        code = ('import metric_depth as m, sys; from pathlib import Path; '
                'm.verify_bundle(Path(sys.argv[1]), Path(sys.argv[2]))')
        result = subprocess.run([sys.executable, '-B', '-O', '-c', code, str(self.root), str(self.weights)],
                                cwd=VISION, capture_output=True, text=True, timeout=10)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Metric source manifest mismatch', result.stderr)


if __name__ == '__main__':
    unittest.main(verbosity=2)
