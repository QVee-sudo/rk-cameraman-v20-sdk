"""Optional, explicitly constructed CPU encoder. Never enabled by the launch profiles."""
import hashlib
import importlib.util
import math
import time


ARCH = "c7c1c29187d6330f859c91da229271531920464c7011aec13842a086b2263cae"
WEIGHTS = "cf55163d78fc44c62c82f85ab62d39f10438679b5abe8c698ae08cfa84aa6e18"


class Encoder:
    def __init__(self, model, folder):
        start = time.perf_counter_ns()
        if not folder.is_absolute():
            raise ValueError('Encoder directory must be absolute')
        source, weights = folder/'osnet.py', folder/'osnet_x0_25_msmt17.pth'
        code = source.read_bytes()
        if (hashlib.sha256(code).hexdigest() != ARCH
                or hashlib.sha256(weights.read_bytes()).hexdigest() != WEIGHTS):
            raise ValueError('Wrong ReID implementation or weights')
        from PIL import Image, __version__ as version
        self.image = Image
        self.torch, self.np = model.torch, model.np
        torch = self.torch
        spec = importlib.util.spec_from_file_location('_follow_osnet', source)
        module = importlib.util.module_from_spec(spec)
        exec(compile(code, str(source), 'exec'), module.__dict__)
        state = torch.load(weights, map_location='cpu', weights_only=True)
        state = {k.removeprefix('module.'): v for k, v in state.get('state_dict', state).items()}
        if tuple(state['classifier.weight'].shape) != (4101, 512):
            raise ValueError('OSNet MSMT17 checkpoint required')
        with torch.random.fork_rng(devices=[]):
            net = module.osnet_x0_25(num_classes=4101, pretrained=False).float().cpu().eval()
        net.load_state_dict(state, strict=True)
        self.forward = model.calls.wrap(net, 'OSNet-forward')
        self.mean = torch.tensor([.485, .456, .406], dtype=torch.float32).reshape(1, 3, 1, 1)
        self.std = torch.tensor([.229, .224, .225], dtype=torch.float32).reshape(1, 3, 1, 1)
        self.info = dict(architecture='osnet_x0_25_msmt17', sourceSHA256=ARCH, weightsSHA256=WEIGHTS,
                         weightBytes=weights.stat().st_size, strict=True, modelsLoaded=1, device='cpu',
                         dtype='float32', batchSize=1, torch=torch.__version__, pillow=version,
                         cpuThreads=torch.get_num_threads(), loadMs=(time.perf_counter_ns()-start)/1e6)

    def encode(self, rgb, box):
        start = time.perf_counter_ns()
        torch, np, image = self.torch, self.np, self.image
        h, w = rgb.shape[:2]
        x, y, bw, bh = box
        x0, y0 = max(0, math.floor(x)), max(0, math.floor(y))
        x1, y1 = min(w, math.ceil(x+bw)), min(h, math.ceil(y+bh))
        if not (bw > 0 and bh > 0 and x1 > x0 and y1 > y0):
            raise ValueError('Empty public detector crop')
        crop = rgb[y0:y1, x0:x1]
        patch = image.fromarray(crop).resize((128, 256), image.Resampling.BILINEAR)
        array = np.asarray(patch, dtype=np.float32).transpose(2, 0, 1).copy()/255.
        tensor = (torch.from_numpy(array).unsqueeze(0)-self.mean)/self.std
        forward = time.perf_counter_ns()
        with torch.inference_mode():
            v = torch.nn.functional.normalize(self.forward(tensor), p=2, dim=1)[0].numpy().copy()
        end = time.perf_counter_ns()
        if (v.shape != (512,) or v.dtype != np.dtype('<f4') or not np.isfinite(v).all()
                or abs(float(np.linalg.norm(v))-1) >= 1e-5):
            raise RuntimeError('Invalid OSNet output')
        values = v.tolist()
        evidence = dict(bboxPixels=box, cropPixels=[x0, y0, x1-x0, y1-y0],
                        cropRGBSHA256=hashlib.sha256(crop.tobytes()).hexdigest(),
                        normalizedTensorSHA256=hashlib.sha256(tensor.numpy().tobytes()).hexdigest(),
                        embeddingFloat32SHA256=hashlib.sha256(v.tobytes()).hexdigest(),
                        appearanceL2=values, preprocessMs=(forward-start)/1e6, forwardMs=(end-forward)/1e6)
        return values, evidence

    @staticmethod
    def distance(anchor, vector):
        return math.sqrt(math.fsum((a-b)**2 for a, b in zip(anchor, vector)))
