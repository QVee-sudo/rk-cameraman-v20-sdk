"""Existing official VKITTI metric Small, RGB only; no scale alignment or training."""
from pathlib import Path
from importlib.machinery import ModuleSpec, SourceFileLoader
from importlib.util import spec_from_file_location
import hashlib,json,math,sys,time
WEIGHT_SHA='9203e538d35255c90dda4b7fedb47ff33fe725497bcca3b1e53b3a65ee63f0cb'
MANIFEST_SHA='2ea677f8d775fdfa4f5aeeed562a754a19057b208cafc38cb6c918d2bc622f4c'

def file_sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def verify_bundle(source, weights):
    source = Path(source).resolve(strict=True)
    weights = Path(weights)
    raw = (source / 'OFFICIAL-SOURCE.json').read_bytes()
    if hashlib.sha256(raw).hexdigest() != MANIFEST_SHA:
        raise ValueError('Metric source manifest mismatch')
    manifest = json.loads(raw)
    if weights.stat().st_size != manifest['weightBytes'] or file_sha(weights) != WEIGHT_SHA:
        raise ValueError('Metric model weight mismatch')
    files = {}
    for item in manifest['files']:
        path = source / item['path']
        if path.resolve(strict=True) != path or path.stat().st_size != item['size']:
            raise ValueError('Metric source mismatch: ' + item['path'])
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != item['sha256']:
            raise ValueError('Metric source mismatch: ' + item['path'])
        files[path] = data
    return manifest, files


def load_depth_class(source, files):
    # The official root and util are namespace packages. Prepending sys.path
    # alone would allow another installed package to override these files.
    base = Path(source).resolve() / 'official' / 'metric_depth'
    package = 'depth_anything_v2'
    if any(name == package or name.startswith(package + '.') for name in sys.modules):
        raise ImportError('Metric model package already loaded before source verification')

    class VerifiedSource(SourceFileLoader):
        def get_code(self, fullname):
            # Compile the verified bytes, never an adjacent cached .pyc.
            return self.source_to_code(files[Path(self.path)], self.path)

    class BundleFinder:
        @staticmethod
        def find_spec(fullname, path=None, target=None):
            if fullname != package and not fullname.startswith(package + '.'):
                return None
            expected = base.joinpath(*fullname.split('.'))
            if fullname in (package, package + '.util'):
                spec = ModuleSpec(fullname, loader=None, is_package=True)
                spec.submodule_search_locations = [str(expected)]
                return spec
            for entry in (expected.with_suffix('.py'), expected / '__init__.py'):
                if entry in files:
                    return spec_from_file_location(fullname, entry, loader=VerifiedSource(fullname, str(entry)))
            raise ImportError('Unverified metric module: ' + fullname)

    sys.meta_path.insert(0, BundleFinder)
    try:
        from depth_anything_v2 import dpt
        if Path(dpt.__file__).resolve() != base / package / 'dpt.py':
            raise ImportError('Metric model entry path mismatch')
        return dpt.DepthAnythingV2
    finally:
        sys.meta_path.remove(BundleFinder)


class MetricDepth:
    def __init__(self,source,weights,out,torch,cv2,np,calls):
        source=Path(source);weights=Path(weights);self.out=Path(out);self.out.mkdir();self.torch=torch;self.cv2=cv2;self.np=np;self.index=0
        manifest,files=verify_bundle(source,weights)
        DepthAnythingV2=load_depth_class(source,files)
        import torch.nn.functional as F
        self.F=F;self.model=DepthAnythingV2(encoder='vits',features=64,out_channels=[48,96,192,384],max_depth=80)
        self.model.load_state_dict(torch.load(weights,map_location='cpu',weights_only=True),strict=True);self.model=self.model.to('cuda:0').eval();torch.cuda.synchronize()
        self.forward=calls.wrap(self.model,'DepthAnything-forward')
        (self.out/'MODEL-LOAD.json').write_text(json.dumps(dict(weightsSHA256=WEIGHT_SHA,sourceManifestSHA256=MANIFEST_SHA,sourceRevision=manifest['githubRevision'],encoder='vits',maxDepth=80,inputSize=518,noTraining=True,noScaleCalibration=True,implicitWarmups=0)))

    def predict(self,rgb,frame,bbox):
        np=self.np;t=time.perf_counter_ns();h,w=rgb.shape[:2]
        with self.torch.inference_mode():
            tensor,shape=self.model.image2tensor(self.cv2.cvtColor(rgb,self.cv2.COLOR_RGB2BGR),518)
            tensor_sha=hashlib.sha256(tensor.detach().cpu().contiguous().numpy().tobytes()).hexdigest()
            depth=self.forward(tensor);depth=self.F.interpolate(depth[:,None],(h,w),mode='bilinear',align_corners=True)[0,0]
            raw=depth.detach().cpu().numpy().astype('<f4',copy=False);self.torch.cuda.synchronize()
        p=self.out/f'{self.index:06d}.f32';self.index+=1;p.write_bytes(raw.tobytes())
        result=dict(valid=False,zM=None,shape=[h,w],imageSHA256=frame['imageSha256'],capturedAt=frame['capturedAtSimSeconds'],bboxPixels=list(map(float,bbox)) if bbox else None,weightsSHA256=WEIGHT_SHA,map=dict(path=str(p.relative_to(self.out.parent)),sha256=file_sha(p),dtype='<f4',shape=[h,w]),inputTensorSHA256=tensor_sha,latencyMs=(time.perf_counter_ns()-t)/1e6,axis='official VKITTI camera-plane Z metres; no domain accuracy claim')
        if bbox:
            x,y,bw,bh=map(float,bbox);left=max(0,math.ceil(x+.4*bw-.5));right=min(w,math.ceil(x+.6*bw-.5));top=max(0,math.ceil(y+.4*bh-.5));bottom=min(h,math.ceil(y+.6*bh-.5));patch=raw[top:bottom,left:right];valid=patch[np.isfinite(patch)&(patch>0)]
            result.update(roi=[left,top,right,bottom],support=int(valid.size),total=int(patch.size))
            if patch.size and valid.size*2>=patch.size:result.update(valid=True,zM=float(np.median(valid)))
        with (self.out/'MAPS.jsonl').open('a') as f:f.write(json.dumps(result,allow_nan=False)+'\n')
        return result
