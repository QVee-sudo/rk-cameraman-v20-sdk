"""Portable standard-library helpers: no project-root imports or implicit models."""
from pathlib import Path,PurePosixPath,PureWindowsPath
import hashlib,json,datetime,math,os
HERE=Path(__file__).resolve().parent
def now():return datetime.datetime.now(datetime.timezone.utc).isoformat()
def read(path):return json.loads(Path(path).read_text('utf-8-sig'))
def write(path,value):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
 with path.open('x',encoding='utf8') as f:json.dump(value,f,ensure_ascii=False,allow_nan=False,indent=2);f.write('\n')
def line(path,value):
 with Path(path).open('a',encoding='utf8') as f:f.write(json.dumps(value,ensure_ascii=False,allow_nan=False)+'\n')
def lines(path):return [json.loads(s) for s in Path(path).read_text('utf-8-sig').splitlines() if s.strip()]
def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for b in iter(lambda:f.read(1024**2),b''):h.update(b)
 return h.hexdigest()
def inventory(root):return {p.relative_to(root).as_posix():sha(p) for p in sorted(Path(root).rglob('*')) if p.is_file()}
def seal(root):write(Path(root)/'SEALED.json',dict(utc=now(),sha256=inventory(root)))
def check(root):
 actual=inventory(root);actual.pop('SEALED.json');assert actual==read(Path(root)/'SEALED.json')['sha256']
def environment_versions(getter=None):
 from importlib.metadata import version,PackageNotFoundError
 getter=getter or version;result={}
 for choices in [('torch',),('torchvision',),('ultralytics',),('opencv-python','opencv-python-headless'),('numpy',),('easydict',),('PyYAML',)]:
  for name in choices:
   try:result[name]=getter(name);break
   except PackageNotFoundError:continue
 return result
def box_valid(box):return isinstance(box,(list,tuple)) and len(box)==4 and all(isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x) for x in box) and box[2]>0 and box[3]>0
def safe_image(root,relative):
 if not isinstance(relative,str) or '\\' in relative or PurePosixPath(relative).is_absolute() or PureWindowsPath(relative).is_absolute() or PureWindowsPath(relative).drive or '..' in PurePosixPath(relative).parts:raise ValueError('imagePath must be a relative path without traversal')
 p=(Path(root)/relative).resolve()
 if not p.is_relative_to(Path(root).resolve()) or p.suffix.lower() not in ['.png','.jpg','.jpeg']:raise ValueError('imagePath outside public image root or invalid image suffix')
 return p
