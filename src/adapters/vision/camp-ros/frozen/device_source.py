"""Load three hash-bound author modules with ONLY explicit device-token changes."""
from pathlib import Path
import sys,types,importlib,importlib.machinery
from common import sha
PATCHES={
 'lib.models.stark.head':('lib/models/stark/head.py',[(".to('cpu')",".to(_VIS_DEVICE)",8)]),
 'lib.test.tracker.stark_utils':('lib/test/tracker/stark_utils.py',[(".to('cpu')",".to(_VIS_DEVICE)",8)]),
 'lib.test.tracker.stark_st':('lib/test/tracker/stark_st.py',[("network.to('cpu')","network.to(_VIS_DEVICE)",1),("torch.load(self.params.checkpoint, map_location='cpu')","torch.load(self.params.checkpoint, map_location='cpu', weights_only=False)",1)])}
def patched(module,root,device,pins):
 rel,changes=PATCHES[module];p=Path(root)/rel;assert sha(p)==pins[rel];source=p.read_text('utf8');diff=[]
 for old,new,count in changes:
  assert source.count(old)==count,(module,old,source.count(old));source=source.replace(old,new);diff.append(dict(old=old,new=new,count=count))
 spec=importlib.machinery.ModuleSpec(module,loader=None,origin=str(p));value=types.ModuleType(module);value.__file__=str(p);value.__spec__=spec;value.__package__=module.rsplit('.',1)[0];value.__dict__['_VIS_DEVICE']=device;sys.modules[module]=value;exec(compile(source,str(p),'exec'),value.__dict__);parent,child=module.rsplit('.',1);setattr(sys.modules[parent],child,value);return diff
def load(root,device,pins):
 root=Path(root);sys.path.insert(0,str(root));importlib.import_module('lib')
 for name in ['lib.train','lib.train.admin','lib.train.data']:
  pkg=types.ModuleType(name);pkg.__path__=[str(root/name.replace('.','/'))];pkg.__package__=name;pkg.__spec__=importlib.machinery.ModuleSpec(name,loader=None,is_package=True);sys.modules[name]=pkg;parent,child=name.rsplit('.',1);setattr(sys.modules[parent],child,pkg)
 importlib.import_module('lib.models');name='lib.models.stark';pkg=types.ModuleType(name);pkg.__path__=[str(root/'lib/models/stark')];pkg.__package__=name;pkg.__spec__=importlib.machinery.ModuleSpec(name,loader=None,is_package=True);sys.modules[name]=pkg;sys.modules['lib.models'].stark=pkg
 differences={};differences['lib.models.stark.head']=patched('lib.models.stark.head',root,device,pins);pkg.build_starkst=importlib.import_module('lib.models.stark.stark_st').build_starkst;importlib.import_module('lib.test.tracker');differences['lib.test.tracker.stark_utils']=patched('lib.test.tracker.stark_utils',root,device,pins);differences['lib.test.tracker.stark_st']=patched('lib.test.tracker.stark_st',root,device,pins);return sys.modules['lib.test.tracker.stark_st'].STARK_ST,differences
