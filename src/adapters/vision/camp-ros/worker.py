"""Own provider globals until they are released while Python/CUDA are alive.

The provider's model code, arguments, protocol and counters are unchanged. No
prewarming, forced successful exit, persistent task service or extra forward.
"""
from pathlib import Path
import faulthandler,gc,json,runpy,sys,threading,time


def run_provider(entry,arguments):
    out=Path(arguments[arguments.index('--out')+1]);namespace=None;started=time.monotonic();success=False
    sys.argv=[str(entry),*arguments]
    try:
        namespace=runpy.run_path(str(entry),run_name='__main__')
        # Calls keeps bound methods and torch objects. Release these references
        # before interpreter-global teardown, not during partially cleared imports.
        state=namespace.get('_STATE',{})
        state.pop('calls',None);namespace.clear();gc.collect()
        torch=sys.modules.get('torch')
        if torch is not None and torch.cuda.is_initialized():
            torch.cuda.synchronize();torch.cuda.empty_cache()
        success=True
    finally:
        if out.exists():
            (out/'WORKER-EXIT.json').write_text(json.dumps(dict(providerReturned=success,referenceCleanupCompleted=success,forcedExit=False,seconds=time.monotonic()-started,livePythonThreads=[dict(name=t.name,daemon=t.daemon) for t in threading.enumerate()]),indent=2))
        # This receipt is not a process-exit proof. Retain an actual stack if
        # interpreter/native-library teardown outlasts normal cleanup.
        if success:faulthandler.dump_traceback_later(10,repeat=True)


if __name__=='__main__':run_provider(Path(__file__).with_name('provider.py'),sys.argv[1:])
