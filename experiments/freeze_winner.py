"""Select once from the development ledger, without further rollouts."""
from study import *
import shutil
a=rows()
meta=json.loads(read('progress.json'))
assert len(a)==500 and meta['end']-meta['start']<3600
b=min(a,key=quality)
assert b['i']==meta['best'] and b['ok']
src=E/f"{b['i']:03}"/'policy.py'
dst=E.parent/'freeze'/'nominal'/'policy.py'
assert digest(src)==json.loads((src.parent/'run.json').read_text())['policy_sha256']
dst.parent.mkdir(parents=True,exist_ok=False)
shutil.copyfile(src,dst)
manifest=dict(source=str(src.relative_to(E.parent)),bytes=dst.stat().st_size,sha256=digest(dst),
              path=str(dst.relative_to(E.parent)),frozen=time.time(),score=quality(b))
write(dst.parents[1]/'manifest.json',manifest)
progress(phase=f"搜尋結束 · 已凍結 V{b['i']:03}，檢查完整軌跡")
print(manifest)
