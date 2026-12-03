"""Check the staged collaboration snapshot against its explicit SHA256 manifest."""
import hashlib,io,json,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
manifest=json.loads((ROOT/'tools/github_snapshot_manifest.json').read_text(encoding='utf-8'))
raw=subprocess.run(['git','ls-files','--stage','-z'],cwd=ROOT,capture_output=True,check=True).stdout
entries=[]
for row in raw.split(b'\0'):
    if not row:continue
    meta,path=row.split(b'\t',1);mode,oid,stage=meta.split()
    assert mode in {b'100644',b'100755'},(mode,path)
    entries.append((path.decode('utf-8'),oid.decode()))
expected=set(manifest['files'])|{'tools/github_snapshot_manifest.json'}
assert {p for p,_ in entries}==expected,'Staged selection differs from manifest'
batch=subprocess.run(['git','cat-file','--batch'],cwd=ROOT,
    input=('\n'.join(oid for _,oid in entries)+'\n').encode(),capture_output=True,check=True).stdout
stream=io.BytesIO(batch)
for p,_ in entries:
    _,kind,size=stream.readline().split();assert kind==b'blob'
    content=stream.read(int(size));assert stream.read(1)==b'\n'
    expected_sha=manifest['files'][p]['sha256'] if p in manifest['files'] else hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
    assert hashlib.sha256(content).hexdigest()==expected_sha,p
print(json.dumps(dict(passed=True,staged_files=len(entries),checks=[
    'explicit selection matches index','all staged bytes match SHA256 manifest','no nested gitlinks'])))
