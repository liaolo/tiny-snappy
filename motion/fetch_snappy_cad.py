"""Fetch the CAD files that a plain clone of Snappy leaves as Git LFS pointers, checking each one against its sha256.

    .venv/bin/python motion/fetch_snappy_cad.py .work/snappy
"""
import json,re,subprocess,sys,hashlib,urllib.request
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
root=Path(sys.argv[1]).resolve(); need=[]
for d in ("robots/crab-hd1910-hang","parts"):
    for p in (root/d).rglob("*"):
        if p.is_file() and p.stat().st_size<400:
            b=p.read_bytes()
            if b.startswith(b"version https://git-lfs"):
                need.append((p,re.search(rb"sha256:(\w+)",b)[1].decode(),int(re.search(rb"size (\d+)",b)[1])))
body={"operation":"download","transfers":["basic"],"objects":[{"oid":o,"size":s} for o,s in {(o,s) for _,o,s in need}]}
r=urllib.request.Request("https://github.com/visnia-ai/snappy-and-harambot.git/info/lfs/objects/batch",json.dumps(body).encode(),{"Accept":"application/vnd.git-lfs+json","Content-Type":"application/vnd.git-lfs+json"})
objs={o["oid"]:o for o in json.load(urllib.request.urlopen(r))["objects"]}
def get(t):
    p,o,s=t; a=objs[o].get("actions")
    if not a: return p.name,"no action",objs[o].get("error")
    d=a["download"]; b=urllib.request.urlopen(urllib.request.Request(d["href"],headers=d.get("header",{}))).read()
    assert hashlib.sha256(b).hexdigest()==o; p.write_bytes(b); return p.name,"ok",s
for x in ThreadPoolExecutor(6).map(get,need): print(*x)
