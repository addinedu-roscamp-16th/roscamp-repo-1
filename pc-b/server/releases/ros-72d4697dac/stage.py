from pathlib import Path
import difflib, hashlib, json
root=Path('image/install/lib/python3.12/site-packages')
patches=[]
manifest={}
for pkg in sorted(Path('frybot').glob('frybot_*')):
    for src in sorted((pkg/pkg.name).rglob('*.py')):
        rel=src.relative_to(pkg)
        dst=root/rel
        a=src.read_text()
        b=a
        if rel.as_posix() in ('frybot_control/central_control_node.py','frybot_sim/ai_server.py','frybot_web/httpd.py'):
            assert a.count("('0.0.0.0', ")==1
            b=a.replace("('0.0.0.0', ", "('127.0.0.1', ")
            if rel.name=='httpd.py':
                line="    srv = ThreadingHTTPServer(('127.0.0.1', port), H)"
                assert line in b
                b=b.replace(line,"""    if port == 8080 and os.environ.get('FRYBOT_BRIDGE'):
        bridge = ThreadingHTTPServer((os.environ['FRYBOT_BRIDGE'], port), H)
        threading.Thread(target=bridge.serve_forever, daemon=True).start()
"""+line)
            patches.extend(difflib.unified_diff(a.splitlines(True),b.splitlines(True),str(rel),str(rel)))
        assert dst.is_file() and dst.read_text() in (a,b),rel
        if a!=b:
            dst.write_text(b)
            for cached in (dst.parent/'__pycache__').glob(dst.stem+'.*.pyc'):
                cached.unlink()
        manifest[str(rel)]=hashlib.sha256(dst.read_bytes()).hexdigest()
Path('network.patch').write_text(''.join(patches))
Path('image/manifest.json').write_text(json.dumps(manifest,indent=2))
print(len(manifest),'modules')
