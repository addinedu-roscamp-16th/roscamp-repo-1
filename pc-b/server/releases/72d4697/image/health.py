import json,sys,urllib.request

def get(url):
    with urllib.request.urlopen('http://'+url,timeout=2) as r:
        return json.load(r)

if sys.argv[1]=='sim':
    state=get('127.0.0.1:8080/api/state')
    assert len(state['rest']['tables'])==6 and len(state['fms']['robots'])>=3
    assert state['world']
else:
    assert 'devices' in get('127.0.0.1:8181/status')
