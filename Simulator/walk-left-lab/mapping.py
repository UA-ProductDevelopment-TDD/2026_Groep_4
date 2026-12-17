import os
import json, urllib.request
s = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..') + r'\user-data\studio-session.json', encoding='utf-8'))
print([k for k in s])
def find(o, path=''):
    if isinstance(o, dict):
        for k, v in o.items():
            if k == 'mapping':
                print(path + '/mapping', json.dumps(v)[:1500])
            else:
                find(v, path + '/' + k)
    elif isinstance(o, list):
        for i, v in enumerate(o[:50]):
            find(v, f'{path}[{i}]')
find(s)
for u in ('http://127.0.0.1:8775/api/crab/config', 'http://127.0.0.1:8775/api/model'):
    try:
        d = json.load(urllib.request.urlopen(u))
        print(u, json.dumps(d.get('mapping', d))[:1500])
    except Exception as e:
        print(u, e)
