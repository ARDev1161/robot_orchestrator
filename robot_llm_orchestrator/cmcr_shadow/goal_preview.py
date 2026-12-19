"""Validate high-level proposals against a supplied navigation snapshot; no ROS I/O."""
import argparse
from collections import deque
import json
from pathlib import Path
import re

SYMBOL=re.compile(r'[a-z][a-z0-9_-]{0,63}\Z')
MAX_NODES,MAX_EDGES=4096,32768


def sym(x):
    return isinstance(x,str) and SYMBOL.fullmatch(x) is not None


def lanes(rows,zones):
    if type(rows) is not list or len(rows)>MAX_EDGES:
        raise ValueError('invalid edges')
    out=set()
    for row in rows:
        if (type(row) not in (list,tuple) or len(row)!=2 or
                not all(sym(v) and v in zones for v in row) or row[0]==row[1]):
            raise ValueError('invalid endpoints')
        out.add(frozenset(row))
    return out


def route(edges,zones,start,target):
    adj={z:[] for z in zones}
    for e in edges:
        a,b=e;adj[a].append(b);adj[b].append(a)
    parents={start:None};queue=deque([start])
    while queue:
        u=queue.popleft()
        if u==target:
            path=[]
            while u is not None:
                path.append(u);u=parents[u]
            return path[::-1]
        for v in sorted(adj[u]):
            if v not in parents:parents[v]=u;queue.append(v)
    return None


def preview(snapshot,request):
    def result(decision,**kw):
        return dict(decision=decision,goal_preview=None,route=None,**kw)
    if not isinstance(snapshot,dict) or not isinstance(request,dict):
        return result('invalid_input')
    mid,rev=snapshot.get('map_id'),snapshot.get('revision')
    robot,start=snapshot.get('robot'),snapshot.get('robot_zone')
    raw=snapshot.get('zones')
    if (not all(sym(x) for x in (mid,robot,start)) or type(rev) is not int or rev<0 or
          type(raw) is not list or not 0<len(raw)<=MAX_NODES or not all(sym(x) for x in raw)):
        return result('invalid_map')
    zones=set(raw)
    if start not in zones or len(zones)!=len(raw):
        return result('invalid_map')
    try:
        edges=lanes(snapshot.get('edges'),zones)
        blocked=lanes(snapshot.get('blocked_edges'),zones)
        if not blocked<=edges:return result('invalid_map')
    except ValueError:
        return result('invalid_map')
    if request.get('map_id')!=mid or type(request.get('revision')) is not int or request['revision']!=rev:
        return result('stale_map')
    kind,target=request.get('kind'),request.get('target')
    if kind not in ('go','find') or not sym(target):
        return result('invalid_request')
    if kind=='find':
        last=snapshot.get('last_seen',{})
        seen=last.get(target) if isinstance(last,dict) else None
        age=seen.get('age_s') if isinstance(seen,dict) else None
        if (type(age) not in (int,float) or not 0<=age<=300 or
                not sym(seen.get('zone')) or seen['zone'] not in zones):
            return result('ask_where_to_search')
        dest=seen['zone']
    else:
        dest=target
        if dest not in zones:return result('unknown_zone')
    path=route(edges-blocked,zones,start,dest)
    if path is None:return result('blocked',map_id=mid,revision=rev)
    return dict(decision='preview',route=path,goal_preview=f'(at {robot} {dest})',
                map_id=mid,revision=rev,
                confirmation='requires_new_observation' if kind=='find' else 'none')


def episode_preview(e):
    obs=e.get('object_last_seen')
    snapshot=dict(map_id=e['map_id'],revision=1,robot='robot',robot_zone=e['robot_zone'],
                  zones=e['zones'],edges=e['edges'],blocked_edges=e['blocked_edges'],
                  last_seen={'mug':dict(zone=obs['zone'],age_s=obs['recency_s'])} if obs else {})
    intent=dict(kind=e['task'],target='mug' if e['task']=='find' else 'kitchen',
                map_id=e['map_id'],revision=1)
    return preview(snapshot,intent)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('episodes',type=Path);a=p.parse_args()
    with a.episodes.open(encoding='utf8') as stream:
        for line in stream:
            if line.strip():
                e=json.loads(line);print(json.dumps(dict(id=e['id'],**episode_preview(e))))
if __name__=='__main__':main()
