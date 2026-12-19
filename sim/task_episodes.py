"""Starter labeled episodes for map → intention, not learned actuator commands."""
import json
from collections import deque

MAPS = (
    ('flat_a', [('hall','kitchen'),('hall','office'),('office','kitchen'),('hall','store')]),
    ('flat_b', [('hall','kitchen'),('hall','store'),('store','office'),('office','kitchen')]),
    ('holdout_c',[('store','kitchen'),('hall','store'),('hall','office'),('office','kitchen')]),
)

def route(edges,start,end,closed):
    links={frozenset(x) for x in edges} - {frozenset(x) for x in closed}
    seen={start}; q=deque([[start]])
    while q:
        p=q.popleft()
        if p[-1]==end:return p
        for nxt in sorted({n for e in links if p[-1] in e for n in e if n!=p[-1]}-seen):
            seen.add(nxt);q.append(p+[nxt])
    return None

def generate():
    for map_i,(map_id,edges) in enumerate(MAPS):
        holdout=map_i==2
        phrases=(
          (('Съезди в кухню','Переместись в кухню') if holdout else ('Поезжай на кухню','Езжай на кухню')),
          (('Отыщи кружку','Проверь, где кружка') if holdout else ('Найди кружку','Посмотри, где кружка')),
        )
        for k in range(4):
            start=('hall','office','store','hall')[k]
            for mode in range(3):
                blocked=([e for e in edges if 'kitchen' in e] if k in (2,3) else
                         [next(e for e in edges if 'kitchen' in e)]) if mode==2 else []
                seen=({'class':'mug','zone':'kitchen','recency_s':20+55*k,'visible_now':False} if mode==1 and k!=3 else None)
                target='kitchen' if mode!=1 or seen else None
                path=route(edges,start,target,blocked) if target else None
                if mode==1 and not seen:
                    expected={'decision':'ask_where_to_search','goal':None,'route':None}
                elif path is None:
                    expected={'decision':'blocked','goal':None,'route':None}
                else:
                    expected={'decision':'propose_goal','goal':'(found robot mug)' if mode==1 else '(at robot kitchen)',
                              'route':path}
                yield dict(id=f'{map_id}_{mode}_{k}',split='test' if holdout else 'train',
                           user_text=phrases[1 if mode==1 else 0][k%2],task='find' if mode==1 else 'go',
                           scene_condition='blocked_initial_passage' if mode==2 else 'normal',
                           map_id=map_id,zones=['hall','office','store','kitchen'],edges=edges,
                           blocked_edges=blocked,robot_zone=start,object_last_seen=seen,
                           expected=expected,result_source='symbolic_fixture_not_robot_run')

if __name__=='__main__':
    for e in generate():print(json.dumps(e,ensure_ascii=False,separators=(',',':')))
