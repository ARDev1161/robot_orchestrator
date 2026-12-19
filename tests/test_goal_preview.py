import unittest
from goal_preview import preview

def snapshot():
    return dict(map_id='demo',revision=3,robot='robot',robot_zone='hall',
                zones=['hall','kitchen','office'],edges=[['hall','kitchen'],['hall','office'],['office','kitchen']],
                blocked_edges=[],last_seen={})
def req(kind='go',target='kitchen',rev=3):
    return dict(kind=kind,target=target,map_id='demo',revision=rev)

class GoalPreview(unittest.TestCase):
    def test_normal_detour_blocked(self):
        s=snapshot()
        r=preview(s,req()); self.assertEqual(r['route'],['hall','kitchen'])
        self.assertEqual(r['goal_preview'],'(at robot kitchen)')
        s['blocked_edges']=[['kitchen','hall']]
        self.assertEqual(preview(s,req())['route'],['hall','office','kitchen'])
        s['blocked_edges'].append(['office','kitchen'])
        self.assertEqual(preview(s,req())['decision'],'blocked')
        self.assertIsNone(preview(s,req())['goal_preview'])
    def test_reject_stale_or_invalid(self):
        for r in (req(rev=2),req(rev=True),req(target='missing'),req(target='kitchen) (found robot mug')):
            p=preview(snapshot(),r);self.assertIsNone(p['goal_preview'])
        s=snapshot();s['edges'].append(['hall','no_room'])
        self.assertEqual(preview(s,req())['decision'],'invalid_map')
    def test_last_seen_does_not_mean_found(self):
        s=snapshot()
        self.assertEqual(preview(s,req('find','mug'))['decision'],'ask_where_to_search')
        s['last_seen']['mug']=dict(zone='kitchen',age_s=300)
        p=preview(s,req('find','mug'))
        self.assertEqual(p['goal_preview'],'(at robot kitchen)')
        self.assertEqual(p['confirmation'],'requires_new_observation')
        s['last_seen']['mug']['age_s']=301
        self.assertIsNone(preview(s,req('find','mug'))['goal_preview'])

    def test_dataset_routes_and_decisions(self):
        import json
        from pathlib import Path
        from goal_preview import episode_preview
        rows=[json.loads(line) for line in (Path(__file__).parents[1]/'sim/task_episodes.jsonl').read_text().splitlines()]
        for e in rows:
            r=episode_preview(e);want=e['expected']
            self.assertEqual(r['route'],want['route'],e['id'])
            self.assertEqual(r['decision'],'preview' if want['decision']=='propose_goal' else want['decision'])
            if want['goal'] and e['task']=='go':
                self.assertEqual(r['goal_preview'],want['goal'])
            if want['goal'] and e['task']=='find':
                self.assertEqual(r['goal_preview'],'(at robot kitchen)')
                self.assertEqual(r['confirmation'],'requires_new_observation')
