import json
from pathlib import Path
import unittest
from sim.task_episodes import generate
class EpisodeTests(unittest.TestCase):
    def test_fixture(self):
        p=Path(__file__).parents[1]/'sim/task_episodes.jsonl'
        a=[json.loads(l) for l in p.read_text().splitlines()]
        b=json.loads(json.dumps(list(generate())))
        self.assertEqual(a,b)
        self.assertEqual(len(a),36)
        self.assertEqual(len({e['id'] for e in a}),36)
        train=[e for e in a if e['split']=='train']
        test=[e for e in a if e['split']=='test']
        for col in ('user_text','map_id'):
            self.assertFalse({e[col] for e in train}&{e[col] for e in test})
        for e in a:
            if e['blocked_edges']:
                self.assertTrue(any(o['map_id']==e['map_id'] and o['user_text']==e['user_text'] and not o['blocked_edges'] for o in a))
                self.assertNotIn('проход',e['user_text'])
            r=e['expected']['route']
            if r:
                self.assertEqual(r[0],e['robot_zone'])
                steps={frozenset(x) for x in zip(r,r[1:])}
                self.assertLessEqual(steps,{frozenset(x) for x in e['edges']})
                self.assertFalse(steps&{frozenset(x) for x in e['blocked_edges']})
            else:self.assertIsNone(e['expected']['goal'])
