import unittest
from pathlib import Path
from cmcr_bridge import Shadow, validate, pddl_summary, replay
ROOT=Path(__file__).parents[1]
class TestBridge(unittest.TestCase):
    def test_schema_rejects_fourth_and_saturated_values(self):
        for f in ({'reserve':[0]*64},{'audio':[2]*64},{'vision':[0]*127},{'pddl':[float('nan')]*64},{'audio':[True]*64}):
            with self.assertRaises(ValueError):validate(f)
    def test_shell_port_input_and_reserved_output(self):
        b=Shadow(4,3)
        pulse=[0.]*64;pulse[0]=1.
        q=b.frame({'audio':pulse})
        self.assertEqual(q['nodes'],486)
        self.assertEqual(q['tick'],1)
        self.assertGreater(q['state_max'],0)
        self.assertEqual(set(q['port_rms']),{'audio','vision','pddl'})
        self.assertEqual(len(q['layer_rms']),3)
        for _ in range(2):q=b.frame({})
        self.assertGreater(q['layer_rms'][-1],0)
    def test_unchanged_after_invalid_frame(self):
        b=Shadow(4,3)
        with self.assertRaises(ValueError):b.frame({'audio':[0]})
        self.assertEqual(b.frame({})['tick'],1)
    def test_pddl_summary_does_not_return_goals_or_invent_them(self):
        v=pddl_summary('(define (problem b) (:objects kitchen - zone) (:init (connected kitchen hall)) (:goal (at robot hall)))')
        self.assertEqual(len(v),64)
        self.assertTrue(all(0<=x<=1 for x in v))
        with self.assertRaises(ValueError):pddl_summary('(define (problem b)')
    def test_fixture_is_replayable_and_has_no_actuation(self):
        p=ROOT/'robot_llm_orchestrator/cmcr_shadow/demo.jsonl'
        a=list(replay(p,Shadow(4,3)));b=list(replay(p,Shadow(4,3)))
        self.assertEqual(a,b)
        self.assertGreater(len(a),7)
        self.assertEqual(set(a[-1]),{'tick','nodes','port_rms','layer_rms','state_max'})
if __name__=='__main__':unittest.main()
