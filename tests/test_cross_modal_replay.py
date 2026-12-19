import unittest
import numpy as np
from cross_modal_replay import PORTS,groups,output_with_veto
class CrossModal(unittest.TestCase):
    def test_each_port_matters_without_leaking_others(self):
        full=list(groups([1]))
        for i,port in enumerate(PORTS):
            omit=list(groups([1],port))
            for k in range(8):
                a,y=full[k];b,z=omit[k]
                self.assertLessEqual(float(np.abs(a).max()),1.)
                self.assertEqual(y,z)
                self.assertTrue(np.array_equal(np.delete(a,i,axis=1),np.delete(b,i,axis=1)))
                self.assertTrue(np.all(b[:,i]==0))
            self.assertTrue(any(np.array_equal(a,b) and x!=y for a,x in omit for b,y in omit))
    def test_veto_does_not_clear_intention_and_handles_unknown(self):
        for hot,stop in ((True,True),(None,True),(False,False)):
            v=output_with_veto('switch_off',True,hot)
            self.assertEqual(v,{'intention':'switch_off','inhibited':stop})
