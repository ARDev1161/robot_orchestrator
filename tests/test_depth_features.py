import unittest
from types import SimpleNamespace
import numpy as np
from depth_features import decode_image,features
class Depth(unittest.TestCase):
    def test_padding_mm_and_out_of_view(self):
        a=np.full((8,20),1500,dtype='>u2');a[:,0]=0
        m=SimpleNamespace(width=16,height=8,encoding='16UC1',is_bigendian=True,step=40,data=a.tobytes())
        z=decode_image(m)
        assert z.shape==(8,16)
        self.assertEqual(features(z)[0],-1.)
        self.assertAlmostEqual(features(z)[1],.25)
    def test_bad_payload_and_infinity(self):
        a=np.full((8,16),np.inf,dtype='<f4')
        self.assertEqual(features(a),[-1.]*128)
        m=SimpleNamespace(width=16,height=8,encoding='32FC1',is_bigendian=False,step=64,data=b'')
        with self.assertRaises(ValueError):decode_image(m)
