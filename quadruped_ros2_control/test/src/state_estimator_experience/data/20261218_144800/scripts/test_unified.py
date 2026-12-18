"""Check pairing and the 34-state ablation's covariance identities."""
import unittest
import numpy as np
from unified_eval import validate_packet


class TestComparison(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(5)*.005
        self.packet = np.zeros((5,133))
        self.packet[:,0] = 36
        self.packet[:,1] = 9
        self.packet[:,19::10] = 1
        self.packet[:,20::10] = 9
        self.packet[:,101::10] = 1
        self.packet[:,32::20] = .01

    def test_valid_packet(self):
        self.assertEqual(validate_packet(self.t,self.packet).shape,(5,12,10))

    def test_unpaired(self):
        for column in [0,19,20,22,101]:
            with self.subTest(column=column), self.assertRaises(ValueError):
                p=self.packet.copy()
                p[2,column]+=1
                validate_packet(self.t,p)
        with self.assertRaises(ValueError):
            validate_packet(self.t*2,self.packet)

    def test_gls(self):
        rng=np.random.default_rng(36)
        A=rng.normal(size=(40,40))
        joint=A@A.T+np.eye(40)
        select=np.eye(34)[[3,4,5,31,32,33]]
        H=np.column_stack([-select,np.eye(6)])
        M=np.vstack([np.eye(34),select])
        delta=rng.normal(size=6)
        rhs=np.r_[np.zeros(34),delta]
        W=np.linalg.solve(joint,M)
        ref=np.linalg.inv(M.T@W)
        C=joint[:34]@H.T
        K=C@np.linalg.inv(H@joint@H.T)
        np.testing.assert_allclose(joint[:34,:34]-K@C.T,ref,atol=1e-10)
        np.testing.assert_allclose(-K@delta,ref@W.T@rhs,atol=1e-10)

    def test_mean_preserves_cross_terms(self):
        rng=np.random.default_rng(36)
        A=rng.normal(size=(40,34))
        Q=rng.normal(size=(34,34))
        Q=Q@Q.T
        R=np.diag([1.]*3+[16.]*3)*.005
        rows=[3,4,5,31,32,33]
        # Independent joint prediction with one shared prior. The mean of
        # the two velocities also drives trapezoidal position integration.
        dt=.005
        D=np.eye(34)[rows]
        gain=.5*D.T
        gain[:3,:3]=.25*dt*np.eye(3)
        M=np.eye(34)-gain@D
        L=np.column_stack([M,gain])
        joint=A@A.T
        joint[:34,:34]+=Q
        joint[34:,34:]+=R
        reduced=M@A[:34]+gain@A[34:]
        noise=M@Q@M.T+gain@R@gain.T
        np.testing.assert_allclose(reduced@reduced.T+noise,L@joint@L.T,atol=1e-10)
        delta=rng.normal(size=6)
        spread=gain@delta
        np.testing.assert_allclose(spread[:3],.5*dt*spread[3:6])
        np.testing.assert_allclose(spread[rows],delta/2)
        self.assertGreater(np.linalg.eigvalsh(noise+np.outer(spread,spread)).min(),0)


if __name__=='__main__':
    unittest.main()
