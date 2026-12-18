"""Numerical identities used by the 200 Hz estimator updates."""
import unittest
import numpy as np


class FilterMath(unittest.TestCase):
    def test_active_rows_and_whitening(self):
        rng=np.random.default_rng(40)
        for n in (18,34):
            a=rng.normal(size=(n,n))
            p=a@a.T+.05*np.eye(n)
            for mask in range(16):
                h=rng.normal(size=(28,n))
                y=rng.normal(size=28)
                r=np.eye(28)*.01
                for leg in range(4):
                    for start in (3*leg,12+3*leg):
                        if n==34:
                            b=rng.normal(size=(3,3))
                            r[start:start+3,start:start+3]+=b@b.T
                        if not mask & (1<<leg):
                            h[start:start+3]=0
                            h[24+leg]=0
                k=np.linalg.solve(h@p@h.T+r,h@p).T
                m=np.eye(n)-k@h
                expected=m@p@m.T+k@r@k.T
                active=np.any(h,axis=1)
                c=h[active]
                l=np.linalg.cholesky(c@p@c.T+r[active][:,active])
                q=np.linalg.solve(l,c@p)
                np.testing.assert_allclose(q.T@np.linalg.solve(l,y[active]),k@y,atol=1e-9)
                np.testing.assert_allclose(p-q.T@q,expected,atol=1e-9)
                self.assertGreater(np.linalg.eigvalsh(p-q.T@q).min(),0)

    def test_sparse_process_and_attitude_reset(self):
        rng=np.random.default_rng(41)
        b=rng.normal(size=(34,28))
        b[np.abs(b)<1.5]=0
        q=rng.random(28)
        p=np.zeros((34,34))
        for i,j in zip(*np.nonzero(b)):
            p[:,i]+=q[j]*b[i,j]*b[:,j]
        np.testing.assert_allclose(p,b@np.diag(q)@b.T,atol=1e-12)
        g=np.eye(34)
        g[6:9,6:9]+=rng.normal(size=(3,3))*.01
        expected=g@p@g.T
        p[6:9]=g[6:9,6:9]@p[6:9]
        p[:,6:9]=p[:,6:9]@g[6:9,6:9].T
        np.testing.assert_allclose(p,expected,atol=1e-12)

    def test_bounded_midpoint(self):
        rng=np.random.default_rng(42)
        dt=.005
        r=.5*dt
        def correction(v):
            return .5*r*v/np.sqrt(r*r+v@v)
        for magnitude in (0.,1e-5,.002,.05,1.):
            v=rng.normal(size=3)*magnitude
            d=r*r+v@v
            gain=.5*r/np.sqrt(d)*(np.eye(3)-np.outer(v,v)/d)
            eps=1e-8
            numeric=np.column_stack([(correction(v+e)-correction(v-e))/(2*eps)
                                     for e in eps*np.eye(3)])
            np.testing.assert_allclose(gain,numeric,atol=1e-9)
            self.assertLess(np.linalg.norm(correction(v)),.5*r)
            # Compare the split process noise transform with the dense map.
            a=rng.normal(size=(34,34))
            q=a@a.T
            m=np.eye(34)
            m[:3,3:6]-=.5*dt*gain
            m[3:6,3:6]-=gain
            dw=rng.normal(size=3)*magnitude
            wr=2.*dt
            wn=wr**2+dw@dw
            wg=.5*wr/np.sqrt(wn)*(np.eye(3)-np.outer(dw,dw)/wn)
            rate=np.eye(3)-wg
            m[-3:,-3:]=rate
            expected=m@q@m.T
            left=gain@q[3:6]
            q[:3]-=.5*dt*left
            q[3:6]-=left
            q[-3:]=rate@q[-3:]
            right=q[:,3:6]@gain.T
            q[:,:3]-=.5*dt*right
            q[:,3:6]-=right
            q[:,-3:]=q[:,-3:]@rate.T
            np.testing.assert_allclose(q,expected,atol=1e-12)

    def test_imu_sample_alignment(self):
        dt,period=.005,.001
        def align(rate,observed):
            missing=(dt-period)*rate-observed
            tick=period*np.linalg.norm(rate)
            if tick>.00015 and np.linalg.norm(missing)<.16*tick:
                return observed+period*rate
            return observed
        w=np.array([.6,-.2,.4])
        np.testing.assert_allclose(align(w,dt*w),dt*w)
        np.testing.assert_allclose(align(w,(dt-period)*w),dt*w)
        for v,angle in [(w,np.zeros(3)),(.01*w,.01*w*(dt-period)),(w,-dt*w)]:
            np.testing.assert_array_equal(align(v,angle),angle)

    def test_rate_hold_uncertainty(self):
        # A constant acceleration ramp has a half-step integrated angle defect.
        dt=.005
        w0=np.array([.3,-.1,.9])
        w1=np.array([1.2,.1,.4])
        d=.5*dt*(w1-w0)
        np.testing.assert_allclose(dt*w0+d,.5*dt*(w0+w1))
        p=np.eye(3)*1e-6+np.outer(d,d)
        self.assertLess(d@np.linalg.solve(p,d),1.)
