"""Local 1-D observability with known attitude. State [v, b_a, s, ds/dt]."""
import numpy as np


def check():
    F = np.eye(4)
    F[0,1], F[2,3] = -.005,.005
    H = np.array([[1.,0.,-1.,0.]])
    O = np.vstack([H@np.linalg.matrix_power(F,k) for k in range(20)])
    assert np.allclose(O @ np.array([[1,0,1,0],[0,1,0,-1]]).T,0.)
    # Slip assumed constant, then variable. An independent body velocity fixes both.
    ranks = [np.linalg.matrix_rank(o) for o in (O[:,:3], O,
             np.vstack([O, np.eye(4)[0]]), np.vstack([O, np.eye(4)[0], F[0]]))]
    assert ranks==[2,2,3,4]
    print('constant slip 2/3, variable slip 2/4, one velocity anchor 3/4, two 4/4')


if __name__=='__main__':
    check()
