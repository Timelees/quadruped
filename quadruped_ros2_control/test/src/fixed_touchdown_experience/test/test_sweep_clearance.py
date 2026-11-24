import sys
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from audit_sweep_clearance import audit, bisect


def test_continuous_enclosure_rejects_between_endpoint_checks():
    # Endpoints clear the bar laterally; the middle crosses its solid interior.
    controls=np.c_[np.linspace(0,.3,6),np.zeros(6),np.full(6,.05)]
    assert audit([dict(bernstein=controls,start=0,end=.4)],.10)['status']=='collision'
    controls[:,2]=.15
    assert audit([dict(bernstein=controls,start=0,end=.4)],.10)['status']=='safe'


def test_contact_and_unknown_are_distinct():
    controls=np.c_[np.linspace(0,.3,6),np.zeros(6),[0,.02,.15,.15,.02,0]]
    segment=dict(bernstein=controls,start=0,end=.4)
    # A loose whole-span hull is inconclusive; it must not count as safe.
    assert audit([segment],.01,max_depth=0)['status']=='unknown'
    assert audit([segment],.01)['status']=='safe'
    left,right=bisect(controls)
    np.testing.assert_allclose(left[-1],right[0])
    np.testing.assert_allclose(left[0],controls[0])
    np.testing.assert_allclose(right[-1],controls[-1])
