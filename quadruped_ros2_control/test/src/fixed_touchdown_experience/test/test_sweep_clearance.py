# 文件功能：连续包络碰撞审计回归测试，区分端点漏检、地面接触和未决区间。
# 输入输出：使用受控样例或既有记录核对协议；这些测试不启动 Gazebo，也不提供新的整机成功率。
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from audit_sweep_clearance import audit, bisect


# 函数功能：验证端点安全但中段穿障的曲线被判碰撞，整体抬高后可被证明安全。
def test_continuous_enclosure_rejects_between_endpoint_checks():
    # Endpoints clear the bar laterally; the middle crosses its solid interior.
    controls=np.c_[np.linspace(0,.3,6),np.zeros(6),np.full(6,.05)]
    assert audit([dict(bernstein=controls,start=0,end=.4)],.10)['status']=='collision'
    controls[:,2]=.15
    assert audit([dict(bernstein=controls,start=0,end=.4)],.10)['status']=='safe'


# 函数功能：验证细分深度不足返回 unknown，允许端点接地，并核对二分后的端点连续性。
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
