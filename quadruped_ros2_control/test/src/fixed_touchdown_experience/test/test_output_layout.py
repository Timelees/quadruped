# 文件功能：核对统一输出入口的依赖清单与输入保护，避免精简后丢失绘图必需的几何文件。
# 输入输出：使用当前精简数据验证清单完整性；不采集仿真、不构建、不修改原始实验数据。
from pathlib import Path
import sys

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from run_suite import plot_inputs


# 函数功能：验证精简后的真实记录仍满足绘图清单，包含球体真实净空计算所需的世界几何。
def test_current_plot_inputs_are_complete_and_have_no_logs():
    source=ROOT/'data/current_20261127'
    if not source.exists():
        pytest.skip('本地未提供该批实验数据')
    paths=plot_inputs(source)
    assert len(paths)==len(set(paths))
    assert all(path.is_file() and path.suffix not in ('.log','.pdf') for path in paths)
    assert sum(path.suffix=='.sdf' for path in paths)==3
    assert not any('aborted' in path.parts for path in paths)


# 函数功能：验证缺少任一高度的原始运行时明确失败，不将缺测包装成空图或零成功率。
def test_missing_inputs_are_reported_without_creating_results(tmp_path):
    with pytest.raises(FileNotFoundError,match='触地运行数据'):
        plot_inputs(tmp_path)
    assert not list(tmp_path.iterdir())
