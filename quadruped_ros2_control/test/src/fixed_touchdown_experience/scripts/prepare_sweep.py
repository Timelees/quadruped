#!/usr/bin/env python3
# 文件功能：从源世界生成扩展扫描的八高度场景副本及旧版先导路线，并记录各障碍的真实顶面高度。
# 输入输出：输入 --world 与 --output；输出 pilot.sdf、scene.json 等准备结果，不修改源世界。
"""Freeze the eight-height scene without changing the user's source SDF."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


# 函数功能：解析源世界中的八档障碍，校正副本底面高度，保存 eight_heights.sdf、pilot.sdf 和 scene.json。
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--world',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    tree=ET.parse(a.world);records=[]
    for cm in range(2,17,2):
        model=tree.getroot().find(f".//model[@name='thin_obstacle_{cm}cm']")
        if model is None:raise ValueError(f'Missing {cm} cm bar')
        size=list(map(float,model.find('.//collision/geometry/box/size').text.split()))
        pose=list(map(float,model.find('pose').text.split()))
        assert abs(size[2]-cm/100)<1e-9 and len(pose)==6 and pose[3:]==[0,0,0]
        records.append(dict(name=model.get('name'),source_pose=pose.copy(),size=size,
                            source_bottom=pose[2]-size[2]/2,source_top=pose[2]+size[2]/2))
        pose[2]=size[2]/2;model.find('pose').text=' '.join(map(str,pose))
        records[-1]['experiment_pose']=pose;records[-1]['experiment_top']=size[2]
    corrected=a.output/'eight_heights.sdf';tree.write(corrected,encoding='unicode')
    # The existing single-route collector uses this first bar for its manifest;
    # The pilot retains only the 2–12 cm bars. The separate full scene is archived.
    tree.getroot().find(".//model[@name='thin_obstacle_2cm']").set('name','thin_obstacle')
    scene=tree.getroot().find('world')
    for cm in (14,16):scene.remove(scene.find(f"model[@name='thin_obstacle_{cm}cm']"))
    tree.write(a.output/'pilot.sdf',encoding='unicode')
    (a.output/'scene.json').write_text(json.dumps(dict(source=str(a.world.resolve()),
        source_sha256=hashlib.sha256(a.world.read_bytes()).hexdigest(),obstacles=records,
        corrected_sha256=hashlib.sha256(corrected.read_bytes()).hexdigest()),indent=2)+'\n')
    print(a.output)

if __name__=='__main__':main()
