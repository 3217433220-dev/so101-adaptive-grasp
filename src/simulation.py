from .robot_model import Robot, ROOT, mj
import xml.etree.ElementTree as ET
from functools import lru_cache


@lru_cache(maxsize=12)
def model(mass=.03,mu=1.,multi=False):
    tree=ET.parse(ROOT/'assets/robotstudio_so101/table.xml')
    world=tree.find('worldbody')
    if not multi:
        world.remove(world.find("body[@name='blue']"))
        world.remove(world.find("geom[@name='blue_zone']"))
    for body in world.findall('body'):
        body.find('geom').set('mass',str(mass))
    tree.find('include').set('file',(ROOT/'assets/robotstudio_so101/so101.xml').as_posix())
    ET.SubElement(tree.getroot(),'compiler',meshdir=(ROOT/'assets/robotstudio_so101/assets').as_posix())
    m=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
    # 指面 priority=1，高于物块。直接设置指面滑动摩擦，保留扭转与滚动摩擦。
    for i in range(m.ngeom):
        if m.geom_priority[i]==1 and m.geom_bodyid[i] in [m.body('gripper').id,m.body('moving_jaw_so101_v1').id]:
            m.geom_friction[i,0]=mu
    return m


def scene(x=.22,y=-.03,mass=.03,mu=1.,multi=False):
    r=Robot(model(mass,mu,multi))
    # 唯一的物体写操作，仅在第零帧初始化。
    r.d.joint('red_free').qpos[:2]=[x,y]
    mj.mj_forward(r.m,r.d)
    return r


