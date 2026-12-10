"""Camp-V2 static visual meshes, conservative collision proxies, existing V20 robot."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


CAMP_ROUTE = ((0.,-1.2,-4.2),(2.,-1.2,-4.2),(6.,-.5,-4.2),
              (10.,.2,-4.2),(14.,.7,-3.8),(18.,1.1,-3.6),(24.,1.1,-3.6))


def make_camp_world(sdk_root, camp_assets, destination):
    sdk_root=Path(sdk_root).resolve()
    camp_assets=Path(camp_assets).resolve()
    source=sdk_root/'src/rk_cameraman_sim/assets/worlds/follow_room.xml'
    tree=ET.parse(source)
    root=tree.getroot()
    root.set('model','v20_camp_v2_integration')
    for mesh in root.findall('asset/mesh'):
        mesh.set('file',str((source.parent/mesh.get('file')).resolve()))
    body=root.find('worldbody')
    for child in list(body):
        if child.tag=='light' or child.get('name') in ('ground','base_link','follow_person'):
            continue
        body.remove(child)
    robot=body.find("body[@name='base_link']")
    # Start clear of the corrected table and bush collision envelopes.
    robot.set('pos','-7.7 -4.2 0.291406668145')
    ground=body.find("geom[@name='ground']")
    ground.set('size','14 12 .05')
    material=root.find("asset/material[@name='floor']")
    if material is not None:
        material.attrib.pop('texture',None)
        material.set('rgba','.16 .36 .085 1')
    ET.SubElement(body,'geom',name='camp_trail',type='box',pos='0 -.6 .001',
                  size='10 .75 .003',rgba='.58 .41 .2 1',contype='0',conaffinity='0',group='5')
    catalog=json.loads((camp_assets/'CATALOG.json').read_text())
    asset=root.find('asset')
    for item in catalog['objects']:
        name=item['name']
        ET.SubElement(asset,'mesh',name=name,file=str(camp_assets/item['file']),inertia='shell')
        ET.SubElement(body,'geom',name=name+'_visual',type='mesh',mesh=name,
                      contype='0',conaffinity='0',group='5',rgba=' '.join(map(str,item['color']+[1.])))
        low,high=item['bounds']
        center=[(a+b)/2 for a,b in zip(low,high)]
        half=[max(.015,(b-a)/2) for a,b in zip(low,high)]
        ET.SubElement(body,'geom',name=name+'_collision',type='box',
                      pos=' '.join(map(str,center)),size=' '.join(map(str,half)),
                      rgba='0 0 0 0',group='5')
    # Fixed external camera is an evaluation view; it is never an algorithm input.
    eye=(-7.,-10.,9.)
    target=(0.,0.,0.)
    forward=[b-a for a,b in zip(eye,target)]
    norm=math.sqrt(sum(x*x for x in forward))
    forward=[x/norm for x in forward]
    right=[forward[1],-forward[0],0.]
    norm=math.hypot(*right[:2])
    right=[x/norm for x in right]
    up=[right[1]*forward[2],-right[0]*forward[2],right[0]*forward[1]-right[1]*forward[0]]
    ET.SubElement(body,'camera',name='camp_overview',pos=' '.join(map(str,eye)),
                  xyaxes=' '.join(map(str,right+up)),fovy='55')
    visual=root.find('visual')
    if visual is None:
        visual=ET.SubElement(root,'visual')
    global_=visual.find('global')
    if global_ is None:
        global_=ET.SubElement(visual,'global')
    global_.set('offwidth','640')
    global_.set('offheight','480')
    destination=Path(destination)
    destination.parent.mkdir(parents=True,exist_ok=True)
    tree.write(destination,encoding='utf8',xml_declaration=True)
    return destination


def camp_simulation(world, *, speed_limit=None, render_near_m=None, render_far_m=None):
    from rk_cameraman_sim import Simulation
    sim=Simulation(world=str(world),command_timeout_s=.15)
    sim._person.route=CAMP_ROUTE
    if speed_limit is not None:
        if not math.isfinite(speed_limit) or not 0 < speed_limit <= 2.3:
            sim.close();raise ValueError('Declared simulation speed must be in (0, 2.3] m/s')
        sim._drive['speed_limit']=speed_limit
    near=render_near_m if render_near_m is not None else sim._backend.model.vis.map.znear*sim._backend.model.stat.extent
    far=render_far_m if render_far_m is not None else sim._backend.model.vis.map.zfar*sim._backend.model.stat.extent
    if not math.isfinite(near) or not math.isfinite(far) or not 0 < near < far:
        sim.close();raise ValueError('Finite ordered rendering clipping planes required')
    if render_near_m is not None:sim._backend.model.vis.map.znear=near/sim._backend.model.stat.extent
    if render_far_m is not None:sim._backend.model.vis.map.zfar=far/sim._backend.model.stat.extent
    sim.reset()
    return sim


def write_png(path,rgb):
    """Lossless native RGB bytes, without a new image processing dependency."""
    import struct,zlib
    h,w,c=rgb.shape
    if c!=3 or str(rgb.dtype)!='uint8':
        raise ValueError('Native RGB8 required')
    def chunk(kind,data):
        return struct.pack('>I',len(data))+kind+data+struct.pack('>I',zlib.crc32(kind+data)&0xffffffff)
    raw=b''.join(b'\0'+rgb[y].tobytes() for y in range(h))
    Path(path).write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',w,h,8,2,0,0,0))+
                           chunk(b'IDAT',zlib.compress(raw))+chunk(b'IEND',b''))
