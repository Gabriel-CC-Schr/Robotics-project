#!/usr/bin/env python3
"""Generate a Gazebo Harmonic SDF warehouse and geometry manifest for Blender.
No third-party Python libraries required.
"""
import json
from pathlib import Path
from xml.etree import ElementTree as ET

print("This is running\n")


ROOT = Path(__file__).resolve().parents[1]
WORLD_DIR = ROOT / 'worlds'
WORLD_DIR.mkdir(parents=True, exist_ok=True)
OBJECTS = []

COLORS = {
    'concrete': (0.58, 0.61, 0.64, 1), 'wall': (0.82, 0.85, 0.86, 1),
    'steel': (0.13, 0.28, 0.43, 1), 'shelf': (0.66, 0.70, 0.72, 1),
    'wood': (0.51, 0.32, 0.17, 1), 'cardboard': (0.72, 0.52, 0.30, 1),
    'yellow': (0.98, 0.75, 0.13, 1), 'green': (0.14, 0.56, 0.28, 1),
    'blue': (0.13, 0.40, 0.77, 1), 'red': (0.78, 0.17, 0.13, 1),
}

def part(group, name, xyz, size, color, collision=True):
    OBJECTS.append(dict(group=group, name=name, xyz=list(xyz), size=list(size),
                        rgba=list(COLORS[color]), collision=collision))

# Floor top is at z=0; walls sit inside its 20 m perimeter.
part('architecture', 'floor', (0,0,-.10), (20,20,.20), 'concrete')
for name, xyz, dims in [
    ('north_wall',(0,9.9,3),(20,.2,6)),
    ('south_wall',(0,-9.9,3),(20,.2,6)),
    ('east_wall',(9.9,0,3),(.2,20,6)),
    ('west_wall',(-9.9,0,1),(.2,20,2)),
]: part('architecture',name,xyz,dims,'wall')

# Rack footprint: 0.85 m wide (X) by 2.5 m long (Y). Each is a single static
# Gazebo model containing physical beams, decks and stock cartons.
for i, (cx,cy) in enumerate([(x,y) for y in (-3,3) for x in (-6,-2,2,6)], 1):
    group=f'rack_{i:02d}'
    for sx in (-.39,.39):
        for sy in (-1.2,1.2):
            part(group,f'post_{sx}_{sy}',(cx+sx,cy+sy,1.12),(.07,.07,2.24),'steel')
    for z in (.28,1.03,1.79):
        part(group,f'deck_{z}',(cx,cy,z),(.85,2.50,.07),'shelf')
        for sx in (-.39,.39):
            part(group,f'beam_{z}_{sx}',(cx+sx,cy,z-.055),(.07,2.50,.10),'steel')
    # Inventory resting on shelving at z ~ 1.1 and ~ 1.86.
    for j, sy in enumerate((-.72,.12,.86),1):
        z=1.065 + .035 + .19
        part(group,f'carton_low_{j}',(cx,cy+sy,z),(.58,.53,.38),'cardboard')
    for j, sy in enumerate((-.55,.48),1):
        part(group,f'carton_high_{j}',(cx,cy+sy,1.825+.035+.13),(.55,.70,.26),'cardboard')

# Pickup and delivery zones are visual markings with no collision, deliberately
# not raised platforms that could snag the robot.
for key, yy, col in [('pickup_A',-7.65,'green'), ('delivery_B',7.65,'blue')]:
    group=f'station_{key}'
    part(group,'floor_zone',(0,yy,.006),(2.2,1.6,.012),col,False)
    for xx in (-1.1,1.1):
        part(group,f'boundary_{xx}',(xx,yy,.014),(.06,1.6,.015),'yellow',False)

# Pallets and boxes near the perimeter, away from the middle travel corridor.
for i,(x,y) in enumerate([(-7.6,-7.1),(7.5,-7.0),(-7.4,7.1),(7.3,7.0)],1):
    g=f'pallet_{i:02d}'
    for j,dy in enumerate((-.34,0,.34)):
        part(g,f'slat_{j}',(x,y+dy,.12),(1.2,.23,.10),'wood')
    for j,dx in enumerate((-.43,0,.43)):
        part(g,f'foot_{j}',(x+dx,y,.045),(.18,.88,.09),'wood')
    part(g,'shipping_carton',(x,y,.48),(.8,.75,.60),'cardboard')

# Small standalone obstacles at safe perimeter positions.
for i,(x,y) in enumerate([(-4.4,-7.7),(4.8,7.5),(-8.6,0),(8.6,0)],1):
    part(f'obstacle_{i:02d}','small_box',(x,y,.25),(.50,.50,.50),'cardboard')

# Striping at endcap cross-aisles, intentionally non-colliding visual markings.
for j,y in enumerate((-5.4,0,5.4),1):
    for x in (-7.9,7.9):
        part('markings',f'stripe_{j}_{x}',(x,y,.008),(.12,.75,.012),'yellow',False)

# A special rerouting scenario blocks the central aisle with a broad temporary
# obstruction. Entirely optional separate SDF, not baked into the base world.
DEMO = dict(group='temporary_obstacle',name='blocking_cart',xyz=[0,0,.45],size=[2.0,.8,.9],
            rgba=list(COLORS['red']),collision=True)

manifest = dict(units='meters',frame='Z-up',bounds=[-10,10,-10,10],
                note='Static geometry. Pickup/delivery colored floor zones are visual-only.',
                objects=OBJECTS, demo_obstacle=DEMO)
(ROOT/'geometry_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')

def _txt(parent,tag,value,**attrib):
    e=ET.SubElement(parent,tag,attrib);e.text=str(value);return e

def world_file(filename, demo=False):
    sdf=ET.Element('sdf',{'version':'1.9'})
    world=ET.SubElement(sdf,'world',{'name':'warehouse'})
    for lib, name in [('gz-sim-physics-system','gz::sim::systems::Physics'),
                      ('gz-sim-user-commands-system','gz::sim::systems::UserCommands'),
                      ('gz-sim-scene-broadcaster-system','gz::sim::systems::SceneBroadcaster')]:
        ET.SubElement(world,'plugin',{'filename':lib,'name':name})
    # Robot lidar/camera and IMU only publish if the world loads these systems.
    sensors=ET.SubElement(world,'plugin',{'filename':'gz-sim-sensors-system','name':'gz::sim::systems::Sensors'})
    _txt(sensors,'render_engine','ogre2')
    ET.SubElement(world,'plugin',{'filename':'gz-sim-imu-system','name':'gz::sim::systems::Imu'})
    _txt(world,'gravity','0 0 -9.8')
    light=ET.SubElement(world,'light',{'type':'directional','name':'sun'})
    _txt(light,'pose','0 0 15 0 0 0')
    _txt(light,'diffuse','.85 .85 .85 1')
    _txt(light,'specular','.1 .1 .1 1')
    _txt(light,'direction','-.4 .25 -.85')
    scene=ET.SubElement(world,'scene');_txt(scene,'ambient','.55 .55 .55 1');_txt(scene,'background','.83 .88 .94 1')
    groups={}
    for obj in OBJECTS + ([DEMO] if demo else []): groups.setdefault(obj['group'],[]).append(obj)
    for group, objs in groups.items():
        # Group all pieces of a rack into one static model for easier inspection.
        model=ET.SubElement(world,'model',{'name':group})
        _txt(model,'static','true')
        link=ET.SubElement(model,'link',{'name':'body'})
        for obj in objs:
            x,y,z=obj['xyz'];a,b,c=obj['size'];n=obj['name']
            if obj['collision']:
                coll=ET.SubElement(link,'collision',{'name':n+'_collision'})
                _txt(coll,'pose',f'{x} {y} {z} 0 0 0')
                geo=ET.SubElement(coll,'geometry'); box=ET.SubElement(geo,'box');_txt(box,'size',f'{a} {b} {c}')
            vis=ET.SubElement(link,'visual',{'name':n+'_visual'})
            _txt(vis,'pose',f'{x} {y} {z} 0 0 0')
            geo=ET.SubElement(vis,'geometry');box=ET.SubElement(geo,'box');_txt(box,'size',f'{a} {b} {c}')
            material=ET.SubElement(vis,'material')
            rgba=' '.join(map(str,obj['rgba']))
            _txt(material,'ambient',rgba);_txt(material,'diffuse',rgba)
    ET.indent(sdf,space='  ')
    target=WORLD_DIR/filename
    ET.ElementTree(sdf).write(target,encoding='utf-8',xml_declaration=True)
    return target

if __name__=='__main__':
    print('Created:',world_file('warehouse.sdf\n'))
    print('Created:',world_file('warehouse_obstacle_demo.sdf\n',demo=True))
    print('Geometry parts:',len(OBJECTS), '\n')
