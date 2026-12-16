#!/usr/bin/env python3
"""Build a simulation-only copy; never edits vendor URDF."""
from pathlib import Path
import xml.etree.ElementTree as E
import json
from convert_meshes import convert
ROOT = Path(__file__).resolve().parent
import os
SOURCE = Path(os.environ.get('MYCOBOT_DESCRIPTION', ROOT.parent/'mycobot_ros2'/'mycobot_description')).expanduser()
r = E.parse(SOURCE/'urdf/mycobot_280_pi/mycobot_280_pi_adaptive_gripper.urdf').getroot()
r.tag = 'robot'; r.set('name', 'arm_lab')
for child in list(r):
    if child.tag.startswith('{'): r.remove(child)
for mesh in r.iter('mesh'):
    source=SOURCE / mesh.get('filename').split('mycobot_description/')[1]
    mesh.set('filename', 'package://leo_arm_gazebo/meshes/'+convert(source,ROOT/'meshes'/source.with_suffix('.obj').name).name)
# Approximate positive-definite inertias, NOT manufacturer identification.
for link in r.findall('link'):
    small = link.get('name').startswith('gripper')
    # Vendor DAE triangle collisions crash ODE; use provisional primitive envelopes.
    for collision in link.findall('collision'): link.remove(collision)
    collision=E.SubElement(link,'collision')
    geom=E.SubElement(collision,'geometry')
    # Match the distal contact pads in link coordinates (metres).
    pads = {'gripper_left1': '0.0125 0.039 -0.008',
            'gripper_right1': '-0.013 0.039 -0.008'}
    if link.get('name') in pads:
        E.SubElement(collision, 'origin', xyz=pads[link.get('name')])
        E.SubElement(geom, 'box', size='0.012 0.028 0.020')
    else:
        E.SubElement(geom,'box',size='0.012 0.025 0.018' if small else '0.035 0.035 0.045')
    inertial = E.SubElement(link,'inertial')
    E.SubElement(inertial,'mass',value='0.025' if small else '0.12')
    v = '0.00001' if small else '0.0001'
    E.SubElement(inertial,'inertia',ixx=v,iyy=v,izz=v,ixy='0',ixz='0',iyz='0')
# Anchor on a provisional rover-height platform. This is not the full Leo model.
E.SubElement(r,'link',name='world')
mount=E.SubElement(r,'joint',name='lab_mount',type='fixed')
E.SubElement(mount,'parent',link='world'); E.SubElement(mount,'child',link='g_base')
E.SubElement(mount,'origin',xyz='0 0 0.35')
joints=[]
for j in r.findall('joint'):
    if j.get('type') != 'revolute': continue
    name=j.get('name'); joints.append(name)
    j.find('limit').set('velocity','0.6'); j.find('limit').set('effort','5')
    E.SubElement(j,'dynamics',damping='0.1',friction='0.01')
    # Explicitly drive mimic fingers as well, with mapped targets.
    mimic=j.find('mimic')
    if mimic is not None: j.remove(mimic)
    gz=E.SubElement(r,'gazebo')
    p=E.SubElement(gz,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
    for tag,value in [('joint_name',name),('topic','/arm_sim/'+name+'/target'),('p_gain','16' if name in {'joint3_to_joint2', 'joint4_to_joint3', 'joint5_to_joint4'} else '8'),('i_gain','0'),('d_gain','0.3'),('cmd_max','3'),('cmd_min','-3')]:
        E.SubElement(p,tag).text=value
p=E.SubElement(E.SubElement(r,'gazebo'),'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
E.SubElement(p,'topic').text='/arm_sim/joint_states'
E.indent(r); E.ElementTree(r).write(ROOT/'arm.urdf',encoding='unicode',xml_declaration=True)
(ROOT/'joints.json').write_text(json.dumps(joints,indent=2))

def box(name,xyz,size,color,static=True,mass=0.02):
    inertia='0.000003'
    return f'''<model name="{name}"><static>{str(static).lower()}</static><pose>{xyz} 0 0 0</pose><link name="body"><inertial><mass>{mass}</mass><inertia><ixx>{inertia}</ixx><iyy>{inertia}</iyy><izz>{inertia}</izz></inertia></inertial><collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision><visual name="visual"><geometry><box><size>{size}</size></box></geometry><material><diffuse>{color}</diffuse><ambient>{color}</ambient></material></visual></link></model>'''
world='''<sdf version="1.9"><world name="arm_lab"><gravity>0 0 -9.81</gravity>
<physics name="physics" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<light name="sun" type="directional"><pose>0 0 5 0 0 0</pose><diffuse>1 1 1 1</diffuse><direction>-0.5 0.2 -1</direction></light>'''
world+=box('floor','0 0 -0.025','4 4 0.05','0.6 0.6 0.6 1')
world+=box('provisional_mount','0 0 0.16','0.35 0.30 0.32','0.15 0.18 0.2 1')
world+=box('pedestal','0.22 0 0.20','0.10 0.10 0.40','0.65 0.5 0.3 1')
world+=box('red_block','0.22 0 0.416','0.03 0.03 0.03','0.9 0.03 0.03 1',False)
# Open bin, separate solid walls (no invisible lid).
world+=box('bin_bottom','0 0.23 0.30','0.12 0.12 0.01','0.8 0.03 0.03 1')
for name,xyz,size in [('a','-0.06 0.23 0.34','0.01 0.12 0.08'),('b','0.06 0.23 0.34','0.01 0.12 0.08'),('c','0 0.17 0.34','0.12 0.01 0.08'),('d','0 0.29 0.34','0.12 0.01 0.08')]: world+=box('bin_'+name,xyz,size,'0.8 0.03 0.03 1')
world+='</world></sdf>'
(ROOT/'world.sdf').write_text(world)
print('Generated',ROOT/'arm.urdf')
