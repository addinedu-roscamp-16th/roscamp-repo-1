from pathlib import Path
import xml.etree.ElementTree as ET
here=Path(__file__).resolve().parent
robot=ET.fromstring('<robot name="frybot"><link name="world"/></robot>')
sdf=ET.fromstring('''<sdf version="1.9"><world name="frybot">
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<scene><ambient>0.40 0.40 0.40 1</ambient><background>0.17 0.19 0.23 1</background><grid>false</grid></scene>
<light type="directional" name="sun"><pose>0 0 6 0 0 0</pose><diffuse>0.40 0.40 0.40 1</diffuse><direction>0.5 0.25 -1</direction></light>
<model name="FryBot"><static>true</static><link name="layout"/></model></world></sdf>''')
files=sorted((here/'meshes').glob('*.stl'))
assert files
for f in files:
    c=' '.join(str(i/255) for i in bytes.fromhex(f.stem))+' 1'
    name='part_'+f.stem
    ET.SubElement(robot,"joint",name="fix_"+name,type="fixed").extend([ET.Element("parent",link="world"),ET.Element("child",link=name)])
    ET.SubElement(robot,"link",name=name).append(ET.fromstring(f'<visual name="{name}"><geometry><mesh filename="meshes/{f.name}"/></geometry><material name="{name}"><color rgba="{c}"/></material></visual>'))
    sdf.find('.//link').append(ET.fromstring(f'<visual name="{name}"><geometry><mesh><uri>meshes/{f.name}</uri></mesh></geometry><material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>'))
for tree,name in [(robot,'map.urdf'),(sdf,'map.sdf')]:
    ET.indent(tree)
    ET.ElementTree(tree).write(here/name,encoding='utf-8')
