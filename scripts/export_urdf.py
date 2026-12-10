#!/usr/bin/env python3
"""Erzeugt eine eigenständige URDF für Isaacs URDF-Importer.

Standard-Konfiguration wie in launch/bringup.launch.py, aber ohne PALs
<ros2_control>- und <gazebo>-Tags. Glieder, Gelenke, Massen, Kollisionen und
Mimic-Gelenke bleiben. Alle benutzten Meshes werden nach
<ausgabeordner>/meshes/<paket>/... kopiert, die Pfade in der URDF zeigen relativ darauf.

--virtual-base: Variante für eine fahrbare Basis ohne Radphysik (docs/base_strategy.md).
  world -> virtual_x_joint (Schub x) -> virtual_y_joint (Schub y) -> virtual_yaw_joint (Dreh z)
  -> base_footprint. Die Räder werden starr und verlieren ihre Kollision, damit sie nicht
  am Boden reiben. Ergebnis: tiago_pro_virtual_base.urdf

Aufruf (Ausgabeordner Standard: ./isaac_export):
  ros2 run tiago_pro_isaac export_urdf.py [ausgabeordner] [--virtual-base]
"""

import argparse
import os
from pathlib import Path
import shutil
import sys
from xml.dom import minidom

from ament_index_python.packages import get_package_share_directory
import xacro

# Grenzen = PALs Hardware-Grenzen (mobile_base_controller.yaml), Kraft großzügig
VIRTUAL_BASE = """<robot>
  <link name="world"/>
  <link name="virtual_x_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <link name="virtual_y_link">
    <inertial><mass value="1.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <joint name="virtual_x_joint" type="prismatic">
    <parent link="world"/>
    <child link="virtual_x_link"/>
    <axis xyz="1 0 0"/>
    <limit lower="-50.0" upper="50.0" effort="10000.0" velocity="1.0"/>
  </joint>
  <joint name="virtual_y_joint" type="prismatic">
    <parent link="virtual_x_link"/>
    <child link="virtual_y_link"/>
    <axis xyz="0 1 0"/>
    <limit lower="-50.0" upper="50.0" effort="10000.0" velocity="1.0"/>
  </joint>
  <!-- revolute statt continuous: Isaacs ros2_control steuert keine continuous-Gelenke.
       +-6.28 rad = eine volle Umdrehung in jede Richtung. -->
  <joint name="virtual_yaw_joint" type="revolute">
    <parent link="virtual_y_link"/>
    <child link="base_footprint"/>
    <axis xyz="0 0 1"/>
    <limit lower="-6.28" upper="6.28" effort="10000.0" velocity="2.09"/>
  </joint>
</robot>"""

# base_footprint ist bei PAL masselos, als Kind eines beweglichen Gelenks braucht er eine Masse
FOOTPRINT_INERTIAL = ('<inertial><mass value="0.1"/>'
                      '<inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/>'
                      '</inertial>')


def add_virtual_base(doc):
    robot = doc.documentElement
    links = {l.getAttribute('name'): l for l in robot.getElementsByTagName('link')}

    links['base_footprint'].appendChild(
        doc.importNode(minidom.parseString(FOOTPRINT_INERTIAL).documentElement, True))
    for element in minidom.parseString(VIRTUAL_BASE).documentElement.childNodes:
        if element.nodeType == element.ELEMENT_NODE:
            robot.appendChild(doc.importNode(element, True))

    for joint in robot.getElementsByTagName('joint'):
        if joint.getAttribute('type') == 'continuous':  # nur die vier Räder
            joint.setAttribute('type', 'fixed')
            for tag in ('axis', 'limit', 'dynamics'):
                for child in joint.getElementsByTagName(tag):
                    joint.removeChild(child)
            wheel = links[joint.getElementsByTagName('child')[0].getAttribute('link')]
            for collision in wheel.getElementsByTagName('collision'):
                wheel.removeChild(collision)


parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
parser.add_argument('out_dir', nargs='?', default='isaac_export', type=Path)
parser.add_argument('--virtual-base', action='store_true',
                    help='Basis über virtuelle Gelenke statt Räder (tiago_pro_virtual_base.urdf)')
args = parser.parse_args()

mesh_dir = args.out_dir / 'meshes'
urdf_file = args.out_dir / ('tiago_pro_virtual_base.urdf' if args.virtual_base else 'tiago_pro.urdf')

pal_xacro = os.path.join(get_package_share_directory('tiago_pro_description'),
                         'robots', 'tiago_pro.urdf.xacro')
# camera_model: Default von PALs Launch-Dateien (xacro-Default wäre realsense-d435i)
doc = xacro.process_file(pal_xacro, mappings={'camera_model': 'realsense-d435'})

for tag in ['ros2_control', 'gazebo']:
    for element in doc.getElementsByTagName(tag):
        element.parentNode.removeChild(element)

if args.virtual_base:
    add_virtual_base(doc)

# Nur die eigenen Ausgaben ersetzen, nie den ganzen Ausgabeordner löschen
shutil.rmtree(mesh_dir, ignore_errors=True)
mesh_dir.mkdir(parents=True)

copied = set()
for mesh in doc.getElementsByTagName('mesh'):
    uri = mesh.getAttribute('filename')
    if not uri.startswith('package://'):
        sys.exit(f'Unerwarteter Mesh-Pfad: {uri}')
    package, rel_path = uri.removeprefix('package://').split('/', 1)
    target = mesh_dir / package / rel_path
    if target not in copied:
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(os.path.join(get_package_share_directory(package), rel_path), target)
        copied.add(target)
    mesh.setAttribute('filename', str(target.relative_to(args.out_dir)))

urdf_file.write_text(doc.toprettyxml(indent='  '))
print(f'{urdf_file} geschrieben, {len(copied)} Meshes nach {mesh_dir} kopiert')
