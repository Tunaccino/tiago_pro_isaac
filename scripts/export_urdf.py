#!/usr/bin/env python3
"""Erzeugt eine eigenständige URDF für Isaacs URDF-Importer.

Standard-Konfiguration wie in launch/moveit.launch.py, aber ohne PALs
<ros2_control>- und <gazebo>-Tags. Glieder, Gelenke, Massen, Kollisionen und
Mimic-Gelenke bleiben. Alle benutzten Meshes werden nach
<ausgabeordner>/meshes/<paket>/... kopiert, die Pfade in der URDF zeigen relativ darauf.

Aufruf (Ausgabeordner Standard: ./isaac_export):
  ros2 run tiago_pro_isaac export_urdf.py [ausgabeordner]
"""

import os
from pathlib import Path
import shutil
import sys

from ament_index_python.packages import get_package_share_directory
import xacro

out_dir = Path(sys.argv[1] if len(sys.argv) > 1 else 'isaac_export')
mesh_dir = out_dir / 'meshes'
urdf_file = out_dir / 'tiago_pro.urdf'

pal_xacro = os.path.join(get_package_share_directory('tiago_pro_description'),
                         'robots', 'tiago_pro.urdf.xacro')
# camera_model: Default von PALs Launch-Dateien (xacro-Default wäre realsense-d435i)
doc = xacro.process_file(pal_xacro, mappings={'camera_model': 'realsense-d435'})

for tag in ['ros2_control', 'gazebo']:
    for element in doc.getElementsByTagName(tag):
        element.parentNode.removeChild(element)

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
    mesh.setAttribute('filename', str(target.relative_to(out_dir)))

urdf_file.write_text(doc.toprettyxml(indent='  '))
print(f'{urdf_file} geschrieben, {len(copied)} Meshes nach {mesh_dir} kopiert')
