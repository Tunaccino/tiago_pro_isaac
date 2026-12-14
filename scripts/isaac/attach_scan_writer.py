"""Isaac Sim 6.2, Script Editor, nach jedem Isaac-Start und Play: /scan_raw veröffentlichen.

Der LaserScan-Writer wird nicht in der Szene gespeichert, deshalb dieses eigene Skript.
Die Scan-Geometrie kommt aus dem Sensor selbst:
  Auflösung = 360° * Drehrate / Schussfrequenz, Winkelbereich -180° … 180° - Auflösung.
Der Bereich endet einen Schritt vor 180°, damit Strahlenzahl und Winkelbereich zusammenpassen.
Bei einem Strahl zu viel verwirft slam_toolbox jeden Scan.

Aufruf: exec(open("/data/isaac_work/attach_scan_writer.py").read())
"""
import builtins
import traceback

import omni.usd
from pxr import Usd

LIDAR = ("/tiago_pro_virtual_base/Geometry/world/virtual_x_link/virtual_y_link/base_footprint/"
         "base_link/base_front_laser_link/front_lidar_2d")

try:
    from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor

    stage = omni.usd.get_context().get_stage()
    lidar = next(p for p in Usd.PrimRange(stage.GetPrimAtPath(LIDAR)) if p.GetTypeName() == "OmniLidar")

    def number(suffix, default=None):
        attrs = [a for a in lidar.GetAttributes() if a.GetName().endswith(suffix)]
        if not attrs:
            if default is not None:
                return default
            raise RuntimeError(f"Kein Attribut auf {suffix}: "
                               f"{[a.GetName() for a in lidar.GetAttributes() if 'Hz' in a.GetName()]}")
        return float(attrs[0].Get())

    rate, firing = number("scanRateBaseHz"), number("FiringRateHz")
    resolution = 360.0 * rate / firing
    meta = {
        "horizontalFov": 360.0,
        "horizontalResolution": resolution,
        # range_min/range_max im LaserScan = Reichweite des Sensors (setup_scene.py setzt nearRangeM)
        "depthRange": [number("nearRangeM", 0.05), number("farRangeM", 25.0)],
        "rotationRate": rate,
        "azimuthRange": [-180.0, 180.0 - resolution],
    }
    if getattr(builtins, "_tiago_scan_sensor", None) is not None:
        print("Scan-Writer läuft schon")
    else:
        sensor = LidarSensor(Lidar(str(lidar.GetPath())), annotators=[])
        # 360°-Rohscan; scan_fov_filter.py (bringup, hardware:=isaac) blendet den Roboter aus -> /scan
        sensor.attach_writer("RtxLidarROS2PublishLaserScan", topicName="scan_raw",
                             frameId="base_front_laser_link", **meta)
        builtins._tiago_scan_sensor = sensor  # Referenz halten, sonst räumt Python den Writer weg
        print(f"/scan_raw angehängt: {round(360.0 / resolution)} Strahlen, {meta}")
except Exception:
    traceback.print_exc()
