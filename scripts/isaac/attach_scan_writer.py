"""Isaac Sim 6.2, Script Editor, nach jedem Isaac-Start und Play: Rohscans beider Lidars veröffentlichen.

  front_lidar_2d (base_front_laser_link) -> /scan_raw
  rear_lidar_2d  (base_rear_laser_link)  -> /scan_rear_raw
Auf der ROS-Seite blenden scan_fov_filter.py den eigenen Roboter aus und scan_merger.py macht
daraus einen 360°-Scan /scan (bringup.launch.py, hardware:=isaac).

Die LaserScan-Writer werden nicht in der Szene gespeichert, deshalb dieses eigene Skript.
Die Scan-Geometrie kommt aus dem Sensor selbst:
  Auflösung = 360° * Drehrate / Schussfrequenz, Winkelbereich -180° … 180° - Auflösung.
Der Bereich endet einen Schritt vor 180°, damit Strahlenzahl und Winkelbereich zusammenpassen.
Bei einem Strahl zu viel verwirft slam_toolbox jeden Scan.
Mehrfach ausführen ist ungefährlich: Schon angehängte Writer werden übersprungen.

Aufruf: exec(open("/data/isaac_work/attach_scan_writer.py").read())
"""
import builtins
import traceback

import omni.usd
from pxr import Usd

# Sensor-Prim (Name aus setup_scene.py) -> (Topic, Frame)
SCANS = {
    "front_lidar_2d": ("scan_raw", "base_front_laser_link"),
    "rear_lidar_2d": ("scan_rear_raw", "base_rear_laser_link"),
}

try:
    from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor

    stage = omni.usd.get_context().get_stage()
    attached = getattr(builtins, "_tiago_scan_sensors", None)
    if attached is None:
        attached = {}
        # Stand vom 11.12.: ein Writer auf /scan bzw. /scan_raw, nicht doppelt anhängen
        old = getattr(builtins, "_tiago_scan_sensor", None)
        if old is not None:
            attached["scan_raw"] = old
        builtins._tiago_scan_sensors = attached  # Referenzen halten, sonst räumt Python die Writer weg

    for sensor_name, (topic, frame) in SCANS.items():
        if topic in attached:
            print(f"/{topic}: Writer läuft schon")
            continue
        prims = [p for p in stage.Traverse() if p.GetName() == sensor_name]
        if not prims:
            print(f"/{topic}: kein Prim {sensor_name}, erst setup_scene.py (Schritt lidar) ausführen")
            continue
        lidar = next(p for p in Usd.PrimRange(prims[0]) if p.GetTypeName() == "OmniLidar")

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
        sensor = LidarSensor(Lidar(str(lidar.GetPath())), annotators=[])
        sensor.attach_writer("RtxLidarROS2PublishLaserScan", topicName=topic, frameId=frame, **meta)
        attached[topic] = sensor
        print(f"/{topic} angehängt ({frame}): {round(360.0 / resolution)} Strahlen, {meta}")
except Exception:
    traceback.print_exc()
