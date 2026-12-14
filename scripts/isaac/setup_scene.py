"""Isaac Sim 6.2, Script Editor, Simulation gestoppt: TIAGo Pro für ROS 2 einrichten.

Fasst alle Schritte vom Lab-Tag 11.12.2026 zusammen (docs/isaac_lab_2026-12-11.md).

Voraussetzung (Bericht, Abschnitt 3):
  - isaac_export/tiago_pro_virtual_base.urdf importiert
    (Base Type Fixed, Self-Collision aus, Collision From Visuals aus, Robot Type Manipulator)
  - Ground Plane angelegt (Create > Physics > Ground Plane), Prim /World/GroundPlane

Schritte (alle wiederholbar, das Skript darf mehrfach laufen):
  1. drives   Antriebe mit PALs Verstärkungen aus dem MuJoCo-Modell (mj_tags.xacro), Kräfte aus der URDF
  1b. mimic   Greifer-Kopplung (Mimic-Faktoren) in die Einheiten des USD umrechnen
  2. root     feste Wurzel virtual_root, damit virtual_x_joint zur Articulation gehört
  3. physics  Eigenkollisionen aus, Masse für zwei masselose Glieder, Boden kollidiert nicht mit der Basis
  4. graph    Action Graph /IsaacTopicGraph: /clock, /isaac_joint_states, /isaac_joint_commands, /isaac_base_commands
  5. camera   Kopfkamera und /CameraGraph
  6. room     Testraum mit Kisten (ROOM = False zum Weglassen)
  7. lidar    Example_Rotary_2D an base_front_laser_link und base_rear_laser_link, Nahbereich freigeschaltet

Danach speichern (Ctrl+S). Nach jedem Isaac-Start und Play einmal attach_scan_writer.py ausführen.

Aufruf im Script Editor (Skripte vorher nach ~/isaac_work kopieren, das ist /data/isaac_work):
  exec(open("/data/isaac_work/setup_scene.py").read())
Nur einzelne Schritte, z. B. auf einer schon eingerichteten Szene:
  STEPS = ["mimic", "lidar"]; exec(open("/data/isaac_work/setup_scene.py").read())
"""
import math
import xml.etree.ElementTree as ET

import omni.graph.core as og
import omni.kit.commands
import omni.usd
import usdrt.Sdf
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

URDF = "/data/isaac_export/tiago_pro_virtual_base.urdf"
ROBOT = "/tiago_pro_virtual_base"
ROOM = True
LIDAR_NEAR_M = 0.1  # Mindestreichweite des Lidars (PALs picoScan150: 0,05 m)
# Laser-Frame aus PALs URDF -> Name des Sensor-Prims darunter. PAL hat zwei Laser, diagonal an den Ecken.
LIDARS = {"base_front_laser_link": "front_lidar_2d", "base_rear_laser_link": "rear_lidar_2d"}
# Glieder ohne Masse in PALs URDF (Isaac-Log: "negative mass"), bekommen in fix_physics 0,5 kg
MASSLESS_LINKS = ("torso_fixed_column_link", "head_screen_link")

stage = omni.usd.get_context().get_stage()
DEG = math.pi / 180.0  # Isaac rechnet Winkelantriebe pro Grad


def find(name, api=None):
    for prim in stage.Traverse():
        if prim.GetName() == name and (api is None or prim.HasAPI(api)):
            return prim
    raise RuntimeError(f"Prim {name} nicht gefunden")


def node_type(name):
    """Knotentyp aus der Registry, statt den Namespace der Extension zu raten."""
    hits = sorted(n for n in og.get_registered_nodes() if n.split(".")[-1] == name)
    if not hits:
        raise RuntimeError(f"Knotentyp {name} nicht registriert")
    return hits[0]


def delete_prim(path):
    if stage.GetPrimAtPath(path).IsValid():
        omni.kit.commands.execute("DeletePrims", paths=[path])


# 1. Antriebe ---------------------------------------------------------------------------
def set_drives():
    joints = ET.parse(URDF).getroot().findall("joint")
    effort = {j.get("name"): float(j.find("limit").get("effort"))
              for j in joints if j.find("limit") is not None}
    mimic = {j.get("name") for j in joints if j.find("mimic") is not None}
    # (Steifigkeit, Dämpfung) pro rad bzw. m: kp/kv aus tiago_pro_description mj_tags.xacro
    pal = {
        "arm_{s}_1_joint": (1000, 60), "arm_{s}_2_joint": (1000, 60),
        "arm_{s}_3_joint": (1000, 30), "arm_{s}_4_joint": (1000, 30),
        "arm_{s}_5_joint": (1000, 12), "arm_{s}_6_joint": (1000, 8),
        "arm_{s}_7_joint": (1000, 20),
        "head_1_joint": (2000, 12), "head_2_joint": (2000, 10),
        "torso_lift_joint": (100000, 1700),
        "gripper_{s}_finger_joint": (100, 10),
    }
    gains = {p.format(s=s): v for p, v in pal.items() for s in ("left", "right")}
    # Virtuelle Basis: nur Dämpfung, also Geschwindigkeitsregelung (docs/base_strategy.md)
    velocity = {"virtual_x_joint": 1e4, "virtual_y_joint": 1e4, "virtual_yaw_joint": 5e3}

    count = 0
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint):
            kind, factor = "angular", DEG
        elif prim.IsA(UsdPhysics.PrismaticJoint):
            kind, factor = "linear", 1.0
        else:
            continue
        name = prim.GetName()
        # Mimic-Gelenke ohne eigenen Antrieb, sonst arbeitet er gegen die Kopplung
        k, d = (0.0, 0.0) if name in mimic else gains.get(name, (0.0, velocity.get(name, 0.0)))
        drive = UsdPhysics.DriveAPI.Apply(prim, kind)
        drive.CreateStiffnessAttr().Set(k * factor)
        drive.CreateDampingAttr().Set(d * factor)
        if (k or d) and name in effort:
            drive.CreateMaxForceAttr().Set(effort[name])
        count += 1
    print(f"1 Antriebe gesetzt: {count} Gelenke")


def fix_mimic():
    """Der URDF-Importer schreibt <mimic> als NewtonMimicAPI und übernimmt Faktor und Versatz
    unverändert. Drehgelenke rechnet das USD aber in Grad: Der Greifer koppelt seine sichtbaren
    Finger mit 8,28 rad/m an das Schiebegelenk, Isaac las 8,28 Grad/m, und die Finger drehten sich
    nur um 0,58° statt 0,58 rad. Deshalb Faktor und Versatz aus der URDF neu setzen, umgerechnet in
    die Einheiten des USD (Grad, Meter). Wiederholbar, weil immer von der URDF aus gerechnet wird."""
    to_usd = {"revolute": 180.0 / math.pi, "continuous": 180.0 / math.pi, "prismatic": 1.0}
    joints = {j.get("name"): j for j in ET.parse(URDF).getroot().findall("joint")}
    count = 0
    for prim in stage.Traverse():
        joint = joints.get(prim.GetName())
        if joint is None or joint.find("mimic") is None or not prim.HasAttribute("newton:mimicCoef1"):
            continue
        mimic = joint.find("mimic")
        target, ref = to_usd[joint.get("type")], to_usd[joints[mimic.get("joint")].get("type")]
        coef1 = float(mimic.get("multiplier", 1.0)) * target / ref
        coef0 = float(mimic.get("offset", 0.0)) * target
        prim.GetAttribute("newton:mimicCoef1").Set(coef1)
        prim.GetAttribute("newton:mimicCoef0").Set(coef0)
        count += 1
        print(f"   {prim.GetName()}: {mimic.get('multiplier')} -> {coef1:.2f}")
    print(f"1b Greifer-Kopplung: {count} Mimic-Gelenke in USD-Einheiten")


# 2. Feste Wurzel ------------------------------------------------------------------------
def fix_root():
    """Der Importer legt die Articulation-Wurzel auf virtual_x_link. virtual_x_joint hängt dann an
    world (kein Starrkörper) und gehört nicht zur Articulation, ist also nicht steuerbar.
    Lösung: kleiner Körper virtual_root, fest mit der Welt verbunden, als neue Wurzel.
    world selbst zum Körper zu machen ließ die Articulation zerfallen (alle Glieder hängen darunter)."""
    world = stage.GetPrimAtPath(ROBOT + "/Geometry/world")
    pose = UsdGeom.Xformable(world).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    root_path = ROBOT + "/Geometry/virtual_root"
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        root = UsdGeom.Xform.Define(stage, root_path).GetPrim()
        UsdGeom.XformCommonAPI(root).SetTranslate(Gf.Vec3d(pose.ExtractTranslation()))
    UsdPhysics.RigidBodyAPI.Apply(root)
    mass = UsdPhysics.MassAPI.Apply(root)
    mass.CreateMassAttr().Set(1.0)
    mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(0.01, 0.01, 0.01))

    fixed = UsdPhysics.FixedJoint.Define(stage, ROBOT + "/Physics/virtual_root_joint")
    fixed.CreateBody1Rel().SetTargets([root.GetPath()])
    fixed.CreateLocalPos0Attr().Set(Gf.Vec3f(pose.ExtractTranslation()))
    fixed.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))

    vx = UsdPhysics.Joint(stage.GetPrimAtPath(ROBOT + "/Physics/virtual_x_joint"))
    vx.CreateBody0Rel().SetTargets([root.GetPath()])

    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI) and prim != root:
            # Greift bei der importierten Referenz nicht immer; PhysX nimmt dann die äußere Wurzel.
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            prim.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
    UsdPhysics.ArticulationRootAPI.Apply(root)
    print("2 Wurzel:", [str(p.GetPath()) for p in stage.Traverse()
                        if p.HasAPI(UsdPhysics.ArticulationRootAPI)])
    return root


# 3. Physik-Korrekturen ------------------------------------------------------------------
def fix_physics(root):
    # Die Import-Option "Self-Collision aus" kommt nicht im USD an. PhysX-Standard ist an.
    PhysxSchema.PhysxArticulationAPI.Apply(root).CreateEnabledSelfCollisionsAttr().Set(False)

    # Zwei Glieder haben in PALs URDF keine Masse (Masse 0, keine Kollisionsform). PhysX meldet dafür
    # bei jedem Start "negative mass", und der Torso brach mit PALs 2000 N nicht los (am 11.12. deshalb
    # 10 000 N). Mit 0,5 kg je Glied fährt er mit 2000 N und hält mit ca. 190 N (14.12.).
    for name in MASSLESS_LINKS:
        mass = UsdPhysics.MassAPI.Apply(find(name, UsdPhysics.RigidBodyAPI))
        mass.CreateMassAttr().Set(0.5)
        mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(0.001, 0.001, 0.001))
    # Torso-Antrieb: PALs Kraft aus der URDF (set_drives). Alten Wert vom 11.12. zurücksetzen.
    torso = UsdPhysics.DriveAPI(stage.GetPrimAtPath(ROBOT + "/Physics/torso_lift_joint"), "linear")
    torso_force = ET.parse(URDF).getroot().find("joint[@name='torso_lift_joint']/limit").get("effort")
    torso.GetMaxForceAttr().Set(float(torso_force))

    # Die virtuellen Gelenke halten die Höhe fest. Berührt die Basis den Boden, entsteht
    # Reibung gegen die Gelenke und die Basis ruckelt. Der Roboter braucht den Boden nicht.
    ground = [p for p in stage.Traverse()
              if str(p.GetPath()).startswith("/World/GroundPlane") and p.HasAPI(UsdPhysics.CollisionAPI)]
    if not ground:
        raise RuntimeError("Kein /World/GroundPlane mit Kollision: Create > Physics > Ground Plane")
    base = find("base_link", UsdPhysics.RigidBodyAPI)
    bodies = [p for p in Usd.PrimRange(base)
              if p.HasAPI(UsdPhysics.RigidBodyAPI) and "torso" not in str(p.GetPath())]
    bodies += [p for p in stage.Traverse()
               if p.GetName() in ("base_footprint", "virtual_x_link", "virtual_y_link", "virtual_root")
               and p.HasAPI(UsdPhysics.RigidBodyAPI)]
    for g in ground:
        UsdPhysics.FilteredPairsAPI.Apply(g).CreateFilteredPairsRel().SetTargets([b.GetPath() for b in bodies])
    print(f"3 Physik: Eigenkollisionen aus, Masse für {list(MASSLESS_LINKS)}, Torso {torso_force} N, "
          f"Boden ignoriert {len(bodies)} Basis-Körper")


# 4. Action Graph für ros2_control (JointStateTopicSystem) und Basis ----------------------
def build_topic_graph(root):
    art = str(root.GetPath())
    delete_prim("/ROS2ControlGraph")
    delete_prim("/IsaacTopicGraph")
    keys = og.Controller.Keys
    og.Controller.edit({"graph_path": "/IsaacTopicGraph", "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [
            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
            ("ReadSimTime", node_type("IsaacReadSimulationTime")),
            ("PublishClock", node_type("ROS2PublishClock")),
            ("PublishJointState", node_type("ROS2PublishJointState")),
            ("SubscribeJointState", node_type("ROS2SubscribeJointState")),
            ("ArticulationController", node_type("IsaacArticulationController")),
            ("SubscribeBase", node_type("ROS2SubscribeJointState")),
            ("BaseController", node_type("IsaacArticulationController")),
        ],
        keys.CONNECT: [
            ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
            ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
            ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
            ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
            ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
            ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
            ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
            ("SubscribeJointState.outputs:positionCommand", "ArticulationController.inputs:positionCommand"),
            ("SubscribeJointState.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
            ("SubscribeJointState.outputs:effortCommand", "ArticulationController.inputs:effortCommand"),
            ("OnPlaybackTick.outputs:tick", "SubscribeBase.inputs:execIn"),
            ("OnPlaybackTick.outputs:tick", "BaseController.inputs:execIn"),
            ("SubscribeBase.outputs:jointNames", "BaseController.inputs:jointNames"),
            ("SubscribeBase.outputs:velocityCommand", "BaseController.inputs:velocityCommand"),
        ],
        keys.SET_VALUES: [
            ("PublishJointState.inputs:targetPrim", [usdrt.Sdf.Path(art)]),
            ("PublishJointState.inputs:topicName", "isaac_joint_states"),
            ("SubscribeJointState.inputs:topicName", "isaac_joint_commands"),
            ("ArticulationController.inputs:targetPrim", [usdrt.Sdf.Path(art)]),
            ("SubscribeBase.inputs:topicName", "isaac_base_commands"),
            ("BaseController.inputs:targetPrim", [usdrt.Sdf.Path(art)]),
        ],
    })
    print("4 Graph /IsaacTopicGraph:", [c.GetName() for c in stage.GetPrimAtPath("/IsaacTopicGraph").GetChildren()])


# 5. Kopfkamera (RealSense D435, Werte aus PALs Gazebo-Kamera) -----------------------------
def build_camera():
    frame = "head_front_camera_color_eye_frame"
    eye = find(frame)
    cam_path = str(eye.GetPath()) + "/isaac_camera"
    cam = UsdGeom.Camera.Define(stage, cam_path)
    xf = UsdGeom.Xformable(cam.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddRotateXYZOp().Set(Gf.Vec3f(180.0, 0.0, 0.0))  # USD-Kamera (-Z, +Y oben) -> optischer Frame
    cam.GetFocalLengthAttr().Set(11.39)        # 85,2° horizontal bei 20,955 mm Blende
    cam.GetHorizontalApertureAttr().Set(20.955)
    cam.GetVerticalApertureAttr().Set(15.72)   # 640 x 480
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.1, 10.0))

    delete_prim("/CameraGraph")
    helpers = ["ColorImage", "ColorInfo", "DepthImage", "DepthInfo"]
    keys = og.Controller.Keys
    og.Controller.edit({"graph_path": "/CameraGraph", "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [
            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
            ("RenderProduct", node_type("IsaacCreateRenderProduct")),
            ("ColorImage", node_type("ROS2CameraHelper")),
            ("ColorInfo", node_type("ROS2CameraInfoHelper")),
            ("DepthImage", node_type("ROS2CameraHelper")),
            ("DepthInfo", node_type("ROS2CameraInfoHelper")),
        ],
        keys.CONNECT: [("OnPlaybackTick.outputs:tick", "RenderProduct.inputs:execIn")]
            + [("RenderProduct.outputs:execOut", f"{h}.inputs:execIn") for h in helpers]
            + [("RenderProduct.outputs:renderProductPath", f"{h}.inputs:renderProductPath") for h in helpers],
        keys.SET_VALUES: [
            ("RenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(cam_path)]),
            ("RenderProduct.inputs:width", 640),
            ("RenderProduct.inputs:height", 480),
            ("ColorImage.inputs:type", "rgb"),
            ("ColorImage.inputs:topicName", "head_front_camera/color/image_raw"),
            ("ColorImage.inputs:frameId", frame),
            ("ColorInfo.inputs:topicName", "head_front_camera/color/camera_info"),
            ("ColorInfo.inputs:frameId", frame),
            ("DepthImage.inputs:type", "depth"),
            ("DepthImage.inputs:topicName", "head_front_camera/depth/image_rect_raw"),
            ("DepthImage.inputs:frameId", frame),
            ("DepthInfo.inputs:topicName", "head_front_camera/depth/camera_info"),
            ("DepthInfo.inputs:frameId", frame),
        ],
    })
    print("5 Kamera:", cam_path)


# 6. Testraum ------------------------------------------------------------------------------
def build_room():
    def box(name, center, size, color):
        cube = UsdGeom.Cube.Define(stage, f"/World/Room/{name}")
        cube.GetSizeAttr().Set(1.0)
        api = UsdGeom.XformCommonAPI(cube)
        api.SetTranslate(Gf.Vec3d(*center))
        api.SetScale(Gf.Vec3f(*size))
        cube.GetDisplayColorAttr().Set([Gf.Vec3f(*color)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    grey, red, blue = (0.9, 0.9, 0.9), (0.95, 0.55, 0.4), (0.45, 0.55, 0.95)
    box("wall_back", (-3.0, 0.0, 0.5), (0.1, 6.0, 1.0), grey)
    box("wall_front", (5.0, 0.0, 0.5), (0.1, 6.0, 1.0), grey)
    box("wall_left", (1.0, 3.0, 0.5), (8.0, 0.1, 1.0), grey)
    box("wall_right", (1.0, -3.0, 0.5), (8.0, 0.1, 1.0), grey)
    box("box_1", (1.8, 0.0, 0.25), (0.4, 0.4, 0.5), red)
    box("box_2", (2.5, -1.5, 0.4), (0.5, 0.5, 0.8), blue)
    box("box_3", (3.5, 1.6, 0.3), (0.8, 0.4, 0.6), red)
    print("6 Testraum 8 x 6 m mit drei Kisten")


# 7. Lidar ---------------------------------------------------------------------------------
def build_lidar():
    """Example_Rotary_2D statt eines SICK-Modells: Das picoScan-Modell lieferte in Isaac 6.2 nur
    ~15 von 276 Strahlen (Bericht, Abschnitt 6.7). Je ein Sensor an PALs beiden Laser-Frames.
    Nahbereich: Example_Rotary_2D hat ab Werk nearRangeM = 1.0 und minDistBetweenEchosM = 0.4.
    minDistBetweenEchosM muss <= nearRangeM sein, sonst greift eine kleinere Mindestreichweite nicht
    (NVIDIA-Forum, Jan. 2024; GitHub isaac-sim/IsaacSim #738). Deshalb fehlte alles unter ca. 1,2 m."""
    from isaacsim.sensors.experimental.rtx import Lidar

    for link_name, sensor_name in LIDARS.items():
        laser = find(link_name)
        lidar_path = str(laser.GetPath()) + "/" + sensor_name
        # Gehäuse-Mesh von PALs Laser umschließt den Sensorursprung
        for prim in Usd.PrimRange(laser):
            if prim != laser and prim.IsA(UsdGeom.Imageable) and not str(prim.GetPath()).startswith(lidar_path):
                UsdGeom.Imageable(prim).MakeInvisible()
        # picoScan-Versuch vom 11.12. (front_lidar), falls vorhanden
        pico = stage.GetPrimAtPath(lidar_path.replace("_2d", ""))
        if pico.IsValid():
            pico.SetActive(False)
        if not stage.GetPrimAtPath(lidar_path).IsValid():
            Lidar.create(path=lidar_path, config="Example_Rotary_2D", tick_rate=10.0)
        lidar = next(p for p in Usd.PrimRange(stage.GetPrimAtPath(lidar_path)) if p.GetTypeName() == "OmniLidar")
        rate = float(next(a for a in lidar.GetAttributes() if a.GetName().endswith("scanRateBaseHz")).Get())
        # tickRate muss gleich scanRateBaseHz sein, sonst kommen nur Teilscans
        lidar.GetAttribute("omni:sensor:tickRate").Set(rate)
        near = []
        for suffix, value in (("nearRangeM", LIDAR_NEAR_M), ("minDistBetweenEchosM", 0.0)):
            attrs = [a for a in lidar.GetAttributes() if a.GetName().endswith(suffix)]
            if not attrs:
                print(f"   WARNUNG: kein Attribut auf {suffix}:",
                      [a.GetName() for a in lidar.GetAttributes() if "Range" in a.GetName() or "Dist" in a.GetName()])
            for attr in attrs:
                near.append(f"{attr.GetName().split(':')[-1]} {attr.Get():.2f} -> {value}")
                attr.Set(value)
        print(f"7 Lidar {sensor_name}:", lidar.GetPath(), "| Drehrate", rate, "Hz |", "; ".join(near))


ALL_STEPS = ["drives", "mimic", "root", "physics", "graph", "camera", "room", "lidar"]
steps = globals().pop("STEPS", None) or ALL_STEPS
print("Schritte:", steps)
if "drives" in steps:
    set_drives()
if "mimic" in steps:
    fix_mimic()
virtual_root = fix_root() if "root" in steps else stage.GetPrimAtPath(ROBOT + "/Geometry/virtual_root")
if "physics" in steps:
    fix_physics(virtual_root)
if "graph" in steps:
    build_topic_graph(virtual_root)
if "camera" in steps:
    build_camera()
if "room" in steps and ROOM:
    build_room()
if "lidar" in steps:
    build_lidar()
print("Fertig. Jetzt Ctrl+S, dann Play und attach_scan_writer.py ausführen.")
