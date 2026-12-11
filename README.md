# tiago_pro_isaac

TIAGo Pro (PAL Robotics) mit ROS 2 Jazzy, MoveIt 2 für die Arme und Nav2 für die holonome Basis, vorbereitet für Isaac Sim 6.2.

PAL veröffentlicht die TIAGo-Pro-Pakete nur für Humble. Dieses Paket baut sie unter Jazzy aus dem Quellcode und lässt sie unverändert. Alles Eigene steckt hier:
- Mock-Hardware für MoveIt
- `move_group` mit Jazzy-Fixes
- Nav2-Parameter
- ein gemeinsamer Bringup
- URDF-Export für Isaac
- Treiber für die virtuelle Basis

**Stand:**
- Lokal (ohne Isaac) laufen MoveIt mit Mock-Hardware und Nav2 mit `nav2_loopback_sim` zusammen und sind per Skript getestet.
- In Isaac Sim 6.2 getestet (11.12.2026): Arme mit MoveIt, Torso, Kopf, Kopfkamera, holonome Basis, Nav2 mit SLAM und Lidar.
  Aufbau, Nachbau, Befunde und offene Punkte: [docs/isaac_lab_2026-12-11.md](docs/isaac_lab_2026-12-11.md).

## Voraussetzungen
- Ubuntu 24.04, [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- `python3-vcstool`, `python3-rosdep`, `python3-colcon-common-extensions`
- Lokal reichen 11 GB RAM (mit 2 Build-Jobs).
- Für den Isaac-Teil: Isaac Sim 6.2 mit RTX-GPU

## Installation
```bash
git clone https://github.com/Tunaccino/tiago_pro_isaac.git ~/tiago_pro_ws/src/tiago_pro_isaac
~/tiago_pro_ws/src/tiago_pro_isaac/scripts/setup_workspace.sh ~/tiago_pro_ws [--jobs N] [--no-build]
source ~/tiago_pro_ws/install/setup.bash
```
Das Skript:
- prüft ROS 2 Jazzy und die Werkzeuge
- holt alle Repos aus `tiago_pro_jazzy.repos` (PAL-Repos auf festen Commits)
- setzt `COLCON_IGNORE` für die Gazebo- und MuJoCo-Teile
- prüft die Abhängigkeiten mit `rosdep` und baut mit `--symlink-install`

Befehle mit sudo (`rosdep init`, `rosdep install`) gibt es nur aus. Danach das Skript erneut starten.

## Starten
```bash
ros2 launch tiago_pro_isaac bringup.launch.py                       # Arme + Basis, Mock + Loopback-Simulator
ros2 launch tiago_pro_isaac moveit.launch.py                        # nur Arme
ros2 launch tiago_pro_isaac nav2_loopback.launch.py                 # nur Basis
ros2 launch tiago_pro_isaac bringup.launch.py hardware:=isaac virtual_base:=true slam:=true   # mit Isaac Sim
```
Argumente von `bringup.launch.py`:

| Argument | Werte | Bedeutung |
|---|---|---|
| `hardware` | `mock` (Standard), `isaac` | `mock`: Mock-Hardware und Loopback-Simulator auf Systemzeit. `isaac`: Isaac liefert `/clock`, Gelenkzustände, Kamera und Scan. ros2_control läuft hier mit `JointStateTopicSystem` über `/isaac_joint_states` und `/isaac_joint_commands`. Alle Knoten mit `use_sim_time:=true`. |
| `moveit` | `true`, `false` | `move_group` starten |
| `navigation` | `true`, `false` | Nav2 starten |
| `map` | Pfad | Karten-YAML, Standard `pal_maps/maps/pal_office/map.yaml` |
| `slam` | `false`, `true` | nur `isaac`: `slam_toolbox` statt AMCL |
| `rviz` | `true`, `false` | ein RViz mit `config/tiago_pro.rviz` |
| `virtual_base` | `false`, `true` | nur `isaac`: Basis über virtuelle Gelenke (`docs/base_strategy.md`) |

Nav2 braucht die Startpose innerhalb von etwa 60 s nach dem Start (RViz „2D Pose Estimate“). Ohne `map→odom` bricht der globale Costmap seine Aktivierung ab.

Tests (Launch muss laufen; bei Isaac jeweils `--ros-args -p use_sim_time:=true` anhängen):
```bash
ros2 run tiago_pro_isaac nav2_goal_test.py     # setzt die Startpose, fährt zwei Ziele in pal_office (eines seitwärts)
ros2 run tiago_pro_isaac moveit_goal_test.py   # plant und fährt beide Arme
```

## Isaac Sim
```bash
cd ~/tiago_pro_ws/src/tiago_pro_isaac
ros2 run tiago_pro_isaac export_urdf.py --virtual-base   # isaac_export/tiago_pro_virtual_base.urdf
ros2 run tiago_pro_isaac export_urdf.py                  # isaac_export/tiago_pro.urdf (Basis auf Rädern)
```
- [docs/isaac_lab_2026-12-11.md](docs/isaac_lab_2026-12-11.md): **aktueller Stand**, Docker-Container, Nachbau mit `scripts/isaac/setup_scene.py`, Befunde
- [docs/isaac_import_checklist.md](docs/isaac_import_checklist.md): Vorbereitung vor dem ersten Lab-Tag (teilweise überholt, siehe Bericht)
- [docs/base_strategy.md](docs/base_strategy.md): warum die Basis über virtuelle Gelenke fährt, Rückfallweg im Action Graph
- [docs/lab_runbook.md](docs/lab_runbook.md): Ablaufplan für einen Lab-Tag mit Zeitfenstern und Rückfallplänen

## Aufbau
| Datei | Inhalt |
|---|---|
| `launch/bringup.launch.py` | Die ganze Logik: genau ein `robot_state_publisher`, Controller, MoveIt, Nav2, RViz |
| `launch/moveit.launch.py`, `launch/nav2_loopback.launch.py` | Wrapper um `bringup.launch.py` mit festen Schaltern |
| `urdf/tiago_pro_mock.ros2_control.xacro` | Mock-Hardware (`mock_components/GenericSystem`), Startpose = PALs `home` |
| `config/controllers.yaml` | `joint_state_broadcaster`, 6 `JointTrajectoryController` mit den Namen aus `tiago_pro_moveit_config` |
| `scripts/isaac/` | Isaac Script Editor: `setup_scene.py` (Szene einrichten), `attach_scan_writer.py` (`/scan` je Sitzung) |
| `docker/` | ROS-Image, Fast-DDS-Profil (UDP zwischen Containern), `ros_env.sh` |
| `config/nav2_params.yaml` | Jazzys Nav2-Referenz mit PAL-Werten (Footprint, Grenzen), MPPI mit `Omni`, Loopback-Simulator |
| `config/tiago_pro.rviz` | Karte, Costmaps, Pfad, Scan, Roboter, MotionPlanning, Kamerabild (aus) |
| `scripts/export_urdf.py` | Eigenständige URDF mit Meshes für Isaacs URDF-Importer |
| `scripts/virtual_base_driver.py` | `/cmd_vel` → Gelenkgeschwindigkeiten im Welt-Frame, `/joint_states` → `/odom` und TF |
| `scripts/setup_workspace.sh` | Workspace aufbauen |
| `tiago_pro_jazzy.repos` | Alle Repos mit Ständen |

## Jazzy-Fixes gegenüber PALs Humble-Paketen
1. PAL-Repos, die `rosdep` als fehlend meldet, stehen in `tiago_pro_jazzy.repos` und werden aus dem Quellcode gebaut.
2. Die Gazebo- und MuJoCo-Pakete sind per `COLCON_IGNORE` ausgeklammert.
3. `launch_pal` aus apt ist zu alt (`CommonArgs` ohne `mj_initial_pose`). Der Zweig `master` im Workspace überlagert es.
4. PALs `ompl_planning.yaml` ist im Humble-Format. `move_group` startet deshalb in `bringup.launch.py` mit Jazzys Planungsadaptern.
5. PALs `chomp_planning.yaml` hat kein `planning_plugins`, deshalb wird nur OMPL geladen.
6. PALs `joint_limits.yaml` hat keine Beschleunigungsgrenzen, Jazzys Zeitparametrisierung (TOTG) bricht dann ab. Wir setzen 1,0 als Platzhalter.

PALs Nav2-Konfiguration ist im Humble-Format und nicht holonom eingestellt (DWB, `max_vel_y: 0`). Übernommen sind nur ihre Werte.

## Bekannte Eigenheiten
- **RViz im VS-Code-Terminal (Snap):** Absturz mit `libpthread`. Vorher `unset GTK_PATH` oder ein normales Terminal nehmen.
- **`move_group` beim Beenden:** Segfault (Exit-Code -11) nur beim Herunterfahren, harmlos.
- **Loopback-Simulator:** Er ist ein einzelner Python-Knoten. Der Scan ist deshalb grob eingestellt (5 m, 3°, 5 Hz), sonst fährt der Roboter langsamer als befohlen.

## Lizenz
Apache-2.0 (siehe `package.xml`). Die PAL-Pakete haben ihre eigenen Lizenzen.
