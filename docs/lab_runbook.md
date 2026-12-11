# Ablaufplan Lab-Tag (Agistri, Isaac Sim 6.2, 6 h)

> **Stand 11.12.2026:** Teilweise überholt. Isaacs `ROS2ControlManager` wird nicht genutzt, ros2_control läuft auf der ROS-Seite (`JointStateTopicSystem`), und die Basis fährt über `/isaac_base_commands`. Aktueller Aufbau und Nachbau: [isaac_lab_2026-12-11.md](isaac_lab_2026-12-11.md).

Priorität: (1) Arme mit MoveIt in Isaac, (2) Kameradaten über ROS 2, (3) Basis und Nav2, (4) Video und Doku.
Details zu jedem Isaac-Schritt: `docs/isaac_import_checklist.md` (Abschnittsnummern unten). Basis: `docs/base_strategy.md`.

**Regeln für den Tag**
- Jeder Block hat ein Zeitfenster. Hängt etwas länger als 20 Minuten, den Rückfallplan nehmen und weitermachen. Die Priorität geht vor Vollständigkeit.
- Nach jedem Meilenstein die USD-Szene speichern (unten mit 💾 markiert) und einen kurzen Videoclip aufnehmen (🎬). Dann ist am Ende nichts verloren.
- In jedem Terminal dieselbe ROS-Umgebung. Isaac aus so einem Terminal starten:
  ```bash
  source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID=42                        # im Lab mit niemandem teilen
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST # Jazzy: nur dieser Rechner
  source ~/tiago_pro_ws/install/setup.bash       # sobald gebaut
  ```
- **[prüfen]** markiert Annahmen über Isaac 6.2, die lokal nicht testbar waren.

---

## 0:00–1:00 Agistri prüfen und Workspace aufbauen

**0:00–0:10 Rechner prüfen**
```bash
lsb_release -ds; nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv
ls /opt/ros; free -h; nproc; df -h ~
```
- Erwartet: Ubuntu 24.04 (oder 22.04), RTX-GPU, `jazzy` in `/opt/ros`.
- Klären: Wo liegt Isaac Sim 6.2 (Startskript `isaac-sim.sh`)? Gibt es `~/tiago_pro_ws` schon (dann einen anderen Pfad nehmen)?
- **Rückfall:** Kein ROS Jazzy → die Installation braucht sudo. Laborverantwortliche fragen, sonst Isaacs mitgelieferte ROS-Bibliotheken nutzen **[prüfen]**. Ohne ROS auf dem Rechner bleibt nur Priorität (1) mit Isaac allein.

**0:10–0:40 Workspace**
```bash
git clone https://github.com/Tunaccino/tiago_pro_isaac.git ~/tiago_pro_ws/src/tiago_pro_isaac
~/tiago_pro_ws/src/tiago_pro_isaac/scripts/setup_workspace.sh ~/tiago_pro_ws --jobs 4
```
- Das Skript gibt fehlende sudo-Schritte aus (`rosdep init`, `rosdep install …`). Diese selbst ausführen, dann das Skript erneut starten.
- `--jobs`: etwa 1 Job pro 2 GB freiem RAM (`free -h`).
- **Prüfpunkt:** Zusammenfassung ohne Fehler, `colcon build` fertig.
- **Rückfall:**
  - Build bricht wegen RAM ab → `--jobs 2`.
  - `rosdep` kann Schlüssel nicht auflösen → `rosdep install --from-paths src --ignore-src -y -r` (überspringt die fehlenden) und den Build-Fehler gezielt lesen.

**0:40–1:00 Gegentest ohne Isaac und URDF-Export**
```bash
ros2 launch tiago_pro_isaac bringup.launch.py rviz:=false &
sleep 20
ros2 run tiago_pro_isaac nav2_goal_test.py     # erwartet: ALLE ZIELE ERREICHT
ros2 run tiago_pro_isaac moveit_goal_test.py   # erwartet: ALLE ARME ERREICHT
kill %1
cd ~/tiago_pro_ws/src/tiago_pro_isaac
ros2 run tiago_pro_isaac export_urdf.py --virtual-base
ros2 run tiago_pro_isaac export_urdf.py
```
- **Prüfpunkt:** beide Tests erfolgreich. `isaac_export/` enthält `tiago_pro_virtual_base.urdf`, `tiago_pro.urdf` und `meshes/`.
- **Rückfall:** Ein Test schlägt fehl, Isaac aber nicht betroffen → notieren und weitermachen. Der Workspace ist für Isaac trotzdem nutzbar.

---

## 1:00–3:00 TIAGo importieren, Arme mit MoveIt (Priorität 1)

**1:00–1:30 Import** (Checkliste 1–4)
1. Isaac aus dem vorbereiteten Terminal starten. ROS-2-Bridge und ros2_control-Extension aktivieren (`isaacsim.ros2.bridge`, `isaacsim.ros2.control` **[prüfen]** Namen).
2. Neue Stage, Ground Plane anlegen.
3. URDF-Importer: `isaac_export/tiago_pro_virtual_base.urdf`, **Fix Base Link an**, **Merge Fixed Joints aus**.
4. Antriebe: Arme, Torso, Kopf und Greifer mit Steifigkeit > 0. Virtuelle Gelenke: Steifigkeit 0, Dämpfung 1e4 / 1e4 / 1e3 (Checkliste 2).
5. Mimic-Gelenke und Gelenknamen prüfen (Checkliste 3, 4).
6. Play: Der Roboter steht still, nichts fällt oder zittert.
- 💾 `~/isaac_scenes/tiago_pro_10_import.usd`
- **Rückfall:** Probleme mit `world` oder den virtuellen Gelenken (Roboter fliegt weg, Import-Fehler) → `tiago_pro.urdf` importieren, Basis bleibt fest. Priorität (3) entfällt dann bis auf den lokalen Nav2-Test.

**1:30–2:15 Action Graph und ros2_control** (Checkliste 5–7)
1. Action Graph: ROS2 Publish Clock, ROS2ControlManager mit `~/tiago_pro_ws/src/tiago_pro_isaac/config/controllers.yaml`, publishRobotDescription aus, kein TF-Publisher für den Roboter.
2. Play, dann ROS-Seite:
   ```bash
   ros2 launch tiago_pro_isaac moveit.launch.py hardware:=isaac
   ```
3. Tests:
   ```bash
   ros2 topic echo /clock --once
   ros2 control list_hardware_interfaces   # 19 x position, bei virtueller Basis 3 x velocity
   ros2 control list_controllers           # 7 active
   ```
   Danach Torso- und Greifer-Trajektorie (Checkliste 7).
- 💾 `~/isaac_scenes/tiago_pro_20_ros2_control.usd`
- **Prüfpunkt:** Torso fährt 20 cm hoch, Greifer öffnet sich mit allen Fingern.
- **Rückfall:**
  - Controller nicht `active`: Gelenknamen in `list_hardware_interfaces` mit `controllers.yaml` vergleichen. Schnittstelle `position` vorhanden (Steifigkeit > 0)? `use_sim_time` und `/clock` da?
  - Zittern oder Nachlaufen: Antriebswerte anpassen (Checkliste 2).
  - ROS2ControlManager nicht verfügbar: Werte von `ros2 control` und die Fehlermeldung notieren. Arme dann nur in Isaac über die Gelenk-Slider zeigen, MoveIt lokal mit Mock. Diesen Block nicht über 2:30 hinaus ziehen.

**2:15–3:00 MoveIt**
```bash
ros2 run tiago_pro_isaac moveit_goal_test.py --ros-args -p use_sim_time:=true   # ALLE ARME ERREICHT
```
- In RViz für `arm_left` ein Ziel ziehen, „Plan & Execute“ (Checkliste 7).
- 🎬 Clip 1: RViz und Isaac nebeneinander, ein Arm fährt per MoveIt.
- 💾 `~/isaac_scenes/tiago_pro_30_moveit.usd`
- **Prüfpunkt:** beide Arme `SUCCEEDED`, Bewegung in Isaac sichtbar.
- **Rückfall:** Planen klappt, Ausführen nicht → `ros2 control list_controllers` und Toleranzen prüfen (`max_error` aus dem Skript notieren). Notfalls Clip mit Plan-Anzeige in RViz und Torso-/Greifer-Bewegung.

---

## 3:00–4:00 Kamera (Priorität 2) (Checkliste 10)
1. Kamera-Prim unter `head_front_camera_color_eye_frame`: Drehung 180° um X, Focal Length 11,39 mm, Aperture 20,955 / 15,72 mm, Clipping 0,1–10 m.
2. Action Graph: Render Product 640 × 480, Camera Helper `rgb` und `depth`, Camera Info. Topics und frameId wie in Checkliste 10.
3. Prüfen:
   ```bash
   ros2 topic hz /head_front_camera/color/image_raw
   ros2 topic echo --once /head_front_camera/color/camera_info --field header
   ```
   In RViz das Display „Kopfkamera“ einschalten.
- 🎬 Clip 2: Kopf über `head_controller` drehen, das Kamerabild in RViz folgt:
  ```bash
  ros2 action send_goal /head_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: [head_1_joint, head_2_joint], points: [{positions: [0.6, -0.3], time_from_start: {sec: 2}}]}}"
  ```
- 💾 `~/isaac_scenes/tiago_pro_40_kamera.usd`
- **Prüfpunkt:** Bild und Tiefe kommen an, Bild steht richtig herum.
- **Rückfall:**
  - Bild gedreht oder gespiegelt → Kamera-Drehung korrigieren (Ziel: blickt entlang +x von `head_front_camera_link`).
  - Tiefe macht Probleme → nur RGB und `camera_info`.
  - Ruckelt → Render Product auf 320 × 240. Focal Length und Aperture bleiben, sonst ändert sich das Sichtfeld.

---

## 4:00–5:30 Basis und Nav2 (Priorität 3)

**4:00–4:30 Basis fahren** (Checkliste 8)
```bash
ros2 launch tiago_pro_isaac bringup.launch.py hardware:=isaac virtual_base:=true slam:=true
ros2 control list_controllers                  # virtual_base_controller active
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"     # Strg+C nach 2 s
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {y: 0.2}}"
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
ros2 run tf2_ros tf2_echo odom base_footprint
```
- **Prüfpunkt:** Vorwärts, seitwärts und Drehen stimmen. Nach einer Drehung geht „vorwärts“ in Blickrichtung. `odom→base_footprint` folgt.
- **Rückfall:**
  - Kein `virtual_*_joint/velocity` in `list_hardware_interfaces` → Action-Graph-Weg (`docs/base_strategy.md`, Abschnitt 5) mit `virtual_base:=false`.
  - Kostet das länger als 30 min → Basis fest lassen. Nav2 nur lokal zeigen (`nav2_loopback.launch.py`), weiter mit Video.

**4:30–4:50 Lidar und Szene** (Checkliste 9)
1. Ein paar Wände oder Kisten um den Roboter stellen (Create → Shape → Cube, skalieren). Eine fertige Umgebung aus Isaacs Assets geht auch, falls verfügbar **[prüfen]**.
2. 2D-Lidar unter `base_front_laser_link`, 270°, Gehäuse-Prim des Lasers ausblenden, RTX Lidar Helper `laser_scan` → `scan`, frameId `base_front_laser_link`.
3. In RViz LaserScan prüfen: liegt auf den Wänden, auch beim Drehen.
- 💾 `~/isaac_scenes/tiago_pro_50_basis_lidar.usd`
- **Rückfall:** Scan gespiegelt → aufrechter Frame mit `static_transform_publisher` (Checkliste 9). Scan bleibt leer → Gehäuse noch sichtbar oder Reichweite/Konfiguration prüfen.

**4:50–5:30 SLAM und Navigation**
1. `slam_toolbox` läuft schon (`slam:=true`). In RViz „Nav2 Goal“ in freie Bereiche setzen, die Karte wächst.
2. Karte speichern:
   ```bash
   mkdir -p ~/tiago_pro_ws/src/tiago_pro_isaac/maps
   ros2 run nav2_map_server map_saver_cli -f ~/tiago_pro_ws/src/tiago_pro_isaac/maps/isaac_szene \
     --ros-args -p use_sim_time:=true
   ```
3. Optional, falls Zeit: neu starten mit Karte und AMCL, Startpose in RViz setzen, Ziel anfahren:
   ```bash
   ros2 launch tiago_pro_isaac bringup.launch.py hardware:=isaac virtual_base:=true \
     map:=$HOME/tiago_pro_ws/src/tiago_pro_isaac/maps/isaac_szene.yaml
   ```
- 🎬 Clip 3: Nav2 Goal in RViz, der Roboter fährt in Isaac (auch seitwärts), die Karte wächst.
- 💾 `~/isaac_scenes/tiago_pro_60_nav2.usd`
- **Prüfpunkt:** Mindestens ein Nav2-Ziel `SUCCEEDED` in Isaac.
- **Rückfall:**
  - Nav2 startet nicht (hängt in der Aktivierung) → `ros2 run tf2_ros tf2_echo odom base_link` prüfen, kommt `/clock`?
  - Planner findet keinen Weg → Ziel näher setzen. `allow_unknown` ist an, unbekannte Bereiche sind erlaubt.

---

## 5:30–6:00 Video, Commit, Notizen (Priorität 4)
1. **Video:** die Clips 1–3 zusammen, notfalls einzeln.
   - Aufnahme mit GNOME-Bildschirmaufnahme (`Strg+Alt+Umschalt+R`), OBS oder Isaacs Movie Capture, je nachdem, was auf Agistri läuft **[prüfen]**.
2. **Commit auf Agistri:**
   ```bash
   cd ~/tiago_pro_ws/src/tiago_pro_isaac
   git status
   git add maps docs config scripts launch
   git commit -m "Lab-Tag: ..."
   ```
   - USD-Szenen nur hinzufügen, wenn eine Datei unter 100 MB liegt (GitHub-Grenze), z. B. nach `isaac/`. Sonst auf einen USB-Stick.
3. **Notizen** (in `NOTIZEN.md` übertragen):
   - tatsächliche Knotennamen in Isaac 6.2
   - verwendete Antriebswerte
   - was von den **[prüfen]**-Punkten zutraf
   - Fehler und Lösungen
   - welche Rückfallpläne nötig waren
4. **Mitnehmen:** USD-Dateien, Karte, Videoclips, Commit (Push oder `git bundle create ~/tiago_lab.bundle --all` auf den Stick).
