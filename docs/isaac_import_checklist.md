# Checkliste: TIAGo Pro in Isaac Sim 6.2 importieren

> **Stand 11.12.2026:** Teilweise überholt. Isaacs `ROS2ControlManager` wird nicht genutzt, ros2_control läuft auf der ROS-Seite (`JointStateTopicSystem`), und die Basis fährt über `/isaac_base_commands`. Aktueller Aufbau und Nachbau: [isaac_lab_2026-12-11.md](isaac_lab_2026-12-11.md).

Für den Import im Lab. Reihenfolge einhalten, jeder Schritt baut auf dem vorigen auf.
Zeitplan und Rückfallpläne: `docs/lab_runbook.md`. Hintergrund zur Basis: `docs/base_strategy.md`.

**[prüfen]** markiert Annahmen, die lokal nicht testbar waren (Isaac läuft hier nicht): UI-Bezeichnungen, Knotennamen im Action Graph und das Verhalten von Isaac 6.2. Alles andere ist geprüft oder folgt direkt aus der URDF.

## 0. Vorbereitung (ROS-Seite)
- [ ] Workspace aufbauen (README): `scripts/setup_workspace.sh ~/tiago_pro_ws`
- [ ] Beide URDF-Varianten exportieren (teilen sich `isaac_export/meshes/`, 39 STL-Dateien, ca. 8 MB):
  ```bash
  cd ~/tiago_pro_ws/src/tiago_pro_isaac
  ros2 run tiago_pro_isaac export_urdf.py                  # tiago_pro.urdf (Basis auf Rädern)
  ros2 run tiago_pro_isaac export_urdf.py --virtual-base   # tiago_pro_virtual_base.urdf
  ```
- [ ] Gleiche ROS-Umgebung für Isaac und alle Terminals: `source /opt/ros/jazzy/setup.bash`, derselbe `ROS_DOMAIN_ID`, Standard-RMW (`rmw_fastrtps_cpp`). Isaac aus so einem Terminal starten. **[prüfen]** ob Isaac 6.2 damit die System-Jazzy-Bibliotheken nimmt oder seine eigenen (beides sollte gehen).

## 1. URDF importieren, mit „Fix Base Link“
- [ ] **`isaac_export/tiago_pro_virtual_base.urdf`** mit dem URDF-Importer laden. Sie ist für die Arme gleichwertig und spart später einen zweiten Import für die Basis (Abschnitt 8).
  - Rückfall, wenn diese Variante Probleme macht: `tiago_pro.urdf`. Dann ist die Basis fest, Arme, Kamera und MoveIt gehen trotzdem.
- [ ] **Fix Base Link an.** Bei der Virtuelle-Basis-Variante ist der Wurzel-Link `world`, die Basis hängt über drei Gelenke daran. **[prüfen]** ob der Importer `world` wie erwartet als festen Anker nimmt (im Stage: Articulation Root, ein festes Gelenk zur Welt).
- [ ] Feste Gelenke nicht zusammenführen („Merge Fixed Joints“ aus), damit die Gliedstruktur der URDF erhalten bleibt (Werkzeug-, Kamera- und Laser-Frames).
- [ ] Physikrate prüfen (Physics Scene → Time Steps Per Second). Erwartet: **60**, passend zu `update_rate: 60` in `config/controllers.yaml`.
  - **Entscheidung:** vorerst 60 Hz Physik und 60 Hz Controller. Isaac kappt höhere `update_rate`-Werte ohnehin auf die Physikrate. 60 ist Isaacs Standard, im Scene muss also nichts geändert werden. Für positionsgeregelte Arme reicht das, weil PhysX die Antriebe in jedem Physikschritt selbst regelt.
  - **Wann ändern:** Wenn Greifen oder Kontakte instabil sind (Objekte rutschen, zittern), die Physikrate erhöhen (z. B. 120 Hz) und `update_rate` auf denselben Wert setzen. Das kostet Rechenzeit pro Simulationssekunde.
- [ ] USD-Szene speichern.

## 2. Antriebe
Isaac wählt die ros2_control-Schnittstelle nach dem Antrieb: Steifigkeit > 0 → `position`, nur Dämpfung → `velocity`, keins → `effort`.
- [ ] **Position** (Steifigkeit > 0, plus etwas Dämpfung) für:
  - `torso_lift_joint`
  - `head_1_joint`, `head_2_joint`
  - `arm_left_1_joint` … `arm_left_7_joint`, `arm_right_1_joint` … `arm_right_7_joint`
  - `gripper_left_finger_joint`, `gripper_right_finger_joint`
- [ ] Zittern die Gelenke, die Dämpfung erhöhen. Laufen sie dem Ziel deutlich hinterher, die Steifigkeit erhöhen.
- [ ] **Velocity** (Steifigkeit 0, nur Dämpfung) für die virtuelle Basis:
  - `virtual_x_joint`, `virtual_y_joint`: Dämpfung 1e4, Max. Kraft 1e4
  - `virtual_yaw_joint`: Dämpfung 1e3, Max. Kraft 1e4
  - Herleitung: Der Roboter wiegt 62,5 kg. 1 m/s² braucht rund 65 N, bei Dämpfung 1e4 bleibt der Geschwindigkeitsfehler unter 1 cm/s.
  - **[prüfen]** Einheit der Dämpfung beim Drehgelenk (Isaac rechnet Winkel-Antriebe pro Grad). Folgt die Drehung schlecht, Dämpfung erhöhen.
- [ ] Räder nicht anfassen. In der Virtuelle-Basis-Variante sind sie starr und ohne Kollision. In `tiago_pro.urdf` sind sie `continuous`, und das unterstützt Isaacs ros2_control nicht.

## 3. Mimic-Gelenke der Greifer prüfen
Pro Greifer folgen 7 Gelenke `gripper_*_finger_joint`:
`gripper_*_{inner,outer}_finger_{left,right}_joint` und `gripper_*_fingertip_{left,right}_joint` (Faktor ±8.28), `gripper_*_finger_right_joint` (Faktor 0.22).
- [ ] Im USD sind die 14 Gelenke als Mimic-Gelenke angelegt (mit diesen Faktoren).
- [ ] Sie haben keinen eigenen Antrieb mit Steifigkeit, sonst arbeitet der Antrieb gegen die Kopplung. **[prüfen]** ob der Importer das schon so anlegt.
- [ ] Beim Greifer-Test (Abschnitt 7) bewegen sich alle Finger mit.

## 4. Gelenknamen identisch zur URDF
`config/controllers.yaml`, MoveIt und `scripts/virtual_base_driver.py` arbeiten mit den URDF-Namen.
- [ ] Die Gelenk-Prims im USD heißen genau wie in der URDF (alle Namen bestehen nur aus `a-z`, `0-9`, `_`, der Importer sollte nichts umbenennen).
- [ ] Gegenprobe nach Abschnitt 6: `ros2 control list_hardware_interfaces` zeigt die Gelenke mit den URDF-Namen.

## 5. Action Graph
- [ ] **Clock:** Playback-Tick → ROS2 Publish Clock (`/clock`). Alle ROS-Knoten laufen mit `use_sim_time:=true`.
- [ ] **ROS2ControlManager:** Robot-Prim = TIAGo Pro, Parameterdatei = `config/controllers.yaml` aus diesem Paket. Isaac startet damit den Controller Manager und baut den ros2_control-Block aus dem USD.
- [ ] **publishRobotDescription aus.** `/robot_description` kommt von unserem `robot_state_publisher`, zwei Quellen würden sich überschreiben.
- [ ] **TF: Isaac sendet keine Roboterteile.** Keinen „ROS2 Publish Transform Tree“ für den Roboter anlegen.
  - Die Gelenk-TFs kommen vom `robot_state_publisher` aus `/joint_states`. Doppelte Quellen würden sich überschreiben.
  - AIS-Bonn berichtet außerdem, dass Isaacs automatische TF-Ausgabe aller Links RViz stark ausbremst.
  - Die einzige TF der Basis ist `odom→base_footprint`. Die sendet `virtual_base_driver.py` (Abschnitt 8), im Rückfallweg ein „ROS2 Publish Raw Transform Tree“ (`docs/base_strategy.md`).
- [ ] USD-Szene speichern.

## 6. ROS-Seite starten
```bash
ros2 launch tiago_pro_isaac moveit.launch.py hardware:=isaac
```
- Entspricht `bringup.launch.py hardware:=isaac navigation:=false`.
- Startet `robot_state_publisher` (URDF ohne ros2_control-Block), Spawner, `move_group` und RViz (`config/tiago_pro.rviz`, Fixed Frame `base_footprint`), alle mit `use_sim_time:=true`. Keinen eigenen Controller Manager.
- Der Spawner wartet, bis Isaac läuft (Play), und aktiviert dann die Controller. Die Reihenfolge Isaac/ROS ist egal.

## 7. Tests (in dieser Reihenfolge)
- [ ] Clock kommt an: `ros2 topic echo /clock --once`
- [ ] Schnittstellen: `ros2 control list_hardware_interfaces` → `position`-Kommandos für die 19 Gelenke aus Abschnitt 2. Bei der Virtuelle-Basis-Variante zusätzlich `virtual_x_joint/velocity`, `virtual_y_joint/velocity`, `virtual_yaw_joint/velocity`.
- [ ] Controller: `ros2 control list_controllers` → `joint_state_broadcaster` und 6 `JointTrajectoryController`, alle `active`.
- [ ] Test-Trajektorie ohne MoveIt, Torso 20 cm hoch:
  ```bash
  ros2 action send_goal /torso_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: [torso_lift_joint], points: [{positions: [0.2], time_from_start: {sec: 3}}]}}"
  ```
- [ ] Greifer öffnen (prüft auch die Mimic-Gelenke):
  ```bash
  ros2 action send_goal /gripper_left_controller/follow_joint_trajectory \
    control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: [gripper_left_finger_joint], points: [{positions: [0.07], time_from_start: {sec: 2}}]}}"
  ```
- [ ] MoveIt per Skript, beide Arme nacheinander:
  ```bash
  ros2 run tiago_pro_isaac moveit_goal_test.py --ros-args -p use_sim_time:=true
  ```
- [ ] MoveIt: in RViz für `arm_left` ein Ziel ziehen, „Plan & Execute“.
  - Startpose nach dem Import ist die Nullpose (nicht PALs `home` wie bei Mock). Sie ist laut MoveIt kollisionsfrei (geprüft am 02.12.).
  - Erwartete Warnung: „complete state … not yet known. Missing wheel_*“, weil die Räder nicht über ros2_control laufen. Planen und Ausführen klappen trotzdem (mit Mock ohne Räder getestet am 02.12.).

## 8. Basis: virtuelle Basis über ros2_control
Hintergrund und Rückfallweg (Action Graph): `docs/base_strategy.md`.
- Die Räder sind in der URDF reine Zylinder ohne Rollen, seitliches Fahren ist damit physikalisch nicht möglich.
- Deshalb hängt die Basis an `world → virtual_x_joint → virtual_y_joint → virtual_yaw_joint → base_footprint`.
- Isaacs ros2_control fährt die drei Gelenke mit `virtual_base_controller` (Geschwindigkeit).
- `scripts/virtual_base_driver.py` dreht `/cmd_vel` in den Welt-Frame und berechnet `/odom` sowie TF `odom→base_footprint` aus `/joint_states`.
- Im Action Graph ist für die Basis nichts zu tun.

- [ ] Voraussetzung: Import der Virtuelle-Basis-Variante (Abschnitt 1) und Velocity-Antriebe (Abschnitt 2).
- [ ] ROS-Seite mit Basis starten (ersetzt den Start aus Abschnitt 6):
  ```bash
  ros2 launch tiago_pro_isaac bringup.launch.py hardware:=isaac virtual_base:=true slam:=true
  ```
- [ ] `ros2 control list_controllers` → zusätzlich `virtual_base_controller` `active`.
- [ ] Fahrtest ohne Nav2, 0,2 m/s vorwärts, nach Strg+C stoppt die Basis nach 0,5 s:
  ```bash
  ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
  ```
  Danach seitwärts (`linear: {y: 0.2}`) und drehen (`angular: {z: 0.5}`).
  - Wichtig: Nach einer Drehung muss „vorwärts“ weiter in Blickrichtung des Roboters gehen. Das prüft die Umrechnung in den Welt-Frame.
- [ ] Odometrie: `ros2 topic echo /odom --once` und `ros2 run tf2_ros tf2_echo odom base_footprint` passen zur Bewegung in Isaac.
- [ ] Grenzen:
  - `virtual_yaw_joint` reicht nur ±6,28 rad, also eine volle Umdrehung in jede Richtung. Dreht der Roboter weiter, bleibt er am Anschlag stehen. Dann die Simulation zurücksetzen (Stop/Play).
  - Die Schubgelenke reichen ±50 m.
- [ ] Bis das TF `odom→base_link` da ist, hängt Nav2 in der Aktivierung. Ohne `/clock` steht die Sim-Zeit, der 60-s-Timeout läuft also nicht ab. Ob Isaac oder ROS zuerst startet, ist egal (lokal ohne Isaac geprüft am 03.12.).
- [ ] Mit Karte statt SLAM braucht AMCL eine Startpose (RViz „2D Pose Estimate“).

## 9. Laser: ein Lidar vorne (Entscheidung 10.12.)
- **Warum nicht 360° in der Mitte:** Lokal liefert `nav2_loopback_sim` einen 360°-Scan im Frame `virtual_base_laser_link`. Für Isaac taugt dieser Frame nicht. Strahlverfolgung gegen die URDF-Meshes (Nullpose): Alle 360 waagerechten Strahlen von dort treffen nach 0,16–0,35 m den `base_link` (Visual und Kollision). Der Punkt liegt in der Verkleidung.
- **Echte Laserposition:** `base_front_laser_link` sieht ohne das eigene Gehäuse 280° frei. Das passt zum 270°-SICK (TiM571).

- [ ] Lidar-Prim als Kind von `base_front_laser_link` anlegen, lokale Transformation = Identität.
  - Der Frame hängt kopfüber (roll = π, gier = −45°). Das ist richtig so, TF kennt die Lage.
- [ ] 2D-Lidar mit 270° (−135° … +135°), Reichweite 0,05–25 m.
  - **[prüfen]** ob Isaac 6.2 eine SICK-Konfiguration für das RTX-Lidar mitbringt (z. B. TiM781, ebenfalls 270°). Sonst eine 2D-Beispielkonfiguration nehmen.
- [ ] Gehäuse ausblenden: Das Visual-Mesh von `base_front_laser_link` umschließt den Sensorursprung (in der Strahlverfolgung trifft jeder Strahl nach 2 cm das eigene Gehäuse).
  - Visual-Prim unsichtbar schalten und Kollision deaktivieren.
  - **[prüfen]** ob das RTX-Lidar unsichtbare Prims ignoriert.
- [ ] Action Graph: Playback-Tick → Isaac Create Render Product (Lidar-Prim) → ROS2 RTX Lidar Helper: Typ `laser_scan`, Topic `scan`, frameId `base_front_laser_link`. **[prüfen]** Knotennamen.
- [ ] `nav2_params.yaml` bleibt unverändert. Costmaps, `collision_monitor`, AMCL und `slam_toolbox` lesen `/scan`, die Lage kommt aus TF.
  - Der Laser liegt 0,21 m über dem Boden, das liegt im Höhenfenster des `collision_monitor` (0,15–2 m).
  - Hinten ist der Roboter blind. Für den ersten SLAM-Test reicht das.
- [ ] Prüfen in RViz (Fixed Frame `odom` oder `map`): Der Scan liegt auf den Wänden der Szene, auch beim Drehen des Roboters.
  - Rückfall, falls er gespiegelt erscheint, weil das Lidar die Kopfüber-Lage anders auslegt: Lidar-Prim um 180° um X drehen und einen aufrechten Frame dazu veröffentlichen:
    ```bash
    ros2 run tf2_ros static_transform_publisher --frame-id base_front_laser_link \
      --child-frame-id base_front_laser_upright --roll 3.14159 --ros-args -p use_sim_time:=true
    ```
    Dann frameId `base_front_laser_upright`.
- Später (b): zweites Lidar hinten auf `/scan_rear_raw`, dann zwei Quellen in Costmaps und `collision_monitor` (Vorlage: PALs `omni_base_2dnav/config/nav_public_sim.yaml`).

## 10. Kopfkamera (RealSense D435)
Werte aus PALs Gazebo-Kamera in `tiago_pro.urdf.xacro`: Bildgröße, Sichtfeld, Bildrate, Reichweite und Topics.
- **Frame:** Die URDF hat keine optischen Frames. Am echten Roboter kommen `head_front_camera_color_optical_frame` und `…_depth_optical_frame` vom RealSense-Treiber.
- **Wir nehmen `head_front_camera_color_eye_frame`.** Er existiert in TF und hat die optische Ausrichtung: `rpy = (−π/2, 0, −π/2)` relativ zu `head_front_camera_link`, also z nach vorn, x nach rechts, y nach unten.

- [ ] Kamera-Prim als Kind von `head_front_camera_color_eye_frame` anlegen, Position 0, **Drehung 180° um X**.
  - Grund: Eine USD-Kamera blickt entlang −Z mit +Y nach oben, der optische Frame entlang +Z mit +Y nach unten. Eine Drehung um 180° um X bildet das eine auf das andere ab.
- [ ] Bild: 640 × 480, 30 Hz. Sichtfeld horizontal 85,2° (wie PAL in Gazebo). Clipping 0,1–10 m.
  - Mit der Standard-Blende (Horizontal Aperture 20,955 mm): Focal Length = 20,955 / (2 · tan 42,6°) = **11,39 mm**, Vertical Aperture = 20,955 · 480/640 = **15,72 mm**.
- [ ] Action Graph: Playback-Tick → Isaac Create Render Product (Kamera-Prim, 640 × 480). Daran hängen, alle mit frameId `head_front_camera_color_eye_frame`:

  | Knoten | Typ | Topic |
  |---|---|---|
  | ROS2 Camera Helper | `rgb` | `head_front_camera/color/image_raw` |
  | ROS2 Camera Info Helper | – | `head_front_camera/color/camera_info` |
  | ROS2 Camera Helper | `depth` | `head_front_camera/depth/image_rect_raw` |
  | ROS2 Camera Info Helper | – | `head_front_camera/depth/camera_info` |
  | ROS2 Camera Helper (optional) | `depth_pcl` | `head_front_camera/depth/color/points` |

  - Die Tiefe kommt aus derselben Kamera, ist also schon auf das Farbbild ausgerichtet. Beide `camera_info` sind deshalb gleich.
  - **[prüfen]** Knotennamen, und ob `camera_info` in 6.2 einen eigenen Helper braucht.
- [ ] Prüfen:
  - `ros2 topic hz /head_front_camera/color/image_raw` liefert ungefähr die Renderrate.
  - `ros2 topic echo --once /head_front_camera/color/camera_info --field header` zeigt den richtigen Frame.
  - In RViz das Display „Kopfkamera“ einschalten (ist standardmäßig aus). Das Bild zeigt, was der Kopf in Isaac sieht, oben ist oben.
  - Punktwolke (falls angelegt) in RViz: liegt auf den Objekten der Szene.
- [ ] USD-Szene speichern.
