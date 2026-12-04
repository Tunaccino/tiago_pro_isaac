# Checkliste: TIAGo Pro in Isaac Sim 6.2 importieren

Für den ersten Import im Lab. Reihenfolge einhalten, jeder Schritt baut auf dem vorigen auf.
Die Bezeichnungen im Isaac-UI können je nach Version leicht abweichen.

## 0. Vorbereitung (ROS-Seite)
- [ ] Workspace bauen und sourcen (siehe `NOTIZEN.md`).
- [ ] URDF exportieren:
  ```bash
  cd ~/tiago_pro_ws/src/tiago_pro_isaac
  ros2 run tiago_pro_isaac export_urdf.py
  ```
  Ergebnis: `isaac_export/tiago_pro.urdf` plus `isaac_export/meshes/` (39 STL-Dateien, ca. 8 MB). Den ganzen Ordner auf den Lab-Rechner kopieren, die Mesh-Pfade sind relativ.

## 1. URDF importieren, zuerst mit „Fix Base Link“
- [ ] `isaac_export/tiago_pro.urdf` mit dem URDF-Importer laden.
- [ ] **Fix Base Link an.** Die Basis bleibt festgehalten, bis Arme und MoveIt laufen (siehe Abschnitt 8).
- [ ] Feste Gelenke nicht zusammenführen („Merge Fixed Joints“ aus), damit die Gliedstruktur der URDF erhalten bleibt (Werkzeug- und Kamera-Frames).
- [ ] Physikrate prüfen (Physics Scene → Time Steps Per Second). Erwartet: **60**, passend zu `update_rate: 60` in `config/controllers.yaml`.
  - **Entscheidung:** vorerst 60 Hz Physik und 60 Hz Controller. Isaac kappt höhere `update_rate`-Werte ohnehin auf die Physikrate. 60 ist Isaacs Standard, im Scene muss also nichts geändert werden. Für positionsgeregelte Arme reicht das, weil PhysX die Antriebe in jedem Physikschritt selbst regelt.
  - **Wann ändern:** Wenn Greifen oder Kontakte instabil sind (Objekte rutschen, zittern), die Physikrate erhöhen (z. B. 120 Hz) und `update_rate` auf denselben Wert setzen. Das kostet Rechenzeit pro Simulationssekunde.

## 2. Antriebe: Arme, Torso, Kopf und Greifer mit Steifigkeit > 0
Isaac wählt die ros2_control-Schnittstelle nach dem Antrieb: Steifigkeit > 0 → `position`, nur Dämpfung → `velocity`, keins → `effort`. Unsere Controller kommandieren `position`.
- [ ] Steifigkeit > 0 (plus etwas Dämpfung) für:
  - `torso_lift_joint`
  - `head_1_joint`, `head_2_joint`
  - `arm_left_1_joint` … `arm_left_7_joint`, `arm_right_1_joint` … `arm_right_7_joint`
  - `gripper_left_finger_joint`, `gripper_right_finger_joint`
- [ ] Zittern die Gelenke, die Dämpfung erhöhen. Laufen sie dem Ziel deutlich hinterher, die Steifigkeit erhöhen.
- [ ] Räder (`wheel_*_joint`, `continuous`) nicht anfassen. Isaacs ros2_control unterstützt sie nicht.

## 3. Mimic-Gelenke der Greifer prüfen
Pro Greifer folgen 7 Gelenke `gripper_*_finger_joint`:
`gripper_*_{inner,outer}_finger_{left,right}_joint` und `gripper_*_fingertip_{left,right}_joint` (Faktor ±8.28), `gripper_*_finger_right_joint` (Faktor 0.22).
- [ ] Im USD sind die 14 Gelenke als Mimic-Gelenke angelegt (mit diesen Faktoren).
- [ ] Sie haben keinen eigenen Antrieb mit Steifigkeit, sonst arbeitet der Antrieb gegen die Kopplung.
- [ ] Beim Greifer-Test (Abschnitt 7) bewegen sich alle Finger mit.

## 4. Gelenknamen identisch zur URDF
`config/controllers.yaml` und MoveIt arbeiten mit den URDF-Namen.
- [ ] Die Gelenk-Prims im USD heißen genau wie in der URDF (alle Namen bestehen nur aus `a-z`, `0-9`, `_`, der Importer sollte nichts umbenennen).
- [ ] Gegenprobe nach Abschnitt 6: `ros2 control list_hardware_interfaces` zeigt `<gelenk>/position` mit den URDF-Namen.

## 5. Action Graph
- [ ] **Clock:** Playback-Tick → ROS2 Publish Clock (`/clock`). Alle ROS-Knoten laufen mit `use_sim_time:=true`.
- [ ] **ROS2ControlManager:** Robot-Prim = TIAGo Pro, Parameterdatei = `config/controllers.yaml` aus diesem Paket. Isaac startet damit den Controller Manager und baut den ros2_control-Block aus dem USD.
- [ ] **publishRobotDescription aus.** `/robot_description` kommt von unserem `robot_state_publisher`, zwei Quellen würden sich überschreiben.

## 6. ROS-Seite starten
```bash
ros2 launch tiago_pro_isaac moveit.launch.py hardware:=isaac
```
- Entspricht `bringup.launch.py hardware:=isaac navigation:=false`.
- Startet `robot_state_publisher` (URDF ohne ros2_control-Block), Spawner, `move_group` und RViz (`config/tiago_pro.rviz`, Fixed Frame `base_footprint`), alle mit `use_sim_time:=true`. Keinen eigenen Controller Manager.
- Der Spawner wartet, bis Isaac läuft (Play), und aktiviert dann die Controller. Die Reihenfolge Isaac/ROS ist egal.

## 7. Tests (in dieser Reihenfolge)
- [ ] Clock kommt an: `ros2 topic echo /clock --once`
- [ ] Schnittstellen: `ros2 control list_hardware_interfaces` → `position`-Kommandos für die 19 Gelenke aus Abschnitt 2.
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

## 8. Basis: zuerst festgehalten, mobile Basis kommt später
- Solange „Fix Base Link“ an ist, bewegt sich die Basis nicht. Das reicht für MoveIt.
- Die mobile Basis (Nav2) ist ein eigener Schritt: Räder sind `continuous` und laufen nicht über Isaacs ros2_control. Geplant ist zuerst eine vereinfachte holonome Basis.
- Später Arme und Basis zusammen:
  ```bash
  ros2 launch tiago_pro_isaac bringup.launch.py hardware:=isaac            # AMCL mit Karte
  ros2 launch tiago_pro_isaac bringup.launch.py hardware:=isaac slam:=true # slam_toolbox
  ```
  - Isaac muss dann liefern: `/odom`, TF `odom→base_footprint`, Scan (Abschnitt 9) und `/cmd_vel` (Twist) annehmen.
  - Bis das TF `odom→base_link` da ist, hängt die Navigation in der Aktivierung. Ohne `/clock` steht die Sim-Zeit, der 60-s-Timeout läuft also nicht ab. Ob Isaac oder ROS zuerst startet, ist egal (lokal ohne Isaac geprüft am 03.12.).
  - AMCL braucht danach eine Startpose (RViz „2D Pose Estimate“ oder `nav2_goal_test.py --ros-args -p use_sim_time:=true`).

## 9. Laser in Isaac (Entscheidung offen)
Lokal liefert `nav2_loopback_sim` einen 360°-Scan auf `/scan` im Frame `virtual_base_laser_link` (`launch/nav2_loopback.launch.py`). In Isaac kommt der Scan aus Lidar-Sensoren. Der echte Roboter hat zwei SICK-Laser an diagonal gegenüberliegenden Ecken, beide kopfüber montiert (roll = π). PAL führt sie mit `ira_laser_tools` zu einem Scan zusammen.

- **(a) Ein 360°-Lidar an `virtual_base_laser_link`**
  - Nav2 bleibt unverändert: ein Topic `/scan`, wie beim Loopback-Test.
  - Weniger realistisch. Prüfen, ob der Roboter selbst (Säule, Verkleidung) Strahlen verdeckt. Falls ja, den Roboter für den Lidar ausblenden oder die Höhe anpassen.
- **(b) Zwei Lidare an `base_front_laser_link` und `base_rear_laser_link`**
  - Realistisch, wie PAL: Topics `/scan_front_raw` und `/scan_rear_raw`. Die Frames sind über TF richtig orientiert, auch kopfüber.
  - Nav2 anpassen: zwei Quellen in beiden Costmaps (Vorlage: PALs `omni_base_2dnav/config/nav_public_sim.yaml`) und im `collision_monitor`.
  - AMCL nimmt nur ein `scan_topic`: entweder nur den vorderen Laser oder einen Scan-Merger (`ira_laser_tools` ist hier nicht installiert).

Entscheidung: offen.
