# Basis-Strategie für Isaac Sim

> **Stand 11.12.2026:** Teilweise überholt. Isaacs `ROS2ControlManager` wird nicht genutzt, ros2_control läuft auf der ROS-Seite (`JointStateTopicSystem`), und die Basis fährt über `/isaac_base_commands`. Aktueller Aufbau und Nachbau: [isaac_lab_2026-12-11.md](isaac_lab_2026-12-11.md).

Wie die holonome Basis des TIAGo Pro in Isaac Sim 6.2 fährt, ohne die Mecanum-Räder physikalisch nachzubauen.
Kurzfassung:
- Die Basis hängt an drei virtuellen Gelenken (x, y, Gier).
- Isaacs ros2_control fährt sie per Geschwindigkeit.
- Ein kleiner ROS-Knoten dreht `/cmd_vel` in den Welt-Frame und liefert die Odometrie.

**[prüfen]** markiert Annahmen über Isaac 6.2, die lokal nicht testbar waren.

## 1. Ausgangslage
- **Räder in der URDF** (`export_urdf.py`, geprüft 10.12.): Die vier `wheel_*_link` haben als Kollision einen glatten Zylinder (Radius 0,0762 m, Breite 0,05 m). Rollen-Links gibt es keine.
  - Ein Zylinder rollt nur in eine Richtung. Seitliches Fahren ist physikalisch nicht möglich, Drehen auf der Stelle nur mit Schlupf.
- Isaac 6.2 hat einen `HolonomicController` für Mecanum-Räder. Der braucht aber Räder mit Rollen, die es hier nicht gibt.
- Die Radgelenke sind `continuous`. Isaacs ros2_control steuert nur Dreh- und Schubgelenke mit Grenzen.

## 2. Wie AIS-Bonn das gelöst hat
Quelle: [AIS-Bonn/tiago_isaac](https://github.com/AIS-Bonn/tiago_isaac) und Schoenbach et al., *Integration of the TIAGo Robot into Isaac Sim with Mecanum Drive Modeling and Learned S-Curve Velocity Profiles*, [arXiv:2510.10273](https://arxiv.org/abs/2510.10273) (2025). Der Roboter dort ist der TIAGo++ Omni.

- **Schweres Modell:** Sie haben Mecanum-Räder neu gebaut. Jede Rolle hängt an einem Drehgelenk und hat Kollisionskugeln (nach Fraunhofers O3dyn und dem Modell `fuji_mecanum`). Das ist physikalisch genau, aber rechenintensiv.
- **Leichtes, geschwindigkeitsbasiertes Modell:**
  - Die Räder sind Attrappen.
  - Ein eigener OmniGraph-Knoten (`OgnOmnidirectionalVelocityController`, Extension `omni.tiago_omnidirectional`) dreht den Twist mit dem aktuellen Gierwinkel in den Welt-Frame.
  - Danach setzt er die Geschwindigkeit der Roboterwurzel direkt über die Python-API (`Articulation.set_linear_velocity` und `set_angular_velocity`).
  - Darüber liegt ein gelerntes S-Kurven-Profil, damit das Anfahren wie am echten Roboter aussieht.
- **TF:** Sie veröffentlichen ausgewählte TFs im Action Graph von Hand. Isaacs automatische TF-Ausgabe aller Links (mit den vielen Rollen) hat RViz stark ausgebremst.
- **Warum wir das nicht direkt übernehmen:**
  - Die Extension nutzt die Python-API der älteren Isaac-Versionen (`omni.isaac.core`). **[prüfen]** ob sie in 6.2 noch lädt.
  - Das S-Kurven-Profil ist auf einen anderen Roboter kalibriert.
  - Die Idee, den Befehl mit dem Gierwinkel in den Welt-Frame zu drehen und die Basis direkt über Geschwindigkeiten zu fahren, ist dieselbe wie unten.

## 3. Bewertung des Vorschlags „virtuelle Basis“
Kette: `world → virtual_x_joint (Schub x) → virtual_y_joint (Schub y) → virtual_yaw_joint (Dreh z) → base_footprint`, Geschwindigkeitsantriebe (nur Dämpfung).

**Dafür:**
- Nur Standardmittel von Isaac (Schub- und Drehgelenke mit Antrieb), keine eigene Extension.
- Voll holonom, auch seitwärts, unabhängig von Radkontakt und Reibung.
- Stabil: Die Basis kann nicht kippen, rutschen oder einsinken. Die Arme arbeiten wie bei fester Basis, denn ohne Befehl halten die Antriebe die Gelenke bei Geschwindigkeit 0.
- Odometrie ohne Drift: Die Gelenkpositionen sind die Pose der Basis.

**Dagegen:**
- Keine Raddynamik: kein Schlupf, keine Trägheit wie am echten Roboter. Das Anfahren begrenzen Nav2 und der `velocity_smoother` (Beschleunigungen = PALs Hardware-Grenzen).
- Stößt die Basis gegen ein Hindernis, drücken die Antriebe dagegen, statt dass der Roboter wegrutscht.
- Gier nur ±6,28 rad (eine Umdrehung je Richtung). Ein `continuous`-Gelenk wäre unbegrenzt, aber das steuert Isaacs ros2_control nicht.

**Die Drehung von `/cmd_vel` ist nötig und richtig:**
- x und y wirken im Welt-Frame, `/cmd_vel` ist im Roboter-Frame.
- Es gilt `v_welt = R(ψ) · v_roboter`, also `vx_w = cos ψ · vx − sin ψ · vy` und `vy_w = sin ψ · vx + cos ψ · vy`.
- Die Gier-Drehung zuerst in die Kette zu setzen, damit x/y im Roboter-Frame liegen, geht nicht: Dann drehte sich der Roboter um den Welt-Ursprung statt um sich selbst.

**Fazit:** Für Nav2 und die Demo ist das die beste Wahl. Für realistische Fahrdynamik später das schwere Modell von AIS-Bonn.

## 4. Umgesetzt: virtuelle Gelenke über ros2_control
Abweichung vom ursprünglichen Plan: Die Umrechnung und die Odometrie laufen nicht im Action Graph, sondern in einem ROS-Knoten. Die Gelenke fährt Isaacs ros2_control.

```
Nav2 ──/cmd_vel──► virtual_base_driver.py ──[vx_w, vy_w, wz]──► virtual_base_controller ──► Isaac (3 Gelenke)
                          ▲                                                                       │
                          └──────────────── /joint_states (joint_state_broadcaster) ◄─────────────┘
                          │
                          └──► /odom und TF odom→base_footprint
```
**Warum einfacher:**
- Im Action Graph ist für die Basis nichts zu tun. Es läuft über dieselbe ros2_control-Brücke wie die Arme, die morgen ohnehin als Erstes funktionieren muss.
- Die Logik (Drehung, Odometrie, Timeout) steht in Git statt im USD und ist lokal getestet.
- Isaac sendet keine TF. `odom→base_footprint` kommt vom Treiber, alle Roboterteile vom `robot_state_publisher`.

**Dateien:**
- `scripts/export_urdf.py --virtual-base` → `isaac_export/tiago_pro_virtual_base.urdf`:
  - virtuelle Gelenke wie oben, Grenzen ±50 m bzw. ±6,28 rad, Geschwindigkeit 1,0 m/s bzw. 2,09 rad/s (PALs Hardware-Grenzen)
  - virtuelle Links mit je 1 kg; `base_footprint` bekommt 0,1 kg, weil er als Kind eines beweglichen Gelenks ein Starrkörper sein muss
  - Räder starr und ohne Kollision, damit sie nicht am Boden reiben
  - `check_urdf` ok, 14 Mimic-Gelenke unverändert
  - nur für den Import in Isaac. `robot_state_publisher` und MoveIt bekommen weiter PALs URDF ohne `world` und virtuelle Gelenke, sonst hätte `base_footprint` zwei Eltern (die `world`-Kette und `odom` vom Treiber). Die virtuellen Gelenke in `/joint_states` ignorieren beide still (getestet).
- `config/controllers.yaml`: `virtual_base_controller` (`velocity_controllers/JointGroupVelocityController`, Gelenke in der Reihenfolge x, y, Gier). Im Mock wird er nicht gespawnt.
- `scripts/virtual_base_driver.py`:
  - `/cmd_vel` → `/virtual_base_controller/commands` mit 50 Hz; nach 0,5 s ohne `/cmd_vel` sendet er 0
  - `/joint_states` → `/odom` (Geschwindigkeit im Roboter-Frame) und TF `odom→base_footprint`
  - Der Ursprung von `odom` ist die Startpose in Isaac.
- `launch/bringup.launch.py virtual_base:=true` (nur bei `hardware:=isaac`): eigener Spawner für den Controller, damit ein Fehler dort die Arme nicht blockiert, plus Treiber.

**Lokal getestet (10.12.):**
- Mit simulierten `/joint_states` (x = 1, y = 2, Gier 90°) und `/cmd_vel` vx = 0,5:
  - Befehl `[0.0, 0.5, 0.0]`
  - `/odom` Pose (1,00 / 2,00 / 90,0°) mit vx = 0,500, vy = 0,000
  - TF gleich
  - nach dem Timeout `[0, 0, 0]`
- `bringup.launch.py hardware:=isaac virtual_base:=true` startet ohne Absturz. Der zweite Spawner wartet auf Isaacs Controller Manager, der Treiber hat `use_sim_time=True`.
- **[prüfen] morgen:**
  - Isaac legt für die drei Gelenke `velocity`-Schnittstellen an.
  - Der Importer nimmt `world` als festen Anker.
  - Die Dämpfungswerte reichen.

**Schritte in Isaac:** Checkliste, Abschnitte 1, 2 und 8.

## 5. Rückfallweg: Action Graph (ohne Treiberknoten)
Falls Isaacs ros2_control die virtuellen Gelenke nicht anbietet. Dann ROS-seitig mit `virtual_base:=false` starten. Alle Knotennamen sind **[prüfen]** (Stand Isaac 4/5).

1. **Takt und Kontext:** On Playback Tick, ROS2 Context.
2. **Befehl:** ROS2 Subscribe Twist, Topic `cmd_vel`. Ausgänge `linearVelocity`, `angularVelocity`.
3. **Pose der Basis:** Isaac Compute Odometry, chassisPrim = `base_footprint`. Ausgänge Position, Orientierung (Quaternion), lineare und Winkelgeschwindigkeit.
4. **Umrechnung:** Script Node (Extension `omni.graph.scriptnode` aktivieren) mit Eingängen `linear` (vector3d), `angular` (vector3d), `orientation` (quatd), Ausgang `velocities` (double[]):
   ```python
   import math

   def compute(db):
       x, y, z, w = db.inputs.orientation  # [prüfen] Reihenfolge, Isaac nutzt meist (x, y, z, w)
       yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
       vx, vy = db.inputs.linear[0], db.inputs.linear[1]
       db.outputs.velocities = [math.cos(yaw) * vx - math.sin(yaw) * vy,
                                math.sin(yaw) * vx + math.cos(yaw) * vy,
                                db.inputs.angular[2]]
       return True
   ```
5. **Ansteuerung:** Articulation Controller. Robot-Prim = TIAGo Pro, jointNames = `[virtual_x_joint, virtual_y_joint, virtual_yaw_joint]`, velocityCommand = Ausgang des Script Node.
   - **[prüfen]** ob Isaacs ros2_control dieselben Gelenke gleichzeitig beschreibt und dagegen arbeitet.
6. **Odometrie:** ROS2 Publish Odometry, Topic `odom`, odomFrameId `odom`, chassisFrameId `base_footprint`, Werte aus Schritt 3.
7. **TF:** ROS2 Publish Raw Transform Tree, parentFrameId `odom`, childFrameId `base_footprint`, Translation und Rotation aus Schritt 3. Das ist die einzige TF aus Isaac (Checkliste, Abschnitt 5).

Wenn auch das nicht klappt: Basis fest lassen. Nav2 läuft lokal mit `nav2_loopback.launch.py`; für die Demo reicht das zusammen mit Armen und Kamera in Isaac.

## 6. Später
- Realistische Fahrdynamik: das schwere Mecanum-Modell von AIS-Bonn (Rollen mit Kollisionskugeln) auf den TIAGo Pro übertragen, oder deren S-Kurven-Profil im Treiber nachbilden.
- Zweites Lidar hinten (Checkliste, Abschnitt 9).
