# ROS 2 Intro — ćwiczenia (LucsRobotics)

Pakiety ROS 2 do kursu **„Wprowadzenie do robotyki przez pryzmat ROS 2"** (Jazzy).
Każdy folder `mN_*` to jedno ćwiczenie powiązane z modułem kursu. Pracujesz na
**szkielecie** (`*_skeleton.py`, z `TODO`), a obok masz **rozwiązanie referencyjne**
(`*_solution.py`) na wypadek gdybyś utknął.

> Kurs i materiały interaktywne: **https://lucsrobotics.com/ros2-intro/**
> Pracujesz na **Ubuntu 24.04 + ROS 2 Jazzy** (natywnie, w maszynie wirtualnej albo w WSL2) —
> to repo klonujesz do swojego workspace'u `~/ros2_ws/src`.

---

## Wymagania

- **Ubuntu 24.04 LTS** (natywnie lub WSL2)
- **ROS 2 Jazzy** zainstalowany — instrukcja: sekcja „ROS 2 u siebie" w kursie
  lub [docs.ros.org/en/jazzy/Installation](https://docs.ros.org/en/jazzy/Installation.html)
  (wariant `ros-jazzy-desktop` — zawiera `turtlesim`, `tf2`, `rviz2`, itd.)
- `git`, `python3-colcon-common-extensions`, `python3-rosdep` (instalka ROS 2 zwykle to ciągnie)

Sprawdź, że ROS 2 żyje:

```bash
source /opt/ros/jazzy/setup.bash
ros2 doctor --report | head -20
```

---

## Setup workspace (jednorazowo)

ROS 2 buduje **cały workspace**, nie pojedynczy plik. Robisz to raz:

```bash
# 1. workspace + klon ćwiczeń do src/
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/lgruszka/ros2-intro-exercises.git

# 2. zależności (rosdep dociągnie czego brakuje)
cd ~/ros2_ws
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 3. build (--symlink-install = edytujesz .py i nie musisz rebuildować)
colcon build --symlink-install

# 4. source overlay — RÓB TO W KAŻDYM NOWYM TERMINALU
source install/setup.bash
```

> 💡 Dopisz `source ~/ros2_ws/install/setup.bash` do `~/.bashrc`, żeby nie pamiętać.
> Pamiętaj że `/opt/ros/jazzy/setup.bash` (underlay) musi iść **przed** overlayem.

Buduj tylko jeden pakiet zamiast wszystkiego:

```bash
colcon build --symlink-install --packages-select intro_node
```

---

## Mapa ćwiczeń

| Folder | Moduł kursu | Pakiet ROS 2 | Uruchom |
|---|---|---|---|
| `m0_first_steps`  | M0 · Czym jest ROS 2        | — (tylko CLI)  | `ros2 doctor`, `ros2 run demo_nodes_cpp talker` |
| `m1_hello_node`   | M1 · Nodes i narzędzia ros2 | `intro_node`   | `ros2 run intro_node hello` |
| `m2_pub_sub`      | M2 · Topics i QoS           | `intro_pubsub` | `ros2 launch intro_pubsub talker_listener.launch.py` |
| —                 | M3 · DDS (eksperymenty CLI)| —              | patrz „DDS na żywo" w module M3 |
| `m3_services`     | M4 · Services/Params/Actions | `intro_services` (+ `intro_actions`) | `ros2 run intro_services add_server` |
| `m4_launch`       | M5 · Pakiety, colcon i launch| `intro_demo`   | `ros2 launch intro_demo two_counters.launch.py` |
| `m4_launch`       | M5 · drabinka „Launch w przeglądarce” | `intro_launch` | `ros2 launch intro_launch turtle.launch.py speed:=2.0` |
| `m5_tf2_turtle`   | M6 · TF2 i drzewo frames   | `m5_tf2_turtle`| `ros2 launch m5_tf2_turtle turtle_tf2.launch.py` |
| `m6_urdf`         | M7 · URDF i RViz            | `m6_urdf`      | `ros2 launch m6_urdf display_arm.launch.py` |
| `m7_turtle_hunter`| W1 · Łowca żółwi           | `m7_turtle_hunter` | `ros2 launch m7_turtle_hunter turtle_hunter_launch.py` |
| `m7_turtle_choreo`| W2 · Choreografia + Race   | `m7_turtle_choreo` | `ros2 launch m7_turtle_choreo choreo.launch.py` |
| `m7_nav2_capstone`| W3 · Nawigacja i SLAM, wariant TurtleBot3 w Webots | `m7_nav2_capstone` | `ros2 launch m7_nav2_capstone slam_w3.launch.py` (wymaga Webots — patrz moduł W3) |
| `w3_go2_sim`      | W3 · Nawigacja i SLAM, wariant Unitree Go2 w Gazebo | `w3_go2_sim` | `ros2 launch w3_go2_sim go2_sim.launch.py` (wymaga Gazebo Harmonic i repo `khaledgabr77/unitree_go2_ros2` - patrz `w3_go2_sim/README.md`) |
| `m8_gazebo`       | M8 · Gazebo na własnym komputerze | `m8_gazebo` (config-only) | `ros2 launch m8_gazebo slam.launch.py` (ROSbot XL w Gazebo, 3 tryby) |
| `rosbot_nav`      | W4 · Realny ROSbot XL (Husarion) | `rosbot_nav` (config-only) | `ros2 launch rosbot_nav slam.launch.py` (mapowanie/nawigacja/eksploracja na sprzęcie) |
| `go2_autonomy`    | W5/W6 · Unitree Go2        | `go2_bringup`/`go2_bridge`/… | patrz `go2_autonomy/README.md` (most ruchu sport API) |
| `fr3_moveit`      | W7/W8 · Franka Research 3 + MoveIt 2 | `fr3_moveit` | W7: `ros2 launch fr3_moveit moveit.launch.py`; W8: `ros2 launch fr3_moveit pick_place.launch.py` + `ros2 run fr3_moveit pick_place` (fake hardware z franka_ros2 albo prawdziwy FR3; wymaga workspace franka_ros2 - patrz `fr3_moveit/README.md`) |
| `panda_moveit`    | archiwum (zastąpiony przez `fr3_moveit`) | `panda_moveit` | dawna wersja W7/W8 na symulowanej Pandzie (mock hardware z `moveit_resources`) |
| `r1_basics`       | Start/W9-W12 · Unitree R1 EDU (humanoid) | `r1_basics` | W9: `ros2 launch r1_basics walk.launch.py use_mock:=true`; W10: `ros2 launch r1_basics arm.launch.py use_mock:=true` + `camera.launch.py` (makieta `r1_mock` bez robota; W11: `walk.launch.py sim_dir:=...` = fizyka MuJoCo z polityką RL; W12: `policy.launch.py` = sim2real (na robocie tylko na szubienicy); na R1 EDU wymaga wiadomości `unitree_api`/`unitree_hg` z unitree_ros2 - patrz `r1_basics/README.md`) |
| `h2_basics`       | Start/W13-W15 · Unitree H2 EDU (humanoid) | `h2_basics` | bez robota: `ros2 launch h2_basics mock.launch.py` (makieta + strażnik `h2_guard`), potem `gesture_demo`, `walk_demo`, `goto_point`, `greeter` (W13) i `arm_poses` w `fsm:=4` (W14); W15: `sim.launch.py sim_dir:=...` = fizyka MuJoCo z naszą polityką (siatki: `tools/get_meshes.sh`). Kod kursanta mówi tylko ze strażnikiem; na H2 EDU wymaga wiadomości `unitree_api`/`unitree_go`/`unitree_hg` z unitree_ros2 - patrz `h2_basics/README.md` |
| `m10_perception`  | M10 · Percepcja: kamera i obraz | `m10_perception` | `ros2 launch m10_perception toy_pipeline.launch.py` (syntetyczna kamera + detektor koloru, zero sprzętu) |

Folder `mN_*` ma własny `README.md` (krok po kroku) i `validate.sh` (auto-sprawdzenie). Pakiety
config-only (`m8_gazebo`, `rosbot_nav`) i sprzętowe (`go2_autonomy`) mają własne README z pełną instrukcją.

`w3_go2_sim` sam się zbuduje, ale uruchomisz go dopiero z zewnętrznym repo symulacji Go2 (CHAMP),
sklonowanym obok w `~/ros2_ws/src`. Instalację Gazebo, `rosdep --skip-keys` i `colcon --base-paths`
opisuje `w3_go2_sim/README.md`.

---

## Skeleton vs solution

Domyślnie `ros2 run <pakiet> <exe>` uruchamia **szkielet** — i dopóki nie wypełnisz
`TODO`, nie zadziała tak jak trzeba. To celowe: to Twoja praca. Rozwiązanie jest pod
osobnym entry pointem:

```bash
ros2 run intro_node hello              # Twój szkielet (m1_hello_node/intro_node/...)
ros2 run intro_node hello_solution     # rozwiązanie referencyjne
```

Launch-e demonstracyjne (`*.launch.py`) odpalają **rozwiązania**, żeby demo działało
od razu po buildzie — kod do napisania znajdziesz w `*_skeleton.py`.

---

## Praca na wielu maszynach (kurs stacjonarny)

ROS 2 nie ma „mastera" — nody same się wykrywają w sieci (DDS discovery). Jeśli kilka
osób jest w **tej samej sieci LAN/Wi-Fi** z **tym samym `ROS_DOMAIN_ID`**, zobaczą
nawzajem swoje topiki. To podstawa eksperymentów w module M3 i fajny pokaz na żywo:

```bash
export ROS_DOMAIN_ID=42       # ustaw TĘ SAMĄ wartość na obu laptopach
# laptop A:
ros2 run intro_pubsub talker_solution
# laptop B (ten sam DOMAIN_ID, ta sama sieć):
ros2 run intro_pubsub listener_solution     # odbiera wiadomości z laptopa A
```

Różne `ROS_DOMAIN_ID` = izolacja (nie widzą się). Szczegóły w module **M3 · DDS**.

---

## Gotchas (rzeczy, które gryzą na początku)

- **`source install/setup.bash` w każdym nowym terminalu** — inaczej `ros2 run` nie znajdzie pakietu.
- **`colcon build` odpalasz z `~/ros2_ws`** (korzeń workspace), nie z `src/`.
- **`--symlink-install`** = edytujesz `.py` i wystarczy ponowny `ros2 run` (bez rebuildu). Zmiany w `setup.py`/`package.xml` wciąż wymagają `colcon build`.
- **`ros2 daemon stop`** gdy `ros2 node list` / `ros2 topic list` pokazują „duchy" po crashu.
- **`/cmd_vel`: `Twist` czy `TwistStamped`** — zależy od konfiguracji sterownika robota (np. `enable_stamped_cmd_vel` w ros2_control), a nie od samej wersji Jazzy. Sprawdź typ: `ros2 topic info /cmd_vel` (dotyczy warsztatów z robotami).

---

*Materiały kursowe LucsRobotics · dr inż. Łukasz Gruszka · licencja: do użytku uczestników kursu.*
