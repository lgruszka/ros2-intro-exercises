# h2_basics - Unitree H2 EDU w ROS 2 (warsztaty W13-W15)

Pakiet ćwiczeń do humanoida **Unitree H2 EDU**: gesty Unitree i chód z `/cmd_vel` (W13), głowa i ręce przez
`arm_sdk` (W14), H2 w symulacji MuJoCo z polityką chodu (W15). ROS 2 **Jazzy** (laptop, Docker) albo **Humble**
(komputer PC2 robota). Pakiet jest budowany i testowany na obu.

- **Tylko H2 EDU.** Zwykły H2 nie ma komputera dla użytkownika ani SDK.
- **Twój kod nie mówi do robota.** Jedynym węzłem, który wysyła polecenia do H2, jest strażnik `h2_guard`.
  Kod kursanta używa zwykłych interfejsów ROS 2 (`/cmd_vel`, usługi `std_srvs`, `/joint_states`), a strażnik
  pilnuje limitów, czuwaka, trybów sterownika i bezpiecznego przejmowania rąk.
- **Bez robota:** makieta `h2_mock` odtwarza zachowanie API H2, a `h2_sim` dodaje fizykę MuJoCo z polityką chodu.
  Strażnik i Twój kod działają z nimi bez zmian.
- **Czego nie robimy:** trybu debug (L2+R2), `/lowcmd`, polityki RL na robocie, sterowania talią, arm_sdk w marszu.
- **Stan sprawdzenia:** testy logiki, makieta (Jazzy i Humble) i symulacja. **Nic z tego pakietu nie było jeszcze
  uruchomione na prawdziwym H2.** Lista rzeczy do sprawdzenia na robocie jest na końcu.

> **Zasada bezpieczeństwa:** arm_sdk na H2 wyłącznie z robotem podwieszonym na suwnicy z luzem, w obecności
> instruktora; chód z kodu tylko przy trzymanym czuwaku i w wolnej strefie min. 3 m.

## Co jest w środku

| Węzeł (`ros2 run h2_basics ...`) | Rola |
|---|---|
| `h2_guard` | strażnik: `/cmd_vel` → SetVelocity 7105 (limity, czuwak, tylko FSM 601/701/703), gesty → usługa `arm` 7106, ręce i głowa → `/arm_sdk` (waga w slocie 31, CRC, rampy, przerwania); publikuje `/joint_states`, `/odom`, `/h2/state` |
| `h2_mock` | makieta robota (usługi sport i arm, arm_sdk, `/lowstate`, `/odommodestate`, pilot) |
| `h2_sim` | W15: robot w MuJoCo z polityką chodu (ta sama strona robota co makieta) |
| `gesture_demo` | W13: gest jednym wywołaniem usługi |
| `walk_demo` | W13: stała prędkość przez kilka sekund |
| `goto_point` | W13: dojazd do punktu regulatorem P po `/odom` |
| `greeter` | W13: scenariusz powitania (maszyna stanów: podejdź, stań, pomachaj, wróć) |
| `arm_poses` | W14: przejęcie rąk, sekwencja póz z biblioteki, oddanie |

Kontrakt (tematy, usługi, komunikaty strażnika): `docs/h2_plan.md` §10 w repo kursu. Parametry z opisami:
`config/h2_basics.yaml`.

**Od kursanta do strażnika:** `/cmd_vel` (Twist), `/h2/stop` (Trigger), `/h2/gesture/<nazwa>` (Trigger; `wave`,
`wave_low`, `shake_hand`, `high_five`, `clap`, `hands_up`, `hug`, `kiss`, `refuse`, `right_hand_up`, `release`),
`/h2/arm/enable` (SetBool), `/h2/arm/pose` (String: `head_center`, `nod`, `look_left`, `look_right`, `rest`,
`hands_front`, `right_hand_up`, `left_hand_up`, `arms_open`), `/h2/arm/goal` (JointState).
**Od strażnika:** `/joint_states`, `/odom` + TF `odom → pelvis`, `/h2/state` (JSON), `/h2/gesture_state`.

## Instalacja (laptop, ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-rosidl-generator-dds-idl \
  ros-jazzy-robot-state-publisher python3-colcon-common-extensions
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc   # strażnik i robot: CycloneDDS (patrz niżej)
mkdir -p ~/h2_ws/src && cd ~/h2_ws/src
git clone https://github.com/lgruszka/ros2-intro-exercises.git      # zawiera h2_basics
git clone https://github.com/unitreerobotics/unitree_ros2.git       # wiadomości unitree_api / unitree_go / unitree_hg
cd ~/h2_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to h2_basics      # buduje też unitree_api, unitree_go, unitree_hg (bez przykładów)
source install/setup.bash
colcon test --packages-select h2_basics && colcon test-result --verbose
```

`ros-jazzy-rosidl-generator-dds-idl` jest potrzebne do budowy wiadomości Unitree, a rosdep go nie zainstaluje.
**CycloneDDS także bez robota:** przy domyślnym FastDDS strażnik dostawał `/lowstate` z przerwami do 0,35 s
i losowo przerywał ruch rąk (recenzja 15.12.2026). Z CycloneDDS: równo, CPU strażnika ok. 20%.
Na Humble (PC2 robota) to samo z `humble` w nazwach pakietów.

## Bez robota: makieta

```bash
ros2 launch h2_basics mock.launch.py                 # makieta (FSM 701, chód) + strażnik
# czuwak: w makiecie zamiast trzymania R1 na pilocie
ros2 service call /h2/mock/deadman std_srvs/srv/SetBool "{data: true}"
ros2 run h2_basics gesture_demo --ros-args -p gesture:=wave
ros2 run h2_basics walk_demo --ros-args -p vx:=0.2 -p seconds:=2.0
ros2 run h2_basics goto_point --ros-args -p goal_x:=1.0 -p goal_y:=0.5
ros2 run h2_basics greeter --ros-args -p goal_x:=1.0
ros2 topic echo /h2/state                              # co robi strażnik i dlaczego czegoś nie przepuścił
```

W14 na makiecie (robot „stoi zablokowany”, FSM 4):

```bash
ros2 launch h2_basics mock.launch.py fsm:=4
ros2 run h2_basics arm_poses                          # domyślnie tylko głowa
ros2 run h2_basics arm_poses --ros-args -p poses:="['hands_front', 'right_hand_up', 'rest']" -p hold_s:=2.0
```

Wady na zamówienie: `ros2 run h2_basics h2_mock --ros-args -p inject_temp_c:=35.0` (gorący napęd),
`-p inject_fault_s:=2.0` (błąd silnika po 2 s trzymania rąk), `-p odom_enabled:=false` (brak odometrii robota),
`-p gesture_code:=7404`. Przyciski pilota: `ros2 topic pub --once /h2/mock/remote std_msgs/msg/String "{data: 'L2+B'}"`.

## Czuwak i jak go wyłączyć (tylko makieta i symulacja)

Strażnik przepuszcza `/cmd_vel` tylko wtedy, gdy operator trzyma `deadman_button` (domyślnie **R1**) na pilocie.
Wyłączenie: `ros2 launch h2_basics mock.launch.py deadman:=off` (albo `-p deadman:=off` dla `h2_guard`).
Strażnik ostrzega o tym przy starcie i co 10 s. W kodzie odpowiada za to jedna linia w
`guard_logic.VelocityGate.deadman_ok`. `robot.launch.py` zawsze włącza czuwak.

## W15: symulacja MuJoCo (`h2_sim`)

```bash
sudo apt install -y python3-pip
pip install --break-system-packages mujoco==3.11.0 onnxruntime   # Ubuntu 24.04 (PEP 668)
cd ~/h2_ws/src/ros2-intro-exercises/h2_basics
bash tools/get_meshes.sh                               # siatki H2 z unitree_rl_mjlab do sim/scene/assets
ros2 launch h2_basics sim.launch.py sim_dir:=$(pwd)/sim
# W14 w symulacji na stojaku (miednica trzymana):  ... sim.launch.py sim_dir:=... fsm:=4 gantry:=true
# upadek (np. po L2+B): ros2 service call /h2/mock/reset std_srvs/srv/Trigger
```

`sim/` zawiera naszą politykę (`policy.onnx`, zadanie `Unitree-H2-Flat` z `unitree_rl_mjlab`), scenę z treningu
(`scene/scene.xml`) i `sim_meta.json`. **Polityka jest tylko do symulacji** - na robocie chodzi wbudowany
sterownik Unitree. Własną politykę trenujesz na maszynie z GPU i eksportujesz `tools/export_sim.py` (W15).

## Na prawdziwym H2 EDU

1. Robot podwieszony, oba zatrzymania przećwiczone (moduł Start H2), strefa min. 3 m, dwie osoby: operator
   z pilotem i osoba przy komputerze.
2. Sieć: kabel w port [12] (gniazdo RJ45 sieci 192.168.123.x na plecach robota), laptop `192.168.123.99/24`.
   Laptop z Ubuntu 24.04 + ROS 2 Jazzy albo Docker **na Linuksie** z `--net=host` (Docker Desktop na macOS
   i Windows nie przepuści DDS do sieci robota). Konfiguracja CycloneDDS raz, potem w każdym terminalu:
   ```bash
   cp $(ros2 pkg prefix h2_basics)/share/h2_basics/config/cyclonedds_h2.xml ~/cyclonedds_h2.xml
   ip -br addr                      # nazwa interfejsu z adresem 192.168.123.99, np. enx00e04c680001
   nano ~/cyclonedds_h2.xml         # NetworkInterface name="..." = ta nazwa
   # w każdym terminalu (albo w ~/.bashrc):
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export CYCLONEDDS_URI=file://$HOME/cyclonedds_h2.xml
   ros2 launch h2_basics robot.launch.py
   ```
   Docker na Linuksie: `docker run -it --net=host -v ~/h2_ws:/root/h2_ws ros:jazzy bash`, w środku to samo.
3. Test bez ruchu: `ros2 topic echo /h2/state --once` (FSM, zgoda arm_sdk), potem trzymaj R1:
   `deadman_held` ma zmienić się na `true`.
4. W13: gest (`gesture_demo`), potem `walk_demo` z `vx:=0.1` przy trzymanym R1, dopiero później `goto_point`.
5. W14 tylko na suwnicy z luzem: najpierw `arm_poses` z samą głową, potem pozy rąk.

## Pliki

| Plik | Zawartość |
|---|---|
| `h2_basics/h2_spec.py` | przeguby, zakresy, FSM, numery API, gesty, przyciski pilota, biblioteka póz |
| `h2_basics/guard_logic.py` | reguły strażnika bez ROS (VelocityGate, ArmGate) |
| `h2_basics/h2_guard.py` | strażnik (ROS 2) |
| `h2_basics/crc.py` | CRC `unitree_hg/LowCmd` (kopia portu z `r1_basics`, zgodnego z C++ Unitree) |
| `h2_basics/h2_mock.py`, `h2_sim.py`, `policy_sim.py` | makieta, symulacja, fizyka + polityka |
| `tools/export_sim.py`, `tools/get_meshes.sh` | eksport sceny z treningu, pobranie siatek |
| `urdf/H2.urdf` | model z `unitree_ros/robots/h2_description` (BSD-3, © Unitree) |

## Status weryfikacji

- Testy jednostkowe (logika strażnika, CRC, biblioteka póz): Jazzy i Humble.
- Scenariusze na makiecie (czuwak, limity, zabity strażnik, gesty i blokady, dojazd, powitanie, ręce, odmowy,
  przerwania, Ctrl+C): `docs/qa/h2/h2_verify.md` w repo kursu.
- **Prawdziwy H2: nic.**

### Do sprawdzenia na prawdziwym H2

1. Czy 7105 z ROS 2 rusza robota w 701/703 i w 601; kody odpowiedzi; czy robot staje po `duration`.
2. Czy bit R1 w `wireless_remote` zmienia się przy samym przytrzymaniu (czuwak).
3. Czy `/odommodestate` ma wypełnioną pozycję i czy kurs z `imu_state.rpy` jest w tym samym układzie.
4. Gesty z ROS 2 (`/api/arm/request`): w których FSM działają, czasy trwania.
5. arm_sdk przez strażnika na suwnicy: najpierw głowa, potem pozy rąk; opadanie barków (w innym projekcie
   zmierzone 4-5° przy przejęciu).
6. Czy `/lowstate` ma ok. 1 kHz i ile CPU zajmuje strażnik na laptopie.
7. Czy w FSM 4 H2 tylko blokuje przeguby (dokumentacja: bez kontroli równowagi).

Licencja: MIT (kod pakietu). Model H2 i siatki: © Unitree Robotics (BSD-3).
