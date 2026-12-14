# sim/ - gotowa polityka chodu H2 do W15 (symulacja)

- `policy.onnx` - polityka chodu wytrenowana przez nas w `unitree_rl_mjlab` (commit 9a8e131, zadanie
  `Unitree-H2-Flat`, PPO, 3000 iteracji, 4096 robotów naraz, 14.12.2026). Wejście 98 liczb, wyjście 29 akcji
  (głowa w modelu z treningu jest sztywna). **Tylko do symulacji** - na robocie chodzi wbudowany sterownik Unitree;
  ścieżka H2 w kursie nie używa trybu debug ani `/lowcmd`.
- `sim_meta.json` - opcje fizyki MuJoCo z treningu (krok 5 ms, solver), decimation, kolejność przegubów
  i układ obserwacji polityki (`observation_layout`).
- `scene/scene.xml` - scena z treningu zapisana przez mjlab (`Scene.write`): model H2 z aktuatorami i kolizjami
  + podłoga. Siatki (`scene/assets/*.stl`, ok. 12 MB) NIE są w repo - pobierz je: `bash ../tools/get_meshes.sh`.

Licencje: model H2 i siatki pochodzą z `unitreerobotics/unitree_rl_mjlab` (Apache-2.0, © Unitree Robotics);
scena jest pochodną tego modelu. Wagi polityki: wytrenowane przez LucsRobotics kodem Apache-2.0, udostępnione
na licencji pakietu (MIT).

Uruchomienie (z katalogu pakietu): `ros2 launch h2_basics sim.launch.py sim_dir:=$(pwd)/sim`
(ręce w W14: dodaj `fsm:=4 gantry:=true`).
