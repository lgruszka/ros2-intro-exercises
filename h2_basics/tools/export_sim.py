#!/usr/bin/env python3
"""W15: eksport modelu symulacji H2 z unitree_rl_mjlab dla węzła h2_sim (ROS 2).

Uruchom w katalogu unitree_rl_mjlab, w tym samym środowisku Pythona co trening (ta sama wersja mujoco):
    python /ścieżka/do/h2_basics/tools/export_sim.py --out ~/h2_policy
Zapisuje:
    scene/scene.xml  - scena MuJoCo z treningu (robot z aktuatorami pozycyjnymi, wzmocnieniami i kolizjami
                       jak w mjlab, podłoga) przez Scene.write() z mjlab; siatki pobiera tools/get_meshes.sh
    sim_meta.json    - opcje fizyki ustawiane przez mjlab dopiero po kompilacji (krok, solver, iteracje),
                       decimation, wysokość startowa, kolejność przegubów, układ obserwacji polityki
                       i wartości kontrolne aktuatorów
Politykę (policy.onnx) skopiuj osobno z logs/rsl_rl/h2_velocity/<data>/.
Wzór: r1_basics/tools/export_sim.py (W11 R1, mjlab 1.2); tu mjlab 1.6 (unitree_rl_mjlab 9a8e131).
"""
import argparse
import json
import os
import sys
from pathlib import Path


def _obs_layout(env):
    """Nazwy i rozmiary składników obserwacji grupy 'actor' (kolejność wejścia polityki)."""
    om = getattr(env, 'observation_manager', None)
    if om is None:
        return None
    try:
        names = om.active_terms['actor']
        dims = om.group_obs_term_dim['actor']
        return [{'name': n, 'dim': [int(x) for x in (d if isinstance(d, (tuple, list)) else [d])]}
                for n, d in zip(names, dims)]
    except Exception as e:  # noqa: BLE001 - eksport ma iść dalej, układ sprawdzimy z ONNX
        return {'error': f'{type(e).__name__}: {e}'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task', default='Unitree-H2-Flat')
    ap.add_argument('--out', default='h2_policy')
    ap.add_argument('--device', default='cuda:0', help='cuda:0 albo cpu')
    a = ap.parse_args()

    sys.path.insert(0, os.getcwd())          # pakiet src/ z unitree_rl_mjlab
    import mujoco
    import mjlab.tasks  # noqa: F401  (rejestr zadań mjlab)
    import src.tasks  # noqa: F401    (zadania Unitree, w tym Unitree-H2-Flat)
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.tasks.registry import load_env_cfg

    cfg = load_env_cfg(a.task, play=True)
    cfg.scene.num_envs = 1
    env = ManagerBasedRlEnv(cfg=cfg, device=a.device)
    m = env.sim.mj_model
    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    env.scene.write(out / 'scene')
    robot = env.scene['robot']
    o = m.opt
    meta = {
        'task': a.task,
        'mujoco_version': mujoco.__version__,
        'decimation': int(cfg.decimation),
        'init_height': float(cfg.scene.entities['robot'].init_state.pos[2]),
        'joint_names': list(robot.joint_names),
        'nu': int(m.nu),
        'observation_layout': _obs_layout(env),
        'opt': {
            'timestep': float(o.timestep), 'integrator': int(o.integrator), 'cone': int(o.cone),
            'solver': int(o.solver), 'jacobian': int(o.jacobian), 'iterations': int(o.iterations),
            'tolerance': float(o.tolerance), 'ls_iterations': int(o.ls_iterations),
            'ls_tolerance': float(o.ls_tolerance), 'ccd_iterations': int(o.ccd_iterations),
            'impratio': float(o.impratio), 'gravity': [float(g) for g in o.gravity],
            'enableflags': int(o.enableflags), 'disableflags': int(o.disableflags),
        },
        'check': {
            'actuator_kp': [float(v) for v in m.actuator_gainprm[:, 0]],
            'actuator_kd': [float(-v) for v in m.actuator_biasprm[:, 2]],
            'actuator_forcerange': [[float(x), float(y)] for x, y in m.actuator_forcerange],
            'dof_armature': [float(v) for v in m.dof_armature],
            'body_mass_total': float(m.body_mass.sum()),
        },
    }
    (out / 'sim_meta.json').write_text(json.dumps(meta, indent=2), encoding='utf-8')
    print(json.dumps({k: meta[k] for k in ('task', 'mujoco_version', 'decimation', 'init_height', 'nu',
                                           'observation_layout')}, indent=2))
    print(f'zapisane: {out / "scene" / "scene.xml"}, {out / "sim_meta.json"}')
    env.close()


if __name__ == '__main__':
    main()
