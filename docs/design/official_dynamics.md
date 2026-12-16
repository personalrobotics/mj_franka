# Design: dynamics from Franka's description (#115)

**Status: phase 1, inventory only.** Nothing here changes the packaged models, generators or
library. The inventory records what the packaged models and Franka's published sources state, in
common frames, before any migration is decided.

## Inventory

### Reproduce

```sh
pip install -r bench/official_dynamics-requirements.txt   # in a Python 3.12 environment
python -I bench/official_dynamics.py inventory \
    --out bench/official_dynamics-inventory.json --doc docs/design/official_dynamics.md
```

The script reads franka_description from `.cache` (fetching it if absent) and refuses it unless
its SHA-256 is the one `tools/make_panda_model.py` pins. It fetches libfranka's
`test/fr3.urdf` at tag 0.21.3 into `.cache` and refuses it unless its SHA-256 matches the pin in
the script. It writes `bench/official_dynamics-inventory.json`, which records every value below
plus the digest of every input file. It also rewrites the generated block of this document.
Two runs give byte-identical outputs, including a run from a fresh environment built from the
requirements file.

### Method and frames

- **Packaged values.** Each of the four packaged XML files per arm is compiled with mujoco
  3.14.0. A body's inertia is reconstructed as R(`body_iquat`) diag(`body_inertia`) Rᵀ about
  `body_ipos`. Joint values are read from the compiled model: `jnt_axis`, `jnt_range`,
  `dof_armature`, `dof_damping` and `dof_frictionloss`, plus the actuator's `ctrlrange` and
  `forcerange`.
- **Franka's values.** The YAML is parsed into line-numbered nodes, and every number is
  converted by the script rather than by YAML 1.1's implicit typing. The bodies are composed as
  the xacros compose them:
  - joint origins come from `kinematics.yaml`, using URDF's fixed-axis rpy, R = Rz(y) Ry(p) Rx(r);
  - every arm joint axis is `0 0 1` (`franka_arm.xacro`);
  - link8 is link7 + `kinematics.yaml` joint8 (0.107 m along z);
  - the hand is link8 rotated by `rpy_ee`, whose default in `{fer,fr3}.urdf.xacro` is
    `0 0 -π/4`;
  - the fingers are the hand + 0.0584 m along z, with the right finger rotated by π about z.
    Each slides along its own y axis over 0–0.04 m, and finger_joint2 mimics finger_joint1
    (`franka_hand.xacro`).
  - Every `<inertial>` takes the YAML's origin, with rpy 0 throughout (checked). Each inertia is
    therefore about the COM, in the link frame.
- **Common frame.** Each packaged inertial is moved into Franka's link frame through both
  models' poses at q = 0. The frame table shows that this is the identity to rounding. The
  comparison uses the full 3×3 tensor about the COM, so the principal-axes form of `quat` and
  `diaginertia` does not matter.
- **Welded bodies.** Packaged and Franka bodies correspond one to one:
  - link0–7, hand, left_finger ↔ leftfinger and right_finger ↔ rightfinger;
  - Franka's massless link8 is the packaged `flange` site;
  - the hand assembly (hand + both fingers) is also compared as one body, about its COM in the
    hand frame, with the fingers closed and fully open.
- **Metrics.**
  - Δ = packaged − Franka.
  - rel F = ‖ΔI‖_F / ‖I_Franka‖_F.
  - "A+B≥C" is the triangle inequality on the principal moments.
  - "MuJoCo compiles" means that a one-body model with that inertial compiles in mujoco 3.14.0
    without `balanceinertia`.

<!-- inventory:begin (bench/official_dynamics.py) -->
### Sources

| source | pin | SHA-256 |
| --- | --- | --- |
| franka_description | 2.9.0 (https://github.com/frankarobotics/franka_description/archive/refs/tags/2.9.0.tar.gz) | `0667dd69e126c18c4af7ba6f7996a1b8178516e7a6af4a8cfef57607838ca3b0` |
| libfranka test/fr3.urdf | 0.21.3 (https://raw.githubusercontent.com/frankarobotics/libfranka/0.21.3/test/fr3.urdf) | `86cc04711b376a1a0760f5572cebd27aa92e70b357dbeb4709282650799295f9` |
| packaged | `python/mj_franka/models/panda/panda.xml` | `48583e358fe2fbdaf75e54f88ac35a7fd118a90ec349a1c3e21dc49cc105a69b` |
| packaged | `python/mj_franka/models/panda/panda_flange.xml` | `1a564ccf5999089b154c5ab88e28cc89ee7ed22942860aa17b84669e2f5d7b78` |
| packaged | `python/mj_franka/models/panda/panda_visual.xml` | `4a319990c35650ab1d896d99cb7935d6818ddef35a8e077d7436eef814bb3f1c` |
| packaged | `python/mj_franka/models/panda/panda_flange_visual.xml` | `b4c21543feb18aebdd9ff50ec994a44b83db546ebc98c43bb11efad9e3ade1a6` |
| packaged | `python/mj_franka/models/fr3/fr3.xml` | `a9dd3865f17c81e63c4fbc2543697394f125d5a17b2bc4993186967899d388a7` |
| packaged | `python/mj_franka/models/fr3/fr3_flange.xml` | `3dd2187c7cedc66348e000952722483a543f43aacd3b07c697cc12f037d0d5fd` |
| packaged | `python/mj_franka/models/fr3/fr3_visual.xml` | `36c993734802b9dad43f242d7b7fcf065ddc88d07777ccf30b49f74ca34b52d1` |
| packaged | `python/mj_franka/models/fr3/fr3_flange_visual.xml` | `c93ccb3d9378d8934e29437019ac3fab4d307119c47a13b45280f84b9088d2bc` |

mujoco 3.14.0, numpy 2.5.5, PyYAML 6.0.5. franka_description files read (SHA-256 of each tarball member in the JSON): `end_effectors/common/franka_hand.xacro`, `end_effectors/common/utils.xacro`, `end_effectors/franka_hand/inertials.yaml`, `robots/common/franka_arm.xacro`, `robots/common/franka_robot.xacro`, `robots/common/utils.xacro`, `robots/fer/dynamics.yaml`, `robots/fer/fer.urdf.xacro`, `robots/fer/inertials.yaml`, `robots/fer/joint_limits.yaml`, `robots/fer/kinematics.yaml`, `robots/fr3/dynamics.yaml`, `robots/fr3/fr3.urdf.xacro`, `robots/fr3/inertials.yaml`, `robots/fr3/joint_limits.yaml`, `robots/fr3/kinematics.yaml`.

### panda (franka_description `fer`)

Bodies: the packaged inertial expressed in Franka's link frame (full tensor about the COM) against Franka's. Δ = packaged − Franka. rel F = ‖ΔI‖_F / ‖I_Franka‖_F.

| link | mass pkg (kg) | mass Franka (kg) | Δ (kg) | Δ rel | COM Δ (mm) | max abs ΔI (kg m²) | rel F | Franka I: A+B≥C | Franka I: MuJoCo compiles | Franka source |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- | --- |
| link0 | 0.629769 | 2.3966 | -1.77 | -73.7% | 34.2 | 0.00762 | 0.631 | yes | yes | `robots/fer/inertials.yaml:5` |
| link1 | 4.970684 | 2.7907 | 2.18 | 78.1% | 24.4 | 0.692 | 44.1 | yes | yes | `robots/fer/inertials.yaml:17` |
| link2 | 0.646926 | 2.542 | -1.9 | -74.6% | 65.4 | 0.0235 | 1.33 | yes | yes | `robots/fer/inertials.yaml:29` |
| link3 | 3.228604 | 2.2513 | 0.977 | 43.4% | 49.3 | 0.0309 | 3.8 | yes | yes | `robots/fer/inertials.yaml:41` |
| link4 | 3.587895 | 2.2037 | 1.38 | 62.8% | 47.4 | 0.0183 | 2.35 | NO | NO | `robots/fer/inertials.yaml:53` |
| link5 | 1.225946 | 2.2855 | -1.06 | -46.4% | 55.8 | 0.0126 | 0.559 | yes | yes | `robots/fer/inertials.yaml:65` |
| link6 | 1.666555 | 1.353 | 0.314 | 23.2% | 16.9 | 0.00257 | 0.873 | yes | yes | `robots/fer/inertials.yaml:77` |
| link7 | 0.735522 | 0.35973 | 0.376 | 104% | 12.3 | 0.0123 | 50.6 | yes | yes | `robots/fer/inertials.yaml:89` |
| hand | 0.73 | 0.6544 | 0.0756 | 11.6% | 18.1 | 0.0022 | 0.921 | yes | yes | `end_effectors/franka_hand/inertials.yaml:5` |
| leftfinger | 0.015 | 0.0291 | -0.0141 | -48.5% | 26.8 | 6.16e-06 | 0.723 | yes | yes | `end_effectors/franka_hand/inertials.yaml:18` |
| rightfinger | 0.015 | 0.0291 | -0.0141 | -48.5% | 26.8 | 6.16e-06 | 0.723 | yes | yes | `end_effectors/franka_hand/inertials.yaml:18` |

Links 1–7: packaged 16.062132 kg, Franka 13.785930 kg (+16.51%).

Hand assembly (hand + both fingers), about its COM in the hand frame:

| fingers open (each) | mass pkg | mass Franka | COM pkg (mm) | COM Franka (mm) | COM Δ (mm) | rel F |
| --- | ---: | ---: | --- | --- | ---: | ---: |
| 0 m | 0.76 | 0.7126 | (-9.6, -0.0, 31.1) | (-0.0, 10.9, 25.6) | 15.55 | 0.822 |
| 0.04 m | 0.76 | 0.7126 | (-9.6, -0.0, 31.1) | (-0.0, 10.9, 25.6) | 15.55 | 0.78 |

Frames: each body's pose in its parent, packaged against Franka's (link0: in the world; hand: in link7, through link8 and the hand mount).

| body | parent | Δ (mm) | Δ (deg) | Franka source |
| --- | --- | ---: | ---: | --- |
| link0 | world | 0 | 0 | `base_joint (identity)` |
| link1 | link0 | 0 | 0 | `robots/fer/kinematics.yaml:3` |
| link2 | link1 | 0 | 2.19e-14 | `robots/fer/kinematics.yaml:12` |
| link3 | link2 | 0 | 2.19e-14 | `robots/fer/kinematics.yaml:21` |
| link4 | link3 | 0 | 2.19e-14 | `robots/fer/kinematics.yaml:30` |
| link5 | link4 | 0 | 2.19e-14 | `robots/fer/kinematics.yaml:39` |
| link6 | link5 | 0 | 2.19e-14 | `robots/fer/kinematics.yaml:48` |
| link7 | link6 | 0 | 2.19e-14 | `robots/fer/kinematics.yaml:57` |
| hand | link7 | 0 | 2e-06 | `robots/fer/fer.urdf.xacro:29` |
| leftfinger | hand | 0 | 0 | `end_effectors/common/franka_hand.xacro:116` |
| rightfinger | hand | 0 | 7.02e-15 | `end_effectors/common/franka_hand.xacro:124` |
| site flange (link7) | link8 in link7 | 0 | 0 | `robots/fer/kinematics.yaml:67` |
| site grasp (hand) | hand_tcp in hand | 3.6 | 180 | `robots/common/franka_robot.xacro:32` |

Joints: range (rad), packaged `range` and Franka's `joint_limits.yaml`; velocity (rad/s); effort (N m) as the packaged actuator's forcerange; armature (kg m²), damping (N m s/rad), frictionloss (N m).

| joint | axis pkg / Franka | range pkg | range Franka | vel. Franka | effort pkg / Franka | armature | damping | frictionloss | Franka limits at |
| --- | --- | --- | --- | ---: | --- | ---: | ---: | ---: | --- |
| joint1 | = | [-2.8973, 2.8973] | [-2.8973, 2.8973] | 2.175 | 87 / 87 | 0.6057 | 0 | 0 | `robots/fer/joint_limits.yaml:3` |
| joint2 | = | [-1.7628, 1.7628] | [-1.7628, 1.7628] | 2.175 | 87 / 87 | 0.6057 | 0 | 0 | `robots/fer/joint_limits.yaml:10` |
| joint3 | = | [-2.8973, 2.8973] | [-2.8973, 2.8973] | 2.175 | 87 / 87 | 0.4625 | 0 | 0 | `robots/fer/joint_limits.yaml:17` |
| joint4 | = | [-3.0718, -0.0698] | [-3.0718, -0.0698] | 2.175 | 87 / 87 | 0.4625 | 0 | 0 | `robots/fer/joint_limits.yaml:24` |
| joint5 | = | [-2.8973, 2.8973] | [-2.8973, 2.8973] | 2.61 | 12 / 12 | 0.2055 | 0 | 0 | `robots/fer/joint_limits.yaml:31` |
| joint6 | = | [-0.0175, 3.7525] | [-0.0175, 3.7525] | 2.61 | 12 / 12 | 0.2055 | 0 | 0 | `robots/fer/joint_limits.yaml:38` |
| joint7 | = | [-2.8973, 2.8973] | [-2.8973, 2.8973] | 2.61 | 12 / 12 | 0.2055 | 0 | 0 | `robots/fer/joint_limits.yaml:45` |

Franka's `dynamics.yaml` (identical keys for every joint; units stated only for motor_inertia):

| joint | D | K | damping | friction | mu_coulomb | mu_viscous | motor_inertia (kg m²) | gear_ratio | motor_inertia × gear_ratio² (kg m²) | packaged armature |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| joint1 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 4.2064e-05 | 120 | 0.60572 | 0.6057 |
| joint2 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 4.2064e-05 | 120 | 0.60572 | 0.6057 |
| joint3 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 120 | 0.46247 | 0.4625 |
| joint4 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 120 | 0.46247 | 0.4625 |
| joint5 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 80 | 0.20554 | 0.2055 |
| joint6 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 80 | 0.20554 | 0.2055 |
| joint7 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 80 | 0.20554 | 0.2055 |

| finger joint | pkg axis, range, armature, damping | Franka axis, range, damping, effort, velocity | coupling pkg / Franka |
| --- | --- | --- | --- |
| finger_joint1 | [0.0, 1.0, 0.0], [0, 0.04], 0.1, 0 | [0.0, 1.0, 0.0], [0, 0.04], 0.3, 100, 0.2 (`end_effectors/common/franka_hand.xacro:116`) | equality joint (finger_joint1 = finger_joint2) / - |
| finger_joint2 | [0.0, 1.0, 0.0], [0, 0.04], 0.1, 0 | [0.0, 1.0, 0.0], [0, 0.04], 0.3, 100, 0.2 (`end_effectors/common/franka_hand.xacro:124`) | equality joint (finger_joint1 = finger_joint2) / mimic |

Variants: `panda_flange` identical inertials, frames and joint parameters on its 9 bodies (0 visual geoms, max mass, density 0, 0); `panda_visual` identical inertials, frames and joint parameters on its 12 bodies (58 visual geoms, max mass, density 0, 0); `panda_flange_visual` identical inertials, frames and joint parameters on its 9 bodies (49 visual geoms, max mass, density 0, 0).

### fr3 (franka_description `fr3`)

Bodies: the packaged inertial expressed in Franka's link frame (full tensor about the COM) against Franka's. Δ = packaged − Franka. rel F = ‖ΔI‖_F / ‖I_Franka‖_F.

| link | mass pkg (kg) | mass Franka (kg) | Δ (kg) | Δ rel | COM Δ (mm) | max abs ΔI (kg m²) | rel F | Franka I: A+B≥C | Franka I: MuJoCo compiles | Franka source |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- | --- |
| link0 | 0 | 2.3966 | -2.4 | -100% | 76.5 | 0.0115 | 1 | yes | yes | `robots/fr3/inertials.yaml:5` |
| link1 | 2.92747 | 2.927465 | 4.65e-06 | 0.000159% | 3.25e-05 | 2.17e-08 | 8.19e-07 | yes | yes | `robots/fr3/inertials.yaml:17` |
| link2 | 2.93554 | 2.935537 | 2.97e-06 | 0.000101% | 3.58e-05 | 5.64e-08 | 1.09e-06 | yes | yes | `robots/fr3/inertials.yaml:29` |
| link3 | 2.2449 | 2.244901 | -1.37e-06 | -6.1e-05% | 3.62e-05 | 1.66e-08 | 8.39e-07 | yes | yes | `robots/fr3/inertials.yaml:41` |
| link4 | 2.6156 | 2.615596 | 4.42e-06 | 0.000169% | 6.2e-06 | 3.54e-08 | 9.79e-07 | yes | yes | `robots/fr3/inertials.yaml:53` |
| link5 | 2.32712 | 2.327121 | -7.59e-07 | -3.26e-05% | 2.62e-05 | 3.78e-08 | 7.97e-07 | yes | yes | `robots/fr3/inertials.yaml:65` |
| link6 | 1.81704 | 1.817038 | 2.35e-06 | 0.000129% | 4.85e-05 | 1.69e-08 | 1.05e-06 | yes | yes | `robots/fr3/inertials.yaml:77` |
| link7 | 0.627143 | 0.6271433 | -2.86e-07 | -4.56e-05% | 2.52e-05 | 5.03e-10 | 1.77e-06 | yes | yes | `robots/fr3/inertials.yaml:89` |
| hand | 0.73 | 0.6544 | 0.0756 | 11.6% | 18.1 | 0.0022 | 0.921 | yes | yes | `end_effectors/franka_hand/inertials.yaml:5` |
| leftfinger | 0.015 | 0.0291 | -0.0141 | -48.5% | 26.8 | 6.16e-06 | 0.723 | yes | yes | `end_effectors/franka_hand/inertials.yaml:18` |
| rightfinger | 0.015 | 0.0291 | -0.0141 | -48.5% | 26.8 | 6.16e-06 | 0.723 | yes | yes | `end_effectors/franka_hand/inertials.yaml:18` |

Links 1–7: packaged 15.494813 kg, Franka 15.494801 kg (+0.00%).

Hand assembly (hand + both fingers), about its COM in the hand frame:

| fingers open (each) | mass pkg | mass Franka | COM pkg (mm) | COM Franka (mm) | COM Δ (mm) | rel F |
| --- | ---: | ---: | --- | --- | ---: | ---: |
| 0 m | 0.76 | 0.7126 | (-9.6, -0.0, 31.1) | (-0.0, 10.9, 25.6) | 15.55 | 0.822 |
| 0.04 m | 0.76 | 0.7126 | (-9.6, -0.0, 31.1) | (-0.0, 10.9, 25.6) | 15.55 | 0.78 |

Frames: each body's pose in its parent, packaged against Franka's (link0: in the world; hand: in link7, through link8 and the hand mount).

| body | parent | Δ (mm) | Δ (deg) | Franka source |
| --- | --- | ---: | ---: | --- |
| link0 | world | 0 | 0 | `base_joint (identity)` |
| link1 | link0 | 0 | 0 | `robots/fr3/kinematics.yaml:3` |
| link2 | link1 | 0 | 2.19e-14 | `robots/fr3/kinematics.yaml:12` |
| link3 | link2 | 0 | 2.19e-14 | `robots/fr3/kinematics.yaml:21` |
| link4 | link3 | 0 | 2.19e-14 | `robots/fr3/kinematics.yaml:30` |
| link5 | link4 | 0 | 2.19e-14 | `robots/fr3/kinematics.yaml:39` |
| link6 | link5 | 0 | 2.19e-14 | `robots/fr3/kinematics.yaml:48` |
| link7 | link6 | 0 | 2.19e-14 | `robots/fr3/kinematics.yaml:57` |
| hand | link7 | 0 | 2e-06 | `robots/fr3/fr3.urdf.xacro:29` |
| leftfinger | hand | 0 | 0 | `end_effectors/common/franka_hand.xacro:116` |
| rightfinger | hand | 0 | 7.02e-15 | `end_effectors/common/franka_hand.xacro:124` |
| site flange (link7) | link8 in link7 | 0 | 0 | `robots/fr3/kinematics.yaml:67` |
| site grasp (hand) | hand_tcp in hand | 3.6 | 180 | `robots/common/franka_robot.xacro:32` |

Joints: range (rad), packaged `range` and Franka's `joint_limits.yaml`; velocity (rad/s); effort (N m) as the packaged actuator's forcerange; armature (kg m²), damping (N m s/rad), frictionloss (N m).

| joint | axis pkg / Franka | range pkg | range Franka | vel. Franka | effort pkg / Franka | armature | damping | frictionloss | Franka limits at |
| --- | --- | --- | --- | ---: | --- | ---: | ---: | ---: | --- |
| joint1 | = | [-2.9007, 2.9007] | [-2.9007, 2.9007] | 2.62 | 87 / 87 | 0.195 | 0.21 | 1.137 | `robots/fr3/joint_limits.yaml:3` |
| joint2 | = | [-1.8361, 1.8361] | [-1.8361, 1.8361] | 2.62 | 87 / 87 | 0.195 | 0.21 | 1.137 | `robots/fr3/joint_limits.yaml:13` |
| joint3 | = | [-2.9007, 2.9007] | [-2.9007, 2.9007] | 2.62 | 87 / 87 | 0.195 | 0.21 | 1.137 | `robots/fr3/joint_limits.yaml:24` |
| joint4 | = | [-3.077, -0.1169] | [-3.077, -0.1169] | 2.62 | 87 / 87 | 0.195 | 0.21 | 1.137 | `robots/fr3/joint_limits.yaml:35` |
| joint5 | = | [-2.8763, 2.8763] | [-2.8763, 2.8763] | 5.26 | 12 / 12 | 0.074 | 0.21 | 0.763 | `robots/fr3/joint_limits.yaml:45` |
| joint6 | = | [0.4398, 4.6216] | [0.4398, 4.6216] | 4.18 | 12 / 12 | 0.074 | 0.21 | 0.44 | `robots/fr3/joint_limits.yaml:55` |
| joint7 | = | [-3.0508, 3.0508] | [-3.0508, 3.0508] | 5.26 | 12 / 12 | 0.074 | 0.21 | 0.248 | `robots/fr3/joint_limits.yaml:65` |

Franka's `dynamics.yaml` (identical keys for every joint; units stated only for motor_inertia):

| joint | D | K | damping | friction | mu_coulomb | mu_viscous | motor_inertia (kg m²) | gear_ratio | motor_inertia × gear_ratio² (kg m²) | packaged armature |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| joint1 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 4.2064e-05 | 120 | 0.60572 | 0.195 |
| joint2 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 4.2064e-05 | 120 | 0.60572 | 0.195 |
| joint3 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 120 | 0.46247 | 0.195 |
| joint4 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 120 | 0.46247 | 0.195 |
| joint5 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 80 | 0.20554 | 0.074 |
| joint6 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 80 | 0.20554 | 0.074 |
| joint7 | 1 | 7000 | 0.003 | 0.2 | 0 | 16 | 3.21163e-05 | 80 | 0.20554 | 0.074 |

| finger joint | pkg axis, range, armature, damping | Franka axis, range, damping, effort, velocity | coupling pkg / Franka |
| --- | --- | --- | --- |
| finger_joint1 | [0.0, 1.0, 0.0], [0, 0.04], 0.1, 0 | [0.0, 1.0, 0.0], [0, 0.04], 0.3, 100, 0.2 (`end_effectors/common/franka_hand.xacro:116`) | equality joint (finger_joint1 = finger_joint2) / - |
| finger_joint2 | [0.0, 1.0, 0.0], [0, 0.04], 0.1, 0 | [0.0, 1.0, 0.0], [0, 0.04], 0.3, 100, 0.2 (`end_effectors/common/franka_hand.xacro:124`) | equality joint (finger_joint1 = finger_joint2) / mimic |

Variants: `fr3_flange` identical inertials, frames and joint parameters on its 10 bodies (0 visual geoms, max mass, density 0, 0); `fr3_visual` identical inertials, frames and joint parameters on its 13 bodies (37 visual geoms, max mass, density 0, 0); `fr3_flange_visual` identical inertials, frames and joint parameters on its 10 bodies (28 visual geoms, max mass, density 0, 0).

### libfranka 0.21.3 `test/fr3.urdf` against franka_description `fr3`

Header: "This document was autogenerated by xacro from /workspaces/src/franka_description/robots/fr3/fr3.urdf.xacro".

Inertials (links 0–7 × mass, COM xyz, ixx ixy ixz iyy iyz izz): 80 of 80 values exactly equal as parsed floats, max abs difference 0.

Joint origins: joint1 equal, joint2 equal, joint3 equal, joint4 equal, joint5 equal, joint6 equal, joint7 equal, joint8 equal (axes 0 0 1 for joints 1–7, as franka_arm.xacro).

| joint | URDF `<limit>` [lower, upper] | URDF `<safety_controller>` soft | 2.9.0 `joint_limits.yaml` | URDF vel., effort | 2.9.0 vel., effort | URDF pbvl offset, decel. | 2.9.0 pbvl offset, decel. |
| --- | --- | --- | --- | --- | --- | --- | --- |
| joint1 | [-2.7501, 2.7501] (`:89`) | [-2.9007, 2.9007] | [-2.9007, 2.9007] (`robots/fr3/joint_limits.yaml:3`) | 2.62, 87 | 2.62, 87 | 0.3, 6 | 0.652, 6 |
| joint2 | [-1.7918, 1.7918] (`:131`) | [-1.8361, 1.8361] | [-1.8361, 1.8361] (`robots/fr3/joint_limits.yaml:13`) | 2.62, 87 | 2.62, 87 | 0.2, 2.585 | 0.25, 2.585 |
| joint3 | [-2.9065, 2.9065] (`:173`) | [-2.9007, 2.9007] | [-2.9007, 2.9007] (`robots/fr3/joint_limits.yaml:24`) | 2.62, 87 | 2.62, 87 | 0.2, 3.5 | 0.2005, 3.5 |
| joint4 | [-3.0481, -0.1458] (`:215`) | [-3.077, -0.1169] | [-3.077, -0.1169] (`robots/fr3/joint_limits.yaml:35`) | 2.62, 87 | 2.62, 87 | 0.3, 4 | 0.3542, 4 |
| joint5 | [-2.8101, 2.8101] (`:257`) | [-2.8763, 2.8763] | [-2.8763, 2.8763] (`robots/fr3/joint_limits.yaml:45`) | 5.26, 12 | 5.26, 12 | 0.35, 17 | 0.5738, 17 |
| joint6 | [0.54092, 4.5205] (`:285`) | [0.4398, 4.6216] | [0.4398, 4.6216] (`robots/fr3/joint_limits.yaml:55`) | 4.18, 12 | 4.18, 12 | 0.35, 5.5 | 0.4885, 5.5 |
| joint7 | [-3.0196, 3.0196] (`:313`) | [-3.0508, 3.0508] | [-3.0508, 3.0508] (`robots/fr3/joint_limits.yaml:65`) | 5.26, 12 | 5.26, 12 | 0.35, 17 | 0.4592, 17 |

URDF `<dynamics>` attributes: D=1, K=7000, damping=0.003, friction=0.2, mu_coulomb=0, mu_viscous=16 (every joint); 2.9.0 adds motor_inertia and gear_ratio.

<!-- inventory:end -->

### Findings

1. **Frames agree.** The packaged body frames of link0–7, the hand and both fingers equal
   Franka's link frames: 0 mm everywhere, and at most 2e-6° of rotation, which comes from the
   hand quaternion being written to 7 digits. The packaged `flange` site is Franka's link8
   exactly. The hand mount (link8, −45° about z), the finger origins (0.0584 m), the right
   finger's π rotation and the opening convention (each finger 0–0.04 m along its own y) are the
   same in both. Phase 2 therefore needs no frame transform for any inertial. One difference
   lies outside dynamics: the packaged `grasp` site is 0.107 m along the hand z axis and rotated
   180° about y, while Franka's `hand_tcp` is 0.1034 m with no rotation (`franka_robot.xacro:32`).
2. **Panda inertials differ wholesale from `fer`.**
   - The masses of links 1–7 sum to 16.062132 kg packaged and 13.785930 kg in Franka's
     description (+16.51%), reproducing the issue.
   - Per link, the COMs differ by 12–65 mm and the masses by 23–105%. The inertia tensors'
     rel F ranges from 0.56 to 50.6.
   - The packaged link1 has Ixx = 0.703 and Iyy = 0.707 kg m², against Franka's 0.0156 and
     0.0144.
3. **Franka's `fer` link4 inertia is not physical.**
   - Its principal moments are 0.00368, 0.00796 and 0.01274 kg m². Since A + B = 0.01164 < C,
     it fails the triangle inequality.
   - mujoco 3.14.0 refuses to compile it ("inertia must satisfy A + B >= C").
   - `balanceinertia="true"` would replace the tensor with an isotropic 0.00812 kg m².
   - Every other Franka tensor, including the hand's and the fingers', compiles.
   - Franka's 2.9.0 README calls `fer` "not supported" (`README.rst:17`).
   - **Needs a decision before the Panda is generated from `fer`.**
4. **FR3 inertials already match `fr3`, to Menagerie's 6 significant digits.** Over links 1–7:
   - masses agree within 4.7e-6 kg (sum 15.494813 vs 15.494801 kg);
   - COMs agree within 5e-5 mm;
   - rel F is at most 1.8e-6.
5. **link0 is welded to the world, so these values do not move the arm.** The packaged FR3's
   link0 has no `<inertial>`, and its collision geoms have mass 0 and density 0, so the link
   compiles to 0 kg. The packaged Panda's link0 is 0.629769 kg. Franka gives 2.3966 kg for both
   arms.
6. **The hand: same bodies, different inertials.** Both arms use the same packaged hand.
   - The packaged hand is 0.73 kg at (−10, 0, 30) mm with a diagonal tensor (Menagerie), and each
     finger is 0.015 kg at the finger origin.
   - Franka's hand is 0.6544 kg at (−0.04, 11.9, 20.7) mm, and each finger is 0.0291 kg at
     (0, 15.3, 22.0) mm.
   - As an assembly: 0.76 vs 0.7126 kg, with COMs 15.6 mm apart and rel F 0.78–0.82.
   - The component boundaries match (one hand body, two finger bodies, the same frames).
   - The coupling differs: the packaged model uses an equality constraint, Franka's description
     a `mimic`.
   - Finger joint parameters differ. Packaged: armature 0.1, damping 0, ±60 N motor. Franka:
     damping 0.3, effort 100, velocity 0.2.
   - Neither source states the hand's hardware revision (not verified).
7. **Limits.** The packaged ranges, and actuator ctrlranges, equal 2.9.0 `joint_limits.yaml`
   exactly for both arms. Each packaged forcerange equals Franka's effort. The packaged models
   carry no velocity limit. 2.9.0 also gives FR3 position-based velocity limits (offset and
   deceleration), which nothing packaged uses.
8. **libfranka 0.21.3 `test/fr3.urdf`.**
   - All 80 inertial values of links 0–7 are exactly equal to 2.9.0 `fr3/inertials.yaml`, and
     all eight joint origins and axes are equal to `kinematics.yaml`.
   - All seven `<limit>` position ranges differ. Six are narrower (joint1 ±2.7501 vs ±2.9007;
     joint6 [0.54092, 4.5205] vs [0.4398, 4.6216]); joint3 is wider (±2.9065 vs ±2.9007).
   - Its `<safety_controller>` soft limits do equal 2.9.0's ranges.
   - Velocity, effort and deceleration limits agree, but all seven position-based velocity
     offsets differ.
   - Its `<dynamics>` lack `motor_inertia` and `gear_ratio`, which CHANGELOG 2.5.0 added, and
     its mesh paths are `meshes/robot_arms/…` where 2.9.0 has `meshes/robots/…`. The fixture was
     therefore generated from an earlier franka_description than 2.9.0 (an inference; the file
     names no version).
9. **`dynamics.yaml` is identical for `fer` and `fr3`.**
   - Every joint has D 1, K 7000, damping 0.003, friction 0.2, mu_coulomb 0 and mu_viscous 16.
   - motor_inertia is 4.206399e-5 kg m² (joints 1–2) and 3.211626e-5 kg m² (joints 3–7). The
     gear ratio is 120 (joints 1–4) and 80 (joints 5–7).
   - The file states units only for motor_inertia. URDF's standard `damping` and `friction` are
     N m s/rad and N m. The description does not document D, K or the mu_* fields; it only
     copies them into `<dynamics>` (`robots/common/utils.xacro:160-169`).
   - motor_inertia × gear_ratio² is 0.60572, 0.46247 and 0.20554 kg m², which equals the packaged
     **Panda** armature (0.6057, 0.4625, 0.2055) to its 4 digits. The packaged Panda armature is
     therefore the reflected rotor inertia.
   - The packaged FR3 armature (0.195, 0.074; Menagerie, identified) and its damping and
     frictionloss (0.21; 1.137, 0.763, 0.44, 0.248) are other values. The packaged Panda has
     damping and frictionloss 0.
   - Not verified offline: whether Franka's link inertials or libfranka's model already include
     the reflected inertia.
10. **Variants.** Every `*_flange`, `*_visual` and `*_flange_visual` variant compiles to the same
    body inertials, body frames and joint parameters as its base model, on all the bodies they
    share. Every visual geom has mass 0 and density 0, the FR3's included.
