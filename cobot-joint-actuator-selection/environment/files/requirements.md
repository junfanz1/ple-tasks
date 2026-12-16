# Project Heron C6 — joint actuator selection: design requirements (Rev. B)

Prepared for the mechatronics design review. All names, parts and prices are fictional.

## 1. Scope

Select one joint module for each of the six joints of the Heron C6 collaborative arm. A joint module is
one motor, one strain-wave gearbox and one holding brake of the same frame size, built into the Heron
housing of that frame size (`catalog.xlsx`, sheets Motors, Gearboxes, Brakes, Housings). The design must
meet every **hard** requirement in section 5 for all four duty cycles. Among designs that do, the one with
the lowest total module cost is preferred, and **soft** requirements should be met wherever that costs
nothing extra.

## 2. Arm model

- `arm.urdf` describes the arm structure only (shells, tubes, bearings, cabling): joint frames, axes,
  link masses, centres of mass and inertias. Every joint origin has zero rotation, so at q = 0 every link
  frame is parallel to the base frame; in that pose (pose S) the arm is stretched horizontally along +x.
- The base is mounted upright; gravity is 9.81 m/s² along −z of the base frame.
- **Joint modules.** Model each module (motor + gearbox + brake + housing) as a point mass at its joint's
  origin, carried by the link on the base side of that joint (joint i's module is fixed to link i−1; joint
  1's module sits on the base). Apart from the rotor-side inertia below, neglect module inertia.
- **Tool (gripper).** 0.80 kg, centre of mass on the flange axis 50 mm from
  the flange, inertia about its centre of mass diag(0.0015, 0.0012, 0.0015) kg·m² in
  the flange axes. The flange frame is parallel to link6's frame and the flange axis is joint 6's axis.
- **TCP.** On the flange axis, 100 mm from the flange.
- **Payload.** The rated part is a 6.0 kg box with its centre of mass at the TCP plus
  30 mm along the flange x axis and inertia about its centre of mass
  diag(0.0272, 0.065, 0.0522) kg·m² in the flange axes. It is held whenever a duty
  cycle's `payload_kg` column reads 6 and absent when it reads 0.
- **Rotor side.** For each joint, J_in = motor rotor inertia + brake inertia + gearbox input (wave generator)
  inertia. The motor supplies J_in · N · q̈ (N = gear ratio, q̈ the joint acceleration in rad/s²) in addition to
  the load torque passed through the gear. Neglect gyroscopic effects of the rotors and all friction other
  than gear efficiency.
- **Gear efficiency.** With T_out the gearbox output torque (the joint torque from the arm's rigid-body
  dynamics) and q̇ the joint speed: if T_out · q̇ ≥ 0 the motor drives, T_m = T_out / (N·η) + J_in·N·q̈;
  otherwise the load back-drives the gear, T_m = T_out · η / N + J_in·N·q̈.

## 3. Duty cycles

`duty_cycles/C1.csv` … `C4.csv` are the four production programs, sampled at 100 Hz: time,
joint positions (deg), velocities (deg/s), accelerations (deg/s²) and the payload in the gripper (kg).
Each program repeats back-to-back for whole shifts, one program at a time.

- Evaluate every quantity at the given samples only (no interpolation or re-sampling).
- Peak values are taken over all samples of all four cycles.
- RMS and average values are computed per cycle over all samples of that cycle, pauses included; the worst
  cycle governs. The drives hold position during pauses (the brakes stay released), so holding torque during
  pauses counts.

## 4. Ambient and catalog rules

- Ambient temperature 40 °C. Derate motor continuous torque as in catalog Note 1.
- Gearbox life, average torque and average input speed follow catalog Notes 4–5; electrical power follows Note 2.

## 5. Requirements

Use these IDs in the deliverables. Margins are (limit − value) / limit for ≤ requirements.

Per joint:

| ID | Type | Requirement |
|---|---|---|
| C1 | hard | Motor, gearbox and brake share one frame size. |
| C2 | hard | Frame size allowed at the joint (link bores and cable passage): J1 25 or 32; J2 25 or 32; J3 20 or 25; J4 17 or 20; J5 14 or 17; J6 14 or 17. |
| C3 | hard | Peak gearbox output torque ≤ repeated peak torque T_R. |
| C4 | hard | Emergency stop: motor peak torque × N × η ≤ gearbox momentary peak torque T_M. |
| C5 | hard | Peak motor torque T_m ≤ motor peak torque. |
| C6 | hard | Peak motor speed (N·\|q̇\|) ≤ motor max speed. |
| C7 | hard | Peak gearbox input speed ≤ gearbox max input speed. |
| C8 | hard | RMS motor torque (worst cycle) ≤ motor continuous torque derated to 40 °C. |
| C9 | hard | Brake: holding torque × N ≥ 1.5 × the largest static gravity torque at the joint over every sample of every duty cycle (with that sample's payload) and over pose S with the rated payload. |
| C10 | soft | Gearbox L10 life ≥ 20,000 h (worst cycle). |
| C11 | soft | Average input speed n_av ≤ the gearbox's average input speed limit (worst cycle). |
| C12 | soft | Average output torque T_av ≤ T_A (worst cycle). |
| C13 | soft | Inertia ratio ≤ 10: the largest load inertia over all duty-cycle samples, i.e. the diagonal element M_ii(q) of the arm's joint-space inertia matrix (links, modules, tool and payload; no rotors), divided by N²·J_in. |

Arm level:

| ID | Type | Requirement |
|---|---|---|
| G1 | hard | Arm mass (URDF structure + six modules + tool; payload excluded) ≤ 30 kg. |
| G2 | hard | Bus power: at every sample, the sum over the six joints of motor electrical input power ≤ 48 V × 12 A = 576 W. |
| G3 | soft | TCP static deflection in pose S with the rated payload ≤ 4.5 mm: δ = ‖J_v · Δq‖ with Δq_i = (static gravity torque at joint i) / K_i, K_i the gearbox torsional stiffness and J_v the TCP's translational Jacobian. |

## 6. Cost

Module cost = motor + gearbox + brake + housing unit prices. Total cost = sum over the six joints.
