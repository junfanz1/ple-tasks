# Joint actuator selection for the Heron C6 collaborative arm

You are the mechatronics engineer on Project Heron, a six-axis collaborative arm with a 6 kg rated
payload. The mechanical structure is frozen. Your job is to select the joint modules: for each of the six
joints, one frameless motor, one strain-wave gearbox (frame size, series and ratio) and one holding brake,
built into the Heron housing of that frame size. The design review needs the selection, a constraint
register and a short design basis.

## Project files (read-only, in `/app/files/`)

- `requirements.md` — the design requirements: how to model the arm, tool, payload and joint modules,
  the conventions for gear efficiency and rotor inertia, and every requirement with its ID (C1–C13 per
  joint, G1–G3 for the arm), marked hard or soft.
- `arm.urdf` — the arm structure (links without joint modules).
- `catalog.xlsx` — the approved parts: Motors, Gearboxes, Brakes, Housings, and Notes with the vendors'
  rating rules. Units differ between sheets; read the column headers.
- `duty_cycles/C1.csv` … `C4.csv` — the four production programs (joint positions, velocities and
  accelerations in degrees, and the payload in the gripper).

## What to do

Choose a motor, gearbox and brake for every joint so that the arm meets **every hard requirement** for all
four duty cycles, at the **lowest total module cost** you can find. Meet the soft requirements wherever that
costs nothing extra. The joint modules' own masses load the joints closer to the base, so the choices are
coupled.

## Deliverables (write them to `/app/output/`)

1. `selection.csv` — exactly six rows, one per joint, with these columns:
   - `joint` — 1 to 6
   - `motor_id`, `gearbox_id`, `brake_id` — part numbers exactly as in `catalog.xlsx`
   - `peak_output_torque_Nm` — largest |gearbox output torque| over all samples of all cycles
   - `rms_motor_torque_Nm` — RMS motor torque of the worst cycle
   - `peak_input_speed_rpm` — largest gearbox input (motor) speed
   - `governing_constraint` — the ID among C3–C9 with the smallest relative margin at that joint
2. `constraint_register.csv` — columns `joint`, `constraint_id`, `value`, `limit`, `unit`, `pass`
   (`true`/`false`): one row for each joint and each of C1–C13 (78 rows), plus three rows with
   `joint` = `arm` for G1, G2 and G3. Values are your computed values for the selected design.
3. `design_basis.md` — the design basis for the review (at least 150 words): modelling assumptions, how you
   handled the module masses, the governing requirement at each joint, and the cost trade-offs you made.

Your selection is checked against every requirement using the part numbers you give; the numbers you report
are compared with independently recomputed values. A lower total cost scores higher, but only if every hard
requirement is met.
