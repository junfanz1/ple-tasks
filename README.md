# Joint actuator selection for a six-axis collaborative arm

A task for [Physical-Engineering's Last Exam (PLE)](https://ple-bench.com) in mechanical engineering. The agent sizes the joint modules of a six-axis collaborative arm: for each joint, one frameless motor, one strain-wave gearbox and one holding brake. The arm must meet every hard requirement over four production duty cycles at the lowest total module cost. Grading is deterministic: the verifier recomputes every requirement from the part numbers the agent selects.

- Task: `ple-community/cobot-joint-actuator-selection`
- Discipline: mechanical engineering (mechatronics, robot actuator sizing)
- Grading: `checks`, no LLM judge; separate verifier container without network
- Agent limits: 6 hours, 2 CPUs, 4 GB memory, no GPU
- Author: Junfan Zhu

## The problem

Project Heron is a fictional collaborative arm with a 6 kg rated payload and a frozen mechanical structure. The agent receives the project files read-only in `/app/files/`:

- `requirements.md`: the modelling conventions (module masses, tool, payload, rotor inertia, gear efficiency by power direction) and every requirement with its ID
- `arm.urdf`: the arm structure without joint modules
- `catalog.xlsx`: motors, gearboxes, brakes and housings, with the vendors' rating rules; units differ between sheets
- `duty_cycles/C1.csv` to `C4.csv`: four production programs sampled at 100 Hz, with the payload on or off

Each joint has nine hard requirements, C1 to C9: frame-size rules, gearbox repeated peak torque, emergency-stop momentary torque, motor peak torque and speed, gearbox input speed, RMS torque against the motor rating derated to 40 °C, and brake holding torque. It also has four soft ones, C10 to C13: gearbox life, average input speed, average output torque and inertia ratio. The arm as a whole has two hard requirements, G1 mass and G2 bus power, and one soft one, G3 TCP deflection. All names, parts and prices are fictional, and the files define every convention, so the task needs no outside data.

The agent writes three deliverables to `/app/output/`:

- `selection.csv`: six rows with the part numbers per joint, the peak output torque, RMS motor torque and peak input speed it computed, and the governing constraint
- `constraint_register.csv`: the value, limit and pass flag of every requirement, 78 joint rows and 3 arm rows
- `design_basis.md`: at least 150 words on assumptions, module masses, governing requirements and cost trade-offs

## Why it is hard

- The choices are coupled. Each module's mass is carried by the link on the base side of its joint, so a heavier module at the wrist raises torque, RMS, brake and bus-power demands at every joint below it. Sizing the joints one at a time from the wrist inward gives a compliant design, but not the cheapest one.
- Every demand comes from the arm's rigid-body dynamics: joint torques at every sample of four cycles with and without payload, the joint-space inertia matrix for the inertia ratio, and the TCP Jacobian for deflection. The agent has to build and check this model itself.
- The ratings follow vendor rules spread over several sheets in mixed units: temperature derating, emergency-stop torque through the gear, L10 life with average torque and speed, and an efficiency that depends on whether the motor drives or the load back-drives. One misapplied rule can make a design infeasible.

## Grading

The verifier reads only the part numbers in `selection.csv` and recomputes every requirement with its own dynamics model (`tests/cobot_model.py`). The numbers the agent reports never decide feasibility; they are only compared with the recomputed values.

- 113 checks: 81 design checks (56 hard, 25 soft) and 32 documentation checks. The documentation checks cover the three reported values and the governing constraint at each joint, the register's pass flags per joint and for the arm, and the length of the design basis.
- A reported value passes within 2% of the recomputed value or a small absolute tolerance. A governing constraint within 0.5 percentage points of the smallest margin counts as correct, and a pass flag within 0.5% of its limit is accepted either way.
- Score: `s = 0.4 p + 0.6 G O'`. Here `p` is the fraction of checks passed, `G = 1` only if every hard check passes, `O' = clip((O - O_naive) / (1 - O_naive), 0, 1)`, `O = C_min / C_design`, and `O_naive` is the same ratio for an oversized compliant baseline. `C_min` is the minimum total cost over every combination of frame, motor, gear series and ratio at all six joints that meets every hard requirement, found by exhaustive search with the grader's model.
- The score depends on the recomputed requirements and the total cost, not on matching a reference selection. More than one selection reaches the minimum cost, and each scores 1.000.
- A missing or malformed `selection.csv`, a row count other than six, or an unknown part number scores 0.

## Calibration

- Reference design: 1.000 (113 of 113 checks)
- Greedy sizing from the wrist inward: 0.735 (every hard requirement met, at a higher cost)
- Oversized compliant baseline: 0.400
- Designs sized with a model that drops one convention of `requirements.md` (module masses, pauses in the RMS, the emergency-stop check or gear efficiency) fail at least one hard requirement and score 0.38 to 0.39.

## How the task was checked

- The grader's recursive Newton–Euler dynamics agree with an independent Lagrangian computation to a worst relative error of 7.6e-10 over 150 random states.
- A reference solver that reads only the agent's files, `catalog.xlsx` included, reproduces the reference deliverables byte for byte and passes all 113 checks. The solver is kept outside this repository, as PLE requires.
- Edge cases score as intended: empty output 0; an unknown part 0; five rows 0; the reference selection without register and design basis 0.972; wrong reported values 0.958; shuffled or whitespace-padded rows 1.000; a design over the emergency-stop limit 0.382.

## Running it

With [Harbor](https://harborframework.com) and Docker:

```bash
harbor run -p cobot-joint-actuator-selection -a <agent> -m <model>
```

To grade a folder of deliverables directly (Python 3 with NumPy):

```bash
python3 tests/grade.py --deliverables /path/to/output --data tests/data --out /tmp/grade
```

This writes `reward.txt` and `grade.json`, which lists every check with its value and limit.

## Files

- `instruction.md`: the task statement the agent sees
- `task.toml`: Harbor configuration and PLE metadata
- `environment/`: the agent image (Python 3.12 with NumPy, SciPy, pandas and openpyxl) and the project files, copied read-only to `/app/files/`
- `tests/`: the verifier image, `test.sh`, `grade.py`, `cobot_model.py` and `data/` (the arm, catalog and cycles in machine-readable form, the requirement limits and the cost bounds)
