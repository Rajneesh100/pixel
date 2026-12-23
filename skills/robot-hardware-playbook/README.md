# robot-hardware-playbook

A Claude skill with the rules, tolerances and checks from building [Pixel](https://github.com/Rajneesh100/pixel), a
tracked robot with a 4-servo arm and a phone for its senses (ESP32-S3, L298N/TB6612, MG90S servos, AS5600 angle sensors, PLA on a Bambu A1 mini, MuJoCo + PPO). It makes
Claude check before each step that can't be undone (first power-up, first motion, starting a print), only claim fits
and strength that a check proved, and design printed parts that need no supports.

| file | what it holds |
|---|---|
| `SKILL.md` | the checks to run before each irreversible step, and how to work with the builder |
| `references/electronics.md` | pins, staged power-up, power, motor drivers, servos, sensors, firmware safety, Wi-Fi/OTA |
| `references/printing.md` | orientation, overhang rules, tolerance table, fasteners, strength and weight, CAD hygiene, slicing |
| `references/mechanical.md` | the play check, holders, torque budgets, printed gearboxes, grippers, tracks, tipping, servo calibration |
| `references/simulation.md` | MuJoCo from CAD, motor/battery/sensor models, randomization, policy export, sim-to-real |
| `references/field-notes.md` | what went wrong, what it cost, and the rule each incident produced |
| `scripts/printcheck.py` | STL checker: floating regions, one-sided ledges, bridges, steep undersides, thin necks across layers, bed contact, tall parts, mesh errors, bed fit |
| `evals/` | three test prompts with pass/fail statements (`claude plugin eval .` runs them) |

## Install

Claude Code, for all your projects (run it again to update):

```
mkdir -p ~/.claude/skills && curl -sL https://github.com/Rajneesh100/pixel/archive/refs/heads/main.tar.gz | tar -xz -C ~/.claude/skills --strip-components=2 pixel-main/skills/robot-hardware-playbook
```

For one project only, run the same line inside the project with `.claude/skills` in place of `~/.claude/skills`.
Claude picks the skill up by itself when a task matches its description; ask for it by name if it doesn't.

Claude apps: zip this folder and upload it where your account manages skills.

## The STL checker on its own

```
pip install numpy scipy
python scripts/printcheck.py part.stl other_parts/ --bed 180x180x180
python scripts/printcheck.py part.stl --turn x180      # check it upside down
```

It reads binary or ASCII STL, checks each part in the orientation stored in the file, and exits with 1 if any part
fails. The defaults (45° slopes, 5 mm bridges fine, 12 mm the limit, 1 mm one-sided ledges) are deliberately
conservative; loosen them with the flags for a printer you know.
