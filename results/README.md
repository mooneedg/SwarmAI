# Verified local experiment records

These JSON files are copied from measured local runs. The paired-batch copy changes only its checkpoint field from a machine-specific absolute path to `train-phase41-180/checkpoints/latest.pt`; the measured cases remain unchanged. Training runs and checkpoints are excluded from Git because they are generated artifacts. Re-run them locally to reproduce the workflow, using the stated seeds, package versions, and limits.

| Record | Meaning |
| --- | --- |
| `phase5-scenarios.json` | Original 24 disturbed rescue/exploration cases, 2,400-step limit |
| `phase5-scenarios-after.json` | First matched replay after frontier changes |
| `phase61-scenarios-final.json` | Matched replay after rescue improvements |
| `phase61-scenarios-longer-80s.json` | Separate 4,800-step time-limit experiment |
| `phase6-paired-batch.json` | Two paired destination seeds, three algorithms |
| `phase7-simulation-profile-before.json`, `phase7-simulation-profile-after.json` | Matched 300-step CPU profile |
| `rendering-comparison.json` | Measured 80-robot browser replay, baseline and optimized display modes |

The records support the exact counts in the root README. They do not establish general performance on arbitrary missions or hardware.
