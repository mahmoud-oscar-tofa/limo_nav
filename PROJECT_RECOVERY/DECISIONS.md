# Decision register

| ID | Choice | Rationale and consequence |
|---|---|---|
| D01 | Preserve the published baseline and distinguish Stanford's external fine-tune | [Decision](decision_records/D01_architecture.md). No waiver of original weights, local fine-tuning or physical validation. |
| D02 | Private same-branch clone at base 48ab43b | A separate shell had an open Git command in the supplied tree. The clone has independent objects/index; original untracked inputs remain intact. Guard all future edits and Git transfers. |
| D03 | Split recordings by physical collection group, then produce 24-action supervision | Reading the upstream head and training rollout identified 24 steps at 333 ms. Neighbouring frames share labels; common group/split and duplicate detection prevent repeated-window leakage. Version and freeze a manifest before model choice. |
| D04 | Freeze vision/text, fit the action head as the first small-data experiment | 30–60 trials are the target. Avoid fitting all visual parameters before a held-out test justifies it. The supervision is behavioral cloning of expert actions and differs from upstream weak visual labeling. Person A reviews before real training. |
| D05 | Predeclare observed-case intervention incidence and retain episode counts | An intervention rate per trial and severity per distance answer different questions. Missing guard logs exclude the trial only from the affected metric. |
| D06 | Reuse recorded detector frames with an independent CPU replay | The 8 labeled historical snapshots test known misses and one successful setup without actuation or new labels. Near-duplicate positions limit inference about generality. |

**Author checkpoint availability.** On 11 Dec 2026 the user confirmed they lacked access to the authors' pretrained model and could not locate it independently. The approved experiment list contains no substitution for the original baseline. Keep the Stanford diagnostic reproducible and refer the academic baseline choice to the team/course.
