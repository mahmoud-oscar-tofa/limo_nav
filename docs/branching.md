# dev
- Is the root branch
- Holds the root files (`.gitignore`, `README.md`, `CITATIONS.bib`) and receives every merge
- When making a branch: from **dev** do `git worktree add -b <section>-<feature> .worktrees/<section>-<feature> dev` (see [worktrees.md](worktrees.md)), e.g. `git worktree add -b docs-conventions .worktrees/docs-conventions dev`

# Branch names
- **No `/` in branch names.** Use `-` instead, so a branch like `docs` never conflicts with `docs-conventions` (git cannot have both `docs` and `docs/conventions`)
- A branch name is the path of the folder it works in, with `/` replaced by `-`

| Folder               | Branch               | Worktree                       |
| -------------------- | -------------------- | ------------------------------ |
| `docs/`              | `docs`               | `.worktrees/docs`              |
| `docs/conventions/`  | `docs-conventions`   | `.worktrees/docs-conventions`  |
| `code/limo_driver/`  | `code-limo_driver`   | `.worktrees/code-limo_driver`  |

# Folder names
- Folder names follow branch names: create the folder at the path the branch name describes
- Use lowercase and `_` inside a folder name, never `-`. `-` is reserved as the path separator in branch names, so `code-limo_driver` can only mean `code/limo_driver` (ROS 2 package names need `_` anyway)

# One folder per branch
- A branch only contains changes to the folder it is named after
- Its worktree uses sparse checkout so only that folder (plus root files) is on disk
- Root files are changed on **dev**

# Sections
- **research**
- **docs**
- **material**
- **code**
- **testing**
- **management**

# Merge sequence
- Merge **dev** to `<section>-<feature>`
- Solve conflicts on `<section>-<feature>`
- Merge solved `<section>-<feature>` to **dev**
