# Worktrees
Every branch is checked out side by side as a git worktree, so all branches can be developed at the same time without switching.

```
limo_nav/                     <- dev (full checkout, root branch)
└── .worktrees/               <- ignored by git
    ├── docs/                 <- branch docs, only docs/
    ├── code-limo_driver/     <- branch code-limo_driver, only code/limo_driver/
    └── research-slam/        <- branch research-slam, only research/slam/
```

- The repo root stays on **dev**
- Each worktree lives in `.worktrees/<branch>`
- Each worktree only checks out its own folder (sparse checkout, cone mode), plus root files

# Create a worktree for a new branch
Run from the repo root (on **dev**):

```
git worktree add -b <branch> .worktrees/<branch> dev
git -C .worktrees/<branch> sparse-checkout set <folder>
```

e.g. for `code/limo_driver`:

```
git worktree add -b code-limo_driver .worktrees/code-limo_driver dev
git -C .worktrees/code-limo_driver sparse-checkout set code/limo_driver
```

Sparse checkout is stored per worktree (`extensions.worktreeConfig`), so the root **dev** checkout keeps every folder.

# Check out an existing branch
```
git worktree add .worktrees/<branch> <branch>
git -C .worktrees/<branch> sparse-checkout set <folder>
```

# Work in a worktree
- `cd .worktrees/<branch>` (or open the folder in VS Code) and follow [commits.md](commits.md)
- First push: `git push -u origin <branch>`

# Merge back
From the worktree, following [branching.md](branching.md):

```
git merge dev
git push
```

Then from the repo root (on **dev**):

```
git merge <branch>
git push
```

# Remove a worktree
```
git worktree remove .worktrees/<branch>
git branch -d <branch>     # only once merged into dev
```

- `git worktree list` — show all worktrees
- `git worktree prune` — clean up worktrees deleted by hand
