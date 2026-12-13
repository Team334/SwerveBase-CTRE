# Git basics

**Git** is a program that records the history of your project's files. **GitHub** is a website that
stores a copy of a git project online so a team can share it. Git is the tool, GitHub is the place.

With git you can:

- See exactly what changed, when, and who changed it.
- Go back to an old version when something breaks.
- Work on a new idea on the side without breaking the working robot code.
- Let many students edit the same project and combine the results.

!!! note "AI agents and git"
    `AGENTS.md` tells AI agents never to run git commands unless a person asks in the same prompt.
    Students and mentors run git themselves. See [Team workflow](team-workflow.md).

## Words you need

| Word | Meaning |
| --- | --- |
| **Repository (repo)** | The project folder plus its whole history (kept in a hidden `.git` folder) |
| **Commit** | A saved snapshot of the files, with a message, an author and a time |
| **Branch** | A named line of commits. Lets you work separately from others |
| **Remote** | A copy of the repo on another computer. Usually called `origin` (GitHub) |
| **Clone** | Download a full copy of a repo |
| **Push** | Send your new commits to the remote |
| **Pull** | Get new commits from the remote into your branch |
| **Working tree** | The files on your disk right now |
| **Staging area** | The list of changes chosen for the next commit |

The cycle is: edit files, **stage** the changes you want, **commit** them, **push** to GitHub.

## Install git and set your name

=== "Windows"

    1. Install [Git for Windows](https://git-scm.com/download/win). The default options are fine.
    2. Open **Git Bash** (or PowerShell) and check:

    ```bash
    git --version
    ```

=== "macOS"

    1. Open Terminal and run `git --version`. If git is missing, macOS offers to install the command
       line developer tools. Accept.
    2. Or install with Homebrew: `brew install git`.

Tell git who you are. This name and email go on every commit you make:

```bash
git config --global user.name "Your Name"
git config --global user.email "you@example.com"
```

!!! tip "Use your GitHub email"
    Commits are linked to your GitHub account when the email matches one on your account. GitHub
    offers a private `noreply` address in Settings > Emails if you do not want your real one public.

## Get the code: clone

```bash
git clone https://github.com/Team334/SwerveBase-CTRE.git
cd SwerveBase-CTRE
```

This makes a folder with all the files and history. Check the repo URL with a mentor: the URL above
is the one in the root `README.md` badge, and your season's repo (made from the template) has its
own.

## The everyday commands

### status: what is going on?

```bash
git status
```

Shows your branch, which files changed, which are staged, and which are new. Run it often.

### add: choose what to commit

```bash
git add src/main/java/frc/robot/Constants.java   # one file
git add docs/                                      # a folder
```

Prefer adding named files over `git add .`, so you do not commit something by accident (a log file,
a key, a half-finished test).

### diff: see the changes

```bash
git diff            # changes not yet staged
git diff --staged   # changes staged for the next commit
```

Lines starting with `-` were removed, lines starting with `+` were added. Read your diff before every
commit.

### commit: save a snapshot

```bash
git commit -m "Tune the front camera std dev scaler"
```

A commit saves only what is **staged**. Make small commits that each do one thing.

### log: see history

```bash
git log --oneline -10
```

### pull and push: sync with GitHub

```bash
git pull     # download and merge others' commits into your branch
git push     # upload your commits
```

The first push of a new branch needs: `git push -u origin my-branch`. The `-u` remembers the link, so
later `git push` is enough.

!!! tip "Pull before you start work"
    Pull at the start of each work session. You then build on the newest code and have fewer
    conflicts. See [Team workflow](team-workflow.md#resolving-merge-conflicts).

## .gitignore

`.gitignore` is a file that lists things git should not track: build output, editor files, local
settings. Our `.gitignore` (at the repo root, started from the WPILib team's) includes:

| Entry | Why |
| --- | --- |
| `/build/` | Gradle output. Rebuilt every time, large |
| `.gradle` | Gradle's local cache |
| `*.class`, `*.jar`, `*.log` | Compiled files and logs |
| `site/` | The built documentation website (see [building these docs](../start/building-these-docs.md)) |
| `.venv/` | A local Python environment used to build the docs |

Open the `.gitignore` file to see the rest. A file already tracked is not ignored just because you add
it to `.gitignore`. Ask a mentor if you need to untrack one.

!!! warning "Do not edit what you do not understand"
    The top of `.gitignore` says WPILib made it and that removing entries can break IntelliSense.

## Good commit messages

A message should say **what the commit does**, so someone scanning `git log` understands the
project's story. This repo's recent history is a good model:

```text
Format the SysIdOpModes javadoc
Update graphify for the swerve notes changes
Apply the team swerve notes: vision heading gate, Limelight, torque current
Split SysId into one OpMode per test
Update CI for WPILib 2027
Add missing class javadocs
```

What these have in common:

- **Imperative mood**, as if finishing "This commit will...": `Add`, `Fix`, `Split`, `Update`.
- **One short line** (under about 70 characters), no period.
- **Specific**: say what changed, not "fixes" or "stuff" or "asdf".
- One idea per commit. If you need "and" three times, make three commits.

For something that needs more explanation, run `git commit` with no `-m`, write the short line, leave
a blank line, then write the reason in a paragraph.

## Undoing things

Git rarely loses committed work. The risk is in commands that throw away **uncommitted** work or
rewrite shared history.

### Safe

| Goal | Command |
| --- | --- |
| Unstage a file (keep your edits) | `git restore --staged path/to/File.java` |
| Throw away edits to one file | `git restore path/to/File.java` |
| Undo a pushed commit safely | `git revert <commit-id>` |
| Look at an old version | `git log`, then `git show <commit-id>` |

!!! warning "git restore path discards edits"
    `git restore File.java` (without `--staged`) permanently throws away your uncommitted changes in
    that file. Check `git diff File.java` first.

`git revert` makes a **new** commit that undoes an old one. History stays honest and it is safe on
shared branches.

### Dangerous

!!! danger "Never run these without a mentor, and never on a shared branch"
    - `git reset --hard` throws away all uncommitted changes and moves your branch. There is no
      undo for the uncommitted part.
    - `git push --force` (or `-f`) overwrites the remote branch with yours. It can delete other
      people's commits.
    - `git clean -fd` deletes untracked files.
    - `git checkout .` discards edits like `restore`.

If you already committed the work, you can usually recover it with `git reflog`, which lists
where your branch used to point. Ask a mentor before you try.

## VS Code Source Control

VS Code has git built in. Click the **Source Control** icon in the left bar (a branching symbol) or
press `Ctrl+Shift+G`.

- **Changes** lists edited files. Click a file to see a side-by-side diff.
- The **+** button next to a file stages it. The **-** on a staged file unstages it.
- Type a message in the box and click **Commit**.
- **Sync Changes** (or the `...` menu) pulls and pushes.
- The branch name in the bottom-left corner switches branches or creates one.

It runs the same git commands you saw above. When something odd happens, open the terminal and run
`git status`: it explains the state in words.

## Try it

!!! example "Exercise: your first commit"
    1. Clone the repo.
    2. Create a branch: `git switch -c my-first-change`.
    3. Edit a comment in any file.
    4. Run `git status`, `git diff`, `git add <file>`, and `git commit -m "Fix a typo in a comment"`.
    5. Run `git log --oneline -3` and find your commit.
    6. Push: `git push -u origin my-first-change`.

Next: [Team workflow](team-workflow.md).
