# Team workflow

How we use git and GitHub together. Read [Git basics](basics.md) first.

## Branches in this repo

| Branch | What it is |
| --- | --- |
| `main` | The default branch, and the only one CI runs on |
| `wpilib-2027` | The 2027 base: WPILib 2027 / Commands v3 / SystemCore. This is what these docs describe, and where 2027 work branches from and merges back into |
| `bline` | An experiment using BLine autos instead of Choreo. The docs mention it only as an alternative |
| `wpilib-2026` | The older 2026 version (exists on the remote) |

Your own computer will also list your feature branches. The list changes, so run `git branch -a` for
the current picture. Branch names starting with `remotes/origin/` are the GitHub copies.

!!! note "Season template flow"
    This repo is a **GitHub template** (see the root `README.md`). At the start of a season we
    re-import the base into that season's WPILib release, then use the **Use this template** button
    on GitHub to create the season's robot repo. The new repo has the same files but a fresh
    history, and it does not stay linked to the template. Fixes made to the template later must be
    copied over by hand. Keep the template clean of season-specific code.

## Feature branches

Don't commit straight to a shared branch (`main`, `wpilib-2027`). Make a branch for each piece of
work, starting from the branch it belongs to. For 2027 code that's `wpilib-2027`:

```bash
git switch wpilib-2027
git pull
git switch -c add-intake-mechanism
```

- Name the branch for the work: `fix-vision-heading-gate`, `add-climber`. Lowercase, hyphens.
- One branch per task. Small branches are easy to review and easy to merge.
- Commit often on your branch. Push it so it is backed up on GitHub: `git push -u origin add-intake-mechanism`.

## Pull requests and reviews

A **pull request** (PR) asks to merge your branch into another. It is where the team reads and
discusses the change.

1. Push your branch.
2. On GitHub, click **Compare & pull request** (or **Pull requests > New**).
3. Pick the base branch (the one you branched from, `wpilib-2027` for 2027 code) and your branch as
   the compare branch.
4. Write a title and a short description: **what** changed, **why**, and **how you tested it**
   (simulation, on the robot, unit tests). Add photos or log screenshots for tuning changes.
5. Ask a teammate or mentor to review.
6. Fix what the reviewer finds: commit and push to the same branch. The PR updates itself.
7. When the reviewer approves and CI is green, merge.

!!! tip "Be a good reviewer"
    Read the diff. Ask "what happens if this fails on the field?" Look for: removed current limits,
    guessed CAN IDs, loops without yields, hand-edited `vendordeps/`. Say what is good too.

!!! warning "Robot safety changes need extra care"
    Never remove or loosen current limits, soft limits or brake settings in a PR without a mentor's
    agreement. This is a repo rule in `AGENTS.md`.

### AI-generated pull requests

If a pull request is opened by an AI agent, its description **must end** with this line, as a large
bold heading:

```text
## **This pull request was generated using AI.**
```

This is a rule in `AGENTS.md` ("Git Rules"). It lets reviewers know to read the change closely. Agents
also do not run git unless the prompt tells them to.

## CI: what runs on a pull request

CI (continuous integration) is a robot that checks your code on GitHub. It is defined in
`.github/workflows/main.yml`. It runs on every push to `main` and every pull request into `main`,
with two jobs on Ubuntu with Java 25:

| Job | Command | Fails when |
| --- | --- | --- |
| `spotless` | `./gradlew spotlessCheck` | Code is not formatted in the team style |
| `build` | `./gradlew build --stacktrace` | The code does not compile or a unit test fails |

If `build` fails, CI uploads Gradle's problems report as an artifact (`problems-report`).

Fix a failing check **before** asking for review:

```bash
./gradlew spotlessApply   # fixes formatting
./gradlew build           # compile and run the tests
```

Windows PowerShell uses `.\gradlew.bat`.

!!! note "CI only watches main"
    The workflow's triggers are `branches: [ main ]`. A PR into another branch (like `wpilib-2027`)
    does not trigger it. Run `./gradlew build` yourself in that case.

## Keeping your branch up to date

While you work, the base branch (`wpilib-2027` for 2027 code) moves. Bring its changes into your
branch regularly.

### Merge (recommended)

```bash
git switch my-branch
git fetch origin
git merge origin/wpilib-2027
```

A merge adds one commit that joins the two histories. It never rewrites your commits, so it is safe
even if you already pushed.

### Rebase

`git rebase origin/wpilib-2027` replays your commits on top of the newest base branch for a cleaner line.
It **rewrites** your commits, and then pushing needs `--force`. That is dangerous on a shared branch.

!!! tip "For students: use merge"
    Merge is harder to get wrong. Leave rebase to mentors, and never rebase a branch someone else is
    also using.

## Resolving merge conflicts

A **conflict** happens when two people changed the same lines. Git cannot choose, so it asks you.
Do not panic: nothing is lost.

1. Merge, and git reports `CONFLICT`:

    ```bash
    git merge origin/wpilib-2027
    ```

2. See which files conflict:

    ```bash
    git status
    ```

    They are listed under **Unmerged paths**.

3. Open a file. The conflict looks like this:

    ```text
    <<<<<<< HEAD
    public static final double ambiguityThreshold = 0.2;
    =======
    public static final double ambiguityThreshold = 0.15;
    >>>>>>> origin/wpilib-2027
    ```

    The part above `=======` is your branch, the part below is the other branch.

4. Decide the final code. It may be one side, the other, or a mix. Ask the other author if you are
   unsure. Then **delete the three marker lines** (`<<<<<<<`, `=======`, `>>>>>>>`). The file must
   be valid Java again.
5. Build to check: `./gradlew build`.
6. Stage and commit the resolved files:

    ```bash
    git add src/main/java/frc/robot/Constants.java
    git commit
    ```

    Git fills in a merge message. Save it.
7. Push: `git push`.

VS Code shows **Accept Current**, **Accept Incoming**, **Accept Both** buttons above each conflict.
They only edit the text, so still read the result and build.

!!! tip "Stuck halfway?"
    `git merge --abort` goes back to before the merge. It is safe.

!!! tip "Avoid conflicts"
    Pull often, keep branches short, and do not reformat whole files in a feature branch. Run
    `./gradlew spotlessApply` before you commit so the format matches everyone's.

Generated files, such as `src/main/java/frc/robot/generated/TunerConstants.java`, are made by the CTRE
tool. On a conflict there, regenerate it rather than hand-merging. Same for `vendordeps/`:
do not edit it by hand, use the WPILib vendor dependency tools (see [Vendordeps](../vendordeps.md)).

## Never commit secrets

A **secret** is a password, token, API key or private key. Git keeps history forever, and a repo that
goes public (or is shared) exposes everything ever committed, even if you delete the file later.

- Do not put tokens, passwords or Wi-Fi/radio credentials in code or config files.
- Check `git status` and `git diff --staged` before you commit.
- If you commit a secret by mistake, **tell a mentor immediately**. The secret must be treated as
  leaked and replaced. Deleting it in a new commit is not enough.

`AGENTS.md` says the same: do not commit secrets or credentials.

## Checklist before a pull request

- [ ] Branch is up to date with its base branch
- [ ] `./gradlew spotlessApply` and `./gradlew build` pass
- [ ] Tested in simulation (and on the robot if hardware changed)
- [ ] No guessed CAN IDs, no removed limits, no hand-edited `vendordeps/`
- [ ] No secrets, no stray files (`git status` is clean of surprises)
- [ ] Description says what, why and how you tested
- [ ] If an AI wrote the PR: the bold AI notice is the last line

## Try it

!!! example "Exercise: practice a conflict"
    In a scratch branch, change one line of a comment. Switch to another new branch from the same
    starting point and change the same line differently. Merge one into the other, resolve the
    conflict, and commit. Then use `git log --oneline --graph` to see the merge.
