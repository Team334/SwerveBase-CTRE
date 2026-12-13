# Building these docs

This site is built with [Zensical](https://zensical.org), a static site generator from the team
behind Material for MkDocs. Pages are Markdown files in `docs/`; `zensical.toml` at the repo root
holds the site settings and the navigation menu.

## One-time setup

You need Python 3.11 or newer (Zensical 0.1.6 requires it). Make a virtual environment (a private
folder of Python packages for this project) and install the pinned Zensical version from
`requirements-docs.txt`:

=== "Windows (PowerShell)"

    ```powershell
    py -m venv .venv
    .venv\Scripts\Activate.ps1
    pip install -r requirements-docs.txt
    ```

=== "macOS / Linux"

    ```bash
    python3 -m venv .venv
    source .venv/bin/activate
    pip install -r requirements-docs.txt
    ```

`.venv/` and the built `site/` folder are in `.gitignore`, so they never get committed.

!!! note "uv users"
    If you install with uv, don't use its symlink link mode; Zensical doesn't support it.

## Preview while you write

```bash
zensical serve
```

This starts a local server (the address is printed in the terminal) and rebuilds when you save a
file.

## Check before you commit

```bash
zensical build --strict
```

`--strict` turns warnings into errors, so a link to a page that doesn't exist fails the build.
Fix every warning it prints.

## Adding a page

1. Create the Markdown file under `docs/`, in the folder for its section.
2. Add it to `nav` in `zensical.toml`, or it won't show in the menu.
3. Link to other pages with relative paths to the `.md` file, for example
   `[Commands v3](../guides/commands-v3.md)`.
4. Run `zensical build --strict`.

## Writing style

- Write for a student who joined this year. Define a term the first time you use it.
- Teach with this repo: real file paths, real class names, short real snippets.
- Don't describe an API you haven't checked against the code or the library. If something is
  unverified, say so in a `!!! warning` box.
- Say which version you checked against when it's 2027 alpha software.

The Markdown features available (admonitions, content tabs, tables, code blocks with copy buttons)
are listed in `[project.markdown_extensions]` in `zensical.toml`.

## Publishing

`.github/workflows/docs.yml` publishes the site to GitHub Pages at
<https://team334.github.io/SwerveBase-CTRE/>. It runs when a push to `main` or `wpilib-2027`
changes `docs/`, `zensical.toml`, `requirements-docs.txt` or the workflow itself. You can also start
it by hand from the repo's **Actions** tab (**Documentation → Run workflow**). It installs the pinned
Zensical, runs `zensical build --clean --strict` (so a broken link stops the deploy), and uploads
`site/` to Pages.

One-time setup, by someone with admin access to the repo:

1. **Settings → Pages → Build and deployment → Source: GitHub Actions.**
2. GitHub usually limits the `github-pages` environment to the default branch (`main`). If a
   deploy from `wpilib-2027` fails with an environment protection error, add `wpilib-2027` under
   **Settings → Environments → github-pages → Deployment branches**.

Both branches publish to the same site, so the last deploy wins. Once `wpilib-2027` is merged into
`main`, drop `wpilib-2027` from the workflow's `branches`.
