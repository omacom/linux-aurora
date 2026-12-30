# Omacom carry workflow (`omacom/linux-aurora`)

This repository is Omacom's Apple Silicon Linux kernel carry fork of [`aurora-silicon/linux`](https://github.com/aurora-silicon/linux). Upstream `AGENTS.md`, `CLAUDE.md`, `GEMINI.md`, and `.github/aurora/` stay untouched so upstream syncs remain conflict-free and upstream-first PRs satisfy Aurora Silicon's policy guard.

For the wider Apple Silicon Omarchy repository map, see [`omacom/omarchy-mac-pkgs` CONTRIBUTING.md](https://github.com/omacom/omarchy-mac-pkgs/blob/main/CONTRIBUTING.md).

## Branch & carry model

| Role | Branch / file | Purpose |
| --- | --- | --- |
| Upstream PR target | `aurora-silicon/linux` (`main`) | Always open kernel PRs upstream here first (`integration/aurora` was renamed to `main` and retired; `aurora-wip` is frozen). |
| Upstream intake | `aurora-silicon/linux` (`rtb-1`) | Upstream baseline tracked in `[upstream]` of `carry.toml`. |
| Omacom integration branch | `omacom/linux-aurora` (`integration/aurora-7.3`) | Default branch. Holds Omacom-only commits (not entries in `carry.toml`) plus `carry.toml` listing upstream-pending carries. |
| Generated carry output | `omacom/linux-aurora` (versioned release branches like `carry/aurora-7.3.0-<N>`, plus rolling `carry/aurora-7.3`) | Built mechanically from `integration/aurora-7.3` (minus `carry.toml`) plus every `[[carry]]` entry in order. |
| Downstream package pin | `omacom/omarchy-pkgs` (`master`: `pkgbuilds/linux-aurora/PKGBUILD`) | Pins an immutable tagged release carry commit (e.g. `carry/aurora-7.3.0-22` / tag `aurora-7.3.0-22`) for `edge` → `rc` → `stable` channels. |

## Adding a carry entry

1. **Open the upstream PR first** against `aurora-silicon/linux` (`main`) following the [Aurora Silicon rulebook](https://github.com/aurora-silicon/agent-guidelines/blob/main/AGENTS.md).
2. **Tag the reviewed commit** on `omacom/linux-aurora`:
   - Upstream PR carry: push an annotated tag `refs/tags/carry-input/<N>-<sha12>` pointing to the full reviewed commit SHA.
   - Omacom-only temporary carry with no upstream PR yet: push `refs/tags/carry-input/ours-<sha12>` and record `upstream = "..."` explaining where it is headed and what blocks upstreaming.
3. **Add a `[[carry]]` entry in `carry.toml`** on `integration/aurora-7.3`:
   - Required fields: `pr = "aurora-silicon/linux#<N>"` (or `ours = "..."`), `commit = "<full-40-char-sha>"`, and `why = "..."` (what `edge` loses without it).
   - Optional fields documented in `carry.toml`: `deps`, `after`, `commits`, `merge = true`, `note`, `closed_ok`.
4. **Verify clean application** onto the current generated carry stack before opening the `carry.toml` PR against `integration/aurora-7.3`.
5. **Retirement**: once the upstream PR merges and reaches the `rtb-1` intake commit, the next sync retires its `[[carry]]` entry.

## PR & commit conventions

- Target `integration/aurora-7.3` for Omacom carry PRs (do not target legacy `main` or `integration/aurora`).
- Sign off every non-merge commit with DCO (`git commit -s` → `Signed-off-by: Name <email>`), required by `.github/workflows/pr-text.yml`.
- Include explicit `Tested:` and `Risk:` lines (stating `one-way` or `two-way` plus affected Macs) in every PR description, as checked by `.github/workflows/pr-text.yml`.
- Omit AI attribution (AI Co-Authored-By trailers, "Generated with" banners, and AI model names) from commits, PR titles/descriptions, code, and docs; human authorship and human `Signed-off-by:` / `Co-authored-by:` trailers are allowed.
- Note kernel/Mesa uAPI lockstep: changes affecting `drm/asahi` uAPI must coordinate with `omacom/mesa` (`integration/aurora-7.3`) and `omacom/omarchy-pkgs` (`pkgbuilds/linux-aurora` and `pkgbuilds/mesa-aurora`).
