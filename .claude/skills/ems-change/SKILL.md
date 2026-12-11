---
name: ems-change
description: Drive a change to rb-ems-go (RB-04 EMS) through the certification process, from GitHub issue to release - requirement issue, architecture / implementation / tests commits referring to #N, make ci per commit, AC trace table on the issue, hardware check record, OTA release. Use whenever the user asks to add a feature, fix a bug, add or change a sensor, config field, payload key or alert, report a field problem, record a hardware check, or cut a release in this repo, even if they don't mention issues or the process.
---

# RB-04 EMS change workflow

The rules are in [docs/development-process.md](../../../docs/development-process.md); read it
when in doubt. This skill is the checklist for running them. Issue #20 (Pi throttling) is the
reference example of a compliant change: `gh issue view 20 --comments`.

## 0. Before touching anything

- `git status`: the working tree often holds the maintainer's own uncommitted edits (debug
  logs, service tweaks). Never stage them with yours; `git add` explicit paths only, never
  `git add -A` / `-a`. Ask if one of them seems to belong to the change.
- Safety gate: if the change touches sensor decoding math, scaling (`r0`, `r0Offset`,
  gains), SPI/I2C/GPIO framing or `alert.go`, stop and get the owner's explicit approval,
  recorded on the issue, before implementing. Such changes also go through a PR on
  `feature/<N>-<slug>` instead of straight to main.

## 1. Requirement issue (before any commit)

Draft the body from `.github/ISSUE_TEMPLATE/requirement.md` in the scratchpad, show it to the
user, then:

```bash
gh issue create --label enhancement|bug|documentation --title "<what the EMS must do>" --body-file <file>
```

Good criteria are testable (bits, units, thresholds, timings) and always cover: a failing
probe/bus/command never stops the other sensors or the daemon; whether RB-01 payload keys,
alert titles or config fields change. State the out-of-scope items in Architecture.
A `bug` states version / OTA counter (`ota/ems.version`), hardware, config, observation,
safety effect, and its test reproduces the fault before the fix.

## 2. Commits, one per step, each green alone

| Step | Typical files | Message |
|---|---|---|
| Architecture | `AGENTS.md`, `CLAUDE.md`, `docs/` | `<Feature>: interface and decision #N` |
| Implementation | module sources, `*.json`, `*.service`, `Makefile`, `README.md` | `<Feature>: implementation #N` |
| Automation test | `*_test.go` | `<Feature>: tests #N` |

- Skip a step with nothing to change and say so on the issue (e.g. #20 skipped Architecture).
- Tag every test that proves a criterion: `// #N AC1` above the func.
- Decoder test values cite the datasheet table (MAX31855/31856/31865, ADS1115).
- `alert.go` / `alert_test.go`: edit in `main/`, copy to `adc/` and `gpio/` in the same commit.
- New source files get the AGPL-3.0 header (© XIAPROJECTS SRL) copied from a sibling file.
- Dual licence (AGPL-3.0-only + commercial): no copyleft third-party code; check a new
  dependency's licence is MIT/BSD/Apache-2.0/ISC, otherwise ask the maintainer first.
- Commit message ends with the Co-Authored-By trailer.

Verify the implementation commit without its tests before committing the tests:

```bash
git worktree add /tmp/claude-wt HEAD && (cd /tmp/claude-wt && make ci); git worktree remove --force /tmp/claude-wt
```

If it fails only because the tests are missing (e.g. `TestShippedConfig` rejects a new
field), squash implementation + tests into one commit and note it on the issue.
Then `make ci && make package` on the final tree.

## 3. Push and record (ask before pushing: it is outward-facing)

```bash
git push origin main
gh run list --limit 1 && gh run watch <id> --exit-status
```

Then on the issue: tick the finished steps in the body (`gh issue edit N --body-file`), and
comment with commits, CI link and the trace table:

```markdown
Commits: abc1234 (implementation), def5678 (tests). Architecture skipped: <why>.
CI: https://github.com/xiaprojects/rb-ems-go/actions/runs/<id>

| Criterion | Evidence |
|---|---|
| AC1 | `sysmon/sysmon_test.go` TestX; hardware check |
```

Leave it open until hardware check and deploy. A red CI is fixed by a new `#N` commit; never
rewrite pushed history.

## 4. Hardware check (the maintainer runs it on the Pi 5)

Claude cannot run the daemons. Help write the procedure and post the result comment: build
(commit or `rb-ems-<v>-linux-arm64.tgz`), hardware (Pi, chip, probe, bus/CS/GPIO/I2C addr),
config excerpt, place (bench / aircraft on ground), expected vs observed, date, who.
Anything unverified goes into a "Not yet verified on hardware" section of `AGENTS.md`.

## 5. Release (only when the maintainer decides)

1. Bump `ota/ems.version` alone: `Release <version> #N`.
2. Tag `v<version>`, GitHub release listing closed issues, OTA counter, CI tarball + SHA-256.
3. Maintainer builds the OTA package on the Pi (`ota/create_ota_package.sh`).
4. Tick Deploy, close the issues. A release video, if wanted, uses the `rb-video` skill.
