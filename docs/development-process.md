# Development process

RB-04 EMS is on the RB-Avionics certification roadmap. Certification asks for evidence that
every line of shipped code comes from a stated requirement, was designed, reviewed and
tested against that requirement, and can be traced to an exact released build. This
process produces that evidence as a side effect of normal work, in GitHub and in git.

Every change goes through the same steps, in order:

**Requirement → Architecture → Implementation → Automation test → Hardware check → Deploy**

The requirement is a GitHub issue; each later step is a commit or an issue record that
refers to it. Issue #16 (probe failure alerts) is the closest existing example, though it
predates the issue template below.

> This process makes the project ready for certification; it does not certify it. The
> certification basis (the standard and the software level, for example DO-178C or
> ASTM F2490 for an engine monitor) is agreed with the authority, and this document will be
> revised to meet it when it is fixed.

## 1. Requirement: open an issue first

Open the issue before any commit, even when the code already exists in the working tree.

```bash
gh issue create --label enhancement --title "<what the EMS must do>" --body-file issue.md
# or, interactively, with the template in .github/ISSUE_TEMPLATE/requirement.md
gh issue create --template requirement.md
```

Labels: `enhancement` for new behaviour, `bug` for a fault (including a problem report from
the field), `documentation` for docs only.

The body has five sections:

```markdown
## Requirement
What must happen and who needs it (pilot, installer, maintainer). No solution here.

## Acceptance criteria
- AC1: Testable statements: thresholds, timings, units, what must NOT happen.
- AC2: ...
- Always include: a failing probe or bus never stops the other probes or the daemon,
  and whether RB-01 payload keys, alert titles or config fields change.

## Safety assessment
- What the pilot sees if this function fails or shows a wrong value
  (lost reading, frozen reading, misleading reading, false alert, missing alert).
- Failure effect: none / minor / major / hazardous. If not "none", say how it is detected
  (probe failure alert, value out of range, etc.).
- Touches sensor decoding, scaling or SPI/I2C/GPIO framing: yes / no.
  If yes, the owner's explicit approval is recorded on this issue before implementation.

## Architecture
Which modules (`main/`, `rpm/`, `adc/`, `gpio/`, `sysmon/`) own what, which sections of
AGENTS.md change, which datasheet tables apply, and what stays out of scope (tech debt).

## Process
- [x] Requirement (this issue)
- [ ] Architecture
- [ ] Implementation
- [ ] Automation test
- [ ] Hardware check: <the concrete test on a Pi 5 with the real probe>
- [ ] Deploy
```

The issue number is the requirement identifier: `#N` for the requirement, `#N AC2` for one
acceptance criterion. Use `#N` in every commit that follows.

## 2–4. One commit per step, straight to main

| Step | Files | Message |
|---|---|---|
| Architecture | `AGENTS.md` (config fields, `kind` reference, alerts, payload keys), `CLAUDE.md` (decision or reminder), `docs/tech-debt.md` | `<Feature>: interface and decision #N` |
| Implementation | `main/`, `rpm/`, `adc/`, `gpio/`, `sysmon/` sources, their `*.json` configs and `*.service` units, `Makefile`, `README.md` | `<Feature>: implementation #N` |
| Automation test | `*_test.go` beside each module | `<Feature>: tests #N` |

Rules:

- **Each commit must pass on its own.** After the implementation commit, run the checks
  in a throwaway worktree of that commit before the tests are committed:

  ```bash
  git worktree add /tmp/wt HEAD
  (cd /tmp/wt && make ci)
  git worktree remove --force /tmp/wt
  ```

  If the implementation fails without its tests (for example `TestShippedConfig` rejects a
  new config field until the test learns it), merge the implementation and tests commits
  into one, and say so on the issue.
- **Every acceptance criterion has a test, and the test names it.** Put `// #N AC1` on the
  test function, so `git grep "#N AC"` lists the evidence for each criterion. A criterion
  that can only be checked on hardware says so and goes into the hardware check.
- **Decoder tests come from the datasheet.** Expected values for MAX31855, MAX31856,
  MAX31865 and ADS1115 cite the datasheet table they come from. Change such a test only
  when the datasheet agrees, and say which table on the issue.
- Before pushing, run locally:

  ```bash
  make ci          # fmt-check, check-dup, vet (native + linux/arm64), test -race, build-arm64
  make package     # the tarball CI will publish
  ```

- Edit `alert.go` / `alert_test.go` in `main/` and copy them to `adc/` and `gpio/` in the
  same commit (`make check-dup` enforces it).
- Keep the AGPL-3.0 header (© XIAPROJECTS SRL) on every source file, new ones included.
  The code is dual-licensed (AGPL-3.0-only community edition + XIAPROJECTS SRL commercial
  licence), so no copyleft third-party code and only permissively licensed dependencies
  (MIT/BSD/Apache-2.0/ISC); anything else needs the maintainer's approval on the issue.
- Commit only the files of this change. Anything unrelated gets its own issue.
- A step with nothing to change (a bug fix with no interface change, for example) is
  skipped, and the issue says so.

## After pushing

```bash
git push origin main
gh run watch <run id> --exit-status      # CI: make ci + make package on Go 1.24
```

Then update the issue:

1. Edit the body to tick Architecture, Implementation and Automation test.
2. Comment with the commit hashes, the link to the green CI run, and the trace from each
   acceptance criterion to its test:

   ```markdown
   Commits: abc1234 (architecture), def5678 (implementation), 9abc012 (tests)
   CI: https://github.com/xiaprojects/rb-ems-go/actions/runs/<id>

   | Criterion | Evidence |
   |---|---|
   | AC1 | `adc/adc_test.go` TestDifferentialReading |
   | AC2 | hardware check |
   ```

3. **Leave the issue open** until the hardware check and deploy are done.

A red CI run is fixed by a new commit referring to the same issue; never rewrite pushed
history on main.

## Hardware check

Run the test written in the checklist on a Raspberry Pi 5 with the real sensor, and comment
on the issue with:

- the build: commit hash or package name (`rb-ems-<version>-linux-arm64.tgz`);
- the hardware: Pi, sensor chip, probe type, wiring (bus, CS / GPIO, I2C address);
- the config used (attach the JSON or the relevant part);
- where: bench, or aircraft on the ground (registration and engine state);
- the procedure, what was expected and what was observed, with photos or logs when useful;
- the date and who did it.

If something is still unverified on hardware, list it in a "Not yet verified on hardware"
section of `AGENTS.md` until it is.

## 5. Deploy

Only when it has been decided, usually after the hardware check:

1. Bump the OTA counter in `ota/ems.version` in one commit: `Release <version> #N`.
2. Tag `v<version>` (the RB-Avionics release, for example `v2.4.1`) and create a GitHub
   release that lists the issues it closes, states the OTA counter, and attaches the
   `rb-ems-<counter>-linux-arm64.tgz` built by CI for that tag with its SHA-256.
3. Build the OTA package on the Pi with `ota/create_ota_package.sh`.
4. Tick Deploy and close the issue.

A released build is never changed: a fix is a new issue and a new release.

## Problem reports

A fault seen in the field, on the bench or in review is a `bug` issue, opened even when the
fix is obvious. It states the released version or OTA counter, the hardware and config,
what was observed, and the safety effect. It then follows the same steps, and the
automation test reproduces the fault before the fix.

## Pull requests

The default is direct commits to main. A change is reviewed first, on a branch
`feature/<N>-<slug>` with a pull request whose description says `Closes #N`, when:

- the safety assessment is not "none", or
- it touches sensor decoding, scaling, SPI/I2C/GPIO framing or the probe failure alerts.

The reviewer is someone other than the author, and the approval is recorded on the pull
request. The same commits and checks apply.

## Where the certification evidence lives

| Evidence | Where |
|---|---|
| Requirements and acceptance criteria | GitHub issues, `#N` / `#N AC1` |
| Safety assessment per change | the issue's "Safety assessment" section |
| Architecture and interfaces | `AGENTS.md`, `docs/`, architecture commits |
| Source and configuration | git history on `main`, one commit per step |
| Requirement → test trace | `// #N ACn` in `*_test.go`, trace table on the issue |
| Verification results | CI runs linked on the issue, hardware check comments |
| Reviews | pull request approvals |
| Configuration of a release | tag `v<version>`, `ota/ems.version`, CI package and SHA-256 |
| Problem reports | `bug` issues and their fixing commits |
