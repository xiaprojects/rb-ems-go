# CLAUDE.md

Full project guidance lives in **[AGENTS.md](AGENTS.md)** — read it first.

Highest-value reminders:

- **Safety-critical avionics (RB-04 EMS).** Be conservative; don't alter sensor decoding
  math, scaling, or SPI/I2C/GPIO framing without explicit confirmation.
- **Hardware-only execution.** Targets Raspberry Pi 5 / ARM64. On a dev box you can
  `go build` / `go vet` but cannot run the daemons (no SPI/I2C/GPIO, no test suite).
  Cross-compile with `GOOS=linux GOARCH=arm64 go build`.
- **Multi-module monorepo.** Each of `main/`, `rpm/`, `adc/`, `gpio/`, `power/`, `sysmon/` has its
  own `go.mod` — build each from its own directory (root `make` builds only `ems-chtegt`).
- **Dual licence: `AGPL-3.0-only` community edition + commercial licence** from
  XIAPROJECTS SRL (see AGENTS.md › Licensing). Keep the header on every source file. No
  copyleft third-party code; new dependencies must be permissive (MIT/BSD/Apache-2.0/ISC).
- **Development process (certification).** Follow
  [docs/development-process.md](docs/development-process.md): issue before any commit,
  one commit per step referring to `#N`, each passing `make ci`, tests tagged `// #N ACn`.
  The project skill [`ems-change`](.claude/skills/ems-change/SKILL.md) walks through it.
- **Commit only your own paths.** The working tree often holds the maintainer's uncommitted
  edits; never `git add -A`, and ask before pushing.
