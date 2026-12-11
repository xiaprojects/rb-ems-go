---
name: Requirement / problem report
about: Every change starts here (see docs/development-process.md)
title: "<what the EMS must do>"
labels: enhancement
---

## Requirement
What must happen and who needs it (pilot, installer, maintainer). No solution here.

## Acceptance criteria
- AC1: Testable statement: threshold, timing, unit, what must NOT happen.
- AC2: A failing probe or bus never stops the other probes or the daemon.
- AC3: RB-01 payload keys, alert titles and config fields: unchanged / changed as follows.

## Safety assessment
- What the pilot sees if this function fails or shows a wrong value:
- Failure effect (none / minor / major / hazardous), and how it is detected:
- Touches sensor decoding, scaling or SPI/I2C/GPIO framing (yes / no):
  if yes, the owner's approval is recorded here before implementation.

## Architecture
Modules involved, AGENTS.md sections that change, datasheet tables that apply,
what stays out of scope.

## Process
- [x] Requirement (this issue)
- [ ] Architecture
- [ ] Implementation
- [ ] Automation test
- [ ] Hardware check: <the concrete test on a Pi 5 with the real probe>
- [ ] Deploy
