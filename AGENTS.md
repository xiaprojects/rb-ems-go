# AGENTS.md — rb-ems-go (RB-04 Engine Monitoring System)

Guidance for AI coding agents (and humans) working in this repository. This is the
single source of truth; `CLAUDE.md` just points here.

## Project overview

`github.com/xiaprojects/rb-ems-go` is the **RB-04 Engine Monitoring System (EMS)**
component of the open-source **RB avionics** suite. It runs on a **Raspberry Pi 5
(ARM64)** with an 8" HDMI display and consists of several small Go daemons that poll
engine and aircraft sensors over **SPI / I2C / GPIO** and push the readings as JSON to
the **RB-01** display unit through a REST endpoint (default `/setEMS`).

Functions covered: engine RPM, temperatures (EGT/CHT/OAT), discrete GPIO state, and
analog (ADC) channels such as oil pressure/temperature and battery voltage, and the
alternator current/voltage/power from a TI INA237/INA238/INA228 power monitor. A system
monitor reports Raspberry Pi health.

> ⚠️ **Safety-critical avionics.** Be conservative. Do not change sensor decoding math,
> scaling factors, or SPI/I2C/GPIO framing without explicit confirmation from the user.

## Development process

Every change follows [docs/development-process.md](docs/development-process.md)
(certification roadmap): issue first, then one commit per step (architecture,
implementation, tests) referring to `#N`, each passing `make ci` on its own, tests tagged
`// #N ACn`, hardware check and release recorded on the issue. Claude Code users: the
project skill `.claude/skills/ems-change/` is the step-by-step checklist.

## Repository layout

This is a **multi-module monorepo**: each subdirectory is its own `main` package with
its **own `go.mod`**, and all of them declare the *same* module path
`github.com/xiaprojects/rb-ems-go`. Build and run each component from its own directory.

| Dir | Binary | Sensor tech | Entry point | Purpose |
|-----|--------|-------------|-------------|---------|
| `main/` | `ems-chtegt` | SPI thermocouple / RTD (MAX31855, MAX31856, MAX31865) | `main/main.go` → `ems_egt_cht_sample_spi()` in `main/egt.go` | EGT / CHT / OAT temperatures |
| `rpm/` | `ems-rpm` | GPIO pulse counting (`go-gpiocdev`, rising-edge IRQ + EMA smoothing) | `rpm/rpm.go` `main()` | Engine RPM |
| `adc/` | `ems-adc` | I2C ADS1115 ADC | `adc/main.go` → `ems_adc_sample_i2c()` in `adc/adc.go` | Oil pressure/temperature, battery voltage |
| `gpio/` | `ems-gpio` | Discrete GPIO read (`go-gpiocdev`) | `gpio/main.go` → `ems_gpio()` in `gpio/gpio.go` | Gear position switches |
| `power/` | `ems-power` | I2C TI INA237 / INA238 / INA228 power monitor | `power/main.go` → `ems_power()` in `power/power.go` | Alternator current, voltage, power, energy, charge |
| `sysmon/` | `rb-sysmon` | Shell commands (`kind:"executable"`) | `sysmon/sysmon.go` `main()` | Pi health: CPU/GPU temp, PMIC voltages, network, RAM |

## Architecture & shared pattern

Every component follows the same shape:

1. Read a JSON config file (`url` + `sensors[]` array).
2. Run an infinite poll loop.
3. Dispatch per-sensor on the `kind` field to the matching driver.
4. Apply linear scaling: `value = raw * r0 + r0Offset` (where present).
5. Change-detection — only POST when a reading changes (or after a max gap).
   `rpm/` repeats a steady value every 3 s. `adc/` repeats steady readings 1.5 s after the
   last successful POST, checked once per cycle, so at most 3 s apart as long as a cycle takes
   less than 3 s (#26; about 2.3 s with the shipped 7 sensors). A probe that cannot be read is
   left out, never repeated. `gpio/` and `power/` send changes only.
6. `http.POST` a JSON map to `url`, the RB-01 `/setEMS` REST API.

Each sensor's `name` becomes the **JSON payload key** sent to RB-01. The POST helper is
named `RBEMSPostData` and is duplicated in each module (intentionally — modules are
independent).

## Build / run / deploy

Target platform is **Linux / ARM64 on a Raspberry Pi**. From a Windows/macOS dev box,
cross-compile:

```sh
GOOS=linux GOARCH=arm64 go build
```

**`ems-chtegt` (root Makefile):**

```sh
make                 # go build -o ems-chtegt ./main/
make install         # deploy to /opt/stratux/bin, install systemd unit, copy ems.version
make clean
```

`make install` copies the binary to `/opt/stratux/bin`, installs
`debian/ems-chtegt.service`, enables it via systemd, and copies `ota/ems.version`.

**Other components** are built per-directory and each ships its own `*.service` systemd
unit (runs as user `pi`, `Restart=always`, logs to syslog):

```sh
cd rpm    && go build      # ems-rpm    (+ rpm/ems-rpm.service)
cd adc    && go build      # ems-adc    (+ adc/ems-adc.service)
cd gpio   && go build      # ems-gpio   (+ gpio/ems-gpio.service)
cd power  && go build      # ems-power  (+ power/ems-power.service)
cd sysmon && go build      # rb-sysmon  (+ sysmon/rb-sysmon.service)
```

**Run locally on the Pi** (each takes its config path):

```sh
./ems-chtegt ems-chtegt.json
./ems-rpm    rpm/ems-rpm.json          # also accepts flags: -ppr -window -alpha ...
./ems-adc    adc/ems-adc.json
./ems-gpio   gpio/ems-gpio.json
./ems-power  power/ems-power.json      # idles if the file is missing or "enabled" is false
./rb-sysmon  -config sysmon/rb-sysmon.json -wait 10 -state ""
```

Config files live beside each module: `main` uses the root `ems-chtegt.json`; the others
use `<dir>/ems-*.json` / `rb-sysmon.json`. The Stratux deploy layout puts configs under
`/opt/stratux/www/settings/`.

## Build & test automation

The root `Makefile` drives every module (CI runs `make ci` in `.github/workflows/ci.yml`):

```sh
make test         # unit tests of every module (-race)
make vet          # go vet, native and linux/arm64
make fmt-check    # gofmt
make check-dup    # main/, adc/, gpio/, power/ alert.go + alert_test.go must stay identical
make build-arm64  # all daemons for the Pi 5 -> dist/linux-arm64/
make package      # + dist/rb-ems-<ota/ems.version>-linux-arm64.tgz (bin, systemd, settings)
make ci           # fmt-check check-dup vet test build-arm64
```

Tests are hardware-free (`*_test.go` beside each module). SPI/I2C are replaced by fakes
of `spi.Conn` / `i2c.Bus` so the real driver functions run unchanged; RB-01 is an
`httptest` server. Decoder expectations come from the datasheet tables (MAX31855,
MAX31856, MAX31865, ADS1115, INA237, INA238, INA228), so a change in decoding math or register framing fails a
test — update the test only when the datasheet agrees. `TestShippedConfig` in each
module checks the JSON config files beside it only use values the driver accepts.
When you edit `alert.go` or `alert_test.go`, copy the file to all four modules.

## Conventions & constraints

- **Hardware-only execution.** `periph.io` (SPI/I2C) and `go-gpiocdev` (GPIO) only
  function on the Pi. On a dev machine you can build, vet and run the unit tests, but you
  **cannot run** the daemons or test against real sensors.
- **Preserve license headers.** See [Licensing](#licensing-rb-avionics-dual-licence) below.
- Some code comments are in **Italian** — that is expected, not a bug.

## Licensing (RB-Avionics dual licence)

RB-Avionics is open source and open design. XIAPROJECTS SRL licenses this repository two ways
(authoritative wording: the License section of [README.md](README.md)):

1. **Community edition: `AGPL-3.0-only`** ([LICENSE](LICENSE)). Free for all builders and
   personal use. Anyone who distributes it, or a modified version, or lets others use a
   modified version over a network, must offer the complete source under the same licence.
2. **Commercial licence** from XIAPROJECTS SRL, for products and services that cannot meet the
   AGPL terms (closed-source devices, firmware, services). Requests go through
   www.rbavionics.com or the Discord community.

What this means when you change the code:

- **Headers.** Every source file keeps the existing block: AGPL v3 notice, © XIAPROJECTS SRL,
  the RB-01..07 product list and the "Community edition / Dual licensing / Discord" lines.
  New files copy it from a sibling file. Don't change the licence text, the SPDX identity
  (`AGPL-3.0-only`) or the copyright holder.
- **XIAPROJECTS SRL must be able to relicense all of it.** The commercial licence only works if
  every line is the company's or under a permissive licence. Don't paste third-party code
  under GPL/LGPL/AGPL or another copyleft licence, and check a new Go dependency's licence
  first (MIT, BSD, Apache-2.0 and ISC are fine). Ask the maintainer about anything else.
- **Outside contributions** (PRs from people outside XIAPROJECTS SRL) affect relicensing: flag
  them to the maintainer and don't merge them on your own.
- Licensing is the maintainer's call: don't change README/LICENSE wording without asking.

## Probe failure alerts (RB-01 `POST /alert`)

`main/`, `adc/`, `gpio/` and `power/` push an `EVENT_TYPE_EMS_GENERIC_FAILURE` (type `13`) alert to
RB-01 when a probe fails to read `alertAfterFailures` times in a row (bus/CS error, chip
not responding, thermocouple fault, I2C error, conversion timeout, GPIO line error). The
alert title is `"<title> probe failure"`. On the first good read the alert is ended with
`{"Id": n, "Active": false}`. No keep-alive is sent while the fault lasts. The logic
lives in `alert.go`, duplicated in each module like `RBEMSPostData`.

Config fields (top level): `alertAfterFailures` (0 or missing = alerts disabled),
`alertUrl` (missing = `url` with the path replaced by `/alert`). Per sensor: `title`
(the name shown in the alert, missing = `name`). `rpm/` and `sysmon/` raise no alerts.
`power/` raises one alert per chip for chip-level faults (I2C error, wrong chip ID,
registers reset, `MATHOF`, `MEMSTAT`), titled with the chip's first sensor `title`, and one
per sensor for an `energy`/`charge` accumulator overflow. Each polling thread has its own
`RBAlertTracker` (the tracker is not goroutine-safe).

## Sensor `kind` reference

Per-component supported `kind` values and key config fields.

**`main/` (SPI temperatures)** — fields: `name`, `dev` (e.g. `/dev/spidev0.0`), `kind`,
`gpio` (>0 = manual chip-select on `GPIO{n}`, 0 = kernel CS), `spiMode` (0–3),
`r0`, `r0Offset`; top-level `busSpeed` (Hz). Supported `kind`:
- `MAX31855` — K-type thermocouple, chip's linear conversion (41.276 µV/°C) as read
- `MAX31855K-NIST` — K-type MAX31855 linearized with the NIST ITS-90 K polynomials using
  the chip's cold-junction temperature (#21); EMF outside −5.891…54.886 mV is a read
  failure. Use `r0: 1` unless a calibration says otherwise.
- Every `MAX31855*` sensor also sends its cold-junction (die) temperature as payload key
  `<name>_cj` (°C, unscaled) whenever the chip answers, even during a thermocouple fault;
  it never drives the probe failure alert.
- `MAX31856` / `MAX31856K` — K-type · `MAX31856J` — J-type · `MAX31856T` — T-type
- `MAX31865` — RTD (PT100)

**`rpm/`** — `kind: "gpiopulse"`; fields: `name`, `dev` (gpiochip, e.g.
`/dev/gpiochip0`), `gpio`. CLI flags tune `-ppr`, `-window`, `-alpha` (EMA), `-mindelta`,
`-maxgap`, `-debounce`.

**`adc/`** — `kind: "ADS1115"`; fields: `name`, `dev` (i2c bus, `0` or `i2c-1`), `addr`
(e.g. `0x48`), `channel` (0–3), `channel_neg` (optional; set it for a differential
`channel`−`channel_neg` reading, pairs 0-1/0-3/1-3/2-3 only; differential readings are
signed and not clamped at 0), `gain_mv` (6144/4096/2048/1024/512/256),
`dr_sps` (8/16/32/64/128/250/475/860), `r0`, `r0Offset`, `value_type` (`float`/`int`),
`average_level` (0 = none).

**`gpio/`** — `kind: "GPIO"`; fields: `name`, `dev`, `channel` (GPIO line offset). Emits
`0`/`1`.

**`power/`** — `kind`: `INA237`, `INA238` or `INA228`. Top level: `enabled` (false or
missing = the daemon idles), `period_ms` (100–5000, default 500), `url`, `alertUrl`,
`alertAfterFailures`. Per sensor: `name`, `title`, `dev` (i2c bus, `0` or `i2c-0`), `addr`
(`0x40`–`0x4F`; mind the ADS1115 at `0x48`/`0x49` on the same bus), `measure`
(`current` A, `bus_voltage` V, `shunt_voltage` mV, `power` W, `die_temp` °C, and on
INA228 only `energy` Wh and `charge` Ah), `shunt_ohm`, `max_current_a`, `adc_range`
(0 = ±163.84 mV, 1 = ±40.96 mV), `adc_avg` (1/4/16/64/128/256/512/1024, default 64),
`r0` (missing = 1), `r0Offset`, `value_type`, `average_level`. Entries with the same
`dev`+`addr` are one chip polled by one thread and must agree on `kind`, `shunt_ohm`,
`max_current_a`, `adc_range`, `adc_avg`. Driver, register table and test vectors:
[docs/power-ina2xx.md](docs/power-ina2xx.md).

**`sysmon/`** — `kind: "executable"`; fields: `name`, `dev` (a shell command whose stdout
is the value), `value_type` (`int`/`float`/`string`). Used for CPU/GPU temp, PMIC
voltages, network state, RAM, uptime, etc.

## Not yet verified on hardware

- `power/` INA237 / INA238 / INA228 driver (#22): unit-tested against the datasheet tables
  only, until the #22 hardware check is recorded.
