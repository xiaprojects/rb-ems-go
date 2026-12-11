# INA2xx power monitor (`power/`, `ems-power`): implementation notes

Requirement: issue #22. This page is the reference for the driver. Use it when you change the
`power/` daemon, add another chip of the family, or add a new daemon module to this repo
along the same lines.

## 1. What it does

`ems-power` reads TI INA237, INA238 and INA228 current/power monitors on the Pi I2C bus.
The shunt sits on the alternator output. The daemon posts the readings to RB-01 `/setEMS`
and raises the #16 probe failure alert when a chip stops answering or reports bad data.

```
ems-power.json ──► loadPowerConfig ──► buildPowerChips (validation, AC8)
                                            │ one powerChip per dev+addr
                                            ▼
                         goroutine per chip: runChipThread (recover + restart, AC6)
                                            │ every period_ms (time.Ticker, AC5)
                                            ▼
                    pollChip.cycle: ina2xx.read ─► scale r0/r0Offset ─► average ─► POST on change
                                            │
                                  RBAlertTracker (one per thread)
```

- **Idle mode (AC7).** A missing or unreadable config, invalid JSON, `enabled: false` or no
  valid sensor makes the daemon log once and sleep forever. It doesn't exit, because
  systemd `Restart=always` would restart it every 5 s, and it doesn't touch I2C. This
  matters because the OTA package ships the binary and unit but no settings.
- **One thread per chip.** Entries with the same `dev` + `addr` are one chip. Different
  chips never wait on each other, and a broken chip never stops another one or the daemon.
  The I2C bus handle is opened once per bus and shared; periph's sysfs I2C serializes `Tx`.
- **Posting.** Each thread posts only its own keys, and only when one of them changes
  (same rule as `adc/`). `RBEMSPostData` here has a 2 s HTTP timeout, unlike the other
  modules, so a hung RB-01 can't freeze a polling thread. A failed post is retried on the
  next cycle. When a chip fails nothing is posted, so RB-01 keeps the last value
  and the probe failure alert tells the pilot it's stale.

## 2. Chips and register map

Sources: TI **INA238** SLYS025B (May 2025), **INA237** SBOSA20A (May 2022), **INA228**
SLYS021A (May 2022). Registers are big-endian, MSB first. Read = write the pointer byte,
then read N bytes (`i2c.Dev.Tx([]byte{reg}, r)`). Write = pointer + 2 bytes.

| Addr | Register | INA237 / INA238 | INA228 |
|---|---|---|---|
| 00h | CONFIG | 16, bit 4 ADCRANGE | 16, bit 4 ADCRANGE, bit 5 TEMPCOMP, bit 14 RSTACC |
| 01h | ADC_CONFIG | 16, reset FB68h | same |
| 02h | SHUNT_CAL | 16, bits 14-0, reset 1000h | same |
| 04h | VSHUNT | 16 signed | 24, bits 23-4 signed (20-bit) |
| 05h | VBUS | 16 (signed, always positive) | 24, bits 23-4 (20-bit) |
| 06h | DIETEMP | 16, bits 15-4 signed | 16 signed |
| 07h | CURRENT | 16 signed | 24, bits 23-4 signed (20-bit) |
| 08h | POWER | 24 unsigned | 24 unsigned |
| 09h | ENERGY | — | 40 unsigned |
| 0Ah | CHARGE | — | 40 signed |
| 0Bh | DIAG_ALRT | 16 | 16 (+ bit 11 ENERGYOF, bit 10 CHARGEOF) |
| 3Eh | MANUFACTURER_ID | 5449h ("TI") | 5449h |
| 3Fh | DEVICE_ID | INA238: DIEID (15-4) = 238h. **INA237: not documented** | DIEID = 228h |

### Conversion factors

| Quantity | INA237 / INA238 | INA228 | Payload unit |
|---|---|---|---|
| Shunt voltage | 5 µV/LSB (ADCRANGE 0), 1.25 µV (ADCRANGE 1) | 312.5 nV, 78.125 nV | mV |
| Bus voltage | 3.125 mV/LSB | 195.3125 µV/LSB | V |
| Die temperature | 125 m°C/LSB (after >> 4) | 7.8125 m°C/LSB | °C |
| CURRENT_LSB | Imax / 2^15 | Imax / 2^19 | — |
| SHUNT_CAL | 819.2e6 × CURRENT_LSB × R | 13107.2e6 × CURRENT_LSB × R | — |
| Current | CURRENT_LSB × CURRENT | CURRENT_LSB × CURRENT | A |
| Power | 0.2 × CURRENT_LSB × POWER | 3.2 × CURRENT_LSB × POWER | W |
| Energy | — | 16 × 3.2 × CURRENT_LSB × ENERGY (J) | Wh (J / 3600) |
| Charge | — | CURRENT_LSB × CHARGE (C) | Ah (C / 3600) |

SHUNT_CAL is multiplied by 4 when ADCRANGE = 1. It is rounded to the nearest integer and
must fit 1…32767 (bit 15 is reserved). Decoding uses the nominal CURRENT_LSB of the
datasheet equations. The rounding error of SHUNT_CAL is at most 0.5 counts, which the
configuration keeps small: for example 2250 counts for 60 A on 1.5 mΩ, an error of 0.02 %.

### Datasheet test vectors (used by `power/ina2xx_test.go`)

Design example: Imax = 10 A, R = 16.2 mΩ, ADCRANGE = 0, so **SHUNT_CAL = 4050** (FD2h) on
all three chips (INA238 section 7.2.2.3; INA228 gives the same from its own equation).

| Parameter | INA237/238 (Table 7-4 / 8-4) | INA228 (Table 8-4) | Value |
|---|---|---|---|
| Shunt voltage | 19440 | 311040 | 0.0972 V |
| Current | 19660 | 314572 | 5.9997 A / 6 A |
| Bus voltage | 15360 | 245760 | 48 V |
| Power | 4718604 | 4718604 | 288 W |
| Energy | — | 1061683200 | 1036800 J = 288 Wh |
| Charge | — | 1132462080 | 21600 C = 6 Ah |
| Temperature | 200 | 3200 | 25 °C |

INA228 "returned values" are the 20-bit fields. The register holds them shifted left by 4,
and the INA237/238 DIETEMP register holds its value shifted left by 4 too. The tests put
the shifted register value on the fake bus.

## 3. Driver sequence (`power/ina2xx.go`)

**Configure** (first read, and after any failed read):
1. Read MANUFACTURER_ID and require 5449h.
2. Read DEVICE_ID. INA238 requires DIEID 238h and INA228 requires 228h. INA237 rejects
   228h: INA237 and INA238 decode identically, so the only harmful mix-up is an INA228
   decoded as a 16-bit chip.
3. Write CONFIG = ADCRANGE << 4. CONVDLY, TEMPCOMP and RSTACC stay 0.
4. Write ADC_CONFIG = F000h (continuous bus, shunt and temperature) | 5 << 9 | 5 << 6 |
   5 << 3 (1052 µs each) | AVG code. AVG 1/4/16/64/128/256/512/1024 maps to code 0–7,
   default 64. So ADC_CONFIG = FB6Bh at 64.
5. Write SHUNT_CAL.
6. **Settle.** Values are withheld (neither success nor failure) until two full conversion
   cycles have passed, 2 × 3 × 1052 µs × AVG (about 404 ms at AVG 64). The first results
   after the writes could still come from the previous calibration.

**Every cycle**:
1. Read back CONFIG (bits 15-14 masked: self-clearing), ADC_CONFIG and SHUNT_CAL. A
   mismatch means the chip was reset or power-cycled (SHUNT_CAL reads 1000h). The cycle
   fails and the next one configures again.
2. Read DIAG_ALRT. MATHOF (bit 9) = 1 or MEMSTAT (bit 0) = 0 fails the whole cycle. On
   INA228, ENERGYOF (bit 11) / CHARGEOF (bit 10) fail only `energy` / `charge`.
3. Read only the registers that a configured measure needs, and decode them with the
   table above.

Not used, on purpose: CNVRF (in transparent mode the datasheet doesn't say when it
clears), the ALERT pin and the limit registers, SHUNT_TEMPCO, and resetting the INA228
accumulators. ENERGY and CHARGE count from the chip's power-up and roll over at 2^40.

## 4. Configuration rules (`buildPowerChips`, AC8)

An invalid entry is logged and dropped, and the rest keep running:
- an empty or duplicated `name` (the second one is dropped);
- an unknown `kind` or `measure`, or `energy` / `charge` on a chip other than INA228;
- `dev` that isn't `N` or `i2c-N`, or `addr` outside `0x40`–`0x4F`;
- `shunt_ohm` ≤ 0, `max_current_a` ≤ 0, `adc_range` not 0/1, `adc_avg` not in the list,
  SHUNT_CAL outside 1…32767, or `max_current_a × shunt_ohm` above the ADC range (the
  reading would saturate before Imax);
- for a second entry of the same chip: `kind`, `shunt_ohm`, `max_current_a`, `adc_range`
  or `adc_avg` that differ from the first entry.

`period_ms` outside 100…5000 is logged and replaced by 500. `r0` missing means 1, unlike
`adc/`: a forgotten `r0` must not post a constant 0 A that looks valid.

## 5. Tests (`power/*_test.go`)

| Test | Proves |
|---|---|
| `TestINA2xxDatasheetVectors`, `TestINA2xxNegativeValues` | decoding of every measure on all three chips, register framing, two's complement (AC1) |
| `TestINA2xxIdentification` | chip ID checks; a wrong `kind` is never decoded or written (AC2) |
| `TestINA2xxShuntCal`, `TestINA2xxConfigureAndSettle` | SHUNT_CAL equations, design example 4050, register writes, settle time (AC3) |
| `TestINA2xxReconfigureAfterReset`, `TestINA2xxDiagFlags` | readback (including SHUNT_CAL as the only sign of a reset), MATHOF / MEMSTAT / accumulator flags (AC3, AC4) |
| `TestPollCycle`, `TestPollCycleAlerts`, `TestPollCycleAccumulatorOverflow` | scaling, value type, average, change detection, alert raise and end (AC1, AC3–AC5) |
| `TestFailingChipDoesNotStopOthers`, `TestThreadRestartsAfterPanic` | failure isolation, panic recovery (AC6) |
| `TestPeriod`, `TestPowerPeriod` | ticker period within ±10 %, `period_ms` range (AC5) |
| `TestIdle` | idle mode: no thread, no bus opened, no post (AC7) |
| `TestBuildPowerChipsRejects`, `TestBuildPowerChipsGrouping`, `TestINA2xxCalibrationRejects` | configuration rules (AC8) |
| `TestShippedConfig` | shipped config disabled, valid, expected payload keys (AC10) |

The decoding tests were checked by mutation: changing a calibration constant, an LSB,
the 20-bit sign extension, the SHUNT_CAL readback, the INA237 die rejection or the MEMSTAT
check each makes at least one test fail.

`fakeINA` in `power/ina2xx_test.go` emulates the register file of each chip, including
the reset value of SHUNT_CAL. A test can "power-cycle" it, flip DIAG_ALRT bits or make
`Tx` fail.

## 6. Reuse

### Adding another chip of the family

1. Add a `inaSpec` entry: die ID, register widths (`wide`), the calibration constant and
   current bits, and the LSB values. Copy each number from the datasheet register
   descriptions, not from a sibling chip.
2. If its register map differs (INA226 and INA219 do: different addresses and no 24-bit
   registers), write a separate driver. Don't bend `inaSpec`.
3. Add its worked example ("Calculating Returned Values" table) to
   `TestINA2xxDatasheetVectors`, and update the tables on this page and in AGENTS.md.
4. SPI variants (INA229, INA239) have the same registers behind an SPI frame. They belong
   in a separate transport, behind the same decoding functions.

### Adding a new daemon module to this repo

What #22 had to touch to add `power/`:

- [ ] `<dir>/go.mod` (same module path `github.com/xiaprojects/rb-ems-go`), `go.sum`
- [ ] `<dir>/main.go`, the driver and daemon sources with the AGPL-3.0 header
- [ ] `<dir>/alert.go` and `alert_test.go` copied unchanged from `main/`, if it raises alerts
- [ ] `<dir>/<binary>.json` (shipped config), `<binary>.service`, `Makefile` (copied from `adc/`)
- [ ] root `Makefile`: `COMPONENTS` (`dir:binary`), `MODULES`, `DUP_DIRS` if alerting,
      `package` (service and config)
- [ ] `ota/create_ota_package.sh`: binary and service
- [ ] `AGENTS.md`: overview, layout table, build/run commands, alerts, `kind` reference,
      "Not yet verified on hardware"; `CLAUDE.md` module list
- [ ] `TestShippedConfig` for the new config
- [ ] First install on an existing RB-01: the OTA package doesn't ship settings and doesn't
      run `systemctl enable`, so plan how the config gets there and how the unit gets
      enabled.
