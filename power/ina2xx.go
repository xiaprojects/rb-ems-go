/*
This file is part of RB.

# Copyright (C) 2026 XIAPROJECTS SRL

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU Affero General Public License as published
by the Free Software Foundation, version 3.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
GNU Affero General Public License for more details.

You should have received a copy of the GNU Affero General Public License
along with this program. If not, see <https://www.gnu.org/licenses/>.

This source is part of the project RB:
01 -> Display with Synthetic vision, Autopilot and ADSB
02 -> Display with SixPack
03 -> Display with Autopilot, ADSB, Radio, Flight Computer
04 -> Display with EMS: Engine monitoring system
05 -> Display with Stratux BLE Traffic
06 -> Display with Android 6.25" 7" 8" 10" 10.2"

Community edition will be free for all builders and personal use as defined by the licensing model
Dual licensing for commercial agreement is available
Please join Discord community
*/
package main

/*
Driver for the TI INA237, INA238 and INA228 current / power monitors (I2C).

Sources (all constants below come from the register descriptions of these datasheets):
  INA238 SLYS025B, section 6.6 and 7.1.2
  INA237 SBOSA20A, section 7.6 and 8.1.2 (same register map as INA238, no DEVICE_ID documented)
  INA228 SLYS021A, section 7.6 and 8.1.2 (20-bit results in 24-bit registers, ENERGY, CHARGE)

See docs/power-ina2xx.md for the register table and the datasheet test vectors.
*/

import (
	"errors"
	"fmt"
	"math"
	"time"

	"periph.io/x/conn/v3/i2c"
)

const (
	inaRegConfig    = 0x00
	inaRegADCConfig = 0x01
	inaRegShuntCal  = 0x02
	inaRegVShunt    = 0x04
	inaRegVBus      = 0x05
	inaRegDieTemp   = 0x06
	inaRegCurrent   = 0x07
	inaRegPower     = 0x08
	inaRegEnergy    = 0x09 // INA228 only
	inaRegCharge    = 0x0A // INA228 only
	inaRegDiagAlrt  = 0x0B
	inaRegManufID   = 0x3E
	inaRegDeviceID  = 0x3F

	inaManufacturerTI = 0x5449 // "TI" in ASCII

	// DIAG_ALRT bits
	inaDiagEnergyOF = 1 << 11 // INA228 only
	inaDiagChargeOF = 1 << 10 // INA228 only
	inaDiagMathOF   = 1 << 9
	inaDiagMemStat  = 1 << 0 // 1 = trim memory OK, 0 = checksum error

	// CONFIG
	inaConfigADCRange  = 1 << 4
	inaConfigSelfClear = 0xC000 // RST (15) and, on INA228, RSTACC (14) clear themselves

	// ADC_CONFIG: MODE Fh (continuous bus, shunt and temperature), VBUSCT, VSHCT, VTCT = 5h
	// (1052 us each); the AVG code goes in bits 2-0. Reset value FB68h is this with AVG 1.
	inaADCConfigBase = 0xF<<12 | 5<<9 | 5<<6 | 5<<3
	inaConvTime      = 1052 * time.Microsecond
	inaChannels      = 3

	inaShuntCalMax = 0x7FFF // bits 14-0, bit 15 reserved

	// Shunt full-scale ranges (CONFIG ADCRANGE 0 / 1)
	inaFullScaleRange0 = 0.16384
	inaFullScaleRange1 = 0.04096
)

// Measures a sensor entry can ask for
const (
	measureCurrent      = "current"       // A
	measureBusVoltage   = "bus_voltage"   // V
	measureShuntVoltage = "shunt_voltage" // mV
	measurePower        = "power"         // W
	measureDieTemp      = "die_temp"      // °C
	measureEnergy       = "energy"        // Wh, INA228 only
	measureCharge       = "charge"        // Ah, INA228 only
)

var inaMeasures = []string{measureCurrent, measureBusVoltage, measureShuntVoltage,
	measurePower, measureDieTemp, measureEnergy, measureCharge}

// inaSpec is what differs between the chips of the family
type inaSpec struct {
	kind         string
	dieID        uint16 // DEVICE_ID bits 15-4 required, 0 = not documented for this chip
	rejectDie    uint16 // DEVICE_ID die that must not be accepted when dieID is 0
	wide         bool   // VSHUNT, VBUS, CURRENT are 24-bit registers holding 20 bits (23-4)
	calConstant  float64
	currentBits  uint // CURRENT_LSB = Imax / 2^currentBits
	vshuntLSB    [2]float64
	vbusLSB      float64
	dieTempLSB   float64
	dieTempShift uint // DIETEMP value field starts at this bit
	powerFactor  float64
	accumulators bool // ENERGY and CHARGE registers
}

var inaSpecs = map[string]*inaSpec{
	// INA237 SBOSA20A: Tables 7-8..7-12, equations 1-4. DEVICE_ID not in Table 7-3.
	"INA237": {
		kind: "INA237", rejectDie: 0x228,
		calConstant: 819.2e6, currentBits: 15,
		vshuntLSB: [2]float64{5e-6, 1.25e-6}, vbusLSB: 3.125e-3,
		dieTempLSB: 0.125, dieTempShift: 4, powerFactor: 0.2,
	},
	// INA238 SLYS025B: Tables 6-8..6-12, 6-21, equations 1-4
	"INA238": {
		kind: "INA238", dieID: 0x238,
		calConstant: 819.2e6, currentBits: 15,
		vshuntLSB: [2]float64{5e-6, 1.25e-6}, vbusLSB: 3.125e-3,
		dieTempLSB: 0.125, dieTempShift: 4, powerFactor: 0.2,
	},
	// INA228 SLYS021A: Tables 7-9..7-15, 7-24, equations 2-7
	"INA228": {
		kind: "INA228", dieID: 0x228, wide: true,
		calConstant: 13107.2e6, currentBits: 19,
		vshuntLSB: [2]float64{312.5e-9, 78.125e-9}, vbusLSB: 195.3125e-6,
		dieTempLSB: 7.8125e-3, dieTempShift: 0, powerFactor: 3.2,
		accumulators: true,
	},
}

func inaValidMeasure(m string) bool {
	for _, v := range inaMeasures {
		if v == m {
			return true
		}
	}
	return false
}

func (s *inaSpec) supports(measure string) bool {
	if measure == measureEnergy || measure == measureCharge {
		return s.accumulators
	}
	return inaValidMeasure(measure)
}

// register returns the result register of a measure and its size in bytes
func (s *inaSpec) register(measure string) (byte, int) {
	wide := 2
	if s.wide {
		wide = 3
	}
	switch measure {
	case measureCurrent:
		return inaRegCurrent, wide
	case measureBusVoltage:
		return inaRegVBus, wide
	case measureShuntVoltage:
		return inaRegVShunt, wide
	case measureDieTemp:
		return inaRegDieTemp, 2
	case measurePower:
		return inaRegPower, 3
	case measureEnergy:
		return inaRegEnergy, 5
	case measureCharge:
		return inaRegCharge, 5
	}
	return 0, 0
}

// INAOpts is the analog front end of one chip
type INAOpts struct {
	ShuntOhm    float64
	MaxCurrentA float64
	ADCRange    int // 0 = ±163.84 mV, 1 = ±40.96 mV
	ADCAvg      int // 1, 4, 16, 64, 128, 256, 512, 1024
}

// inaCalibration is what gets written to the chip and how results are scaled
type inaCalibration struct {
	currentLSB float64 // A per CURRENT count
	shuntCal   uint16
	config     uint16
	adcConfig  uint16
	settle     time.Duration // two full conversion cycles
}

func inaAvgCode(avg int) (uint16, error) {
	switch avg {
	case 1:
		return 0, nil
	case 4:
		return 1, nil
	case 16:
		return 2, nil
	case 64:
		return 3, nil
	case 128:
		return 4, nil
	case 256:
		return 5, nil
	case 512:
		return 6, nil
	case 1024:
		return 7, nil
	}
	return 0, fmt.Errorf("unsupported adc_avg=%d (use 1/4/16/64/128/256/512/1024)", avg)
}

/*
inaCalibrate().

	CURRENT_LSB = Imax / 2^15 (INA237/238) or 2^19 (INA228)
	SHUNT_CAL   = 819.2e6 (INA237/238) or 13107.2e6 (INA228) x CURRENT_LSB x R, x4 for ADCRANGE 1
*/
func inaCalibrate(spec *inaSpec, o INAOpts) (inaCalibration, error) {
	var c inaCalibration
	if !(o.ShuntOhm > 0) || math.IsInf(o.ShuntOhm, 0) {
		return c, fmt.Errorf("shunt_ohm=%v must be > 0", o.ShuntOhm)
	}
	if !(o.MaxCurrentA > 0) || math.IsInf(o.MaxCurrentA, 0) {
		return c, fmt.Errorf("max_current_a=%v must be > 0", o.MaxCurrentA)
	}
	fullScale := inaFullScaleRange0
	switch o.ADCRange {
	case 0:
	case 1:
		fullScale = inaFullScaleRange1
	default:
		return c, fmt.Errorf("adc_range=%d must be 0 (±163.84 mV) or 1 (±40.96 mV)", o.ADCRange)
	}
	if o.MaxCurrentA*o.ShuntOhm > fullScale {
		return c, fmt.Errorf("max_current_a x shunt_ohm = %.2f mV exceeds the ±%.2f mV ADC range",
			o.MaxCurrentA*o.ShuntOhm*1000, fullScale*1000)
	}
	avgCode, err := inaAvgCode(o.ADCAvg)
	if err != nil {
		return c, err
	}
	c.currentLSB = o.MaxCurrentA / float64(uint32(1)<<spec.currentBits)
	cal := spec.calConstant * c.currentLSB * o.ShuntOhm
	if o.ADCRange == 1 {
		cal *= 4
	}
	cal = math.Round(cal)
	if cal < 1 || cal > inaShuntCalMax {
		return c, fmt.Errorf("SHUNT_CAL=%.0f outside 1..%d: change shunt_ohm or max_current_a", cal, inaShuntCalMax)
	}
	c.shuntCal = uint16(cal)
	c.config = uint16(o.ADCRange) << 4
	c.adcConfig = inaADCConfigBase | avgCode
	c.settle = 2 * inaChannels * inaConvTime * time.Duration(o.ADCAvg)
	return c, nil
}

// inaSigned20 sign-extends the 20-bit field held in bits 23-4 of a 24-bit register
func inaSigned20(raw uint64) int64 {
	return int64(int32(uint32(raw)<<8) >> 12)
}

// inaSigned40 sign-extends a 40-bit register
func inaSigned40(raw uint64) int64 {
	return int64(raw<<24) >> 24
}

func (s *inaSpec) signedResult(raw uint64) int64 {
	if s.wide {
		return inaSigned20(raw)
	}
	return int64(int16(uint16(raw)))
}

// decode converts the raw register value of a measure to its payload unit
func (s *inaSpec) decode(measure string, raw uint64, cal inaCalibration, adcRange int) float64 {
	switch measure {
	case measureShuntVoltage:
		return float64(s.signedResult(raw)) * s.vshuntLSB[adcRange&1] * 1000
	case measureBusVoltage:
		return float64(s.signedResult(raw)) * s.vbusLSB
	case measureCurrent:
		return float64(s.signedResult(raw)) * cal.currentLSB
	case measureDieTemp:
		return float64(int16(uint16(raw))>>s.dieTempShift) * s.dieTempLSB
	case measurePower:
		return float64(raw&0xFFFFFF) * s.powerFactor * cal.currentLSB
	case measureEnergy: // J -> Wh
		return float64(raw&0xFFFFFFFFFF) * 16 * s.powerFactor * cal.currentLSB / 3600
	case measureCharge: // C -> Ah
		return float64(inaSigned40(raw)) * cal.currentLSB / 3600
	}
	return math.NaN()
}

// errINASettling: the chip was just configured and the results may predate the calibration
var errINASettling = errors.New("waiting for the first conversions after configuration")

// ina2xx is one chip on a bus
type ina2xx struct {
	bus         i2c.Bus
	addr        uint16
	spec        *inaSpec
	cal         inaCalibration
	adcRange    int
	configured  bool
	settleUntil time.Time
	now         func() time.Time
}

func newINA2xx(bus i2c.Bus, addr uint16, spec *inaSpec, cal inaCalibration, adcRange int) *ina2xx {
	return &ina2xx{bus: bus, addr: addr, spec: spec, cal: cal, adcRange: adcRange, now: time.Now}
}

func (c *ina2xx) readReg(reg byte, n int) (uint64, error) {
	r := make([]byte, n)
	if err := c.bus.Tx(c.addr, []byte{reg}, r); err != nil {
		return 0, fmt.Errorf("%s 0x%02X read reg 0x%02X: %w", c.spec.kind, c.addr, reg, err)
	}
	var v uint64
	for _, b := range r {
		v = v<<8 | uint64(b)
	}
	return v, nil
}

func (c *ina2xx) writeReg16(reg byte, v uint16) error {
	if err := c.bus.Tx(c.addr, []byte{reg, byte(v >> 8), byte(v)}, nil); err != nil {
		return fmt.Errorf("%s 0x%02X write reg 0x%02X: %w", c.spec.kind, c.addr, reg, err)
	}
	return nil
}

// configure checks the chip identity and writes CONFIG, ADC_CONFIG and SHUNT_CAL
func (c *ina2xx) configure() error {
	c.configured = false
	id, err := c.readReg(inaRegManufID, 2)
	if err != nil {
		return err
	}
	if id != inaManufacturerTI {
		return fmt.Errorf("%s 0x%02X: manufacturer id 0x%04X, not TI (0x%04X)", c.spec.kind, c.addr, id, inaManufacturerTI)
	}
	devID, err := c.readReg(inaRegDeviceID, 2)
	if err != nil {
		return err
	}
	die := uint16(devID >> 4)
	if c.spec.dieID != 0 && die != c.spec.dieID {
		return fmt.Errorf("%s 0x%02X: device id 0x%04X (die 0x%03X), not a %s", c.spec.kind, c.addr, devID, die, c.spec.kind)
	}
	if c.spec.dieID == 0 && c.spec.rejectDie != 0 && die == c.spec.rejectDie {
		return fmt.Errorf("%s 0x%02X: device id 0x%04X is an INA%03X, not a %s", c.spec.kind, c.addr, devID, die, c.spec.kind)
	}
	if err := c.writeReg16(inaRegConfig, c.cal.config); err != nil {
		return err
	}
	if err := c.writeReg16(inaRegADCConfig, c.cal.adcConfig); err != nil {
		return err
	}
	if err := c.writeReg16(inaRegShuntCal, c.cal.shuntCal); err != nil {
		return err
	}
	c.configured = true
	c.settleUntil = c.now().Add(c.cal.settle)
	return nil
}

/*
read().

	Configures the chip when needed, checks it still holds its configuration and has no
	fault, then reads the result registers of the measures. err fails the whole chip and
	makes the next read configure it again; errINASettling means no value yet (not a
	failure). measureErrs fails single measures (INA228 accumulator overflow).
*/
func (c *ina2xx) read(measures []string) (values map[string]float64, measureErrs map[string]error, err error) {
	defer func() {
		if err != nil && err != errINASettling {
			c.configured = false
		}
	}()
	if !c.configured {
		if err := c.configure(); err != nil {
			return nil, nil, err
		}
	}
	// A reset or power-cycled chip is back to its reset values (SHUNT_CAL 1000h)
	cfg, err := c.readReg(inaRegConfig, 2)
	if err != nil {
		return nil, nil, err
	}
	adcCfg, err := c.readReg(inaRegADCConfig, 2)
	if err != nil {
		return nil, nil, err
	}
	shuntCal, err := c.readReg(inaRegShuntCal, 2)
	if err != nil {
		return nil, nil, err
	}
	if uint16(cfg)&^inaConfigSelfClear != c.cal.config || uint16(adcCfg) != c.cal.adcConfig || uint16(shuntCal) != c.cal.shuntCal {
		return nil, nil, fmt.Errorf("%s 0x%02X: configuration lost (CONFIG 0x%04X ADC_CONFIG 0x%04X SHUNT_CAL 0x%04X, want 0x%04X 0x%04X 0x%04X)",
			c.spec.kind, c.addr, cfg, adcCfg, shuntCal, c.cal.config, c.cal.adcConfig, c.cal.shuntCal)
	}
	if c.now().Before(c.settleUntil) {
		return nil, nil, errINASettling
	}
	diag, err := c.readReg(inaRegDiagAlrt, 2)
	if err != nil {
		return nil, nil, err
	}
	if diag&inaDiagMathOF != 0 {
		return nil, nil, fmt.Errorf("%s 0x%02X: math overflow (DIAG_ALRT 0x%04X), current and power invalid", c.spec.kind, c.addr, diag)
	}
	if diag&inaDiagMemStat == 0 {
		return nil, nil, fmt.Errorf("%s 0x%02X: trim memory checksum error (DIAG_ALRT 0x%04X)", c.spec.kind, c.addr, diag)
	}

	values = make(map[string]float64)
	measureErrs = make(map[string]error)
	for _, m := range measures {
		if _, done := values[m]; done {
			continue
		}
		if m == measureEnergy && diag&inaDiagEnergyOF != 0 {
			measureErrs[m] = fmt.Errorf("ENERGY overflow (DIAG_ALRT 0x%04X)", diag)
			continue
		}
		if m == measureCharge && diag&inaDiagChargeOF != 0 {
			measureErrs[m] = fmt.Errorf("CHARGE overflow (DIAG_ALRT 0x%04X)", diag)
			continue
		}
		reg, n := c.spec.register(m)
		if n == 0 || !c.spec.supports(m) {
			measureErrs[m] = fmt.Errorf("measure %q not supported by %s", m, c.spec.kind)
			continue
		}
		raw, err := c.readReg(reg, n)
		if err != nil {
			return nil, nil, err
		}
		values[m] = c.spec.decode(m, raw, c.cal, c.adcRange)
	}
	return values, measureErrs, nil
}
