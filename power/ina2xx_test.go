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
Hardware-free tests for the INA237 / INA238 / INA228 driver (#22).
Expected values come from the TI datasheets:
  INA238 SLYS025B  Table 7-4 "Calculating Returned Values", section 7.2.2.3 (SHUNT_CAL 4050)
  INA237 SBOSA20A  Table 8-4 (same values as INA238)
  INA228 SLYS021A  Table 8-4
The I2C bus is replaced by fakeINA, a register file of the chip, so the driver runs unchanged.
*/

import (
	"errors"
	"math"
	"sync"
	"testing"
	"time"

	"periph.io/x/conn/v3/i2c"
)

/*************** fake INA2xx ****************/

// register sizes in bytes per chip (datasheet register maps)
var fakeINASizes = map[string]map[byte]int{
	"INA238": {0x00: 2, 0x01: 2, 0x02: 2, 0x04: 2, 0x05: 2, 0x06: 2, 0x07: 2, 0x08: 3, 0x0B: 2, 0x3E: 2, 0x3F: 2},
	"INA228": {0x00: 2, 0x01: 2, 0x02: 2, 0x04: 3, 0x05: 3, 0x06: 2, 0x07: 3, 0x08: 3, 0x09: 5, 0x0A: 5, 0x0B: 2, 0x3E: 2, 0x3F: 2},
}

type fakeINA struct {
	i2c.Bus
	mu      sync.Mutex
	addr    uint16
	sizes   map[byte]int
	regs    map[byte]uint64
	failTx  bool
	panicTx bool
	writes  [][]byte
	reads   []time.Time // time of every CONFIG read (one per cycle)
}

// newFakeINA builds a chip at its power-on reset values. family is INA238 (also INA237) or INA228.
func newFakeINA(family string, deviceID uint16, addr uint16) *fakeINA {
	f := &fakeINA{addr: addr, sizes: fakeINASizes[family], regs: map[byte]uint64{}}
	f.regs[0x3E] = 0x5449
	f.regs[0x3F] = uint64(deviceID)
	f.powerCycle()
	return f
}

// powerCycle puts the configuration registers back to their reset values
func (f *fakeINA) powerCycle() {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.regs[0x00] = 0x0000 // CONFIG
	f.regs[0x01] = 0xFB68 // ADC_CONFIG
	f.regs[0x02] = 0x1000 // SHUNT_CAL
	f.regs[0x0B] = 0x0001 // DIAG_ALRT: MEMSTAT ok
}

func (f *fakeINA) set(reg byte, v uint64) {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.regs[reg] = v
}

func (f *fakeINA) setFail(fail bool) {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.failTx = fail
}

func (f *fakeINA) writeCount() int {
	f.mu.Lock()
	defer f.mu.Unlock()
	return len(f.writes)
}

func (f *fakeINA) Tx(addr uint16, w, r []byte) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	if f.panicTx {
		f.panicTx = false
		panic("fake bus panic")
	}
	if f.failTx {
		return errors.New("i2c: remote I/O error")
	}
	if addr != f.addr {
		return errors.New("i2c: no ACK")
	}
	if len(w) == 0 {
		return errors.New("fake: no register pointer")
	}
	size, ok := f.sizes[w[0]]
	if !ok {
		return errors.New("fake: reserved register")
	}
	if len(w) == 3 && len(r) == 0 { // 16-bit register write
		f.writes = append(f.writes, append([]byte(nil), w...))
		v := uint64(w[1])<<8 | uint64(w[2])
		if w[0] == 0x02 {
			v &= 0x7FFF // SHUNT_CAL bit 15 reserved
		}
		if w[0] == 0x00 {
			v &^= 0xC000 // RST / RSTACC self-clear
		}
		f.regs[w[0]] = v
		return nil
	}
	if len(w) != 1 || len(r) != size {
		return errors.New("fake: bad framing")
	}
	if w[0] == 0x00 {
		f.reads = append(f.reads, time.Now())
	}
	v := f.regs[w[0]]
	for i := size - 1; i >= 0; i-- {
		r[i] = byte(v)
		v >>= 8
	}
	return nil
}

type fakeClock struct{ t time.Time }

func (c *fakeClock) now() time.Time          { return c.t }
func (c *fakeClock) advance(d time.Duration) { c.t = c.t.Add(d) }

// designOpts is the datasheet design example: Imax 10 A, 16.2 mOhm, ADCRANGE 0
var designOpts = INAOpts{ShuntOhm: 0.0162, MaxCurrentA: 10, ADCRange: 0, ADCAvg: 64}

func mustCal(t *testing.T, kind string, o INAOpts) inaCalibration {
	t.Helper()
	cal, err := inaCalibrate(inaSpecs[kind], o)
	if err != nil {
		t.Fatalf("%s %+v: %v", kind, o, err)
	}
	return cal
}

// newTestDev returns a configured, settled chip on a fake bus
func newTestDev(t *testing.T, kind string, bus *fakeINA, o INAOpts, clk *fakeClock) *ina2xx {
	t.Helper()
	d := newINA2xx(bus, bus.addr, inaSpecs[kind], mustCal(t, kind, o), o.ADCRange)
	d.now = clk.now
	if _, _, err := d.read(nil); err != errINASettling {
		t.Fatalf("first read: %v, want settling", err)
	}
	clk.advance(d.cal.settle)
	return d
}

func near(a, b, tol float64) bool { return math.Abs(a-b) <= tol }

/*************** tests ****************/

// #22 AC3
func TestINA2xxShuntCal(t *testing.T) {
	// Section 7.2.2.3 (INA238): 10 A, 16.2 mOhm -> CURRENT_LSB 305.1758 uA, SHUNT_CAL 4050 (FD2h).
	// INA228 equation 2 with 2^19 gives the same SHUNT_CAL and CURRENT_LSB 19.073486 uA (Table 8-4).
	for kind, lsb := range map[string]float64{"INA237": 305.1758e-6, "INA238": 305.1758e-6, "INA228": 19.073486e-6} {
		cal := mustCal(t, kind, designOpts)
		if cal.shuntCal != 4050 {
			t.Errorf("%s SHUNT_CAL = %d, want 4050", kind, cal.shuntCal)
		}
		if !near(cal.currentLSB, lsb, 1e-10) {
			t.Errorf("%s CURRENT_LSB = %g, want %g", kind, cal.currentLSB, lsb)
		}
		if cal.config != 0x0000 || cal.adcConfig != 0xFB6B {
			t.Errorf("%s CONFIG 0x%04X ADC_CONFIG 0x%04X, want 0x0000 0xFB6B", kind, cal.config, cal.adcConfig)
		}
		if want := 2 * 3 * 1052 * time.Microsecond * 64; cal.settle != want {
			t.Errorf("%s settle %v, want %v", kind, cal.settle, want)
		}
	}
	// ADCRANGE 1: SHUNT_CAL x4, CONFIG bit 4. 2 A on 16.2 mOhm = 32.4 mV < 40.96 mV.
	// 819.2e6 x 2/2^15 x 0.0162 = 810 -> 3240
	cal := mustCal(t, "INA238", INAOpts{ShuntOhm: 0.0162, MaxCurrentA: 2, ADCRange: 1, ADCAvg: 1})
	if cal.shuntCal != 3240 || cal.config != 0x0010 || cal.adcConfig != 0xFB68 {
		t.Errorf("ADCRANGE 1: SHUNT_CAL %d CONFIG 0x%04X ADC_CONFIG 0x%04X, want 3240 0x0010 0xFB68", cal.shuntCal, cal.config, cal.adcConfig)
	}
	// ADC_CONFIG AVG field (Table 6-6 bits 2-0)
	for avg, code := range map[int]uint16{1: 0, 4: 1, 16: 2, 64: 3, 128: 4, 256: 5, 512: 6, 1024: 7} {
		if got, err := inaAvgCode(avg); err != nil || got != code {
			t.Errorf("inaAvgCode(%d) = %d, %v; want %d", avg, got, err, code)
		}
	}
}

// #22 AC8
func TestINA2xxCalibrationRejects(t *testing.T) {
	bad := []INAOpts{
		{ShuntOhm: 0, MaxCurrentA: 10, ADCAvg: 64},
		{ShuntOhm: -0.001, MaxCurrentA: 10, ADCAvg: 64},
		{ShuntOhm: math.NaN(), MaxCurrentA: 10, ADCAvg: 64},
		{ShuntOhm: 0.001, MaxCurrentA: 0, ADCAvg: 64},
		{ShuntOhm: 0.001, MaxCurrentA: math.Inf(1), ADCAvg: 64},
		{ShuntOhm: 0.001, MaxCurrentA: 10, ADCRange: 2, ADCAvg: 64},
		{ShuntOhm: 0.001, MaxCurrentA: 10, ADCAvg: 3},
		{ShuntOhm: 0.02, MaxCurrentA: 10, ADCAvg: 64},                // 200 mV > 163.84 mV
		{ShuntOhm: 0.0162, MaxCurrentA: 10, ADCRange: 1, ADCAvg: 64}, // 162 mV > 40.96 mV
		{ShuntOhm: 0.00001, MaxCurrentA: 1, ADCAvg: 64},              // SHUNT_CAL rounds to 0
	}
	for _, kind := range []string{"INA238", "INA228"} {
		for _, o := range bad {
			if _, err := inaCalibrate(inaSpecs[kind], o); err == nil {
				t.Errorf("%s accepted %+v", kind, o)
			}
		}
	}
}

// #22 AC1
func TestINA2xxDatasheetVectors(t *testing.T) {
	all := []string{measureShuntVoltage, measureCurrent, measureBusVoltage, measurePower, measureDieTemp}
	type vec struct {
		reg  byte
		raw  uint64 // register content
		m    string
		want float64
		tol  float64
	}
	// INA237 / INA238 Table 7-4 (SLYS025B) / Table 8-4 (SBOSA20A)
	ina238 := []vec{
		{0x04, 19440, measureShuntVoltage, 97.2, 1e-9}, // 19440 x 5 uV = 0.0972 V
		{0x07, 19660, measureCurrent, 5.9997, 1e-4},    // 19660 x 305.176 uA
		{0x05, 15360, measureBusVoltage, 48, 1e-9},     // 15360 x 3.125 mV
		{0x08, 4718604, measurePower, 288, 1e-3},       // 4718604 x 61.035156 uW
		{0x06, 200 << 4, measureDieTemp, 25, 1e-9},     // 200 x 125 m°C, field 15-4
	}
	// INA228 Table 8-4 (SLYS021A): 20-bit returned values sit in bits 23-4
	ina228 := []vec{
		{0x04, 311040 << 4, measureShuntVoltage, 97.2, 1e-9}, // x 312.5 nV
		{0x07, 314572 << 4, measureCurrent, 6, 1e-4},         // x 19.073486 uA
		{0x05, 245760 << 4, measureBusVoltage, 48, 1e-9},     // x 195.3125 uV
		{0x08, 4718604, measurePower, 288, 1e-3},             // x 61.035156 uW
		{0x09, 1061683200, measureEnergy, 288, 1e-3},         // 1036800 J = 288 Wh
		{0x0A, 1132462080, measureCharge, 6, 1e-6},           // 21600 C = 6 Ah
		{0x06, 3200, measureDieTemp, 25, 1e-9},               // x 7.8125 m°C
	}
	run := func(kind, family string, devID uint16, vecs []vec, measures []string) {
		t.Run(kind, func(t *testing.T) {
			bus := newFakeINA(family, devID, 0x40)
			for _, v := range vecs {
				bus.set(v.reg, v.raw)
			}
			clk := &fakeClock{t: time.Unix(0, 0)}
			d := newTestDev(t, kind, bus, designOpts, clk)
			values, merrs, err := d.read(measures)
			if err != nil || len(merrs) != 0 {
				t.Fatalf("read: %v %v", err, merrs)
			}
			for _, v := range vecs {
				if got := values[v.m]; !near(got, v.want, v.tol) {
					t.Errorf("%s raw %d = %v, want %v", v.m, v.raw, got, v.want)
				}
			}
		})
	}
	run("INA238", "INA238", 0x2381, ina238, all)
	run("INA237", "INA238", 0x2371, ina238, all)
	run("INA228", "INA228", 0x2281, ina228, append(all, measureEnergy, measureCharge))
}

// #22 AC1: two's complement results (negative current, shunt voltage, charge, temperature)
func TestINA2xxNegativeValues(t *testing.T) {
	c16 := mustCal(t, "INA238", designOpts)
	c20 := mustCal(t, "INA228", designOpts)
	s16, s20 := inaSpecs["INA238"], inaSpecs["INA228"]
	neg16 := func(v int) uint64 { return uint64(uint16(int16(-v))) }
	neg20 := func(v int) uint64 { return (uint64(-v) & 0xFFFFF) << 4 }
	cases := []struct {
		spec *inaSpec
		cal  inaCalibration
		m    string
		raw  uint64
		want float64
		tol  float64
	}{
		{s16, c16, measureCurrent, neg16(19660), -5.9997, 1e-4},
		{s16, c16, measureShuntVoltage, neg16(19440), -97.2, 1e-9},
		{s16, c16, measureDieTemp, neg16(320 << 4), -40, 1e-9},
		{s16, c16, measureCurrent, 0x8000, -10, 1e-9}, // full scale
		{s20, c20, measureCurrent, neg20(314572), -6, 1e-4},
		{s20, c20, measureShuntVoltage, neg20(311040), -97.2, 1e-9},
		{s20, c20, measureCharge, (uint64(1) << 40) - 1132462080, -6, 1e-6},
		{s20, c20, measureDieTemp, neg16(5120), -40, 1e-9},
		{s20, c20, measureCurrent, 0x800000, -10, 1e-9}, // full scale
	}
	for _, c := range cases {
		if got := c.spec.decode(c.m, c.raw, c.cal, 0); !near(got, c.want, c.tol) {
			t.Errorf("%s %s raw 0x%X = %v, want %v", c.spec.kind, c.m, c.raw, got, c.want)
		}
	}
	// ADCRANGE 1 shunt LSB: 1.25 uV (INA238), 78.125 nV (INA228)
	if got := s16.decode(measureShuntVoltage, 1000, c16, 1); !near(got, 1.25, 1e-9) {
		t.Errorf("INA238 ADCRANGE 1: %v mV, want 1.25", got)
	}
	if got := s20.decode(measureShuntVoltage, 16000<<4, c20, 1); !near(got, 1.25, 1e-9) {
		t.Errorf("INA228 ADCRANGE 1: %v mV, want 1.25", got)
	}
}

// #22 AC2
func TestINA2xxIdentification(t *testing.T) {
	cases := []struct {
		kind   string
		family string
		manuf  uint64
		devID  uint16
		ok     bool
	}{
		{"INA238", "INA238", 0x5449, 0x2381, true},
		{"INA238", "INA238", 0x5449, 0x2382, true}, // another revision
		{"INA228", "INA228", 0x5449, 0x2281, true},
		{"INA237", "INA238", 0x5449, 0x2381, true}, // same register map
		{"INA237", "INA238", 0x5449, 0x0000, true}, // DEVICE_ID not documented for INA237
		{"INA238", "INA238", 0x1234, 0x2381, false},
		{"INA238", "INA228", 0x5449, 0x2281, false}, // an INA228 configured as INA238
		{"INA237", "INA228", 0x5449, 0x2281, false}, // an INA228 configured as INA237
		{"INA228", "INA238", 0x5449, 0x2381, false}, // an INA238 configured as INA228
	}
	for _, c := range cases {
		bus := newFakeINA(c.family, c.devID, 0x41)
		bus.set(0x3E, c.manuf)
		bus.set(0x07, 1234)
		d := newINA2xx(bus, 0x41, inaSpecs[c.kind], mustCal(t, c.kind, designOpts), 0)
		values, _, err := d.read([]string{measureCurrent})
		if c.ok {
			if err != errINASettling {
				t.Errorf("%s on 0x%04X/0x%04X: %v, want settling", c.kind, c.manuf, c.devID, err)
			}
			continue
		}
		if err == nil || err == errINASettling || values != nil {
			t.Errorf("%s on 0x%04X/0x%04X accepted (err %v)", c.kind, c.manuf, c.devID, err)
		}
		if bus.writeCount() != 0 {
			t.Errorf("%s on 0x%04X/0x%04X: wrote to the wrong chip", c.kind, c.manuf, c.devID)
		}
	}
}

// #22 AC3
func TestINA2xxConfigureAndSettle(t *testing.T) {
	bus := newFakeINA("INA228", 0x2281, 0x45)
	bus.set(0x05, 245760<<4)
	clk := &fakeClock{t: time.Unix(0, 0)}
	o := INAOpts{ShuntOhm: 0.0015, MaxCurrentA: 60, ADCRange: 0, ADCAvg: 16}
	d := newINA2xx(bus, 0x45, inaSpecs["INA228"], mustCal(t, "INA228", o), 0)
	d.now = clk.now

	if _, _, err := d.read([]string{measureBusVoltage}); err != errINASettling {
		t.Fatalf("first read: %v, want settling", err)
	}
	// 13107.2e6 x 60/2^19 x 0.0015 = 2250
	want := [][]byte{{0x00, 0x00, 0x00}, {0x01, 0xFB, 0x6A}, {0x02, 0x08, 0xCA}}
	if len(bus.writes) != len(want) {
		t.Fatalf("writes %X, want %X", bus.writes, want)
	}
	for i := range want {
		if string(bus.writes[i]) != string(want[i]) {
			t.Errorf("write %d = %X, want %X", i, bus.writes[i], want[i])
		}
	}
	clk.advance(d.cal.settle - time.Microsecond)
	if _, _, err := d.read([]string{measureBusVoltage}); err != errINASettling {
		t.Fatalf("read before two conversion cycles: %v, want settling", err)
	}
	clk.advance(time.Microsecond)
	values, _, err := d.read([]string{measureBusVoltage})
	if err != nil || !near(values[measureBusVoltage], 48, 1e-9) {
		t.Fatalf("settled read = %v, %v; want 48 V", values, err)
	}
	if len(bus.writes) != 3 {
		t.Errorf("chip written again while configured: %X", bus.writes)
	}
}

// #22 AC3 AC4
func TestINA2xxReconfigureAfterReset(t *testing.T) {
	bus := newFakeINA("INA238", 0x2381, 0x40)
	bus.set(0x07, 19660)
	clk := &fakeClock{t: time.Unix(0, 0)}
	d := newTestDev(t, "INA238", bus, designOpts, clk)
	m := []string{measureCurrent}
	if _, _, err := d.read(m); err != nil {
		t.Fatal(err)
	}

	// Power-cycled chip: SHUNT_CAL back to 1000h, its CURRENT must not be used
	bus.powerCycle()
	if v, _, err := d.read(m); err == nil || err == errINASettling || v != nil {
		t.Fatalf("read after power cycle = %v, %v; want configuration lost", v, err)
	}
	if _, _, err := d.read(m); err != errINASettling {
		t.Fatalf("read after the failure: %v, want reconfigured and settling", err)
	}
	if bus.writeCount() != 6 {
		t.Errorf("%d register writes, want 3 + 3", bus.writeCount())
	}
	clk.advance(d.cal.settle)
	if v, _, err := d.read(m); err != nil || !near(v[measureCurrent], 5.9997, 1e-4) {
		t.Fatalf("read after reconfigure = %v, %v", v, err)
	}

	// I2C error: the next read configures again before any value
	bus.setFail(true)
	if _, _, err := d.read(m); err == nil {
		t.Fatal("no error on I2C failure")
	}
	bus.setFail(false)
	if _, _, err := d.read(m); err != errINASettling {
		t.Fatalf("read after I2C failure: %v, want reconfigured and settling", err)
	}

	// Only ADC_CONFIG changed (e.g. a glitch on the bus): also configuration lost
	clk.advance(d.cal.settle)
	bus.set(0x01, 0xFB68)
	if _, _, err := d.read(m); err == nil || err == errINASettling {
		t.Fatalf("ADC_CONFIG changed: %v, want configuration lost", err)
	}

	// ADCRANGE 0 and AVG 1 write CONFIG and ADC_CONFIG equal to their reset values:
	// SHUNT_CAL back to 1000h is then the only sign of a power cycle
	avg1 := designOpts
	avg1.ADCAvg = 1
	bus = newFakeINA("INA238", 0x2381, 0x40)
	d = newTestDev(t, "INA238", bus, avg1, clk)
	if _, _, err := d.read(m); err != nil {
		t.Fatal(err)
	}
	bus.powerCycle()
	if v, _, err := d.read(m); err == nil || err == errINASettling || v != nil {
		t.Fatalf("AVG 1 power cycle = %v, %v; want configuration lost (SHUNT_CAL 1000h)", v, err)
	}
}

// #22 AC4
func TestINA2xxDiagFlags(t *testing.T) {
	clk := &fakeClock{t: time.Unix(0, 0)}
	for name, diag := range map[string]uint64{"MATHOF": 0x0201, "MEMSTAT": 0x0000} {
		bus := newFakeINA("INA238", 0x2381, 0x40)
		d := newTestDev(t, "INA238", bus, designOpts, clk)
		bus.set(0x0B, diag)
		if v, _, err := d.read([]string{measureCurrent, measurePower}); err == nil || err == errINASettling || v != nil {
			t.Errorf("%s: %v, %v; want a failed read", name, v, err)
		}
	}
	// Alert and conversion-ready flags are not faults
	bus := newFakeINA("INA238", 0x2381, 0x40)
	d := newTestDev(t, "INA238", bus, designOpts, clk)
	bus.set(0x0B, 0x00FF)
	if _, _, err := d.read([]string{measureCurrent}); err != nil {
		t.Errorf("limit/CNVRF flags failed the read: %v", err)
	}

	// INA228 accumulator overflow fails only that measure
	bus = newFakeINA("INA228", 0x2281, 0x40)
	bus.set(0x05, 245760<<4)
	d = newTestDev(t, "INA228", bus, designOpts, clk)
	all := []string{measureBusVoltage, measureEnergy, measureCharge}
	for flag, failed := range map[uint64]string{inaDiagEnergyOF: measureEnergy, inaDiagChargeOF: measureCharge} {
		bus.set(0x0B, 0x0001|flag)
		values, merrs, err := d.read(all)
		if err != nil {
			t.Fatalf("%s overflow failed the chip: %v", failed, err)
		}
		if merrs[failed] == nil || len(merrs) != 1 {
			t.Errorf("%s overflow: measure errors %v", failed, merrs)
		}
		if _, sent := values[failed]; sent {
			t.Errorf("%s overflow: value still returned", failed)
		}
		if !near(values[measureBusVoltage], 48, 1e-9) {
			t.Errorf("%s overflow: bus voltage %v", failed, values[measureBusVoltage])
		}
	}
}
