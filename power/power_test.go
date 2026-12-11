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
Hardware-free tests for the ems-power daemon (#22): configuration rules, idle mode, the
polling cycle, alerts, failure isolation and the polling period. Chips are fakeINA
(ina2xx_test.go), RB-01 /alert is fakeRB01 (alert_test.go).
*/

import (
	"encoding/json"
	"errors"
	"os"
	"path/filepath"
	"sort"
	"strings"
	"sync"
	"testing"
	"time"

	"periph.io/x/conn/v3/i2c"
)

func f64(v float64) *float64 { return &v }

func goodSensor(name, measure string) powerSensorConfig {
	return powerSensorConfig{Name: name, Kind: "INA238", Dev: "0", Addr: "0x40", Measure: measure,
		ShuntOhm: 0.0162, MaxCurrentA: 10}
}

// #22 AC8
func TestBuildPowerChipsRejects(t *testing.T) {
	mod := func(f func(*powerSensorConfig)) powerSensorConfig {
		s := goodSensor("bad", measureCurrent)
		f(&s)
		return s
	}
	bad := map[string]powerSensorConfig{
		"empty name":            mod(func(s *powerSensorConfig) { s.Name = "" }),
		"duplicated name":       mod(func(s *powerSensorConfig) { s.Name = "amps" }),
		"unknown kind":          mod(func(s *powerSensorConfig) { s.Kind = "INA226" }),
		"unknown measure":       mod(func(s *powerSensorConfig) { s.Measure = "voltage" }),
		"energy on INA238":      mod(func(s *powerSensorConfig) { s.Measure = measureEnergy }),
		"charge on INA237":      mod(func(s *powerSensorConfig) { s.Kind = "INA237"; s.Measure = measureCharge }),
		"bad bus":               mod(func(s *powerSensorConfig) { s.Dev = "/dev/i2c" }),
		"addr below range":      mod(func(s *powerSensorConfig) { s.Addr = "0x3F" }),
		"addr above range":      mod(func(s *powerSensorConfig) { s.Addr = "0x50" }),
		"addr missing":          mod(func(s *powerSensorConfig) { s.Addr = "" }),
		"shunt zero":            mod(func(s *powerSensorConfig) { s.ShuntOhm = 0 }),
		"current negative":      mod(func(s *powerSensorConfig) { s.MaxCurrentA = -1 }),
		"adc_range 2":           mod(func(s *powerSensorConfig) { s.ADCRange = 2 }),
		"adc_avg 5":             mod(func(s *powerSensorConfig) { s.ADCAvg = 5 }),
		"saturating":            mod(func(s *powerSensorConfig) { s.MaxCurrentA = 20 }),
		"value_type string":     mod(func(s *powerSensorConfig) { s.ValueType = "string" }),
		"average negative":      mod(func(s *powerSensorConfig) { s.AverageLevel = -1 }),
		"same chip other shunt": mod(func(s *powerSensorConfig) { s.Name = "x"; s.ShuntOhm = 0.01 }),
		"same chip other kind":  mod(func(s *powerSensorConfig) { s.Name = "x"; s.Kind = "INA237" }),
	}
	for name, s := range bad {
		cfg := powerConfig{Sensors: []powerSensorConfig{goodSensor("amps", measureCurrent), s, goodSensor("volts", measureBusVoltage)}}
		chips, errs := buildPowerChips(cfg)
		if len(errs) != 1 {
			t.Errorf("%s: %d errors %v, want 1", name, len(errs), errs)
		}
		if len(chips) != 1 || len(chips[0].sensors) != 2 || chips[0].sensors[0].Name != "amps" || chips[0].sensors[1].Name != "volts" {
			t.Errorf("%s: the valid entries were not all kept", name)
		}
	}
}

// #22 AC5 AC8
func TestBuildPowerChipsGrouping(t *testing.T) {
	a := goodSensor("amps", measureCurrent)
	a.Title = "Alternator"
	b := goodSensor("volts", measureBusVoltage)
	b.Dev = "i2c-0" // same bus written another way
	b.R0 = f64(2)
	c := goodSensor("amps2", measureCurrent)
	c.Addr = "0x41"
	c.Kind = "INA228"
	c.ADCAvg = 1024
	chips, errs := buildPowerChips(powerConfig{Sensors: []powerSensorConfig{a, b, c}})
	if len(errs) != 0 || len(chips) != 2 {
		t.Fatalf("chips %d errs %v", len(chips), errs)
	}
	if chips[0].key != "i2c-0@0x40" || len(chips[0].sensors) != 2 || chips[0].title != "Alternator" {
		t.Errorf("chip 0 = %s %d sensors title %q", chips[0].key, len(chips[0].sensors), chips[0].title)
	}
	if chips[0].sensors[0].r0 != 1 || chips[0].sensors[1].r0 != 2 {
		t.Errorf("r0 = %v %v, want 1 (missing) and 2", chips[0].sensors[0].r0, chips[0].sensors[1].r0)
	}
	if chips[0].opts.ADCAvg != 64 {
		t.Errorf("default adc_avg = %d, want 64", chips[0].opts.ADCAvg)
	}
	if chips[1].key != "i2c-0@0x41" || chips[1].spec.kind != "INA228" || chips[1].title != "amps2" {
		t.Errorf("chip 1 = %s %s title %q", chips[1].key, chips[1].spec.kind, chips[1].title)
	}
}

// #22 AC5
func TestPowerPeriod(t *testing.T) {
	for ms, want := range map[int]time.Duration{0: 500 * time.Millisecond, 100: 100 * time.Millisecond, 5000: 5 * time.Second, 250: 250 * time.Millisecond} {
		if got, err := powerPeriod(ms); err != nil || got != want {
			t.Errorf("powerPeriod(%d) = %v, %v; want %v", ms, got, err, want)
		}
	}
	for _, ms := range []int{99, 5001, -1} {
		if got, err := powerPeriod(ms); err == nil || got != 500*time.Millisecond {
			t.Errorf("powerPeriod(%d) = %v, %v; want 500ms and an error", ms, got, err)
		}
	}
}

// The shipped ems-power.json shall be disabled and only use values the driver accepts
// #22 AC10
func TestShippedConfig(t *testing.T) {
	cfg, err := loadPowerConfig("ems-power.json")
	if err != nil {
		t.Fatal(err)
	}
	if cfg.Enabled {
		t.Error("ems-power.json shall ship disabled")
	}
	if cfg.Url == "" || cfg.AlertAfterFailures <= 0 {
		t.Error("missing url or alertAfterFailures")
	}
	if _, err := powerPeriod(cfg.PeriodMs); err != nil {
		t.Error(err)
	}
	chips, errs := buildPowerChips(cfg)
	if len(errs) != 0 {
		t.Fatalf("config errors: %v", errs)
	}
	var names []string
	for _, c := range chips {
		for _, s := range c.sensors {
			names = append(names, s.Name)
			if s.Title == "" {
				t.Errorf("%s: missing title", s.Name)
			}
		}
	}
	sort.Strings(names)
	want := "alternatorcharge alternatorenergy alternatorout alternatorpower alternatorshunt amps powerchiptemp"
	if got := strings.Join(names, " "); got != want {
		t.Errorf("payload keys %q, want %q", got, want)
	}
}

func writeFile(t *testing.T, name, content string) string {
	t.Helper()
	p := filepath.Join(t.TempDir(), name)
	if err := os.WriteFile(p, []byte(content), 0o644); err != nil {
		t.Fatal(err)
	}
	return p
}

// #22 AC7
func TestIdle(t *testing.T) {
	enabledNoValid, _ := json.Marshal(powerConfig{Url: "http://localhost/setEMS", Enabled: true,
		Sensors: []powerSensorConfig{{Name: "x", Kind: "INA999"}}})
	shipped, err := os.ReadFile("ems-power.json")
	if err != nil {
		t.Fatal(err)
	}
	cases := map[string]string{
		"no argument":     "",
		"missing file":    filepath.Join(t.TempDir(), "nope.json"),
		"invalid json":    writeFile(t, "bad.json", "{"),
		"enabled missing": writeFile(t, "nokey.json", `{"url":"http://localhost/setEMS","sensors":[]}`),
		"shipped (false)": writeFile(t, "shipped.json", string(shipped)),
		"no valid sensor": writeFile(t, "novalid.json", string(enabledNoValid)),
	}
	for name, path := range cases {
		opened, posted := 0, 0
		open := func(int) (i2c.Bus, error) { opened++; return nil, errors.New("no bus") }
		post := func(string, map[string]float32) int { posted++; return 0 }
		if n := startPower(path, open, post, nil); n != 0 {
			t.Errorf("%s: %d threads started, want idle", name, n)
		}
		time.Sleep(10 * time.Millisecond)
		if opened != 0 || posted != 0 {
			t.Errorf("%s: idle daemon opened %d buses, posted %d times", name, opened, posted)
		}
	}
}

// recorder collects the /setEMS posts of the threads
type recorder struct {
	mu    sync.Mutex
	posts []map[string]float32
}

func (r *recorder) post(_ string, p map[string]float32) int {
	r.mu.Lock()
	defer r.mu.Unlock()
	cp := map[string]float32{}
	for k, v := range p {
		cp[k] = v
	}
	r.posts = append(r.posts, cp)
	return 0
}

func (r *recorder) count() int {
	r.mu.Lock()
	defer r.mu.Unlock()
	return len(r.posts)
}

func (r *recorder) last() map[string]float32 {
	r.mu.Lock()
	defer r.mu.Unlock()
	if len(r.posts) == 0 {
		return nil
	}
	return r.posts[len(r.posts)-1]
}

func (r *recorder) seen(key string) int {
	r.mu.Lock()
	defer r.mu.Unlock()
	n := 0
	for _, p := range r.posts {
		if _, ok := p[key]; ok {
			n++
		}
	}
	return n
}

func testPoller(t *testing.T, sensors []powerSensorConfig, bus i2c.Bus, rec *recorder, alertUrl string, threshold int, clk *fakeClock) *chipPoller {
	t.Helper()
	cfg := powerConfig{Url: "http://rb01/setEMS", AlertUrl: alertUrl, AlertAfterFailures: threshold, Sensors: sensors}
	chips, errs := buildPowerChips(cfg)
	if len(errs) != 0 || len(chips) != 1 {
		t.Fatalf("chips %d errs %v", len(chips), errs)
	}
	p := newChipPoller(chips[0], cfg, func(int) (i2c.Bus, error) { return bus, nil }, rec.post)
	p.now = clk.now
	return p
}

// #22 AC1 AC5: scaling, value type, average, change detection
func TestPollCycle(t *testing.T) {
	bus := newFakeINA("INA238", 0x2381, 0x40)
	bus.set(0x07, 19660) // 5.9997 A
	bus.set(0x05, 4480)  // 14.0 V
	clk := &fakeClock{t: time.Unix(0, 0)}
	amps := goodSensor("amps", measureCurrent)
	amps.R0 = f64(2)
	amps.R0Offset = 1
	volts := goodSensor("alternatorout", measureBusVoltage)
	voltsInt := goodSensor("voltsint", measureBusVoltage)
	voltsInt.ValueType = "int"
	avg := goodSensor("voltsavg", measureBusVoltage)
	avg.AverageLevel = 1
	rec := &recorder{}
	p := testPoller(t, []powerSensorConfig{amps, volts, voltsInt, avg}, bus, rec, "", 0, clk)

	p.cycle() // configures
	if rec.count() != 0 {
		t.Fatal("posted before the chip settled")
	}
	clk.advance(time.Second)
	p.cycle()
	got := rec.last()
	if !near(float64(got["amps"]), 5.9997*2+1, 1e-3) || got["alternatorout"] != 14 || got["voltsint"] != 14 || got["voltsavg"] != 14 {
		t.Fatalf("payload %v", got)
	}
	p.cycle()
	if rec.count() != 1 {
		t.Errorf("unchanged values posted again (%d posts)", rec.count())
	}
	bus.set(0x05, 4800) // 15.0 V: average (14*1 + 15)/2
	p.cycle()
	got = rec.last()
	if rec.count() != 2 || got["alternatorout"] != 15 || got["voltsavg"] != 14.5 || got["voltsint"] != 15 {
		t.Errorf("after change: %d posts, payload %v", rec.count(), got)
	}
}

// #22 AC3 AC5: chip failure raises "<title> probe failure", nothing is posted, recovery ends it
func TestPollCycleAlerts(t *testing.T) {
	rb, srv := newFakeRB01(t)
	bus := newFakeINA("INA238", 0x2381, 0x40)
	bus.set(0x07, 19660)
	clk := &fakeClock{t: time.Unix(0, 0)}
	amps := goodSensor("amps", measureCurrent)
	amps.Title = "Alternator"
	rec := &recorder{}
	p := testPoller(t, []powerSensorConfig{amps}, bus, rec, srv.URL+"/alert", 2, clk)
	p.cycle()
	clk.advance(time.Second)
	p.cycle()
	if rec.count() != 1 {
		t.Fatalf("%d posts, want 1", rec.count())
	}

	bus.setFail(true)
	p.cycle()
	if len(rb.requests()) != 0 {
		t.Fatal("alert raised after 1 failure, threshold is 2")
	}
	p.cycle()
	reqs := rb.requests()
	if len(reqs) != 1 || reqs[0]["Title"] != "Alternator probe failure" || reqs[0]["Active"] != true || reqs[0]["Type"] != float64(13) {
		t.Fatalf("alert requests %v", reqs)
	}
	if rec.count() != 1 {
		t.Errorf("posted while failing")
	}

	// Recovery: reconfigure and settle (no value, alert still open), then a good read ends it
	bus.setFail(false)
	bus.powerCycle()
	p.cycle()
	if len(rb.requests()) != 1 {
		t.Error("alert ended before the first good read")
	}
	clk.advance(time.Second)
	bus.set(0x07, 9830) // 2.9999 A, a change
	p.cycle()
	reqs = rb.requests()
	if len(reqs) != 2 || reqs[1]["Active"] != false || reqs[1]["Id"] != float64(7) {
		t.Fatalf("alert requests after recovery %v", reqs)
	}
	if rec.count() != 2 {
		t.Errorf("%d posts after recovery, want 2", rec.count())
	}
}

// #22 AC4 AC6: an INA228 accumulator overflow fails only that sensor
func TestPollCycleAccumulatorOverflow(t *testing.T) {
	rb, srv := newFakeRB01(t)
	bus := newFakeINA("INA228", 0x2281, 0x40)
	bus.set(0x05, 245760<<4)
	clk := &fakeClock{t: time.Unix(0, 0)}
	volts := goodSensor("alternatorout", measureBusVoltage)
	volts.Kind = "INA228"
	energy := goodSensor("alternatorenergy", measureEnergy)
	energy.Kind = "INA228"
	energy.Title = "Alternator energy"
	rec := &recorder{}
	p := testPoller(t, []powerSensorConfig{volts, energy}, bus, rec, srv.URL+"/alert", 1, clk)
	p.cycle()
	clk.advance(time.Second)
	bus.set(0x0B, 0x0001|inaDiagEnergyOF)
	p.cycle()
	got := rec.last()
	if _, sent := got["alternatorenergy"]; sent || got["alternatorout"] != 48 {
		t.Errorf("payload %v, want alternatorout only", got)
	}
	reqs := rb.requests()
	if len(reqs) != 1 || reqs[0]["Title"] != "Alternator energy probe failure" {
		t.Errorf("alerts %v", reqs)
	}
}

func startTestThreads(t *testing.T, cfg powerConfig, buses map[int]i2c.Bus) (*recorder, func()) {
	t.Helper()
	data, _ := json.Marshal(cfg)
	path := writeFile(t, "ems-power.json", string(data))
	rec := &recorder{}
	stop := make(chan struct{})
	open := func(idx int) (i2c.Bus, error) {
		if b, ok := buses[idx]; ok {
			return b, nil
		}
		return nil, errors.New("no such bus")
	}
	n := startPower(path, open, rec.post, stop)
	var once sync.Once
	stopAll := func() { once.Do(func() { close(stop) }) }
	t.Cleanup(stopAll)
	if n == 0 {
		t.Fatal("no thread started")
	}
	return rec, stopAll
}

// #22 AC6: a failing chip or missing bus never stops the other chips
func TestFailingChipDoesNotStopOthers(t *testing.T) {
	good := newFakeINA("INA238", 0x2381, 0x40)
	good.set(0x07, 19660)
	broken := newFakeINA("INA238", 0x2381, 0x41)
	broken.setFail(true)
	// one bus holds both chips: route by address
	both := &twoChips{a: good, b: broken}
	g := goodSensor("amps", measureCurrent)
	g.ADCAvg = 1
	b := goodSensor("brokenamps", measureCurrent)
	b.Addr = "0x41"
	b.ADCAvg = 1
	m := goodSensor("missingbus", measureCurrent)
	m.Dev = "7"
	m.ADCAvg = 1
	cfg := powerConfig{Url: "http://rb01/setEMS", Enabled: true, PeriodMs: 100, Sensors: []powerSensorConfig{g, b, m}}
	rec, stop := startTestThreads(t, cfg, map[int]i2c.Bus{0: both})

	time.Sleep(350 * time.Millisecond)
	good.set(0x07, 9830)
	time.Sleep(250 * time.Millisecond)
	stop()
	if rec.seen("amps") < 2 {
		t.Errorf("good chip posted %d times, want its value and the change", rec.seen("amps"))
	}
	if rec.seen("brokenamps") != 0 || rec.seen("missingbus") != 0 {
		t.Error("failing chips posted values")
	}
}

type twoChips struct {
	i2c.Bus
	a, b *fakeINA
}

func (c *twoChips) Tx(addr uint16, w, r []byte) error {
	if addr == c.a.addr {
		return c.a.Tx(addr, w, r)
	}
	return c.b.Tx(addr, w, r)
}

// #22 AC6: a panic in a polling thread is recovered and the thread restarts
func TestThreadRestartsAfterPanic(t *testing.T) {
	bus := newFakeINA("INA238", 0x2381, 0x40)
	bus.set(0x07, 19660)
	bus.panicTx = true
	g := goodSensor("amps", measureCurrent)
	g.ADCAvg = 1
	cfg := powerConfig{Url: "http://rb01/setEMS", Enabled: true, PeriodMs: 100, Sensors: []powerSensorConfig{g}}
	rec, stop := startTestThreads(t, cfg, map[int]i2c.Bus{0: bus})
	time.Sleep(500 * time.Millisecond)
	stop()
	if rec.seen("amps") == 0 {
		t.Error("no value after the panic: the thread did not restart")
	}
}

// #22 AC5: the polling period is kept within ±10 %
func TestPeriod(t *testing.T) {
	bus := newFakeINA("INA238", 0x2381, 0x40)
	g := goodSensor("amps", measureCurrent)
	g.ADCAvg = 1
	cfg := powerConfig{Url: "http://rb01/setEMS", Enabled: true, PeriodMs: 100, Sensors: []powerSensorConfig{g}}
	_, stop := startTestThreads(t, cfg, map[int]i2c.Bus{0: bus})
	time.Sleep(1150 * time.Millisecond)
	stop()
	bus.mu.Lock()
	reads := append([]time.Time(nil), bus.reads...)
	bus.mu.Unlock()
	if len(reads) < 11 {
		t.Fatalf("%d cycles in 1.15 s at 100 ms", len(reads))
	}
	// first cycle configures, then one CONFIG read per cycle
	mean := reads[len(reads)-1].Sub(reads[0]) / time.Duration(len(reads)-1)
	if mean < 90*time.Millisecond || mean > 110*time.Millisecond {
		t.Errorf("mean period %v, want 100 ms ±10 %%", mean)
	}
}
