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
ems-power: alternator current, voltage and power from TI INA237 / INA238 / INA228 (#22).

One polling thread per chip (sensors with the same dev + addr), each with its own alert
tracker, posting its own keys to RB-01 /setEMS when they change. A missing or disabled
configuration leaves the daemon idle. See docs/power-ina2xx.md.
*/

import (
	"bytes"
	"encoding/json"
	"errors"
	"fmt"
	"log"
	"net/http"
	"os"
	"strconv"
	"strings"
	"sync"
	"time"

	"periph.io/x/conn/v3/i2c"
	"periph.io/x/conn/v3/i2c/i2creg"
	"periph.io/x/host/v3"
)

const (
	powerDefaultPeriodMs = 500
	powerMinPeriodMs     = 100
	powerMaxPeriodMs     = 5000
	powerDefaultADCAvg   = 64
	powerAddrMin         = 0x40 // A1/A0 strapping: 0x40..0x4F
	powerAddrMax         = 0x4F
	powerHTTPTimeout     = 2 * time.Second
)

var powerHTTPClient = &http.Client{Timeout: powerHTTPTimeout}

// RBEMSPostData posts the payload to RB-01. Unlike the other modules it has a timeout:
// a hung RB-01 must not freeze a polling thread.
func RBEMSPostData(url string, payload map[string]float32) int {
	data, err := json.Marshal(payload)
	if err != nil {
		return 1
	}
	resp, err := powerHTTPClient.Post(url, "application/json", bytes.NewBuffer(data))
	if err != nil {
		return 2
	}
	defer resp.Body.Close()
	return 0
}

type powerSensorConfig struct {
	Name         string   `json:"name"`
	Title        string   `json:"title"` // shown in the RB-01 probe failure alert, empty = name
	Kind         string   `json:"kind"`  // INA237, INA238, INA228
	Dev          string   `json:"dev"`   // i2c bus: "0" or "i2c-0"
	Addr         string   `json:"addr"`  // 0x40..0x4F
	Measure      string   `json:"measure"`
	ShuntOhm     float64  `json:"shunt_ohm"`
	MaxCurrentA  float64  `json:"max_current_a"`
	ADCRange     int      `json:"adc_range"`
	ADCAvg       int      `json:"adc_avg"` // 0 = 64
	R0           *float64 `json:"r0"`      // nil = 1
	R0Offset     float64  `json:"r0Offset"`
	ValueType    string   `json:"value_type"`    // "float" or "int"
	AverageLevel int      `json:"average_level"` // 0 = no average, N: (existing*N + val)/(N+1)
}

type powerConfig struct {
	Url                string              `json:"url"`
	AlertUrl           string              `json:"alertUrl"`           // RB-01 POST /alert, empty = url with path /alert
	AlertAfterFailures int                 `json:"alertAfterFailures"` // 0 = no alerts
	Enabled            bool                `json:"enabled"`            // false or missing = idle
	PeriodMs           int                 `json:"period_ms"`          // 0 = 500
	Sensors            []powerSensorConfig `json:"sensors"`
}

type powerSensor struct {
	powerSensorConfig
	r0 float64
}

// powerChip is one INA on one bus, with the sensor entries that read it
type powerChip struct {
	key     string // "i2c-0@0x40", also the alert name of chip-level faults
	bus     int
	addr    uint16
	spec    *inaSpec
	opts    INAOpts
	cal     inaCalibration
	title   string // alert title of chip-level faults: the first entry's title
	sensors []powerSensor
}

func (c *powerChip) measures() []string {
	var out []string
	seen := map[string]bool{}
	for _, s := range c.sensors {
		if !seen[s.Measure] {
			seen[s.Measure] = true
			out = append(out, s.Measure)
		}
	}
	return out
}

func loadPowerConfig(path string) (powerConfig, error) {
	var cfg powerConfig
	if path == "" {
		return cfg, errors.New("no configuration file given")
	}
	raw, err := os.ReadFile(path)
	if err != nil {
		return cfg, err
	}
	if err := json.Unmarshal(raw, &cfg); err != nil {
		return cfg, fmt.Errorf("%s: %w", path, err)
	}
	return cfg, nil
}

// powerPeriod returns the polling period; out of range values fall back to the default
func powerPeriod(ms int) (time.Duration, error) {
	if ms == 0 {
		return powerDefaultPeriodMs * time.Millisecond, nil
	}
	if ms < powerMinPeriodMs || ms > powerMaxPeriodMs {
		return powerDefaultPeriodMs * time.Millisecond,
			fmt.Errorf("period_ms=%d outside %d..%d, using %d", ms, powerMinPeriodMs, powerMaxPeriodMs, powerDefaultPeriodMs)
	}
	return time.Duration(ms) * time.Millisecond, nil
}

func parseBusIndex(dev string) (int, error) {
	s := strings.TrimPrefix(dev, "i2c-")
	n, err := strconv.Atoi(s)
	if err != nil || n < 0 {
		return 0, fmt.Errorf("invalid i2c bus %q (use 0 or i2c-0)", dev)
	}
	return n, nil
}

func parseINAAddr(s string) (uint16, error) {
	v, err := strconv.ParseUint(s, 0, 8)
	if err != nil || v < powerAddrMin || v > powerAddrMax {
		return 0, fmt.Errorf("invalid addr %q (use 0x40..0x4F)", s)
	}
	return uint16(v), nil
}

/*
buildPowerChips().

	Validates every sensor entry and groups the valid ones by chip. An invalid entry is
	reported in errs and dropped; the others are kept.
*/
func buildPowerChips(cfg powerConfig) (chips []*powerChip, errs []error) {
	byKey := map[string]*powerChip{}
	names := map[string]bool{}
	for i, s := range cfg.Sensors {
		bad := func(format string, a ...interface{}) {
			errs = append(errs, fmt.Errorf("sensor %d %q: %s", i, s.Name, fmt.Sprintf(format, a...)))
		}
		if s.Name == "" {
			bad("empty name")
			continue
		}
		if names[s.Name] {
			bad("duplicated name")
			continue
		}
		spec, ok := inaSpecs[s.Kind]
		if !ok {
			bad("unsupported kind %q (use INA237, INA238 or INA228)", s.Kind)
			continue
		}
		if !inaValidMeasure(s.Measure) {
			bad("unsupported measure %q (use %s)", s.Measure, strings.Join(inaMeasures, ", "))
			continue
		}
		if !spec.supports(s.Measure) {
			bad("measure %q needs an INA228, not %s", s.Measure, s.Kind)
			continue
		}
		bus, err := parseBusIndex(s.Dev)
		if err != nil {
			bad("%v", err)
			continue
		}
		addr, err := parseINAAddr(s.Addr)
		if err != nil {
			bad("%v", err)
			continue
		}
		opts := INAOpts{ShuntOhm: s.ShuntOhm, MaxCurrentA: s.MaxCurrentA, ADCRange: s.ADCRange, ADCAvg: s.ADCAvg}
		if opts.ADCAvg == 0 {
			opts.ADCAvg = powerDefaultADCAvg
		}
		cal, err := inaCalibrate(spec, opts)
		if err != nil {
			bad("%v", err)
			continue
		}
		switch s.ValueType {
		case "", "float", "int", "integer":
		default:
			bad("unsupported value_type %q (use float or int)", s.ValueType)
			continue
		}
		if s.AverageLevel < 0 {
			bad("average_level=%d must be >= 0", s.AverageLevel)
			continue
		}
		key := fmt.Sprintf("i2c-%d@0x%02X", bus, addr)
		chip, exists := byKey[key]
		if exists && (chip.spec != spec || chip.opts != opts) {
			bad("%s already configured as %s %+v, not %s %+v", key, chip.spec.kind, chip.opts, s.Kind, opts)
			continue
		}
		if !exists {
			title := s.Title
			if title == "" {
				title = s.Name
			}
			chip = &powerChip{key: key, bus: bus, addr: addr, spec: spec, opts: opts, cal: cal, title: title}
			byKey[key] = chip
			chips = append(chips, chip)
		}
		r0 := 1.0
		if s.R0 != nil {
			r0 = *s.R0
		}
		chip.sensors = append(chip.sensors, powerSensor{powerSensorConfig: s, r0: r0})
		names[s.Name] = true
	}
	return chips, errs
}

// busCache opens each I2C bus once and shares it between the polling threads
type busCache struct {
	mu    sync.Mutex
	open  func(int) (i2c.Bus, error)
	buses map[int]i2c.Bus
}

func newBusCache(open func(int) (i2c.Bus, error)) *busCache {
	return &busCache{open: open, buses: map[int]i2c.Bus{}}
}

func (b *busCache) get(idx int) (i2c.Bus, error) {
	b.mu.Lock()
	defer b.mu.Unlock()
	if bus, ok := b.buses[idx]; ok {
		return bus, nil
	}
	bus, err := b.open(idx)
	if err != nil {
		return nil, err
	}
	b.buses[idx] = bus
	return bus, nil
}

var (
	hostOnce sync.Once
	hostErr  error
)

// openI2CBus is the real bus opener; periph is initialized on first use only
func openI2CBus(idx int) (i2c.Bus, error) {
	hostOnce.Do(func() { _, hostErr = host.Init() })
	if hostErr != nil {
		return nil, fmt.Errorf("periph host init: %w", hostErr)
	}
	return i2creg.Open(strconv.Itoa(idx))
}

// chipPoller is the state of one polling thread
type chipPoller struct {
	chip     *powerChip
	url      string
	getBus   func(int) (i2c.Bus, error)
	post     func(string, map[string]float32) int
	alerts   *RBAlertTracker
	now      func() time.Time
	dev      *ina2xx
	filtered map[string]float32
	prev     map[string]float32
	lastLog  string
}

func newChipPoller(chip *powerChip, cfg powerConfig, getBus func(int) (i2c.Bus, error), post func(string, map[string]float32) int) *chipPoller {
	return &chipPoller{
		chip:     chip,
		url:      cfg.Url,
		getBus:   getBus,
		post:     post,
		alerts:   NewRBAlertTracker(cfg.AlertUrl, cfg.Url, cfg.AlertAfterFailures),
		now:      time.Now,
		filtered: map[string]float32{},
	}
}

// logChange logs a state message only when it differs from the previous one
func (p *chipPoller) logChange(msg string) {
	if msg != p.lastLog {
		log.Printf("%s %s: %s", p.chip.key, p.chip.spec.kind, msg)
		p.lastLog = msg
	}
}

func (p *chipPoller) chipFailure(err error) {
	p.logChange("error: " + err.Error())
	p.alerts.Failure(p.chip.key, p.chip.title)
}

// cycle is one poll of the chip
func (p *chipPoller) cycle() {
	if p.dev == nil {
		bus, err := p.getBus(p.chip.bus)
		if err != nil {
			p.chipFailure(fmt.Errorf("open i2c bus %d: %w", p.chip.bus, err))
			return
		}
		p.dev = newINA2xx(bus, p.chip.addr, p.chip.spec, p.chip.cal, p.chip.opts.ADCRange)
		p.dev.now = p.now
	}
	values, measureErrs, err := p.dev.read(p.chip.measures())
	if err == errINASettling {
		p.logChange("configured, " + err.Error())
		return
	}
	if err != nil {
		p.chipFailure(err)
		return
	}
	p.alerts.Success(p.chip.key)

	payload := make(map[string]float32)
	measureFailed := false
	for _, s := range p.chip.sensors {
		if merr, failed := measureErrs[s.Measure]; failed {
			p.logChange(fmt.Sprintf("%s error: %v", s.Name, merr))
			measureFailed = true
			p.alerts.Failure(s.Name, s.Title)
			continue
		}
		v, ok := values[s.Measure]
		if !ok {
			continue
		}
		p.alerts.Success(s.Name)
		val := float32(v*s.r0 + s.R0Offset)
		if s.AverageLevel > 0 {
			if existing, exists := p.filtered[s.Name]; exists {
				val = (existing*float32(s.AverageLevel) + val) / float32(s.AverageLevel+1)
			}
			p.filtered[s.Name] = val
		}
		if s.ValueType == "int" || s.ValueType == "integer" {
			val = float32(int(val))
		}
		payload[s.Name] = val
	}
	if !measureFailed {
		p.logChange("reading")
	}

	changed := len(payload) != len(p.prev)
	if !changed {
		for k, v := range payload {
			if pv, ok := p.prev[k]; !ok || pv != v {
				changed = true
				break
			}
		}
	}
	if changed && len(payload) > 0 {
		if p.post(p.url, payload) == 0 {
			p.prev = payload
		}
	}
}

// runChipLoop polls until stop is closed (true) or a panic is recovered (false)
func runChipLoop(p *chipPoller, period time.Duration, stop <-chan struct{}) (stopped bool) {
	defer func() {
		if r := recover(); r != nil {
			log.Printf("%s: polling thread panic: %v, restarting", p.chip.key, r)
			p.dev = nil // configure the chip again
			stopped = false
		}
	}()
	t := time.NewTicker(period)
	defer t.Stop()
	for {
		p.cycle()
		select {
		case <-stop:
			return true
		case <-t.C:
		}
	}
}

// runChipThread is the polling thread of one chip: a panic restarts it after one period
func runChipThread(p *chipPoller, period time.Duration, stop <-chan struct{}) {
	for !runChipLoop(p, period, stop) {
		select {
		case <-stop:
			return
		case <-time.After(period):
		}
	}
}

/*
startPower().

	Loads the configuration and starts one polling thread per valid chip. Returns the
	number of threads started: 0 means idle (no I2C bus has been touched).
*/
func startPower(path string, openBus func(int) (i2c.Bus, error), post func(string, map[string]float32) int, stop <-chan struct{}) int {
	cfg, err := loadPowerConfig(path)
	if err != nil {
		log.Printf("ems-power idle: %v", err)
		return 0
	}
	if !cfg.Enabled {
		log.Printf("ems-power idle: \"enabled\" is false or missing in %s", path)
		return 0
	}
	period, err := powerPeriod(cfg.PeriodMs)
	if err != nil {
		log.Printf("ems-power: %v", err)
	}
	chips, errs := buildPowerChips(cfg)
	for _, e := range errs {
		log.Printf("ems-power config error, entry disabled: %v", e)
	}
	if len(chips) == 0 {
		log.Printf("ems-power idle: no valid sensor in %s", path)
		return 0
	}
	buses := newBusCache(openBus)
	for _, chip := range chips {
		var names []string
		for _, s := range chip.sensors {
			names = append(names, s.Name+"="+s.Measure)
		}
		log.Printf("ems-power: %s %s shunt %g ohm, Imax %g A, SHUNT_CAL %d, every %v: %s",
			chip.key, chip.spec.kind, chip.opts.ShuntOhm, chip.opts.MaxCurrentA, chip.cal.shuntCal, period, strings.Join(names, " "))
		go runChipThread(newChipPoller(chip, cfg, buses.get, post), period, stop)
	}
	return len(chips)
}

func ems_power(configFilename string) {
	startPower(configFilename, openI2CBus, RBEMSPostData, nil)
	// Idle or polling, never exit: systemd would restart the daemon every RestartSec
	for {
		time.Sleep(time.Hour)
	}
}
