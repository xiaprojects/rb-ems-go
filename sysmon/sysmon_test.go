/*
This file is part of RB.

# Copyright (C) 2023 XIAPROJECTS SRL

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
07 -> Display with Stratux BLE Traffic composed by RB-05 + RB-03 in the same box

Community edition will be free for all builders and personal use as defined by the licensing model
Dual licensing for commercial agreement is available
Please join Discord community
*/
package main

/*
Tests for rb-sysmon. Commands are run with bash like on the Pi, but only harmless
echo/exit commands are used: the shipped config is validated, never executed
(it needs vcgencmd and other Pi only tools), except the get_throttled sensors, which run
against a fake vcgencmd put first on PATH.
*/

import (
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"os"
	"path/filepath"
	"sync"
	"testing"
)

func TestParseValue(t *testing.T) {
	cases := []struct {
		in, typ string
		want    interface{}
		wantErr bool
	}{
		{"42", "int", int64(42), false},
		{"-3", "int", int64(-3), false},
		{"4.2", "int", nil, true},
		{"", "int", nil, true},
		{"51.5", "float", 51.5, false},
		{"0.8625V", "float", nil, true},
		{"up", "string", "up", false},
		{"raw", "", "raw", false},
		{"raw", "unknown", "raw", false},
	}
	for _, c := range cases {
		got, err := parseValue(c.in, c.typ)
		if (err != nil) != c.wantErr {
			t.Errorf("parseValue(%q, %q) err = %v, wantErr %v", c.in, c.typ, err, c.wantErr)
			continue
		}
		if !c.wantErr && got != c.want {
			t.Errorf("parseValue(%q, %q) = %#v, want %#v", c.in, c.typ, got, c.want)
		}
	}
}

func TestValuesEqual(t *testing.T) {
	cases := []struct {
		a, b interface{}
		want bool
	}{
		{nil, nil, true},
		{nil, int64(0), false},
		{int64(1), int64(1), true},
		{int64(1), int64(2), false},
		{float64(42), int64(42), true}, // value reloaded from the JSON state file
		{51.5, 51.5, true},
		{"a", "a", true},
	}
	for _, c := range cases {
		if got := valuesEqual(c.a, c.b); got != c.want {
			t.Errorf("valuesEqual(%#v, %#v) = %v, want %v", c.a, c.b, got, c.want)
		}
	}
}

func TestProcessSensor(t *testing.T) {
	st := &SensorState{}
	s := Sensor{Name: "cpu", Dev: "echo ' 42 '", Kind: "executable", ValueType: "int"}

	v, changed, err := processSensor(s, st)
	if err != nil || !changed || v != int64(42) {
		t.Fatalf("first read = %v %v %v, want 42 true nil", v, changed, err)
	}
	v, changed, err = processSensor(s, st)
	if err != nil || changed || v != nil {
		t.Errorf("unchanged read = %v %v %v, want nil false nil", v, changed, err)
	}
	s.Dev = "echo 43"
	if v, changed, _ = processSensor(s, st); !changed || v != int64(43) {
		t.Errorf("changed read = %v %v, want 43 true", v, changed)
	}

	for name, bad := range map[string]Sensor{
		"failing command": {Dev: "exit 1", Kind: "executable", ValueType: "int"},
		"unparsable":      {Dev: "echo abc", Kind: "executable", ValueType: "float"},
		"unknown kind":    {Dev: "echo 1", Kind: "spi", ValueType: "int"},
	} {
		st := &SensorState{}
		if _, changed, err := processSensor(bad, st); err == nil || changed || st.Valid {
			t.Errorf("%s: err=%v changed=%v valid=%v", name, err, changed, st.Valid)
		}
	}
}

type sysmonRecorder struct {
	mu     sync.Mutex
	posts  []map[string]interface{}
	status int
}

func (r *sysmonRecorder) ServeHTTP(w http.ResponseWriter, req *http.Request) {
	r.mu.Lock()
	defer r.mu.Unlock()
	var body map[string]interface{}
	_ = json.NewDecoder(req.Body).Decode(&body)
	r.posts = append(r.posts, body)
	if r.status != 0 {
		w.WriteHeader(r.status)
	}
}

func TestExecuteSensorsPostsOnlyChanges(t *testing.T) {
	rec := &sysmonRecorder{}
	srv := httptest.NewServer(rec)
	defer srv.Close()

	stateFile := filepath.Join(t.TempDir(), "state.json")
	cfg := &Config{URL: srv.URL, Sensors: []Sensor{
		{Name: "a", Dev: "echo 1", Kind: "executable", ValueType: "int"},
		{Name: "b", Dev: "echo up", Kind: "executable", ValueType: "string"},
		{Name: "broken", Dev: "exit 3", Kind: "executable", ValueType: "int"},
	}}
	states := initSensorStates(cfg.Sensors)

	if err := executeSensors(cfg, states, stateFile); err != nil {
		t.Fatal(err)
	}
	if err := executeSensors(cfg, states, stateFile); err != nil { // nothing changed
		t.Fatal(err)
	}
	cfg.Sensors[1].Dev = "echo down"
	if err := executeSensors(cfg, states, stateFile); err != nil {
		t.Fatal(err)
	}

	if len(rec.posts) != 2 {
		t.Fatalf("posts = %v, want 2", rec.posts)
	}
	if len(rec.posts[0]) != 2 || rec.posts[0]["a"] != float64(1) || rec.posts[0]["b"] != "up" {
		t.Errorf("first post = %v", rec.posts[0])
	}
	if len(rec.posts[1]) != 1 || rec.posts[1]["b"] != "down" {
		t.Errorf("second post = %v, want only b=down", rec.posts[1])
	}

	// After a restart the persisted state suppresses the duplicate post
	restarted := initSensorStates(cfg.Sensors)
	loadSensorStates(restarted, stateFile)
	if !restarted["a"].Valid || restarted["broken"].Valid {
		t.Errorf("reloaded state a=%v broken=%v", restarted["a"].Valid, restarted["broken"].Valid)
	}
	if err := executeSensors(cfg, restarted, stateFile); err != nil {
		t.Fatal(err)
	}
	if len(rec.posts) != 2 {
		t.Errorf("post after restart with unchanged values: %v", rec.posts[2:])
	}
}

func TestPostDataErrors(t *testing.T) {
	rec := &sysmonRecorder{status: http.StatusBadRequest}
	srv := httptest.NewServer(rec)
	if err := postData(srv.URL, SensorData{"x": 1}); err == nil {
		t.Error("no error on HTTP 400")
	}
	srv.Close()
	if err := postData(srv.URL, SensorData{"x": 1}); err == nil {
		t.Error("no error with the server down")
	}
}

func TestLoadSensorStatesMissingOrCorrupt(t *testing.T) {
	dir := t.TempDir()
	states := initSensorStates([]Sensor{{Name: "a"}})
	loadSensorStates(states, filepath.Join(dir, "missing.json"))
	bad := filepath.Join(dir, "bad.json")
	_ = os.WriteFile(bad, []byte("{not json"), 0o644)
	loadSensorStates(states, bad)
	if states["a"].Valid {
		t.Error("state marked valid from a missing or corrupt file")
	}
}

func TestShippedConfig(t *testing.T) {
	cfg, err := loadConfig("rb-sysmon.json")
	if err != nil {
		t.Fatal(err)
	}
	if cfg.URL == "" || len(cfg.Sensors) == 0 {
		t.Fatal("missing url or sensors")
	}
	names := map[string]bool{}
	for _, s := range cfg.Sensors {
		if s.Name == "" || names[s.Name] {
			t.Errorf("sensor name %q empty or duplicated", s.Name)
		}
		names[s.Name] = true
		if s.Kind != "executable" {
			t.Errorf("%s: kind %q", s.Name, s.Kind)
		}
		if s.Dev == "" {
			t.Errorf("%s: empty command", s.Name)
		}
		switch s.ValueType {
		case "int", "float", "string":
		default:
			t.Errorf("%s: value_type %q", s.Name, s.ValueType)
		}
	}
	if _, err := loadConfig("does-not-exist.json"); err == nil {
		t.Error("loadConfig accepted a missing file")
	}
}

// fakeVcgencmd puts first on PATH a vcgencmd script that runs body, so shipped commands
// that read `vcgencmd get_throttled` can run off the Pi
func fakeVcgencmd(t *testing.T, body string) {
	t.Helper()
	dir := t.TempDir()
	script := "#!/bin/sh\n" + body + "\n"
	if err := os.WriteFile(filepath.Join(dir, "vcgencmd"), []byte(script), 0o755); err != nil {
		t.Fatal(err)
	}
	t.Setenv("PATH", dir+string(os.PathListSeparator)+os.Getenv("PATH"))
}

// shippedSensor returns the sensor called name from rb-sysmon.json
func shippedSensor(t *testing.T, name string) Sensor {
	t.Helper()
	cfg, err := loadConfig("rb-sysmon.json")
	if err != nil {
		t.Fatal(err)
	}
	for _, s := range cfg.Sensors {
		if s.Name == name {
			return s
		}
	}
	t.Fatalf("sensor %q not in rb-sysmon.json", name)
	return Sensor{}
}

var throttlingSensors = []string{"freq_capped_now", "throttled_now", "soft_temp_limit_now"}

// #20 AC1
func TestThrottlingSensorsDecodeBits(t *testing.T) {
	cases := []struct {
		raw  string
		want [3]int64 // freq_capped_now, throttled_now, soft_temp_limit_now
	}{
		{"0x0", [3]int64{0, 0, 0}},
		{"0x2", [3]int64{1, 0, 0}},
		{"0x4", [3]int64{0, 1, 0}},
		{"0x8", [3]int64{0, 0, 1}},
		{"0xe", [3]int64{1, 1, 1}},
		{"0x50005", [3]int64{0, 1, 0}}, // under-voltage + throttled, now and occurred
		{"0xf0001", [3]int64{0, 0, 0}}, // only under-voltage now and "occurred" bits
		{"0x8000e", [3]int64{1, 1, 1}},
	}
	for _, c := range cases {
		fakeVcgencmd(t, "echo throttled="+c.raw)
		for i, name := range throttlingSensors {
			v, changed, err := processSensor(shippedSensor(t, name), &SensorState{})
			if err != nil || !changed || v != c.want[i] {
				t.Errorf("%s with throttled=%s = %v %v %v, want %d", name, c.raw, v, changed, err, c.want[i])
			}
		}
	}
}

// #20 AC2
func TestThrottlingSensorsFailWithoutVcgencmd(t *testing.T) {
	fakeVcgencmd(t, "echo 'VCHI initialization failed' >&2; exit 1")
	for _, name := range throttlingSensors {
		st := &SensorState{}
		if v, changed, err := processSensor(shippedSensor(t, name), st); err == nil || changed || st.Valid {
			t.Errorf("%s with failing vcgencmd = %v %v %v, want an error", name, v, changed, err)
		}
	}

	// the other sensors are still read and posted
	rec := &sysmonRecorder{}
	srv := httptest.NewServer(rec)
	defer srv.Close()
	cfg := &Config{URL: srv.URL, Sensors: []Sensor{
		shippedSensor(t, "throttled_now"),
		{Name: "cpu", Dev: "echo 42", Kind: "executable", ValueType: "int"},
	}}
	if err := executeSensors(cfg, initSensorStates(cfg.Sensors), ""); err != nil {
		t.Fatal(err)
	}
	if len(rec.posts) != 1 || rec.posts[0]["cpu"] != float64(42) || len(rec.posts[0]) != 1 {
		t.Errorf("posts = %v, want one post with only cpu=42", rec.posts)
	}
}
