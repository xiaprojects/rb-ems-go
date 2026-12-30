# Technical debt

Known weaknesses that were found and deliberately left out of a change. Nothing here is
approved work: fixing an item starts with its own issue, as in
[development-process.md](development-process.md). Remove the item in the change that fixes it.

All items below were found by reading the code during #26 (2026-12-30). None was
reproduced on hardware.

## Posting to RB-01 `/setEMS`

How each daemon behaves after #26:

| Module | Repeats a steady value | Failed post is tried again | HTTP timeout | Checks the HTTP status |
|---|---|---|---|---|
| `main/` | yes, posts every cycle | yes, posts every cycle | **no** | **no** |
| `rpm/` | yes, every 3 s | yes | 2 s | yes |
| `adc/` | yes, at most 3 s apart (#26) | yes (#26) | **no** | **no** |
| `gpio/` | **no** | **no** | **no** | **no** |
| `power/` | **no** | yes | 2 s | **no** |
| `sysmon/` | **no** | **no** | **no** | yes, but the value still counts as sent |

### TD-1: `gpio/` and `sysmon/` lose a change when the post fails
The new value is stored as the previous one before the post, so a failed post is not tried
again. RB-01 keeps the old value until the input changes again. For `gpio/` that is a landing
gear switch: RB-01 can go on showing the old gear position.
Where: `ems_gpio()` in `gpio/gpio.go`, `processSensor()` in `sysmon/sysmon.go`.
Possible fix: store the value only after a post that worked, as `power/` and `adc/` do.

### TD-2: `gpio/`, `power/` and `sysmon/` do not repeat a steady value
RB-01 cannot tell a steady value from a stopped daemon, and after a restart of RB-01 the value
is missing until it changes. These values are not among those that
xiaprojects/roastbeef pull request 368 empties after 5 s, so that change does not make it worse.
If RB-01 ever applies an age limit to them, this must be fixed first.
Possible fix: repeat as in `adcSender` (`adc/adc.go`), with the interval worked out from the
real cycle time of the module.

### TD-3: `main/`, `adc/`, `gpio/` and `sysmon/` post without a timeout
They use `http.Post`, which has no timeout. If RB-01 accepts the connection and never answers,
the loop waits: no reading and no probe alert goes out until the connection breaks.
Possible fix: an `http.Client` with a 2 s timeout, as in `rpm/` and `power/`.

### TD-4: `main/` posts an empty frame when no probe can be read
`main/egt.go` posts every cycle, also with no values in the payload. RB-01 takes any frame, even
an empty one, as a sign that the feed is alive, so the loss of all the temperature probes does
not look like a silent feed. The probe failure alerts still report it.
Possible fix: do not post an empty payload.

### TD-5: `main/`, `adc/`, `gpio/` and `power/` ignore the HTTP status
`RBEMSPostData` returns success for any answer, also a 404 or a 500, so a rejected post counts
as sent. The effect is small where the values are repeated (`main/`, `adc/`).
Possible fix: treat a status outside 200-299 as a failed post, as in `rpm/`.

## `adc/` cycle time

### TD-6: the repeat interval depends on the length of the cycle
`ems-adc` decides whether to post once per cycle, and a cycle grows by about 185 ms per sensor
at 8 SPS. The gap between posts is at most 3 s only while a cycle takes less than 3 s: about
10 sensors at 8 SPS. A blocked I2C bus can also make it longer. The shipped 7 sensors take
about 2.3 s.
Possible fix: a higher `dr_sps` for some sensors (it changes the noise of the reading, so it
needs the owner's approval), or posting from a separate thread.
