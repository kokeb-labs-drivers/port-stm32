# Watchdog (IWDG)

`kb::port::stm32::Watchdog` is one independent watchdog and satisfies `kb::iface::Watchdog`. It is driven by
registers (the HAL's own start waits on `HAL_GetTick()`, which the port never relies on), in
`src/boundary/iwdg.cpp`; every decision is in `src/watchdog.cpp`.

## How it works

| Call | What |
| --- | --- |
| `EnsureReady()` | Claims the instance (a second object on it gets `Busy`) and latches the reset cause |
| `Arm(window)` | Writes the enable key, the access key, the prescaler and the reload, waits (at most 120 ms of core cycles, enough for the slowest oscillator at the largest prescaler) for the update flags to clear, then writes the reload key; once started the IWDG cannot be stopped |
| `Kick()` | One write of the reload key: atomic, no lock, no wait, safe from any context |
| `ResetCause()` | The cause latched by `EnsureReady()`; `Unknown` before it |
| `DebugFreezeState()` | Reads the debug unit's bit that stops the IWDG while the core is halted (`Runs`, `Frozen`, `Unknown`); writes nothing |

The armed window is kept per instance, not per object: an object made later on an armed instance gets `Ok` for the same hardware window and `AlreadyStarted` for another. `Kick()` before a successful `Arm()` is refused: nothing is written, `RefusedKicks()` counts it. A kick written to
an IWDG nobody has armed would hide a missing `Arm()`.

## The window

`ComputeIwdgSetting(window, lsi_hz)` picks the smallest prescaler (divide by 4 to 256) whose 12-bit reload holds
`window` rounded up to a whole tick, so the timeout is never shorter than `window` at `lsi_hz`. The longest window
is 4096 ticks at divide by 256: 32.768 s at 32 kHz.

The IWDG runs from the low-speed RC oscillator, whose tolerance is wide, so the window is only as exact as
`WatchdogConfig::lsi_hz`. Set it to the highest frequency the part's data sheet gives and the watchdog never bites
early; a period measured on the bench is what a safety case may rely on, not the
nominal value.

| Window | At 32 kHz | Prescaler code | Reload |
| --- | --- | --- | --- |
| 1 ms | 8 ticks of 125 us | 0 | 7 |
| 100 ms | 800 ticks | 0 | 799 |
| 1000 ms | 4000 ticks of 250 us | 1 | 3999 |
| 32768 ms | 4096 ticks of 8 ms | 6 | 4095 |

## The reset cause is read once

The RCC reset flags stay set until cleared and accumulate across resets, so the port reads and clears them once per
boot: the first `Watchdog` to be ready takes them, later objects (the second IWDG, or an object made again) get the
same reason. Several flags can be set at once (a power-on also sets the pin flag on some parts); the most specific
wins, in the order watchdog, software, power-on, brown-out, pin, illegal low-power entry (`Other`). Parts with a
single power flag (G4, L4) report it as `PowerOn`. Nothing else in the application may clear the flags before.

## Arm results

| Result | When |
| --- | --- |
| `Ok` | Armed, or already armed with the same hardware window (nothing is written again) |
| `InvalidArgument` | Window 0 or longer than the hardware holds; an instance the device does not have (IWDG2 on most parts) |
| `AlreadyStarted` | Already armed with another window |
| `Busy` | The instance belongs to another object, or another call is arming |
| `Timeout` | The IWDG did not take the values: it is running with whatever it holds (the reset window, or the new values if only the flag was late), so the part may reset unless `Arm()` is called again; the instance stays unarmed and kicks are refused |

## Debug freeze

While a probe halts the core, the debug unit can stop the IWDG (the `DBGMCU` freeze bit, set by the debugger or the
start-up code). `DebugFreezeState()` reports it so a bench test knows whether a halted target is reset by the
watchdog. It is read only on G4, L4, F4 and instance 1 of H7; IWDG2 reports `Unknown`.
