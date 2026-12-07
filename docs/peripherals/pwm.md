# PWM (TIM)

`kb::port::stm32::PwmChannel` is one output channel of a timer in PWM mode 1 and satisfies
`kb::iface::PwmOutput`. HAL `stm32<family>xx_hal_tim`.

## How it works

| Call | What |
| --- | --- |
| `EnsureReady()` | The timer's clock and `HAL_TIM_PWM_Init` the first time a channel of the timer starts (counted), the prescaler and auto-reload from `ComputePwmPeriod()` for `frequency_hz`; the pin as alternate function; `HAL_TIM_PWM_ConfigChannel` and `HAL_TIM_PWM_Start`; the output held at its idle level |
| `SetFrequencyHz(hz)` | New PSC and ARR, an update event (`HAL_TIM_GenerateEvent`); the duty is kept as a fraction |
| `SetDuty(duty)` | CCR = duty x (ARR + 1) / 10000, rounded to nearest |
| `Enable(on)` | `false` holds the output at `idle_high` by a compare of 0 or full; the counter keeps running |
| `Release()` | `HAL_TIM_PWM_Stop`; `HAL_TIM_PWM_DeInit` with the last channel of the timer |

`ComputePwmPeriod()` picks the smallest prescaler whose period fits the 16-bit auto-reload, so the duty has the
finest steps the timer allows (ARR + 1 steps). Advanced timers (TIM1, TIM8, TIM20) get their main output enabled by
the HAL. One `PwmChannel` per timer channel: the port counts the channels of a timer but does not refuse a second
object on the same channel.

Timer ownership is enforced: the timer of a running `Clock` (TIM2 or TIM5) is refused (`Busy`, port code
`kOwned`), since a PWM channel there would rewrite its prescaler and stop the clock at release. The channels of one
timer share its prescaler and auto-reload, so they must run at one frequency: a channel at another frequency than
the timer's other channels is refused (`InvalidArgument`, port code `kConflict`), and `SetFrequencyHz()` on a
channel whose timer has other channels open is refused the same way.

## Cutting a channel by registers (`TimerCut`)

`TimerCut` is the register-only cut of one running channel, shaped as kb-core's `kb::runtime::StopLine`
(`kRegisterLevel`, `Cut()`, `ReadBack()`), so it can be a line of `CutAll()`, stage 1 of a safe stop.

| Call | What |
| --- | --- |
| `EnsureReady()` | Checks the timer, channel, pin and `idle_high` (refused), and that a `PwmChannel` runs on the timer (else `NotReady`) |
| `Cut()` | The compare register to 0, then an update event: two writes, no read-modify-write, no HAL call, no lock, no wait. In PWM mode 1 a compare of 0 holds the pin low; the update event makes it take effect now, not at the end of the period. Safe from any context and from an interrupt handler. Before `EnsureReady()` it does nothing |
| `ReadBack()` | Reads the pad (IDR) through the HAL, so a stuck or shorted output shows: `Ok(true)` is the safe (low) level. For tasks, not for the cut path |

The cut is not latched. The channel's compare is preloaded (the HAL turns that on), so a `SetDuty()` or `Enable()`
that runs after `Cut()` writes the preload and the duty comes back at the next update event, within one period. The
owner of the safe stop (the authority and its latch in kb-core's runtime) must not call them on a cut channel until
it re-enables it on purpose; this port does not stop a racing writer. A channel with `idle_high` is refused by
`EnsureReady()` (`InvalidArgument`): low would energise its load. The update event restarts the counter, so the other
channels of the timer lose their phase: acceptable when stopping. The safe level is low; a load that a high level
de-energises needs a line of its own. The latency from a call to the pin is a scope measurement (a bench
measurement), not a claim of this page.

## Pins and clock

| Item | Note |
| --- | --- |
| Timer, channel | TIM1 to TIM20 where the device has them; channel 1 to 4 |
| Pin | The channel's pin with its alternate function (AF1 or AF2 for TIM1 to TIM5 on most pins) |
| Timer clock | `timer_clock_hz`, or 0: the APB clock of the timer, doubled when the APB prescaler is not 1 |
| Frequency | 1 Hz (at timer clocks up to 4.29 GHz) to timer clock / 2 |
| Resolution | ARR + 1 steps: 65536 at low frequencies, timer clock / frequency at high ones (80 steps at 2 MHz from 160 MHz) |

## Timing limits

Every call is a few register writes; nothing waits. A frequency change takes effect at the update event it
generates (the counter restarts).

## Results

| Result | When |
| --- | --- |
| `Ok` | Done |
| `InvalidArgument` | Frequency 0 or above timer clock / 2, a timer, channel or pin the device does not have; another frequency on a shared timer (`kConflict`) |
| `Busy` | The timer is the clock's (`kOwned`) |
| `NotReady` | Before `EnsureReady()`; or the timer clock reads 0 Hz |
