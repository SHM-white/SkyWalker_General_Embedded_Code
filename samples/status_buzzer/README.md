# Onboard status buzzer

This bench sample plays the diagnostic tones through the board's `buzzer0` PWM alias.
The console prints the name of each signal as it starts.

## Build and flash

Run the pair of commands for your board from the repository root.

### Damiao MC02 (TIM12 channel 2, PB15)

```sh
west build -b dm_mc02/stm32h723xx -d build/status_buzzer_mc02 samples/status_buzzer
west flash -d build/status_buzzer_mc02
```

### RM Type C (TIM4 channel 3, PD14)

```sh
west build -b rm_typec -d build/status_buzzer_typec samples/status_buzzer
west flash -d build/status_buzzer_typec
```

## What to listen for

The sample mutes the automatic startup chime so each loop begins with HardwareTest.
The sweep rises from 2 kHz to 4 kHz in four 200 ms steps. The final note should stop
cleanly, leaving one second of quiet before Boot.

| Signal | Expected sound |
| --- | --- |
| Boot | Three ascending notes |
| Ready | Two ascending notes |
| Disarmed | One soft blip |
| LinkLost | Two beeps every 3 seconds |
| SensorFault | Three beeps every 3 seconds |
| InitFault | Two high-low pairs every 2.2 seconds |
| EStop | Two high beeps every 1.2 seconds |
| Silence | Two seconds of quiet before the next sweep |

If the console reports an unavailable buzzer, check that PWM and the status buzzer
are enabled and that the board has an enabled `buzzer0` alias. A negative `start`
result indicates a PWM device or initial output error.
