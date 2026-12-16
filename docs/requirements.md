# Requirements

## ✅ Multiple prioritised tasks.
### ✅ at least three FreeRTOS tasks
See here [here](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L376).
### ✅ all FreeRTOS tasks run at different priorities
Priorities described [here](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L53).
Tasks are dispatched in [here](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L376).
### ✅ able to explain and justify each priority choice
Priorities follow deadline tightness; each is justified by a comment at its [definition](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L53):
- control = 20 (hard real-time): the 100 Hz loop has the tightest deadline and must never be starved, so it is the highest.
- ranging = 18: its distance readings feed the emergency brake, so it sits just below control but above everything else.
- host = 10 and rc = 10: command parsing and the remote link tolerate delay, so they share a middle priority on CORE_1.
- telemetry = 5: printing is purely informational and may lag or drop samples, so it is lowest.
The realtime pair runs on CORE_0 while the rest run on CORE_1, so these numbers only order tasks that compete for the same core.

## ✅ Interrupt service routines.
### ✅ At least one ISR (e.g. button, timer, sensor or UART).
Tasks wait on information to come over queues. This is the case in [main.c/control_task](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L130), [timer tasks](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L185).
### ✅ ISRs must be kept short.
Both ISRs do the minimum and defer all real work to a task. The control-timer ISR [on_control_tick](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L109) only notifies the control task; the echo-edge ISR [on_echo_edge](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L97) just records the edge timestamp and hands the raw pulse width to the ranging task (the distance maths happens there, not in the ISR). Neither blocks, allocates or does floating-point, and both are `IRAM_ATTR`.

### ✅ processing deferred to a task using a queue, semaphore or task notification
The control task reads from [s_command_q](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L86), [rc_link_task](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/rc_link.c#L99). It is dispatched [here](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L382).
Tasks wait on information to come over queues. This is the case in [main.c/control_task](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L130), [timer tasks](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L185).
### ✅ uses the FromISR APIs.
Both ISRs wake their task with the FromISR API and yield if a higher-priority task was readied: the echo ISR calls [xTaskNotifyFromISR](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L105), the control-timer ISR calls [xTaskNotifyFromISR](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L114).

## ✅ Inter-task communication.
### ✅ data moves between tasks using queues
Three FreeRTOS queues carry data between tasks:
- range_task [sends to](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L197) [s_range_q](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L87), the control task [receives](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L140).
- rc_link and host tasks [send commands](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L86) to the control task over `s_command_q`.
- the control task [hands samples](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L164) to the telemetry task over `s_telemetry_q`.
### ✅ at least one bi-directional exchange
The WiFi/UDP remote-control link carries data in both directions over one socket.
The laptop streams drive commands to the car, and [rc_link_task](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/rc_link.c#L99) records the sender so [telemetry goes back](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/rc_link.c#L140) to it.
The car replies with telemetry via [rc_link_send](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L321), which [sendto()s](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/rc_link.c#L168) the stored peer.

## ✅ Real-time control.
### ✅ system performs real-time data acquisition and control (DAAC)
A hardware timer ISR [wakes the control task](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L114) at a fixed 100 Hz.
Acquisition: the HC-SR04 echo is timed in an [ISR](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L105) and the gyro is read each tick ([hal_gyro_yaw_dps()](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L148)).
Control: every tick computes a step and [drives the motors](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L149).
### ✅ DAAC is kept working correctly at all times, regardless of what the rest of the system is doing
The realtime loop is isolated from the rest of the system:
- [highest priority](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L53), so nothing below can starve it.
- control and ranging are [pinned to CORE_0](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L376) while the link, console and telemetry run on CORE_1 (and [WiFi/lwIP is moved off CORE_0](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L64)).
- the control task never blocks on the rest of the system: queue reads use a [zero timeout](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L145) and telemetry is handed off [without blocking](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L157), dropping samples rather than stalling.
## ✅ Sensor or actuator interface.
### ✅ The system must interface to at least one electronic sensor or actuator (e.g. an LED).
Actuator: the DRV8835 motors are driven by [hal_motor_set](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/hal_board.c#L281) via LEDC PWM.
Sensors: an HC-SR04 ultrasonic rangefinder and a QMI8658C/MPU6050 gyro ([hal_gyro_yaw_dps](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/hal_board.c#L324)).
### ✅ Sensors can be connected by GPIO, SPI or I2C, or read using the ADC.
All three bus types are used:
- GPIO: HC-SR04 [trigger](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/hal_board.c#L45) / echo pins.
- I2C: the gyro is on the [I2C master bus](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/hal_board.c#L180).
- ADC: battery voltage via [hal_battery_volts](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/hal_board.c#L365) ([adc_oneshot_read](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/hal_board.c#L370)).
## ✅ External interface.
### ✅ The device must communicate with an external host (laptop or phone) over USB serial, Bluetooth or WiFi,
Two links: WiFi/UDP ([rc_link_task](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/rc_link.c#L99)) and USB serial to the laptop ([SerialLink](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/host/app/server.py#L119)).
### ✅ using a simple protocol your team designs (binary message format, JSON, etc.).
Commands are a packed [rc_packet_t](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/rc_link.h#L61) binary datagram guarded by a [magic/version](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/rc_link.h#L48); telemetry comes back as plain `T ...` text lines ([parse_telemetry](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/host/app/server.py#L83)). Documented in [docs/rc-link.org](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/docs/rc-link.org).
### ✅ The host must be able to display data and send commands (e.g. start, stop, change a setpoint).
The host serves a web page on port 8000 that displays telemetry and sends [drive](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/host/app/server.py#L195) / [stop](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/host/app/server.py#L198) commands.
### ✅ Real-time control must continue correctly whether or not the host is connected
Control runs off its own timer ISR and never blocks on the host (see Real-time control, above). If remote commands stop arriving, [stale-command safety](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/components/car_core/safety.c#L210) ([cmd_timeout_s = 0.5 s](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/components/car_core/car_config.c#L46)) stops the car on its own.
### ✅ the device should tolerate disconnects and reconnects.
On a socket error the RC task [reopens the socket](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/rc_link.c#L124); the host serial link [reconnects by itself](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/host/app/server.py#L193). The firmware keeps the last peer so telemetry resumes when the host returns.
## ✅ Evidence of timing.
### ✅ You must show evidence that your system meets its timing requirements
The control task raises a scope pin [HIGH](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L132) for the duration of each step and drops it [LOW](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L152), so a logic analyser on [SCOPE_GPIO](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L69) measures both the period (100 Hz) and the execution time.
In software the loop also tracks the worst-case [exec_max_us](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L77) and [period_max_us](https://github.com/Patrick0shea/embedded/blob/4b37e76e759fb27ba945d3803c6d715f9d471195/main/main.c#L78), reported in every telemetry sample.
