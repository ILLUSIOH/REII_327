# REII crane dashboard - start here

The Windows launcher opens **Wireless dashboard** disconnected. Choose the STM32 COM port and click **Connect** for hoist travel, calibrated lateral travel and speed, HX711 readings and brake signal controls over the STM32 radio bridge. For offline review, select **Simulation** and click **Connect**. **Sensor bench** and **USB lateral PWM bench** use direct ESP32 USB. **PWM bench** uses the STM32 for the hoist radio test. **USB serial** runs the proposed `REII-DASH-1` crane protocol.

Choose **Vertical encoder bench** or **Lateral encoder bench** on the STM32 port (usually COM5) for a wireless encoder check. Both show A/B and signed counts. The vertical bench uses the measured hoist factor for rope travel. The lateral bench captures measured distance trials for travel and speed. Both export raw and zero-relative counts to CSV. [Vertical encoder setup](radio_bench/README.md#12-check-the-vertical-encoder-over-nrf24) · [Lateral encoder setup](radio_bench/README.md#13-check-the-lateral-encoder-over-nrf24)

Choose **Wireless lateral PWM bench** on COM5 for short scope pulses or a one-motor direction check. Enter measured **Encoder counts/rev** to show average encoder-shaft RPM for a completed pulse. [Wireless lateral PWM procedure](radio_bench/README.md#14-test-lateral-pwm-and-motor-direction-over-nrf24)

## 1. Start it on your Windows laptop

Double-click [START_DASHBOARD.bat](START_DASHBOARD.bat) in this folder. You can also launch from PowerShell in this folder.

```powershell
py -3 -B .\reii_dashboard.py --wireless
```

Use Python 3.10 or later with Tkinter. The serial modes also need the optional [pyserial dependency](requirements-hardware.txt) installed in that Python.

## 2. Try the demo

1. Wait for **SIMULATION | LIVE**. The six cards show simulated trolley position and velocity, payload height and hoist velocity, load, and motor current. Each card identifies the data quality. Both position references initially say **needed**.
2. Keep **Both** selected next to **HOME** and click **HOME**. The simulated hoist homes first, then the trolley. Wait for both references to show **valid** and the state to return to **IDLE**.
3. Leave the default target at **2.70 m** rail distance and **0.45 m** payload-centre height, with **Planned route** selected. Click **MOVE**.
4. The PC checks every route segment. Between stages it waits for completion and fresh position/reference confirmation, then checks clearance again from the reported position. The course view shows the rail, rope/load, obstacle, expanded clearance region and planned route.
5. Inspect **Live trend**, **Commands** and **Events**. Acceptance, execution and completion are displayed separately.
6. To return around the obstacle, change trolley target to **0.30**, leave height at **0.45**, and use **Planned route** again. The planner raises the load, traverses and then lowers as necessary.

The simulated moves take seconds rather than happening instantly. Homing itself can excite sway; open-loop shaping does not automatically remove sway already present. Use the separate MATLAB program for controlled numerical anti-sway comparisons.

## 3. Controls

| Control | Behaviour |
|---|---|
| Planned route + MOVE | Plans along the fixed rail and height, using axis-by-axis lift/travel/lower stages when needed |
| Trolley only + MOVE | Checks a single lateral segment at the present height; a blocked path is rejected |
| Hoist only + MOVE | Checks a single vertical segment at the current rail position |
| Lateral ZVD | Calculates three weights and delays from the hanging length at the start of each lateral stage and sends them with the local-controller move request |
| HOME + Both, Trolley or Hoist | Homes the selected axis. Both homes the hoist first and waits for fresh confirmation before homing the trolley |
| Jog | Hold LEFT or RIGHT for lateral travel, or UP or DOWN for hoist travel. Release to stop |
| Distance step | Enter metres, then press one direction once. The dashboard adds that signed distance to the current position and checks the single-axis route |
| STOP, Space or Esc | Cancels the PC queue and requests a controlled stop; it is not the physical hardware emergency stop |
| FAULT_RESET | Requests recovery after the fault source is cleared and stopping has completed. Movement begins with a fresh command |
| Export CSV | Saves the retained command/event/telemetry log |

The **Move to position** form takes absolute rail position and payload-height targets. **Distance step** moves by the entered distance using the selected axis's configured jog speed. Both movement modes require a valid home reference. In **Jog**, mouse release, pointer exit or window focus loss ends the held movement. Keyboard arrows work in both modes after clicking the course or trend area. Arrows edit the field when an entry or combo box has focus.

JOG requests are renewed while held and have an independent lease at the simulated controller. ACTIVE messages do not renew that lease. The PC also checks a conservative configured clearance/stop reserve before renewing. Actual firmware must implement its own limits and expiry independently of the GUI.

### Simulate the connection loss fault

Enable **Connection loss fault (100 ms)** in **Simulation**, then use **Pause link** or **Simulate ESP32 power loss**. The model starts controlled deceleration and applies its brake-hold sequence when the interruption reaches 100 ms. Restoring the link or power leaves the fault latched. Wait for the model to stop and click **FAULT_RESET** before sending a fresh movement request.

The power-loss test models an independent stop path. **Wireless dashboard** offers a separate 100 ms timing check on the isolated brake signals. A powered brake sequence needs a controlled stop and verified standstill from the drive. [Isolated wireless test](radio_bench/README.md#9-check-the-brake-signals-over-nrf24)

## 4. Try a fault and a link interruption

**Demo drive fault:** click `Inject demo fault`. A controller-side simulated fault latches and motion stops according to the model. Wait for stopping, click `Clear demo fault source`, then `FAULT_RESET`. A fresh MOVE is required afterwards.

**Demo link loss:** while moving, enable `Pause link`. The simulated controller continues advancing independently and its local timeout/lease initiates stopping. The dashboard identifies stale telemetry and cancels queued stages. Untick the checkbox, wait for fresh telemetry and use FAULT_RESET. Old movement does not restart.

These controls affect the simulator only. They are disabled for USB serial mode.

## 5. What to edit and where

Close and restart the app after editing `dashboard_config.json`. **All supplied dimensions, masses, motion limits, timeouts and obstacle settings are examples, not group-validated ratings.**

| Setting | Meaning |
|---|---|
| `s_limits_m` | Permitted trolley-centre positions in metres along the rail, after actual travel/stopping margins |
| `h_limits_m` | Permitted payload-centre height above the floor, in metres |
| `rail_height_m` | Suspension-point height above the floor; hanging length is approximated by rail height minus payload-centre height |
| `home_s_m`, `home_h_m` | Demo home positions; actual hardware homing must be implemented and verified on the controller |
| `max_speed_mps`, `acceleration_mps2` | Per-axis reference limits |
| `jog_speed_mps` | Per-axis manual preset speeds |
| `obstacles_sh_m` | Rows `[sMin,sMax,hMin,hMax]` for mapped exclusion geometry |
| Payload dimensions / clearance / position uncertainty / assumed sway | Margins used to expand obstacle regions |
| `design_damping_ratio` | Assumed ZVD damping; 0.02 is an example |
| `active_interval_s`, `link_timeout_s` | PC refresh and required local link-loss detection settings |
| `jog_renew_s`, `jog_lease_s` | Independent held-button request renewal/expiry |
| `required_measurements` | Validity channels required before a new PC motion request |
| `hardware_motion_enabled`, `hardware_map_verified` | Both default false; USB can monitor/STOP without enabling new motion |

To change the layout, edit `reii_dashboard.py`. PC validation/planning/state logic is in `dashboard_core.py`. Simulation and USB adapters are in `dashboard_transports.py`.

## 6. Course and anti-sway model limits

The course view uses **distance measured along the rail versus height**. For the real course, measure along the bends and project known obstacles onto conservative blocked `[sMin,sMax,hMin,hMax]` intervals. Verify the swept clearance of the payload, hook, rope and attachments through the bends. The supplied map and sway margin are simulation inputs. Route validation covers known mapped obstacles.

ZVD is applied to lateral stages at a fixed hanging length; vertical stages use an ordinary ramped reference. The simulator's point-pendulum motion is illustrative and assumes ideal trolley tracking. It omits validated drive dynamics, actual brake timing, gear effects and real sensor errors. Load/current readings in Simulation are synthetic. Hardware sway is not claimed to be measured: the trend is labelled unavailable in USB mode.

The **Brake request** field shows the requested state. Verifying physical engagement requires independent evidence.

## 7. Check hoist PWM from the dashboard

Use the PWM-capable STM32 and ESP32 bench firmware and disconnect the drive, motors and powered brake. Choose **PWM bench**, select the STM32's CP210x port (COM5 on the verified bench) and click **Connect**. The app reads the STM32 configuration and checks for a matching radio PONG. The ESP32 can run without its PC console for this test.

Arm the scope, confirm the disconnected outputs in the dashboard and click **Run 20-pulse test**. The defaults are 50% duty on U, V and W. Each can be set to a whole percentage from 10 to 90. The button sends one request for a 20-pulse, 10 kHz burst. The ESP32 returns its pad measurements so the app can report the carrier, duty, pulse-count/period checks and return-to-low checks. **Export CSV** saves the carrier, requested and measured duty, check masks, radio outcome and timings. The scope verifies the physical waveform. [Detailed bench procedure](radio_bench/README.md#6-send-and-verify-pwm-commands-over-the-radio)

The pin allocation and shared supplies show the current bench wiring, the encoder and HX711 connections, and the proposed brake outputs. Group 8 report §§2.4 and 4.4 define the dashboard functionality and message flow.

| Function | Schematic assignment |
|---|---|
| Hoist PWM bench | U at J7 IO1 / GPIO38, V at J7 IO2 / GPIO39, W at J7 IO3 / GPIO40. Probe against the shared logic ground at J4 lower GND. |
| Lateral PWM and feedback | Motor 1 RPWM / LPWM at GPIO41 / GPIO1. Motor 2 RPWM / LPWM at GPIO42 / GPIO44. Lateral encoder A / B at GPIO4 / GPIO21. |
| Hoist and load feedback | Hoist encoder green A to J7 IOA / GPIO18 and white B to J7 IOB / GPIO10. Verify the hoist encoder's 5 V rating and A/B levels before final wiring. HX711 uses J4 3V, clock from J7 TXD / GPIO43 and DOUT to the J3 pad connected to U4 GPA4 (pin 25). Display these channels as unavailable when the hardware is absent. |
| Bench power and ground | USB-C powers the ESP32. Buck OUT+ supplies both encoders and both BTS7960 logic VCC pins. Buck OUT- joins the shared logic ground bus, which connects to J4 lower GND on wire 39. Leave J4 5V open. See page 4 of the pin map. |
| Current and brake | J6 AN0 is the ADS1220 analog test input. Amps require a calibrated current-sense chain. Verify the J3 magnet request pad to U4 GPA5 (pin 26) and the timed latch request pad to U4 GPA2 (pin 23). Powered control requires firmware support, an independent motor cutoff and a verified brake interlock. |

## 8. Connect the crane protocol after firmware integration

**USB serial** needs controller firmware and an STM32 bridge implementing [REII-DASH-1](PROTOCOL.md), including an agreed on-air encoding. The dashboard labels the connection LIVE after a matching ESP32 handshake and a fresh sample. Keep both motion flags off while checking handshake and telemetry. Powered tests depend on a measured course and calibrated motion limits, a verified stopping/holding response and the actual drive and brake interfaces.

Timed PWM, position tracking, the link watchdog, drive/brake protection and stopping/holding run locally on the ESP32. Under the group's reduced scope the payload attaches mechanically. The dashboard provides trolley and hoist controls.

## 9. Check lateral PWM and enable from the dashboard

Unplug the IBT-2 signal leads and keep motor power off for the scope checks. Use the ESP32's native USB port with the new `build-sensors` firmware. Close the ESP-IDF monitor with **Ctrl+]** before connecting. [Flash instructions](radio_bench/README.md#load-the-combined-bench-build)

1. Open **START_DASHBOARD.bat**. Select **USB lateral PWM bench**, choose **COM9** (the previously verified ESP32 port) and click **Connect**.
2. Clip the probe ground to **J4 lower GND** and probe the selected J7 pin. Tick the disconnected-drivers checkbox. Use **Run selected** for one pin or **Run all four** to check each output in sequence. Set **Scope duty (%)** from 10 to 90.
3. The dashboard checks that outputs block while disabled, starts the selected 10 kHz burst and disables it after about two seconds. It verifies all four pins are low and a fresh start request is blocked. **Disable [Esc]** interrupts a run.
4. Use **Export CSV** to save the result for each attempted output. The table and CSV record the ESP32's reported PWM settings, disable readback and command checks. Measure the waveform at the pin with the scope.

After confirming continuity from the J3 enable pad to **U4 GPA3 (pin 24)** with power removed, tick the disconnected-drivers box and click **Confirm GPA3 (U4 pin 24)**. On a scope run verify the enable readback and the downstream hardware STOP. [Enable wiring and manual checks](radio_bench/README.md#check-the-four-lateral-pwm-outputs-and-enable)

For a powered test, secure and unload the connected motors and use a current-limited supply and verified physical STOP. Select **Motor 1 RPWM** for forward or **Motor 1 LPWM** for reverse. Both directions use the shared GPA3 enable. Confirm the powered setup and click **Pulse lateral drive**. The default is 20% for 200 ms. The firmware caps the short pulse at 500 ms and 50% duty. The result shows GPA3 and PWM idle readback and the lateral encoder change during the pulse. [Powered motor bench steps](radio_bench/README.md#check-a-powered-motor-on-the-bench)

## 10. Check the load cell and encoders

Choose **Sensor bench** on the ESP32 USB port. Zero each encoder independently and turn each shaft by hand in both directions. Check the signed count, A/B levels and return to zero. Enter measured counts per revolution to display RPM.

The **Hoist pulley** section starts at 50 mm. Enter measured Hoist counts/rev and use one full pulley turn to confirm how the 107:20 ratio is oriented. Select it in **Encoder : pulley turns**, then zero the hoist at the bench reference to display nominal rope travel and record it in the CSV. [Hoist geometry check](radio_bench/README.md#convert-hoist-counts-to-nominal-rope-travel)

For wireless calibration, choose **Wireless load cell bench → COM5 → Connect**. With the board unpowered, check the HX711 DOUT connection to **U4 GPA4 (pin 25)**. Use **Start HX711**, **Tare empty**, then **Add known mass** at several settled loads. Each capture displays the reference mass and mean raw counts. Use **Check known mass** with a separate mass and **Save calibration** to retain the factor for this assembly. The CSV records the mean raw counts, count spread, calibrated mass and check error. [Wiring and full sensor procedure](radio_bench/README.md#10-check-both-encoders-and-the-load-cell)

### Use the wireless dashboard

1. Select **Wireless dashboard → COM5 → Connect**. Click **Zero hoist** at the hoist reference point. **Hoist travel from zero** uses 46,736.65 counts/m. **Payload height** requires a separate floor reference.
2. Click **Zero lateral** at the starting mark. The main cards use **0.486947 mm/count** for signed lateral travel and velocity. This estimate uses a 60 mm wheel, 360 counts per wheel turn and a 7% travel allowance. A saved measurement from **Lateral encoder bench** takes precedence. [Measure lateral travel](radio_bench/README.md#measure-lateral-travel-and-speed)
3. Tick the DOUT verification checkbox, then click **Start HX711** and **Tare empty** to use the saved counts-per-kilogram factor. Use **Wireless load cell bench** to capture and check reference masses. Tare, calibration and check each collect twelve valid conversions. [Load calibration procedure](radio_bench/README.md#calibrate-and-save-the-hx711-factor)
4. For a scope test with brake and drive power isolated and their signal leads unplugged, confirm isolation and select **100 ms radio-loss test**. **Deactivate brake (test)** starts the isolated signal test with the matching ESP32 build. **Activate brake (test)** clears the release signals. Sensor polling pauses during the test. [Brake signal procedure](radio_bench/README.md#9-check-the-brake-signals-over-nrf24)

### Wireless lateral movement

The main dashboard supports version 2 (`build-wireless-lateral-motion`, 350 ms watchdog) and version 3 (`build-wireless-lateral-100ms`, 100 ms bench candidate). The STM32 forwards the existing `M` command frames. Verify the drive direction, encoder direction, local stop and stopping clearance before powered travel. The wheel factor is an estimate until measured on the rail.

1. Click **Zero lateral** at the reference position, then click **Enable transmission-loss protection**. The dashboard checks the ESP32 motion firmware and the controller confirms idle outputs before arming the lateral controls. The dashboard shows the watchdog time for the detected firmware. **Disable lateral** disarms the controls.
2. **MOVE** accepts a target in metres from that zero and a trolley speed. **HOME** returns to zero. With **Distance step** selected, Left and Right move by the requested step from the current position. Each command can travel up to 4 m by the encoder from where it starts.
3. In **Jog**, hold Right for forward or Left for reverse. Releasing the button or key, or leaving the window during jog, requests a stop. **STOP** or **Esc** stops a move or jog. The ESP32 clears PWM and GPA3 on completion, count faults or a link timeout. Version 3 disarms the motion session after the watchdog expires and requires a fresh arm.

**Enable vertical (demo)** remains a display control. Hoist movement requires a hoist drive interface. The load and hoist readings pause while the lateral controller owns the radio session. [Lateral motion protocol](radio_bench/README.md#wireless-lateral-motion-commands)

## 11. Logs and testing

The crane CSV includes PC timestamps, local monotonic receipt/send times, telemetry with validity flags, commands, controller status replies and events. It retains the most recent 100,000 rows in memory. Export before closing.

Run:

```powershell
..\tools\python\python.exe -B .\dashboard_tests.py
```

The individual REII327 report records the PC, simulator and radio bench verification results.
