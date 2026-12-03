# REII327 Wireless Link Bench Test

This test sends numbered 16-byte PINGs from the STM32F411 to the ESP32-S3. The ESP32 replies with a matching PONG. The PC records each result, including the hardware ACK, retry count, round-trip time and any missing reply. Use it for the radio bring-up and link-quality parts of H01 and H02.

**Test path** · PC → CP210x USB–UART → STM32F411 → nRF24L01+ ⇄ nRF24L01+ → ESP32-S3. The PONG returns through the same path. Record the PC connection as USB–UART. The final native STM32 USB check and dashboard command tests have their own procedures.

## 1. Check the wiring

Disconnect the drive, motors and powered brake from the controller for this test. Use the existing ESP32 radio wiring and verify the STM32 connections against the teaching-board labels. Power down before fitting or moving any wire. Fit both antennas before powering the radios.

| Radio | STM32 teaching board | University ESP32-S3 board |
|---|---|---|
| VCC | Verified local regulated 3.3 V | Existing J1 3.3VP |
| GND | Local GND | Existing J1 GND |
| CE | PC6, PORT-1 position 6. Remove the switch/LED shunts on that signal. | Existing J3 CE lead, confirmed as U4 GPA7 by continuity |
| CSN | PB12, PORT-0 position 3, GPIO output | J1 xCS, GPIO17 |
| SCK | PB13, PORT-0 position 0 | J1 CLK, GPIO12 |
| MISO | PB14, PORT-0 position 1 | J1 MISO, GPIO13 |
| MOSI | PB15, PORT-0 position 2 | J1 MOSI, GPIO11 |
| IRQ | Unconnected | Unconnected |

- Verify 3.3 V at each radio relative to its own board GND. Probe the rail during transmissions if there are resets or erratic loss. Use a supply suitable for the exact module, especially a PA/LNA board.
- Connect the STM32 radio's SPI leads to the MCU side of the header marked `PORT-0`, at positions 0 through 3. Keep those four positions isolated from the adjacent `PERIPHERAL` row.
- The existing ESP32 CE lead was continuity-tested to U4 GPA7 (MCP23017 pin 28). [board_config.h](esp32s3/main/board_config.h) sets `REII_RF_CE_GPA` to `7` and the expander's 7-bit address to `0x20`. If using a different board, verify its CE connection with power off and check the address jumpers. [MCP23017 data sheet](https://www.microchip.com/en-us/product/MCP23017)
- For the STM32 PC link, fit one shunt across position 4 and one across position 5 of the `PORT-0 / PERIPHERAL` header. Position 4 connects PA9/TXD to CP210x RX, and position 5 connects PA10/RXD to CP210x TX. Remove competing peripheral shunts on the SPI positions. Check the USB–UART port in Windows Device Manager.

## 2. Build and flash the ESP32 responder

Run relative paths from the repository root and use the COM ports assigned on your PC.

Use the ESP-IDF v6.0 environment for ESP32-S3 from the starter guide. The responder is a separate ESP-IDF project. It drives GPIO47 to enable 3.3VP, resets and configures the expander through GPIO5 and I²C on GPIO8/9, and deselects the other shared SPI devices. It starts receiving after the radio register readbacks pass.

1. Use the pin assignments in [board_config.h](esp32s3/main/board_config.h), including GPA7 for CE.
2. In an **ESP-IDF terminal**, change to the responder directory. Windows assigned `COM9` to the ESP32's native USB Serial/JTAG port on this bench. Use the currently assigned port if it changes. Run `set-target` only when setting up a fresh build.

To open the installed ESP-IDF 6.0.3 terminal from Command Prompt on this PC, run this line first. The script policy applies to that PowerShell session.

~~~cmd
powershell.exe -NoLogo -NoProfile -ExecutionPolicy RemoteSigned -NoExit -File "C:\Espressif\tools\Microsoft.v6.0.3.PowerShell_profile.ps1"
~~~

~~~powershell
Set-Location '.\dashboard\radio_bench\esp32s3'
idf.py set-target esp32s3
idf.py -p COM9 flash monitor
~~~

3. Check for `RF_READY` and verify the printed channel, rate, power and retry settings. The project defaults route the console to the ESP32's native USB Serial/JTAG port. If you switch to an external UART adapter, select the UART console in `idf.py menuconfig` before rebuilding. [ESP32-S3 console setup](https://docs.espressif.com/projects/esp-idf/en/v6.0/esp32s3/api-guides/usb-serial-jtag-console.html)
4. Leave this monitor open to see `RF_RX` for every valid PING. To record the ESP32 side, press **Ctrl+T**, then **Ctrl+L** to toggle logging, before starting the PC run. **Ctrl+]** exits the monitor. [IDF Monitor controls](https://docs.espressif.com/projects/esp-idf/en/v6.0/esp32s3/api-guides/tools/idf-monitor.html)

## 3. Build and flash the STM32 sender

The built sender is [reii_rf_sender.elf](stm32f411/build/reii_rf_sender.elf) for the teaching board's **STM32F411RET6**. Programming it replaces the current STM32 application. Save any firmware you need to restore.

1. With the board unpowered, fit the CP210x shunts across positions 4 and 5 as described above. Connect the CP210x USB port, close any terminal or programmer using COM5, and leave the ESP32 monitor on COM9 open.
2. On the NWU STM32F411 shield, hold **BOOT0 (SW2)** and **BOOT1 (SW3)** together. Press and release **RESET (SW1)** while holding both, then release both BOOT buttons. On this shield SW2 drives BOOT0 high and SW3 pulls BOOT1 low through R15. These levels select the STM32 ROM bootloader at reset. [STM32F411 boot configuration](https://www.st.com/resource/en/reference_manual/dm00119316.pdf)
3. Run the following in a second Windows Command Prompt. Wait for the download and verification to succeed. [STM32CubeProgrammer CLI](https://dev.st.com/stm32cube-docs/prog/2.23.0/en/docs/markup/CubeProg_Command_Lines.html)

~~~cmd
"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe" ^
  -c port=COM5 br=115200 -w ".\dashboard\radio_bench\stm32f411\build\reii_rf_sender.elf" -v
~~~

4. With both BOOT buttons released, press and release RESET again to run the sender. The sender waits for commands from the PC test script.

To rebuild after source changes, run this from `Codex_Workspace` in Command Prompt. The script uses the installed STM32CubeIDE Arm compiler and STM32CubeF4 HAL, startup code and linker script.

~~~cmd
powershell.exe -NoLogo -NoProfile -ExecutionPolicy RemoteSigned -File .\dashboard\radio_bench\stm32f411\build.ps1
~~~

### Configure a CubeMX project

These settings integrate the sender into a separate STM32CubeF4 HAL project built with STM32CubeIDE. Select the MCU that matches the chip marking on your board. PC6 and PB12 are also configured in the standalone build's [main.c](stm32f411/main.c). [STM32CubeMX](https://www.st.com/en/development-tools/stm32cubemx.html) · [STM32F411RE device information](https://www.st.com/en/microcontrollers-microprocessors/stm32f411re.html)

| Cube configuration | Setting |
|---|---|
| Clock | HSI at 16 MHz is sufficient. Keep the HAL millisecond tick enabled. |
| GPIO | PC6 output push-pull initially LOW. PB12 output push-pull initially HIGH. |
| SPI2 | Full-duplex master, PB13 SCK, PB14 MISO and PB15 MOSI on AF5. Software NSS, Motorola format, 8 bits, MSB first, CPOL low, first-edge sampling, CRC off. With 16 MHz PCLK1, prescaler 64 gives the 250 kHz SPI clock used for this bench. |
| USART1 | Asynchronous PA9 TX and PA10 RX, 115200 baud, 8 data bits, no parity, one stop bit and no hardware flow control. |
| Debug | Serial Wire if using a SWD programmer. |

Copy the files below into the generated project.

| From this package | Destination |
|---|---|
| `common/reii_rf.h` and `stm32f411/reii_rf_stm32.h` | `Core/Inc/` |
| `common/reii_rf.c` and `stm32f411/reii_rf_stm32.c` | `Core/Src/` |

In the generated `main.c`, add the header in the `USER CODE BEGIN Includes` block.

~~~c
#include "reii_rf_stm32.h"
~~~

Add the call in `USER CODE BEGIN 2`, after `MX_GPIO_Init()`, `MX_SPI2_Init()` and `MX_USART1_UART_Init()`. The call handles UART requests for the duration of the test.

~~~c
reii_rf_stm32_run(&hspi2, &huart1);
~~~

Build and use the resulting `.elf` in the flash command above.

## 4. Run a 30-packet check from Windows

Open PowerShell in the repository root. This PC's ESP-IDF Python already has `pyserial`. If you use another Python, install the dependency listed in `dashboard/requirements-hardware.txt`. Windows assigned `COM5` to the STM32's CP210x bridge on this bench.

~~~powershell
& $py -m serial.tools.list_ports -v
$stamp = Get-Date -Format 'yyyy-MM-dd_HHmmss'
py -3 -B .\dashboard\radio_bench\run_rf_test.py --port COM5 --count 30 --label '1 m line of sight' --out ".\evidence\${stamp}_rf_1m.csv"
~~~

Start at about 1 m with both modules and antennas similarly oriented. Look for validated echoes in the PC output and corresponding `RF_RX` lines with the same run ID and sequence on the ESP32. For a controlled link-loss check, switch off the entire ESP32 board and run ten probes to a new CSV. Expect `max_rt` and `no_echo`. Restore power, confirm `RF_READY`, then repeat the short run to demonstrate recovery.

## 5. Collect the link measurements

1. Keep the same build and antenna configuration while changing distance or orientation. Use the actual near, middle and far positions on the course. To compare with the checkpoint, add the earlier 1, 2, 4, 8, 12 and 16 m distances where practical.
2. For quantitative loss measurements run five bursts of 1,000 probes per selected condition. Change `--count 30` to `--count 1000`. Give each burst its own CSV and record the position, obstructions, antenna orientation, supply reading and radio model with it.
3. Both builds use [the shared settings](common/reii_rf.h). Start with channel 80, 250 kbps, radio power code 0 and three automatic retries with 1 ms retry delay. Power code 0 is the lowest setting of the nRF24L01+ chip. An external PA changes module output. To compare retries, set `REII_RF_ARC` to `0`, rebuild and reflash both boards, and repeat the same positions. Auto-ACK remains enabled, with one transmission attempt per packet. To compare rates, set `REII_RF_KBPS` to `2000` in both builds and keep the other conditions fixed. [nRF24L01+ product specification](https://devzone.nordicsemi.com/cfs-file/__key/communityserver-discussions-components-files/4/nRF24L01P_5F00_PS_5F00_v1.0.pdf)
4. Record the agreed limit for each test condition. Use about 30 successful timing trials per selected condition for a latency distribution, alongside the full sample count and all missing probes.

| Output | Interpretation |
|---|---|
| `echo` | A PONG matched the run, sequence and expected data. This demonstrates application delivery in both directions. |
| `no_echo` | The ground station received no valid matching PONG by the 120 ms probe deadline. |
| `ack` or `max_rt` | Hardware PING ACK received or retry budget exhausted. An ESP32 PING may still have arrived when its ACK was lost. Compare against its console if direction matters. |
| `ping_retries` | Retransmissions reported by the STM32 radio for that PING. Each ESP32 `RF_RX` line includes the PONG transmit status and retry count. |
| `radio_elapsed_ms` | STM32 time from starting the probe until a valid PONG or the recorded outcome. Echo timing includes a 20 ms responder turnaround guard plus radio attempts and software overhead. |
| `pc_elapsed_ms` | PC elapsed time, including USB–UART transfer. The summary reports latency percentiles for valid echoes. |
| `radio_error` or `serial_error` | A local test failure. The logger stops and preserves the completed rows. Link loss is calculated from evaluated `echo` and `no_echo` probes. |

Calculate round-trip probe loss as `100 × no_echo / (echo + no_echo)`. Keep the raw CSV and report count, median, 95th percentile, maximum, retries and loss for each condition. To estimate **forward application delivery**, count unique `RF_RX` sequence IDs for the matching run in the ESP32 capture and divide by unique sent probes. Check the capture on the near bench run first, and keep any duplicate receiver lines in the evidence. A timing or delivery claim should identify this diagnostic PING/PONG and its settings.

Use the two files from the same run to count the matching ESP32 receipts. Replace both example paths.

~~~powershell
$groundCsv = '.\evidence\rf_run.csv'
$espLog = '.\evidence\esp_monitor.txt'
$rows = @(Import-Csv $groundCsv | Where-Object { $_.outcome -in 'echo','no_echo' })
if ($rows.Count -eq 0) { throw 'No evaluated probes in this file' }
$run = $rows[0].run_id
$sent = $rows.seq
$seen = @(Select-String -LiteralPath $espLog -Pattern "RF_RX,$run,(\d+)," |
    ForEach-Object { $_.Matches[0].Groups[1].Value } |
    Where-Object { $_ -in $sent } | Sort-Object -Unique)
"{0}/{1} PINGs recorded at the ESP32" -f $seen.Count, $rows.Count
~~~

## 6. Send and verify PWM commands over the radio

Disconnect the motor drive and brake connections from the ESP32 before this test. Flash the PWM-capable sender and responder using sections 2 and 3, then start both boards in normal mode. If COM9 shows `waiting for download`, tap the ESP32's EN/RESET button with its BOOT button released. [Espressif USB download-mode troubleshooting](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/troubleshooting.html)

| PWM output | J7 label | ESP32-S3 pin |
|---|---|---|
| U | IO1 | GPIO38 |
| V | IO2 | GPIO39 |
| W | IO3 | GPIO40 |

Open a separate Windows Command Prompt for the PC test.

~~~cmd
py -3 -B .\dashboard\radio_bench\run_pwm_test.py --port COM5
~~~

The PC sends two sets of duty percentages, **25/50/75** and **75/25/50**, through the STM32 and nRF24 link. For each request, the ESP32's RMT peripheral generates 20 pulses at 10 kHz on each of the three pins and measures the timing through the GPIO input buffers. Each output ends low after its 20th pulse. The ESP32 checks the idle levels and sends the measurements back over the radio. You can supply your own profile with `--duty 20 40 60`. Repeat `--duty` for each profile. Each duty must be between 10% and 90%.

A short profile passes when a matching 10 kHz wireless reply arrives, each output produces 20 pulses with periods within 95–105 µs, each duty is within 3 percentage points of its target, and all three pins return low. A `0b111` period or idle mask means all three outputs passed that check. The script saves a CSV in `evidence/`. The ESP32 monitor prints the averaged periods and pulse counts in `PWM_CHECK` lines with the matching run and sequence. [ESP32-S3 RMT](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/rmt.html)

For a scope capture, connect the probe ground to verified J4 lower GND and the tip to the chosen J7 output. Set 500 µs/div and arm a single rising-edge trigger at about 1.6 V before running a profile. Expect 20 consecutive pulses across roughly 2 ms. Set 20 µs/div before arming for a new capture to see the pulse shape. At 10% duty, each period is 10 µs high and 90 µs low. At 50%, expect 50 µs high and 50 µs low. If the script reports `no_echo`, check the ESP32's `RF_READY` line and run ordinary PINGs before troubleshooting the scope trigger.

For a 30-second live scope test, close the COM9 monitor and set the scope to Run at 500 µs/div. With the drive and brake disconnected, run this command from the same folder.

~~~cmd
py -3 -B .\dashboard\radio_bench\run_pwm_test.py --port COM5 --esp-port COM9 --stream-30s
~~~

The script arms the ESP32 over COM9 and sends the PWM request over the radio. The ESP32 generates 30,000 cycles at 1 kHz and 50% duty, then returns the pins low. The script checks the measured pulse count and elapsed time on COM9 and retrieves the final duty and idle measurements over the radio. The pad log reports the time from the first rising edge to the final falling edge, about 29.9995 seconds for this profile.

## 7. Test the lateral encoder and PWM from ESP32 USB

Use the ESP32's native USB port on the laptop. Unplug the IBT-2 signal connectors and leave motor and brake power isolated for the scope test. The same build supports the two encoders and the HX711. [Sensor procedure](#10-check-both-encoders-and-the-load-cell)

### Load the combined bench build

Close the dashboard connection and any COM9 monitor. For the already-flashed bench board, load the combined image from ESP-IDF PowerShell. Use the ESP32 port Windows currently lists.

```powershell
Set-Location '.\dashboard\radio_bench\esp32s3'
idf.py -B build-sensors -p COM9 app-flash
```

For a dashboard test, leave the monitor closed and select **USB lateral PWM bench** on COM9. [Dashboard controls and CSV export](../REII_Dashboard_README.md#9-check-lateral-pwm-and-enable-from-the-dashboard)

For console checks, run `idf.py -B build-sensors -p COM9 monitor` and look for `LAT_READY`. Paste one command per line. Use **Ctrl+]** to release COM9 for the dashboard. The sensor and lateral checks run over native USB independently of the radio.

### Count the lateral encoder by hand

For the confirmed CN3806-AB-600N open-collector encoder, use the verified regulated 5 V supply and common logic ground. Connect A to **J7 IOC (GPIO4)** and B to **J7 IOD (GPIO21)**. The updated bench firmware enables the ESP32's weak internal pull-ups on both inputs for slow hand turning. You can try the hand-turn check with the existing A/B wires. [ESP32-S3 pulse counter input configuration](https://docs.espressif.com/projects/esp-idf/en/v6.0.3/esp32s3/api-reference/peripherals/pcnt.html)

1. Mark the shaft position. With the shaft still, enter `ENC ZERO`. Expect `ENC,count=0` and the current A/B levels.
2. Turn one full revolution and enter `ENC`. Record the signed count. The ESP32 counts both edges on both phases. Repeat and use the observed counts per revolution. [ESP32-S3 pulse counter](https://docs.espressif.com/projects/esp-idf/en/v6.0.3/esp32s3/api-reference/peripherals/pcnt.html)
3. Turn one full revolution back to the mark and enter `ENC` again. The count should return near zero and hold steady at rest. Save the console output.

The final wiring plan uses one external **4.7 kΩ pull-up to verified 3.3 V** per signal. If you need to fit them to an already-soldered harness, use accessible points on the two signal wires, ideally near the ESP32 input connector. Check A/B voltage levels and count accuracy with the final cable at the intended shaft speed.

### Check the four lateral PWM outputs and enable

Use the **J3 pad with continuity to U4 GPA3 (pin 24)** for the lateral enable probe and **J4 lower GND** for the logic reference. On the board with reversed J3 labels, this is the pad printed **PA4**. Check continuity with power removed. Keep motor power off and the driver signal leads disconnected. Click **Confirm GPA3 (U4 pin 24)** in the dashboard or send `LAT MAP 3` at the console. The firmware configures GPA3 and checks that it reads LOW. At reset, the bench reports `enable=unmapped` until the mapping is restored.

Each scope command produces 10 kHz on one pin for up to four seconds. The default is 50% duty. Set **Scope duty (%)** in the dashboard or append a value from 10 to 90, for example `LAT 1 R 25`. R and L refer to the inputs on the driver.

| USB command | ESP32 pin | Driver input |
| --- | --- | --- |
| `LAT 1 R` | J7 IO4 / GPIO41 | Motor 1 RPWM |
| `LAT 1 L` | J7 IO6 / GPIO1 | Motor 1 LPWM |
| `LAT 2 R` | J7 IO5 / GPIO42 | Motor 2 RPWM |
| `LAT 2 L` | J7 RXD / GPIO44 | Motor 2 LPWM |

1. On startup, try a start command. Expect `LAT_BLOCKED,disabled`. With PA3 configured, check that PA3 is near 0 V.
2. Send `LAT ENABLE`. Expect all four PWM outputs to stay low. With PA3 configured, it should rise to about 3.3 V. Send one start command within ten seconds.
3. Expect 50 µs high and 50 µs low on the selected pin and 0 V on the other three. A DC meter that averages the waveform should show about 1.65 V during the burst. Use a scope to verify pulse timing and leave any external UART lead off RXD.
4. Send `LAT DISABLE` during the burst. The PWM signal should end early and PA3 should return to 0 V on the mapped build. Expect `LAT_DISABLED,levels=0/0/0/0,enable=0` or `enable=unmapped` in the software-only build. Repeat the start command while disabled and expect it to be blocked. Re-enable and confirm the pins remain low until you send a fresh start.
5. Repeat on each of the four PWM pins. Test the automatic timeout by letting a burst finish. Both the PWM outputs and mapped enable should return low. `LAT STOP` also clears PWM and enable. Save the console log and scope capture if available.

To check a fitted hardware STOP circuit, keep motor power disconnected. Measure **EN_BUS** downstream of the normally closed switch while PA3 is high. Opening the switch should pull EN_BUS low through its pull-down. PA3 is upstream and can stay high during this test.

### Check a powered motor on the bench

1. Finish the scope and EN_BUS checks with power isolated. Confirm the actual driver accepts the PWM and enable levels. Secure and unload the connected motors, isolate hoist and brake power, and use the motors' rated supply with current limiting and an independent hardware STOP. [BTS7960 input and inhibit behavior](https://www.infineon.com/assets/row/public/documents/10/57/infineon-bts7960-ds-en.pdf)
2. Select **Motor 1 RPWM** for forward or **Motor 1 LPWM** for reverse on **USB lateral PWM bench**. Confirm the powered setup, then click **Pulse lateral drive**. The default is 20% for 200 ms. The firmware accepts 10–50% and 100–500 ms for one pulse after each arm. **Disable** or **Esc** ends the request early. The controller also ends the burst locally at its deadline.
3. Observe the actual shaft direction and compare the reported lateral encoder count change if that encoder is mechanically coupled. Check PA3 and PWM return low. **Export CSV** records the reported settings, the cutoff result and the count change. Keep automatic trolley travel for the separate integration procedure.

## 8. Check the brake signals and upper switch from ESP32 USB

Remove USB and external power before moving or checking the wiring. Unplug both brake driver signal leads. Use continuity mode to check the three routes below and check for solder bridges between adjacent pads and to the supply rails. Leave brake and drive power disconnected and power the ESP32 by USB for the scope measurements. The U4 assignments are the expected ones from the current allocation. Pin allocation and shared supplies · [MCP23017 data sheet](https://ww1.microchip.com/downloads/aemDocuments/documents/APID/ProductDocuments/DataSheets/MCP23017-Data-Sheet-DS20001952.pdf)

| Signal | Probe point | Expected U4 pin | Expected level |
| --- | --- | --- | --- |
| Magnet release request | J3, second pad past CE, wire 14 | GPA5, pin 26 | High for the duration of the release test |
| Latch motor request | J3, fifth pad past CE, wire 42 | GPA2, pin 23 | High for 1.5 seconds at the start of release |
| Hoist upper switch | J4 PB2, wire 20 | GPB2, pin 3 | High when pressed, low when released |

Count the soldered CE pad as position zero and follow the J3 row in the direction of the four signal wires. If those wires fill positions 1 through 4, check the next pad for the latch signal. The top-side drawing labels the planned magnet pad PA5 and the latch pad PA2.

The active-high upper switch should give **J4 PB2** 0 V when released and **J4 3V** when pressed. For a break-before-make changeover switch, connect COM to PB2, NC to **J4 lower GND** (wire 39) and NO to J4 3V (wire 29). Use a **10 kΩ pull-down from PB2 to GND** if the switch opens the circuit when released or is unplugged for the simulated test. Use J4 lower GND for the scope reference. If continuity differs from the table, resolve the mapping before running a pulse.

Both brake requests initialize low. An allowed release starts both requests together. The ESP32 clears the latch after 1.5 seconds and holds the magnet high while the release test is active. A physical PB2 high, a simulated switch high, STOP or an unreadable PB2 ends the release. When both switch states return low, the firmware waits for a fresh arm and a deliberate release command.

Close any program using the ESP32's USB serial port. In the ESP-IDF PowerShell from section 2, use COM9 or the port currently assigned to the ESP32.

```powershell
Set-Location '.\dashboard\radio_bench\esp32s3'
idf.py -B build-wireless-brake-timeout -p COM9 flash monitor
```

1. At `BRK_READY`, enter `BRK STATUS`. Press the upper switch by hand and repeat the command, then release it and repeat again. Expect `upper=0`, `upper=1`, `upper=0` and both outputs low. Hold the switch and try `BRK ARM 5 2`. Expect `BRK_BLOCKED,home_inhibit`.
2. Place the probe on the **magnet pad** and arm a rising-edge trigger near 1.6 V at 50 ms/div. Enter `BRK ARM 5 2` once you have verified the GPA mapping. Both brake signals should be near 0 V after `BRK_ARMED`. Send `BRK MAGNET` within 10 seconds. Expect one nominal 250 ms pulse near 3.3 V on the magnet pad and the latch pad to stay low. `BRK_DONE,magnet=0,latch=0` reports the controller's final digital readback.
3. Move the probe to the **latch pad**, rearm the scope, enter `BRK ARM 5 2` again, then send `BRK LATCH`. Expect one nominal 250 ms pulse near 3.3 V on the latch pad and the magnet pad to stay low. Use a second scope channel to check the inactive output. With one channel, use Auto trigger and repeat the test with the probe on the inactive pad.
4. Enter `BRK HOME 1` to simulate the switch pressed. Expect `BRK_HOME,simulated=1,magnet=0,latch=0`. A fresh arm should be blocked. Enter `BRK HOME 0` to release the simulated switch and verify both outputs are still low. A physical press takes priority over a simulated release.
5. `BRK STOP` clears both requests and cancels the arm. Each pulse also cancels the arm automatically. Test an unarmed request with both switch states low and expect `BRK_BLOCKED,disarmed`. If you see `BRK_ERROR,outputs_low_unconfirmed`, remove power and check the expander and soldered pads. Exit the monitor with **Ctrl+]**.

For the dashboard, close the monitor with **Ctrl+]** and choose **Brake bench** on the ESP32 port. Connecting clears the requests and releases the simulated switch. With PB2 reading LOW, arm the scope, confirm the driver isolation checkbox and click **Deactivate brake (test)**. Expect both outputs high together, then the latch low at about 1.5 seconds while the magnet remains high. Confirm both return low with **Activate brake** or **Simulate upper switch**. **Release simulated switch** leaves them low. **Read PB2** reads the physical switch.

The dashboard prioritises `BRK KEEP` during the isolated release test. The ESP32 clears both signals after 100 ms without a fresh keepalive. At the console, `BRK ARM 5 2 1` is the explicit arming command for this test. Use `BRK ARM 5 2` for the individual 250 ms `BRK MAGNET` and `BRK LATCH` scope pulses.

The ESP32 pauses radio, hoist PWM and lateral bench work while the brake test is active. Powered brake testing requires a secured hoist, an independent hardware cutoff and verified interlocks, latch on-time and magnet duty rating.

## 9. Check the brake signals over nRF24

Use the existing nRF24 wiring. Keep the brake and drive power off and the driver signal leads unplugged. The STM32 stays on PC USB through the CP210x adapter. After flashing, power the ESP32 from its USB adapter or power bank.

Install the current ESP32 brake test image. Disconnect the dashboard and serial monitors first.

1. In the ESP-IDF PowerShell, change to the ESP32 project folder and run the following to update the previously flashed brake bench on COM9.

   ~~~powershell
   idf.py -B build-wireless-brake-timeout -p COM9 app-flash
   ~~~

2. Use the STM32 bridge that supports the existing wireless encoder, load and brake commands. [STM32 bench setup](#3-build-and-flash-the-stm32-sender)

3. Reopen the dashboard and select **Wireless brake bench**, the STM32 port (COM5 on this bench), and **Connect**. Connection should confirm both outputs LOW and show the physical PB2 level. Use **Read PB2** and confirm that the released switch reads LOW and a real press reads HIGH.
4. With the scope connected as in [section 8](#8-check-the-brake-signals-and-upper-switch-from-esp32-usb) and the board isolated, confirm the checkbox and click **Deactivate brake (test)**. Expect both requests HIGH initially. With continuing keepalives, the latch goes LOW after about 1.5 seconds. **Activate brake**, a simulated press or a physical PB2 press clears both requests.
5. In **Wireless dashboard**, confirm isolation and tick **100 ms radio-loss test** before starting the release. Leave the ESP32 powered during the scope check. Interrupt the STM32 link to end keepalives and check when both isolated signals return LOW. The firmware deadline is 100 ms from the last valid refresh. Scope verification on the physical link is still open.

If the wireless brake check gets no echo, use **PWM bench** on the STM32 port to look for **ESP32 PONG** first. A missing PONG means the radio link needs attention before testing the brake over it.

## 10. Check both encoders and the load cell

Use the [combined ESP32 bench build](#load-the-combined-bench-build). The ESP32 firmware includes the HX711 reader for **Sensor bench**. Keep actuator power isolated. The encoder bench continues to show A/B and counts while the HX711 is unavailable.

| Signal | Assigned connection |
|---|---|
| Lateral encoder | WHITE A to J7 IOC / GPIO4, GREEN B to J7 IOD / GPIO21 |
| Hoist encoder | GREEN A to J7 IOA / GPIO18, WHITE B to J7 IOB / GPIO10 |
| HX711 | VCC to J4 3V with a compatible breakout, GND to J4 lower GND, DOUT to the J3 pad connected to U4 GPA4 (pin 25), SCK to J7 TXD / GPIO43 |

Use the shared supply and bridge terminal wiring from the latest pin allocation and shared supplies. For each encoder, verify its supply and 3.3 V-compatible A/B waveforms before connecting the signal leads.

1. Open **Sensor bench** and connect to the ESP32 USB port. With the shaft stationary, click **Zero** for the selected encoder. Mark the shaft, turn it one revolution and record the signed count. Turn back to the mark and compare against zero. Repeat on both shafts in both directions. Enter the measured absolute counts per revolution in **Counts/rev** to display signed RPM. Check that counts hold at rest.
2. With power removed, confirm continuity from the HX711 DOUT pad at J3 to **U4 GPA4 (pin 25)**. Power the board, tick the DOUT verification checkbox and click **Start HX711**. The raw 24-bit reading and recent count span should respond when you apply a known load. The reader sends 25 short SCK pulses per conversion and reads GPA4 while SCK is low. [Avia HX711 timing, Figure 2](https://cdn.sparkfun.com/datasheets/Sensors/ForceFlex/hx711_english.pdf)
3. With the load cell securely mounted and unloaded, click **Tare empty**. Follow the calibration procedure below to check and save a factor for this assembly. [Calibrate and save the HX711 factor](#calibrate-and-save-the-hx711-factor)

### Calibrate and save the HX711 factor

1. With the HX711 started and the fixture unloaded, click **Tare empty**. Use known masses across the intended working range within the fixture and cell ratings. Allow each load to settle, enter the mass in kg and click **Add known mass**. Each capture averages twelve valid conversions.
2. The dashboard subtracts the unloaded tare from each mean reading and fits a signed counts-per-kg factor through zero. **Check known mass** compares a separate reference mass against the fitted conversion. Check zero again after unloading and verify the errors across the intended range before relying on the saved factor. [NIST instrument calibration](https://www.itl.nist.gov/div898/handbook/mpc/section3/mpc36.htm)
3. **Save calibration** becomes available after two distinct positive masses. It writes `counts_per_kg` and the calibration readings to `dashboard/hx711_calibration.json`. Use **Export CSV** to retain the raw samples and errors. The dashboard reloads the factor for the same assembly and uses a fresh unloaded tare after reconnecting.

For serial troubleshooting, `SENS INFO` checks the firmware, `SENS READ 1` returns a timestamped sample and `SENS ZERO L` or `SENS ZERO H` zeros one counter. `SENS LOAD 4` starts the HX711 after the continuity check. An unavailable counter appears as `-`. HX711 replies distinguish waiting, missing setup, saturation, stuck-low DOUT and I²C errors.

### Convert hoist counts to nominal rope travel

The supplied hoist measurements are a 50 mm pulley and a 107:20 ratio. The selector is **encoder turns : pulley turns**. Enter the measured Hoist **Counts/rev**, zero the hoist counter and turn the pulley one full revolution. Match the absolute count to the dashboard's estimated counts for each ratio before selecting it. At 1,440 measured counts per encoder turn, the two candidates give 7,704 or about 269 counts per pulley turn.

The dashboard divides the pulley circumference by counts per pulley turn and uses the signed count from zero. CSV records the diameter, selected ratio, counts per pulley turn, mm per count and nominal rope travel. Compare the result with independently measured rope travel before calibrating hook height. Use the effective diameter at the rope centreline if it differs from the supplied 50 mm.

## 11. Check the load cell over nRF24

Use the HX711 connections in [section 10](#10-check-both-encoders-and-the-load-cell). Keep brake and drive power isolated and the brake-driver signal leads unplugged during this bench test.

1. With the ESP32 board powered off, verify continuity from the HX711 DOUT pad at J3 to **U4 GPA4 (pin 25)**. Update both boards using the procedure in [section 9](#9-check-the-brake-signals-over-nrf24) with the firmware in `build-wireless-load` for each board. The ESP32 app-only update assumes the existing bench bootloader and partition table. After flashing, leave the STM32 on PC USB and power the ESP32 locally.
2. Reopen the dashboard. Select **Wireless load cell bench**, choose the STM32 port (COM5 on this bench) and click **Connect**. The dashboard checks that both boards support the load-cell commands.
3. Tick the DOUT verification checkbox and click **Start HX711**. Watch the signed raw counts while applying and removing a small known load on the secured fixture.
4. With the load cell empty, click **Tare empty**. Add and check known loads if you are establishing a new factor. [Calibrate and save the HX711 factor](#calibrate-and-save-the-hx711-factor)

**Wireless sample missed** marks a missing reply. The CSV records it as `no_reply` with blank count and mass. Tare, calibration and known-mass checks keep collecting through missed replies and wait up to six seconds for twelve valid conversions. A timeout reports the number of valid conversions and any missed replies. HX711 faults stop the capture with the specific error. Restarting the ESP32 or reconnecting the dashboard requires a fresh unloaded tare. A saved factor is reused for the same assembly.

## 12. Check the vertical encoder over nRF24

Keep the hoist unloaded and the drive and brake power isolated. The hoist encoder uses the J7 inputs in section 10 (green A to IOA / GPIO18 and white B to IOB / GPIO10). [Encoder wiring](#10-check-both-encoders-and-the-load-cell)

1. Use the current STM32 radio bridge and ESP32 `build-wireless-brake-timeout` application. Connect the STM32 through its CP210x USB adapter and power the ESP32 locally. [Flashing procedure](#9-check-the-brake-signals-over-nrf24)
2. Select **Vertical encoder bench** and the STM32 port (COM5 on this bench), then click **Connect**. Click **Zero** at the start position. Signed distance in metres is the count change divided by 46,736.65 counts/m, calibrated from ten 2.00 m trials. The sign follows encoder count direction.
3. After verifying the brake pads and isolating the brake and drive, tick the checkbox and click **Deactivate brake (test)**. Sensor polling pauses during the isolated timing check. **Activate brake** clears both release requests and confirms both read LOW. A PB2 press or loss of keepalive also ends the test.
4. **Export CSV** saves raw and zero-relative counts, A/B levels, distance in metres and the calibration used. Missed replies leave gaps. Reconnect and zero again after an ESP32 restart or a hoist counter reset over USB.

## 13. Check the lateral encoder over nRF24

Keep the drive and brake power isolated for the hand-turn check. The lateral encoder uses **J7 IOC / GPIO4** for A (white) and **J7 IOD / GPIO21** for B (green). [Supply, pull-ups and hand-turn procedure](#count-the-lateral-encoder-by-hand)

1. Use `build-wireless-encoder` on the STM32 bridge and `build-wireless-lateral-encoder` on the ESP32-S3. From the ESP32 project folder, use `idf.py -B build-wireless-lateral-encoder -p COM9 app-flash` for an ESP32 with the existing bench bootloader and partition table. This ESP32 build supports both encoder benches and the wireless load-cell bench. [Flashing procedure](#9-check-the-brake-signals-over-nrf24)
2. Open the dashboard and choose **Lateral encoder bench → COM5 → Connect**. Check the A/B levels. Mark the shaft, click **Zero** while it is stationary and turn it one full revolution by hand. Return it to the mark and check that the signed count comes back near zero.
3. Enter the absolute count measured per encoder revolution in **Counts/rev** to show estimated RPM. Use **Export CSV** for raw counts, counts relative to zero, A/B and RPM estimates. Missed replies leave gaps. **Zero** sets the reference in the dashboard. Reconnect and zero again after an ESP32 restart or a lateral counter reset over the ESP32 USB console.

### Measure lateral travel and speed

The built-in estimate is **0.486947 mm/count** from a 60 mm wheel, 360 counts per wheel turn and a 7% travel allowance. Use measured trials to refine it.

1. Mark two points a measured 1 or 2 m apart along the rail. With the drive isolated, keep the trolley still at the first mark and click **Zero**. Move it by hand to the second mark and let it settle. Enter the measured separation in **Reference travel (m)** and click **Add distance trial**.
2. Click **Zero** at the start of each new leg. Repeat in both directions to check repeatability. The first captured leg defines positive travel. The dashboard fits one counts-per-metre factor from the magnitudes of all recorded legs in the session.
3. Take a separate leg and click **Check distance** to record the measured distance and error against the reference. Click **Save lateral calibration** to share the factor and its trial records with **Wireless dashboard**. **Export CSV** includes the trial counts, distance measurements, signed speed and check errors.
4. The dashboard uses the active factor to convert signed count change and count rate to metres and metres per second. Speed uses the interval between consecutive wireless samples at the PC. After reconnecting, set **Zero** at the new start point before relying on travel.

### Wireless lateral motion commands

The ESP32 handles the `M` radio frames below. Each request carries the run ID and sequence used by the existing STM32 bridge.

| Operation | Request bytes after the operation | Purpose |
| --- | --- | --- |
| `10` | `0 0 0` | Read motion support and idle flags. |
| `11` | Per-move limit in counts as two little-endian bytes, then `0` for a positive encoder scale or `1` for negative | Arm the motion session and bind it to the run ID. |
| `12` | Distance in counts as two little-endian bytes, then speed in units of four counts/s | Request reverse travel from the current count. |
| `13` | Distance in counts as two little-endian bytes, then speed in units of four counts/s | Request forward travel from the current count. |
| `14` | `0 0 0` | Renew the move and read its position and status. |
| `7` | `0 0 0` | Stop and verify idle PWM and enable. |

Move and renewal replies carry the raw signed 24-bit encoder count. The dashboard converts each absolute target to a displacement and sends the 4 m count limit when arming. The ESP32 selects RPWM 1 for forward and LPWM 1 for reverse, increases duty toward the requested speed, and reduces speed near the target. Firmware caps motion duty at 50%. Missing counts, movement in the wrong direction and an exceeded per-move limit stop the output.

The existing version 2 image uses a 350 ms renewal deadline. Version 3 reports its 100 ms deadline in the last data byte of motion INFO. The dashboard targets a 40 ms interval between renewal sends on version 3, with one exchange in flight at a time. On expiry, version 3 clears PWM and GPA3, returns `REII_LAT_LINK_EXPIRED` if idle outputs are confirmed, and requires a new arm. Validate the received renewal gaps and actual output cutoff times on the isolated bench before using the candidate for powered travel.

## 14. Test lateral PWM and motor direction over nRF24

Install `build-wireless-lateral-pwm` on both boards. Use `idf.py -B build-wireless-lateral-pwm -p COM9 app-flash` for the ESP32 with the existing bench bootloader and partition table. Use the STM32 ELF from its `build-wireless-lateral-pwm` folder. Keep drive and brake power isolated and the driver signal leads unplugged during the update. [Flashing sequence](#9-check-the-brake-signals-over-nrf24)

1. Select **Wireless lateral PWM bench → COM5 → Connect**. With motor power off and the driver signal leads unplugged, select one output and click **Run selected** to generate a 500 ms scope pulse. Set the scope to capture the short burst. **Run all four** checks the outputs sequentially. Use the J7 pins and J4 lower GND in the lateral pin table. [PWM pin table and PA3 verification](#check-the-four-lateral-pwm-outputs-and-enable)
2. With power removed, verify continuity from the **J3 enable pad to U4 GPA3 (pin 24)**. This is the pad printed **PA4** on the board with reversed J3 labels. With the drivers isolated, click **Confirm GPA3 (U4 pin 24)**. Complete the scope and downstream EN_BUS STOP checks with motor power off. Verify that the actual driver accepts the logic levels and its STOP removes both enable inputs.
3. For movement, secure and unload the connected motors and isolate hoist and brake power. Use a current-limited supply and a verified physical STOP. Select **Motor 1 RPWM** for forward or **Motor 1 LPWM** for reverse, confirm the powered setup and click **Pulse lateral drive**. The default is 20% for 200 ms. Wait until the motors are stationary and the dashboard confirms low outputs before confirming and pulsing the opposite direction.
4. **Disable [Esc]** requests a wireless stop. Use the physical STOP for immediate isolation. Each pulse requires a fresh arm, and the ESP32 locally limits its duration to 500 ms. After a lost start reply the dashboard requests STOP and reports whether it verified the idle outputs.

For speed, measure **encoder counts/rev** over one hand-turned encoder revolution with motor power off. The dashboard shares this field with **Lateral encoder bench**. During a motor pulse the ESP32 records the signed count change and elapsed time, and the dashboard calculates average encoder RPM as 60 × count change ÷ (counts/rev × elapsed seconds). This sample window includes acceleration. With the encoder on the motor shaft, it gives motor RPM directly. With the encoder on a wheel or geared shaft, multiply encoder RPM by motor turns per encoder turn to estimate motor RPM. CSV records the input, settings, timed sample interval, count change, RPM and idle readback.

### Check the enable level on its own

Use the ESP32 app from `build-lateral-enable-hold` with the existing STM32 bridge. With motor power off and the driver signal leads disconnected, tick the isolation checkbox and click **Set enable HIGH**. Measure the verified GPA3 pad against **J4 lower GND**. The ESP32 holds GPA3 HIGH while the dashboard renews the request and keeps all four PWM outputs LOW. Click **Set enable LOW** or press **Esc** to end the hold. If the dashboard stops renewing the request, the ESP32 returns the isolated enable LOW after 10 seconds.

### Capture the 3-second PWM ramp

Install `build-wireless-lateral-ramp` on the ESP32 and use the same STM32 wireless lateral PWM bridge. With drive and brake power off and the driver signal leads unplugged, connect to **Wireless lateral PWM bench** on COM5. Pick one J7 output, set **Scope duty (%)** to the desired peak and clip the scope reference to J4 lower GND. The ESP32 holds PA3 low throughout the ramp when the enable is mapped.

Set a single rising-edge trigger near 1.5 V and use about 2 s/div with the trigger near the left of the screen. Tick the isolation checkbox and click **Run 3 s ramp**. The ESP32 sends 10 kHz PWM for 11 seconds. Duty reaches the selected peak at 3 s, holds until 8 s, and returns to zero at 11 s. Use enough scope memory to zoom in on the pulse widths. For a 50% peak, expect about 16.7 µs high at 1 s, 33.3 µs at 2 s, 50 µs from 3 to 8 s, then 33.3 µs at 9 s and 16.7 µs at 10 s. The period is 100 µs. **Disable [Esc]** requests an early stop.

## 15. Test the ESP32 FreeRTOS build

The `build-rtos-bench` ESP32 image uses three application tasks.

| Task | Priority | Responsibility |
| --- | --- | --- |
| `bench_control` | 5 | Owns brake and lateral output state, checks PB2 and the release timeout, and applies queued radio commands. |
| `bench_radio` | 3 | Receives and sends nRF24 frames and waits for radio turnaround. STOP requests go to control before the reply delay. |
| `bench_sensors` | 2 | Handles encoder and HX711 requests and returns their results to control. |

The tasks share a mutex around MCP23017 transactions and Port A latch updates. An HX711 acquisition can proceed without holding the mutex between I²C reads. The hoist PWM scope capture runs as an exclusive diagnostic.

For an ESP32 with the bench bootloader and partition table already installed, run `idf.py -B build-rtos-bench -p COM9 app-flash` from the ESP32 project folder, using the board's current USB port. Use the STM32 bench bridge on COM5. Keep the brake and drive power isolated and the driver signal leads unplugged.

Check the encoder and HX711 readings, then use the isolated brake release test. Measure from a PB2 edge to both release outputs LOW while encoder requests are arriving. Measure the release timeout after the last keepalive. Use these timing measurements to verify the task scheduling on the board.

## Troubleshooting

| Symptom | Check |
|---|---|
| No reply to `INFO` | Correct STM32 COM port, CP210x shunts, USART1 at 115200 8N1, boot mode, and the bench call in `main.c`. Close any serial terminal on that port. |
| `ERR,radio_init` | Check module seating and measure VCC to GND at the installed STM32-side module. CSN idles high. With power off and the module removed, check adjacent SPI contacts for solder bridges. The STM32 reports the failing startup transfer and the received bytes. The `ch` and `fifo` fields are hex register reads. The `hal_ch` and `gpio_ch` fields show the observed and expected values of a temporary channel write, in decimal. After a hardware SPI startup failure the STM32 retries startup on the same pins using software timing. The `SPIMODE` command reports which mode is active. |
| `RF_ERROR,radio_init` | Measure 3.3 V at the ESP32-side radio, then probe CSN, SCK, MOSI and MISO during reset. Verify an nRF24L01+ compatible module for 250 kbps. |
| `RF_ERROR,expander_init` | Check switched 3.3VP, PX_RESET, actual 7-bit address, and SDA/SCL pull-ups. Confirm the CE bit by continuity and observe the level at the module pin. |
| Mostly `max_rt` | Verify matching channel, rate, address and powered receiver. Scope CE, confirm both antennas, and repeat near 1 m. |
| ACKs with no echoes | Compare ESP32 `RF_RX` transmit status and scope CE during the reverse transmission. Check that the ground radio returns to receive mode and both builds use the same shared source. |

Source code · [Radio driver and frame format](common/reii_rf.c) · [STM32 sender](stm32f411/reii_rf_stm32.c) · [ESP32 responder](esp32s3/main/app_main.c) · [PC logger](run_rf_test.py)
