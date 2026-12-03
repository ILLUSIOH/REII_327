# REII327 crane dashboard

Source for the REII327 remote-control dashboard, anti-sway and obstacle-planning studies, and STM32F411 and ESP32-S3 bench firmware.

The **Wireless dashboard** is the main operator interface for the crane hardware.

## Start the dashboard on Windows

1. Install Python 3.10 or later with Tcl/Tk support.
2. Clone the repository or download and extract its ZIP file.
3. Double-click [dashboard/START_DASHBOARD.bat](dashboard/START_DASHBOARD.bat). It opens **Wireless dashboard** in a disconnected state.

From PowerShell in the repository root, you can also run the command below. Use `python` in place of `py -3` if Python is on your system path.

```powershell
py -3 .\dashboard\reii_dashboard.py --wireless
```

## Review in Simulation

1. Select **Simulation** in the **Connection** menu and click **Connect**. Simulation runs with Python and Tkinter on a PC without the crane hardware.
2. Wait for **SIMULATION | LIVE**. Leave **Both** selected, click **HOME**, and wait for both references to become valid.
3. Leave **Planned route** selected and click **MOVE**. The default move shows the planned route around the obstacle. Use **Commands**, **Events** and **Live trend** to inspect what happens.

[Dashboard operating guide](dashboard/REII_Dashboard_README.md)

## Wireless dashboard

For the STM32 and nRF24 bench link, select **Wireless dashboard**, choose the STM32 COM port and click **Connect**. The encoder, lateral PWM and brake bench modes support the separate demonstration checks.

The ESP32-S3 project builds the version 3 **100 ms lateral watchdog candidate**. The dashboard also supports the earlier version 2 firmware with its 350 ms watchdog. Physical timing and powered stopping for version 3 still require verification. [Wireless motion setup](dashboard/REII_Dashboard_README.md#wireless-lateral-movement)

## Find the source

| Area | Files |
| --- | --- |
| Dashboard and operator controls | [Application](dashboard/reii_dashboard.py), [state and route planning](dashboard/dashboard_core.py), [transports](dashboard/dashboard_transports.py) |
| Interface and pin allocation | [PC protocol](dashboard/PROTOCOL.md), [ESP32-S3 board definitions](dashboard/radio_bench/esp32s3/main/board_config.h) |
| Anti-sway | [Python trade study](dashboard/anti_sway/anti_sway_trade_study.py), [C lateral profile](dashboard/anti_sway/reii_lateral_profile.c), [MATLAB model](Anti_Sway/EngDes26_AntiSway_Test.m) |
| Obstacle planning | [MATLAB test model](Known_Obstacle_Algorithm/REII_Known_Obstacle_Tests.m) |
| Bench firmware | [STM32F411 radio bridge](dashboard/radio_bench/stm32f411), [ESP32-S3 responder](dashboard/radio_bench/esp32s3), [shared radio messages](dashboard/radio_bench/common) |

## Reproduce the software checks

Run these commands from the repository root. The trade study writes comparison CSVs to `evidence/reproduction` and checks the overlapping cases against the included MATLAB baseline.

```powershell
py -3 -B .\dashboard\dashboard_tests.py
py -3 -B .\Logic_Testing\REII_Offline_Logic_Tests.py
py -3 -B .\dashboard\anti_sway\anti_sway_trade_study.py .\evidence\reproduction
```

With a GCC installation matching the Python architecture, run `py -3 -B .\dashboard\anti_sway\anti_sway_tests.py --cc gcc` to compile and check the C lateral profile. In MATLAB, add the `Anti_Sway` and `Known_Obstacle_Algorithm` folders to the path and run `REII_AntiSway_Batch_Tests` and `REII_Known_Obstacle_Tests`.

## Build and flash the bench firmware

For the STM32F411 radio bridge, install STM32CubeF4 v1.28.3 and the Arm GNU toolchain. Run [build.ps1](dashboard/radio_bench/stm32f411/build.ps1) with PowerShell. It accepts `-CubeF4` and `-Gcc` for custom install locations.

For the ESP32-S3 responder, open an ESP-IDF 6.0.3 terminal in [dashboard/radio_bench/esp32s3](dashboard/radio_bench/esp32s3). Run `idf.py set-target esp32s3` on a fresh checkout followed by `idf.py build`.

Flash the boards using ESP-IDF for ESP32-S3 and STM32CubeProgrammer for STM32F411. [Build and flash procedures](dashboard/radio_bench/README.md#2-build-and-flash-the-esp32-responder)

If you have the bench hardware, install the optional serial dependency with `py -3 -m pip install -r dashboard/requirements-hardware.txt` and follow the [radio and sensor bench guide](dashboard/radio_bench/README.md). The simulator, numerical model and controller bench checks cover separate parts of the system.

## Flash a prebuilt ESP32-S3 image

The merged image for the v3 100 ms watchdog bench candidate contains the bootloader, partition table and application. It supports a first-time installation on the project ESP32-S3 board.

1. Isolate drive and brake power. Connect the ESP32-S3 by USB and find its COM port in Windows Device Manager. Close programs using that port.
2. Open PowerShell in the folder containing the supplied merged image. Replace `COM9` with the ESP32-S3 port and run the commands below. Use `python` in place of `py` if that is how Python is installed.

```powershell
py -m pip install esptool
py -m esptool --chip esp32s3 --port COM9 write-flash 0x0 ".\REII327_ESP32S3_v3_100ms_merged_50d5250.bin"
```

Wait for esptool to verify the write. If it cannot connect, hold **BOOT**, tap **EN/RESET**, release **BOOT**, then check the port and retry. [esptool installation](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/installation.html) · [ESP32-S3 boot mode](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/advanced-topics/boot-mode-selection.html)
