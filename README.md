# REII327 crane dashboard

Source for the REII327 remote-control dashboard, anti-sway and obstacle-planning studies, and STM32F411 and ESP32-S3 bench firmware.

The **Wireless dashboard** is the main operator interface for the crane hardware.

## Run the dashboard in simulation

1. On Windows, install Python 3.10 or later with Tcl/Tk support.
2. Open the repository and double-click [dashboard/START_DASHBOARD.bat](dashboard/START_DASHBOARD.bat). The launcher opens Simulation. No controller or serial library is needed for this mode.
3. Wait for **SIMULATION | LIVE**. Leave **Both** selected, click **HOME**, and wait for both references to become valid.
4. Leave **Planned route** selected and click **MOVE**. The default move shows the planned route around the obstacle. Use **Commands**, **Events** and **Live trend** to inspect what happens.

You can also start the dashboard from PowerShell in the repository root. Use `python` in place of `py -3` in the commands below if your Python is installed on the system path.

```powershell
py -3 .\dashboard\reii_dashboard.py
```

[Dashboard operating guide](dashboard/REII_Dashboard_README.md)

## Wireless dashboard

Select **Wireless dashboard** for the STM32 and nRF24 bench link. The encoder, lateral PWM and brake bench modes support the separate demonstration checks. Simulation runs without connected hardware.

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

## Build the bench firmware

For the STM32F411 radio bridge, install STM32CubeF4 v1.28.3 and the Arm GNU toolchain. Run [build.ps1](dashboard/radio_bench/stm32f411/build.ps1) with PowerShell. It accepts `-CubeF4` and `-Gcc` for custom install locations.

For the ESP32-S3 responder, open an ESP-IDF 6.0.3 terminal in [dashboard/radio_bench/esp32s3](dashboard/radio_bench/esp32s3). Run `idf.py set-target esp32s3` on a fresh checkout followed by `idf.py build`.

If you have the bench hardware, install the optional serial dependency with `py -3 -m pip install -r dashboard/requirements-hardware.txt` and follow the [radio and sensor bench guide](dashboard/radio_bench/README.md). The simulator, numerical model and controller bench checks cover separate parts of the system.
