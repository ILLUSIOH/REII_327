"""Send PWM duty profiles and check the ESP32's measured pad signals."""

import argparse
from contextlib import nullcontext
import csv
from datetime import datetime
from pathlib import Path
import secrets
import sys
import time

if __package__:
    from .run_rf_test import exchange, read_config, wait_for_reply
else:
    from run_rf_test import exchange, read_config, wait_for_reply


CHANNELS = ("u", "v", "w")
PERIOD_OK = 0x07
IDLE_LOW = 0x38
CARRIER_10_KHZ = 0x40
BENCH_CARRIER_HZ = 10_000
STREAM_CARRIER_HZ = 1_000
DUTY_TOLERANCE = 3
FIELDS = (
    "run_id", "seq", "stm32_spi", "channel", "rate_kbps", "tx", "retries", "reply", "stm32_ms",
    "pc_ms", "unexpected_rx", *(f"requested_{name}" for name in CHANNELS),
    *(f"measured_{name}" for name in CHANNELS), "carrier_hz", "period_ok_mask", "idle_low_mask", "pass",
)


def check_profile(port, run, seq, requested, *, expected_carrier_hz=BENCH_CARRIER_HZ):
    if len(requested) != len(CHANNELS) or any(type(value) is not int or not 10 <= value <= 90 for value in requested):
        raise ValueError("Enter three whole duty percentages from 10 to 90")
    u, v, w = requested
    command = f"PWM {run} {seq} {u} {v} {w}\n".encode("ascii")
    fields, pc_ms = exchange(port, command, f"PWM_R,{run},{seq},")
    if len(fields) != 12:
        raise ValueError("Malformed PWM test reply")
    tx, retries, reply, stm32_ms, unexpected_rx = fields[3:8]
    if tx not in {"ack", "max_rt", "tx_timeout", "io"} or reply not in {"echo", "no_echo", "radio_error"}:
        raise ValueError("Unknown PWM radio status")
    measured = tuple(map(int, fields[8:11]))
    flags = int(fields[11])
    has_measurement = reply == "echo" and flags != 0
    carrier_hz = BENCH_CARRIER_HZ if flags & CARRIER_10_KHZ else STREAM_CARRIER_HZ
    passed = (
        has_measurement
        and carrier_hz == expected_carrier_hz
        and (flags & ~CARRIER_10_KHZ) == (PERIOD_OK | IDLE_LOW)
        and all(abs(actual - target) <= DUTY_TOLERANCE
                for actual, target in zip(measured, requested, strict=True))
    )
    return {
        "tx": tx, "retries": int(retries), "reply": reply, "stm32_ms": int(stm32_ms),
        "pc_ms": round(pc_ms, 3), "unexpected_rx": int(unexpected_rx),
        **dict(zip((f"requested_{name}" for name in CHANNELS), requested, strict=True)),
        **dict(zip((f"measured_{name}" for name in CHANNELS),
                   measured if has_measurement else (None,) * len(CHANNELS), strict=True)),
        "carrier_hz": carrier_hz if has_measurement else None,
        "period_ok_mask": (flags & PERIOD_OK) if has_measurement else None,
        "idle_low_mask": ((flags & IDLE_LOW) >> 3) if has_measurement else None,
        "pass": passed,
    }


def check_stream(port, esp, run, seq, requested, capture):
    arm, _ = exchange(esp, f"PWM30 {run}\n".encode("ascii"), f"PWM_ARMED,{run},")
    if arm[-1] != "30":
        raise ValueError("Unexpected stream duration from the ESP32")

    initial = check_profile(port, run, seq, requested)
    print(f"Stream request TX {initial['tx']}", flush=True)
    if initial["reply"] != "no_echo" or initial["tx"] not in {"ack", "max_rt"}:
        raise ValueError("The radio did not start the 30-second test as expected")
    print("Waiting for the ESP32 to finish the 30-second stream", flush=True)
    fields, _ = wait_for_reply(esp, f"PWM_CHECK,{run},{seq},", timeout=32)
    measurement = ",".join(fields)
    with capture.open("x", encoding="utf-8") as stream:
        stream.write(measurement + "\n")
    print(measurement, flush=True)
    print(f"ESP32 pad log {capture.resolve()}", flush=True)
    pad_fields = dict(field.split("=", 1) for field in fields[3:])
    spans = [int(value) for value in pad_fields["span_us"].split("/")]
    result = check_profile(port, run, seq, requested, expected_carrier_hz=STREAM_CARRIER_HZ)
    result["pass"] = (
        result["pass"] and pad_fields["pulses"] == "30000/30000/30000"
        and len(spans) == len(CHANNELS) and all(29_990_000 <= value <= 30_010_000 for value in spans)
    )
    return result


def read_spi_mode(port):
    spi_fields, _ = exchange(port, b"SPIMODE\n", "SPI,")
    if len(spi_fields) != 2 or spi_fields[1] not in {"HAL", "GPIO"}:
        raise ValueError("Unexpected STM32 SPI mode reply")
    return spi_fields[1]


def run(port, profiles, output, esp=None):
    spi_mode = read_spi_mode(port)
    config = read_config(port)
    run_id = f"{secrets.randbelow(2**32 - 1) + 1:08x}"
    print(f"Run {run_id}, STM32 SPI {spi_mode}, RF channel {config['channel']}", flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    passed = 0
    with output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, FIELDS)
        writer.writeheader()
        print(f"CSV {output.resolve()}", flush=True)
        for seq, requested in enumerate(profiles, start=1):
            if esp is None:
                result = check_profile(port, run_id, seq, requested)
            else:
                capture = output.with_name(output.stem + "_pad_log.txt")
                result = check_stream(port, esp, run_id, seq, requested, capture)
            writer.writerow({
                "run_id": run_id, "seq": seq, "stm32_spi": spi_mode,
                "channel": config["channel"], "rate_kbps": config["rate_kbps"], **result,
            })
            stream.flush()
            passed += result["pass"]
            targets = "/".join(map(str, requested))
            if result["carrier_hz"] is None:
                print(f"FAIL profile {seq}: requested {targets}%, ESP32 measurement unavailable "
                      f"(radio {result['reply']}, TX {result['tx']}, retries {result['retries']})", flush=True)
                continue
            measured = "/".join(str(result[f"measured_{name}"]) for name in CHANNELS)
            status = "PASS" if result["pass"] else "FAIL"
            print(f"{status} profile {seq}: requested {targets}%, measured {measured}%, "
                  f"{result['carrier_hz'] / 1000:g} kHz outputs {result['period_ok_mask']:#05b}, "
                  f"idle-low outputs {result['idle_low_mask']:#05b}, radio {result['reply']}", flush=True)
    print(f"PWM profiles passed {passed}/{len(profiles)}")
    return 0 if passed == len(profiles) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5", help="STM32 CP210x port")
    parser.add_argument("--duty", action="append", nargs=3, metavar=("U", "V", "W"), type=int,
                        help="three duty percentages from 10 to 90, repeat for multiple profiles")
    parser.add_argument("--stream-30s", action="store_true", help="send one continuous 30-second bench profile")
    parser.add_argument("--esp-port", default="COM9", help="ESP32 console port for the 30-second test")
    parser.add_argument("--out", type=Path, help="new CSV path, defaults to the workspace evidence folder")
    args = parser.parse_args()
    default_profiles = [(50, 50, 50)] if args.stream_30s else [(25, 50, 75), (75, 25, 50)]
    profiles = args.duty or default_profiles
    if len(profiles) > 65535 or any(not 10 <= value <= 90 for profile in profiles for value in profile):
        parser.error("Use up to 65535 profiles with three duty percentages from 10 to 90")
    if args.stream_30s and len(profiles) != 1:
        parser.error("Use one duty profile for the 30-second stream")
    stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S%f")
    suffix = "pwm_stream_30s" if args.stream_30s else "pwm_bench"
    output = args.out or Path(__file__).resolve().parents[2] / "evidence" / f"{stamp}_{suffix}.csv"
    if output.exists():
        parser.error(f"Choose a new CSV path. {output} already exists.")
    try:
        import serial
    except ImportError:
        parser.error("Install dashboard/requirements-hardware.txt with this Python")
    try:
        esp_console = serial.Serial(baudrate=115200, timeout=0.05, write_timeout=0.5) if args.stream_30s else nullcontext()
        with serial.Serial(baudrate=115200, timeout=0.05, write_timeout=0.5) as port, esp_console as esp:
            for connection, name in ((port, args.port), (esp, args.esp_port)):
                if connection is not None:
                    connection.dtr = False
                    connection.rts = False
                    connection.port = name
                    connection.open()
            time.sleep(0.25)
            port.reset_input_buffer()
            if esp is not None:
                esp.reset_input_buffer()
            return run(port, profiles, output, esp)
    except (OSError, ValueError) as exc:
        print(f"PWM bench error. {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
