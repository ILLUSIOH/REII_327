"""Collect one ground-station result per numbered REII radio bench probe."""

import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
import secrets
import statistics
import sys
import time


SETTINGS = (
    "channel", "rate_kbps", "power_code", "arc", "ard_us",
    "guard_ms", "payload_bytes", "reply_deadline_ms",
)
FIELDS = (
    "timestamp", "condition", "run_id", "seq", *SETTINGS, "outcome",
    "ping_tx", "ping_retries", "radio_elapsed_ms", "pc_elapsed_ms", "unexpected_rx", "error",
)


def exchange(port, command, prefix, timeout=0.60):
    started = time.perf_counter()
    if port.write(command) != len(command):
        raise OSError("Incomplete serial write")
    return wait_for_reply(port, prefix, timeout, started=started)


def wait_for_reply(port, prefix, timeout, *, started=None):
    if started is None:
        started = time.perf_counter()
    pending = bytearray()
    discard = False
    while time.perf_counter() - started < timeout:
        # read_until may return a partial line at the port's read timeout.
        chunk = port.read_until(b"\n", size=256)
        if not discard:
            pending.extend(chunk)
            discard = len(pending) > 256
        if not chunk.endswith(b"\n"):
            continue
        if not discard:
            try:
                line = pending.decode("ascii").strip()
            except UnicodeDecodeError:
                line = ""
            if line.startswith("ERR,"):
                raise OSError(f"Ground station reported {line}")
            if line.startswith(prefix):
                return line.split(","), (time.perf_counter() - started) * 1000
        pending.clear()
        discard = False
    raise TimeoutError(f"No serial reply matching {prefix.rstrip(',')}")


def read_config(port):
    fields, _ = exchange(port, b"INFO\n", "CFG,")
    if len(fields) != len(SETTINGS) + 2 or fields[1] != "1":
        raise ValueError("Ground station replied with an incompatible bench protocol")
    return dict(zip(SETTINGS, map(int, fields[2:]), strict=True))


def ping(port, run, seq):
    cmd = f"P {run} {seq}\n".encode("ascii")
    fields, elapsed = exchange(port, cmd, f"R,{run},{seq},")
    if len(fields) != 8:
        raise ValueError("Malformed ground-station result")
    tx, retries, outcome, radio_ms, unexpected = fields[3:]
    if tx not in {"ack", "max_rt", "tx_timeout", "io"}:
        raise ValueError(f"Unknown PING radio status {tx!r}")
    if outcome not in {"echo", "no_echo", "radio_error"}:
        raise ValueError(f"Unknown RF result {outcome!r}")
    return {
        "outcome": outcome,
        "ping_tx": tx,
        "ping_retries": int(retries),
        "radio_elapsed_ms": int(radio_ms),
        "pc_elapsed_ms": round(elapsed, 3),
        "unexpected_rx": int(unexpected),
    }


def print_latency(label, samples):
    if samples:
        low_to_high = sorted(samples)
        p95 = low_to_high[math.ceil(0.95 * len(samples)) - 1]
        print(f"{label} ms  median {statistics.median(samples):.2f}  "
              f"p95 {p95:.2f}  max {low_to_high[-1]:.2f}")


def run_probes(port, config, args):
    run_id = f"{secrets.randbelow(2**32 - 1) + 1:08x}"
    print("Run", run_id, " ".join(f"{key}={value}" for key, value in config.items()), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    successful_radio_ms = []
    successful_pc_ms = []
    evaluated = acked = max_rt = retries = unexpected = 0
    failure = None
    interrupted = False
    with args.out.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, FIELDS)
        writer.writeheader()
        try:
            for seq in range(1, args.count + 1):
                row = {
                    "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
                    "condition": args.label, "run_id": run_id, "seq": seq, **config,
                }
                try:
                    probe = ping(port, run_id, seq)
                    row.update(probe)
                    if probe["outcome"] == "radio_error":
                        failure = f"Local radio error on probe {seq} ({probe['ping_tx']})"
                        row["error"] = failure
                    else:
                        evaluated += 1
                        acked += probe["ping_tx"] == "ack"
                        max_rt += probe["ping_tx"] == "max_rt"
                        retries += probe["ping_retries"]
                        unexpected += probe["unexpected_rx"]
                        if probe["outcome"] == "echo":
                            successful_radio_ms.append(probe["radio_elapsed_ms"])
                            successful_pc_ms.append(probe["pc_elapsed_ms"])
                except (OSError, ValueError) as exc:
                    failure = str(exc)
                    row.update(outcome="serial_error", error=failure)
                writer.writerow(row)
                stream.flush()
                if failure:
                    break
                if seq == 1 or seq % 100 == 0 or seq == args.count:
                    print(f"{seq}/{args.count} probes, {len(successful_radio_ms)} validated echoes",
                          flush=True)
                if seq != args.count:
                    time.sleep(args.gap_ms / 1000)
        except KeyboardInterrupt:
            interrupted = True

    print(f"CSV {args.out.resolve()}")
    if evaluated:
        received = len(successful_radio_ms)
        loss = 100 * (evaluated - received) / evaluated
        print(f"Validated echoes {received}/{evaluated}  Round-trip probe loss {loss:.2f}%")
        print(f"PING hardware ACK {acked}  MAX_RT {max_rt}  PING retries {retries}  "
              f"Unmatched RX frames {unexpected}")
        print_latency("STM32 round trip for echoes", successful_radio_ms)
        print_latency("PC round trip for echoes", successful_pc_ms)
    if failure:
        print(f"Run stopped. {failure}. Partial results saved.", file=sys.stderr)
        return 1
    if interrupted:
        print("Run interrupted. Partial results saved.", file=sys.stderr)
        return 130
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="STM32 teaching-board CP210x COM port")
    parser.add_argument("--count", type=int, default=30, help="number of probes (default 30)")
    parser.add_argument("--gap-ms", type=int, default=30, help="pause after each result (default 30 ms)")
    parser.add_argument("--label", required=True, help="distance, orientation or test condition")
    parser.add_argument("--out", type=Path, required=True, help="new CSV path")
    args = parser.parse_args()
    if not 1 <= args.count <= 9999999 or args.gap_ms < 0:
        parser.error("count must be 1 to 9999999 and gap-ms must be non-negative")
    if args.out.exists():
        parser.error(f"Choose a new CSV path. {args.out} already exists.")
    try:
        import serial
    except ImportError:
        parser.error("Install dashboard/requirements-hardware.txt with this Python")
    try:
        with serial.Serial(baudrate=115200, timeout=0.05, write_timeout=0.5) as port:
            port.dtr = False
            port.rts = False
            port.port = args.port
            port.open()
            time.sleep(0.25)
            port.reset_input_buffer()
            return run_probes(port, read_config(port), args)
    except (OSError, ValueError) as exc:
        print(f"RF bench setup error. {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
