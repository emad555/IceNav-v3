"""Read-only live GPS checks. Run with the PlatformIO Python (pyserial installed)."""

import argparse
import json
import re
import time

import serial


def command(port, text):
    port.reset_input_buffer()
    port.write((text + "\r\n").encode("ascii"))
    time.sleep(1)
    return port.read_all().decode("utf-8", errors="replace")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM10")
    args = parser.parse_args()
    samples = []
    with serial.Serial(args.port, 115200, timeout=1, dsrdtr=False, rtscts=False) as port:
        for _ in range(3):
            reply = command(port, "gps")
            fields = dict(re.findall(r"^([^\r\n:]+): (.*)\r?$", reply, re.MULTILINE))
            samples.append({key: value.strip() for key, value in fields.items()})
            print(reply, flush=True)
            time.sleep(5)
        print(command(port, "gpsraw"), flush=True)

    checks = {
        "real_mode": all(s.get("GPS mode") == "REAL" for s in samples),
        "pins_18_17": all(s.get("GPS pins RX/TX") == "18/17" for s in samples),
        "continuous_bytes": all(
            int(b.get("Raw NMEA bytes", 0)) > int(a.get("Raw NMEA bytes", 0))
            for a, b in zip(samples, samples[1:])
        ),
        "continuous_decoding": all(
            int(b.get("Fix cycles", 0)) > int(a.get("Fix cycles", 0))
            for a, b in zip(samples, samples[1:])
        ),
        "no_new_parse_errors": len({s.get("Parse errors") for s in samples}) == 1,
        "fresh_position": all(s.get("Fix fresh") == "YES" for s in samples),
    }
    print(json.dumps(checks, indent=2))
    if not all(value for key, value in checks.items() if key != "fresh_position"):
        raise SystemExit(1)
    if not checks["fresh_position"]:
        print("UART and parser passed; satellite position fix is not yet verified.")
        raise SystemExit(2)


if __name__ == "__main__":
    main()
