#!/usr/bin/env python3
"""
Read measurements from a Water-i.d. PoolLab 1.0 over Bluetooth Low Energy.

Implements the official "PoolLab 1.0 Bluetooth API" (Water-i.d. GmbH, v2, 2022).

Usage:
    pip install bleak
    python3 poollab_read.py                     # scan + read + print table
    python3 poollab_read.py --address AA:BB:..  # skip scan, connect directly
    python3 poollab_read.py --csv out.csv       # also write CSV
    python3 poollab_read.py --scan-timeout 20   # longer scan window

The PoolLab's BLE radio is off by default. Turn the device on and press the
Bluetooth button so the BT symbol on the LCD is active before running this.
"""

from __future__ import annotations

import argparse
import asyncio
import csv
import struct
import sys
from dataclasses import dataclass
from datetime import datetime, timezone

from bleak import BleakClient, BleakScanner
from bleak.backends.device import BLEDevice

POOLLAB_SERVICE_UUID = "a7ee04a9-507b-4910-a528-b619d5501924"
MOSI_CMD_UUID        = "91bfa536-3036-4901-8813-3635fced7b90"
MISO_CMD_UUID        = "2ff18b59-195d-4ee1-b78c-0cbde3eff9c2"
MISO_SIGNAL_UUID     = "c2296c06-c7e0-4657-b42e-c8330826454c"

CMD_PREAMBLE       = 0xAB
CMD_LEN            = 128
RESP_LEN           = 250

CMD_GET_INFO       = 0x0001
CMD_GET_MEASURES   = 0x0005
CMD_RESET_MEASURES = 0x0006

# Measurement type table from the spec (pages 21-22).
MEASURE_TYPES: dict[int, tuple[str, str, int]] = {
    1:  ("Total Chlorine",        "Cl2 ppm",   2),
    2:  ("Ozone",                 "O3 ppm",    2),
    3:  ("Chlorine Dioxide",      "ClO2 ppm",  1),
    5:  ("Active Oxygen",         "O2 ppm",    1),
    6:  ("Bromine",               "Br ppm",    1),
    7:  ("Hydrogen Peroxide",     "H2O2 ppm",  2),
    8:  ("Free Chlorine",         "fCl ppm",   2),
    9:  ("pH",                    "pH",        2),
    10: ("Total Alkalinity",      "TA ppm",    0),
    11: ("Cyanuric Acid",         "Cya ppm",   0),
    12: ("Hydrogen Peroxide HR",  "H2O2 ppm",  0),
    13: ("Total Hardness HR",     "CaCO3 ppm", 1),
    14: ("Isothiazilinone",       "C3H3NOS ppm", 1),
    15: ("Nitrite LR",            "NO2 ppm",   2),
    16: ("Nitrate",               "NO3 ppm",   1),
    17: ("Phosphate",             "PO4 ppm",   2),
    18: ("Iron LR",               "Fe ppm",    2),
    19: ("Dissolved Oxygen",      "DO2 ppm",   2),
    20: ("Ammonia",               "NH4 ppm",   2),
    21: ("Silica",                "SiO2 ppm",  2),
    22: ("Copper",                "Cu ppm",    2),
    23: ("Calcium",               "CaCO3 ppm", 0),
    24: ("Ozone i.p.o. Chlorine", "O3 ppm",    2),
    25: ("Magnesium",             "Mg ppm",    0),
    26: ("Potassium",             "K ppm",     1),
    27: ("pH HR",                 "pH",        2),
    28: ("pH LR",                 "pH",        2),
    29: ("pH HR (Saltwater)",     "pH",        2),
    30: ("pH HR (Seawater)",      "pH",        2),
    31: ("pH LR (Saltwater)",     "pH",        2),
    32: ("pH LR (Seawater)",      "pH",        2),
    33: ("pH MR (Saltwater)",     "pH",        2),
    34: ("pH MR (Seawater)",      "pH",        2),
    35: ("Total Hardness",        "CaCO3 ppm", 0),
    36: ("pH MR",                 "pH",        2),
    37: ("Iodine",                "I2 ppm",    2),
    38: ("Urea",                  "CH4N2O ppm",2),
    39: ("PHMB",                  "PHMB ppm",  0),
    40: ("Total Alkalinity (Seawater)", "TA ppm", 0),
    41: ("Total Chlorine (liquid)",     "tCl ppm",  2),
    42: ("Ozone (liquid)",              "O3 ppm",   2),
    43: ("Chlorine Dioxide (liquid)",   "ClO2 ppm", 2),
    44: ("Active Oxygen (liquid)",      "O2 ppm",   1),
    45: ("Bromine (liquid)",            "Br ppm",   1),
    46: ("Hydrogen Peroxide (liquid)",  "H2O2 ppm", 2),
    47: ("Free Chlorine (liquid)",      "fCl ppm",  2),
    48: ("pH (liquid)",                 "pH",       2),
    49: ("Ozone i.p.o. Chlorine (liquid)", "O3 ppm", 2),
}

STATUS_NAMES = {0: "OK", 1: "Underrange", 2: "Overrange"}


@dataclass
class DeviceInfo:
    oem_id: int
    fw_version: int
    result_count: int
    device_time: datetime
    mac: str
    battery_pct: int


@dataclass
class Measurement:
    result_id: int
    type_id: int
    type_name: str
    unit: str
    status: str
    timestamp: datetime
    value: float

    @property
    def value_str(self) -> str:
        decimals = MEASURE_TYPES.get(self.type_id, (None, None, 2))[2]
        return f"{self.value:.{decimals}f}"


def build_command(cmd_id: int, params: bytes = b"") -> bytes:
    if len(params) > CMD_LEN - 3:
        raise ValueError("params too long")
    buf = bytearray(CMD_LEN)
    buf[0] = CMD_PREAMBLE
    buf[1] = cmd_id & 0xFF
    buf[2] = (cmd_id >> 8) & 0xFF
    buf[3:3 + len(params)] = params
    return bytes(buf)


def parse_info(data: bytes) -> DeviceInfo:
    if len(data) < 23 or data[0] != CMD_PREAMBLE:
        raise ValueError(f"bad GET_INFO response (len={len(data)}, b0={data[:1].hex()})")
    oem_id, fw, result_count, unix_time = struct.unpack_from("<HHHQ", data, 1)
    mac_bytes = data[15:21]
    battery_pct, = struct.unpack_from("<H", data, 21)
    mac = ":".join(f"{b:02X}" for b in reversed(mac_bytes))
    return DeviceInfo(
        oem_id=oem_id,
        fw_version=fw,
        result_count=result_count,
        device_time=datetime.fromtimestamp(unix_time, tz=timezone.utc),
        mac=mac,
        battery_pct=battery_pct,
    )


def parse_measurement(record: bytes) -> Measurement | None:
    if len(record) != 16:
        raise ValueError("measurement record must be 16 bytes")
    result_id, m_type, m_status, ts, value = struct.unpack_from("<HBBIf", record, 0)
    # Empty / unused slots in a half-cell are all-zero; skip them.
    if result_id == 0 and m_type == 0 and ts == 0 and value == 0.0:
        return None
    name, unit, _ = MEASURE_TYPES.get(m_type, (f"Unknown(type={m_type})", "?", 2))
    return Measurement(
        result_id=result_id,
        type_id=m_type,
        type_name=name,
        unit=unit,
        status=STATUS_NAMES.get(m_status, f"?({m_status})"),
        timestamp=datetime.fromtimestamp(ts, tz=timezone.utc),
        value=value,
    )


class PoolLab:
    def __init__(self, client: BleakClient) -> None:
        self.client = client
        self._signal = asyncio.Event()

    async def __aenter__(self) -> "PoolLab":
        await self.client.start_notify(MISO_SIGNAL_UUID, self._on_signal)
        return self

    async def __aexit__(self, *exc) -> None:
        try:
            await self.client.stop_notify(MISO_SIGNAL_UUID)
        except Exception:
            pass

    def _on_signal(self, _char, _data: bytearray) -> None:
        # Per the spec the payload is a confirmation only; the actual response
        # is read from CommandMISO. We just need to know the device finished.
        self._signal.set()

    async def _request(self, cmd_id: int, params: bytes = b"", timeout: float = 5.0) -> bytes:
        self._signal.clear()
        await self.client.write_gatt_char(MOSI_CMD_UUID, build_command(cmd_id, params), response=False)
        await asyncio.wait_for(self._signal.wait(), timeout=timeout)
        return await self.client.read_gatt_char(MISO_CMD_UUID)

    async def get_info(self) -> DeviceInfo:
        return parse_info(await self._request(CMD_GET_INFO))

    async def get_half_cell(self, cell_id: int, upper: bool) -> list[Measurement]:
        params = struct.pack("<HB", cell_id, 1 if upper else 0)
        data = await self._request(CMD_GET_MEASURES, params)
        if not data or data[0] != CMD_PREAMBLE:
            raise ValueError(f"bad GET_MEASURES response (b0={data[:1].hex()})")
        out: list[Measurement] = []
        for i in range(8):
            off = 1 + i * 16
            m = parse_measurement(bytes(data[off:off + 16]))
            if m is not None:
                out.append(m)
        return out

    async def reset_measurements(self) -> None:
        data = await self._request(CMD_RESET_MEASURES)
        if not data or data[0] != CMD_PREAMBLE:
            raise RuntimeError(f"bad RESET_MEASURES response (b0={data[:1].hex()})")
        code = data[1]
        if code != 0x01:
            raise RuntimeError(f"RESET_MEASURES failed (result code 0x{code:02X})")

    async def get_all_measurements(self, result_count: int) -> list[Measurement]:
        if result_count <= 0:
            return []
        results: list[Measurement] = []
        # Each cell holds 16 measurements (lower half 0..7, upper half 8..15).
        # Cell IDs are 0..15. We stop once we've collected result_count items.
        for cell_id in range(16):
            results.extend(await self.get_half_cell(cell_id, upper=False))
            if len(results) >= result_count:
                break
            results.extend(await self.get_half_cell(cell_id, upper=True))
            if len(results) >= result_count:
                break
        return results[:result_count]


async def find_device(address: str | None, scan_timeout: float) -> BLEDevice:
    if address:
        print(f"Connecting directly to {address} ...", file=sys.stderr)
        dev = await BleakScanner.find_device_by_address(address, timeout=scan_timeout)
        if not dev:
            raise SystemExit(f"No BLE device found at address {address}")
        return dev

    print(f"Scanning for PoolLab (timeout={scan_timeout}s)...", file=sys.stderr)
    candidates: list[BLEDevice] = []

    def _match(dev: BLEDevice, adv) -> bool:
        name = (dev.name or adv.local_name or "").lower()
        if name.startswith("poollab"):
            return True
        uuids = [u.lower() for u in (adv.service_uuids or [])]
        return POOLLAB_SERVICE_UUID in uuids

    devices = await BleakScanner.discover(timeout=scan_timeout, return_adv=True)
    for dev, adv in devices.values():
        if _match(dev, adv):
            candidates.append(dev)

    if not candidates:
        raise SystemExit("No PoolLab found. Make sure the device is on and Bluetooth is enabled.")
    if len(candidates) > 1:
        print("Multiple PoolLabs found, using the first. Use --address to pick one:", file=sys.stderr)
        for d in candidates:
            print(f"  {d.address}  {d.name}", file=sys.stderr)
    return candidates[0]


def print_table(measurements: list[Measurement]) -> None:
    if not measurements:
        print("(no measurements stored on device)")
        return
    header = ("ID", "Time (UTC)", "Parameter", "Value", "Unit", "Status")
    rows = [
        (
            str(m.result_id),
            m.timestamp.strftime("%Y-%m-%d %H:%M:%S"),
            m.type_name,
            m.value_str,
            m.unit,
            m.status,
        )
        for m in measurements
    ]
    widths = [max(len(r[i]) for r in (header, *rows)) for i in range(len(header))]
    fmt = "  ".join(f"{{:<{w}}}" for w in widths)
    print(fmt.format(*header))
    print(fmt.format(*("-" * w for w in widths)))
    for r in rows:
        print(fmt.format(*r))


def write_csv(path: str, measurements: list[Measurement]) -> None:
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["result_id", "timestamp_utc", "type_id", "parameter", "value", "unit", "status"])
        for m in measurements:
            w.writerow([
                m.result_id,
                m.timestamp.isoformat(),
                m.type_id,
                m.type_name,
                m.value_str,
                m.unit,
                m.status,
            ])
    print(f"Wrote {len(measurements)} rows to {path}", file=sys.stderr)


def confirm_delete(count: int, assume_yes: bool) -> bool:
    if assume_yes:
        return True
    if not sys.stdin.isatty():
        print("Refusing to delete without --yes when stdin is not a TTY.", file=sys.stderr)
        return False
    prompt = f"Permanently delete all {count} measurement(s) from the PoolLab? [y/N] "
    try:
        return input(prompt).strip().lower() in ("y", "yes")
    except EOFError:
        return False


async def main_async(args: argparse.Namespace) -> None:
    device = await find_device(args.address, args.scan_timeout)
    print(f"Connecting to {device.address} ({device.name})...", file=sys.stderr)
    async with BleakClient(device) as client, PoolLab(client) as lab:
        info = await lab.get_info()
        print(
            f"PoolLab OEM={info.oem_id} fw={info.fw_version} "
            f"battery={info.battery_pct}% device_time={info.device_time.isoformat()} "
            f"stored={info.result_count}",
            file=sys.stderr,
        )
        measurements = await lab.get_all_measurements(info.result_count)

        print_table(measurements)
        if args.csv:
            write_csv(args.csv, measurements)

        if args.delete:
            if confirm_delete(info.result_count, args.yes):
                print("Deleting all measurements from device...", file=sys.stderr)
                await lab.reset_measurements()
                print("Done. Device memory cleared.", file=sys.stderr)
            else:
                print("Delete cancelled.", file=sys.stderr)


def main() -> None:
    p = argparse.ArgumentParser(description="Read measurements from PoolLab 1.0 over BLE.")
    p.add_argument("--address", help="BLE MAC address of the PoolLab (skip scan).")
    p.add_argument("--scan-timeout", type=float, default=10.0, help="Scan duration in seconds.")
    p.add_argument("--csv", help="Write results to this CSV file in addition to the table.")
    p.add_argument("--delete", action="store_true",
                   help="After reading, erase all measurements from the device (irreversible).")
    p.add_argument("--yes", "-y", action="store_true",
                   help="Skip the interactive confirmation prompt for --delete.")
    args = p.parse_args()
    asyncio.run(main_async(args))


if __name__ == "__main__":
    main()
