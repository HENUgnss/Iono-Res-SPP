"""Build timed replay streams from normalized C++ callbacks and test4 archives."""

import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path, PurePosixPath
import re
import struct

from verify_toolbox_raw_epochs import CLOCK, RAW, EPOCH, OBS


def csv_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        yield from csv.DictReader(stream)


def archive_path(path, root, replay_root):
    return str(PurePosixPath(replay_root) / path.resolve().relative_to(root.resolve()).as_posix())


def nav_events(log, events):
    pending = None
    profile = ""
    types = Counter()
    with log.open(encoding="utf-8-sig") as stream:
        for line in stream:
            if line.startswith("# BiasDeviceProfile: "):
                profile = line.split(": ", 1)[1].strip()
            elif line.startswith("Nav,"):
                pending = line.strip().split(",")
            elif line.startswith("NavMeta,"):
                if pending is None:
                    raise ValueError(f"Missing Nav record in {log}")
                _, sequence, _, elapsed, _ = line.strip().split(",")
                _, sv, kind, status, mid, sid, *data = pending
                pending = None
                payload = bytes(int(value) & 255 for value in data)
                if not payload:
                    continue
                types[kind] += 1
                events.append((int(elapsed), 1, f"N {kind} {sv} {status} {mid} {sid} {elapsed} {sequence} {payload.hex()}\n"))
    return profile, types


def observation_hash(rows):
    value = 0xcbf29ce484222325
    for row in rows:
        for byte in struct.pack("<4i", *row[:4]):
            value = ((value ^ byte) * 0x100000001b3) & ((1 << 64) - 1)
    return f"{value:x}"


def observation_line(row):
    (system, sv, slot, code, ps_state, present, align, isb, cn0, ps, doppler,
     rate_sigma, align_sigma, _, pr, phase, hz, offset, rate, full, full_sigma,
     satellite, satellite_sigma, bias, bias_sigma) = row
    values = (system, sv, slot, code, pr, ps, cn0, hz, full, full_sigma, satellite,
              satellite_sigma, present, phase, doppler, rate_sigma, ps_state, align_sigma,
              offset, rate, align, isb, bias, bias_sigma)
    return "S " + " ".join(map(str, values)) + "\n"


def epoch_key(row):
    return tuple(int(row[field]) for field in (
        "android_time_nanos", "android_full_bias_nanos", "callback_received_elapsed_ns"))


def build_session(capture, work, output, root, replay_root):
    name = capture["name"]
    log = Path(capture["log"])
    index = json.loads((work / f"{name}.index.json").read_text(encoding="utf-8"))
    capture_keys = {tuple(row[:3]) for row in index}
    candidates = []
    for path in log.parent.parent.rglob("epochs.csv"):
        rows = list(csv_rows(path))
        if rows and epoch_key(rows[0]) in capture_keys:
            candidates.append((path.parent, rows))
    if len(candidates) != 1:
        raise ValueError(f"Expected one matching session for {log}: {len(candidates)}")
    session, rows = candidates[0]
    epochs = {epoch_key(row): row for row in rows if int(row["native_batch_started_elapsed_ns"] or 0) > 0}
    manifest = json.loads((session / "manifest.json").read_text(encoding="utf-8-sig"))
    events = []
    profile, nav_types = nav_events(log, events)
    binary = session / "diagnostics/ntrip_rtcm3.bin"
    length = binary.stat().st_size if binary.exists() else 0
    prefix = 0
    prefix_events = 0
    snapshots = []
    for snapshot in csv_rows(session / "nav_snapshots.csv"):
        match = re.search(r"(?:^|,)bytes=(\d+)", snapshot["summary"])
        if match:
            snapshots.append((int(snapshot["first_seen_elapsed_ns"]), int(match.group(1)),
                              snapshot["transport_state"]))
    snapshots.sort()
    previous_counter = None
    if len(snapshots) > 1 and snapshots[0][2] == "STOPPED" and snapshots[0][1] > 0:
        _, stopped_bytes, _ = snapshots[0]
        for other in session.parent.glob("session_*/manifest.json"):
            prior = json.loads(other.read_text(encoding="utf-8-sig"))
            prior_bin = other.parent / "diagnostics/ntrip_rtcm3.bin"
            if (prior["device_model"] == manifest["device_model"]
                    and prior["ended_at_elapsed_ns"] <= manifest["started_at_elapsed_ns"]
                    and prior_bin.is_file() and prior_bin.stat().st_size == stopped_bytes):
                if snapshots[1][1] != 0:
                    raise ValueError(f"Cannot locate the RTCM counter reset in {session.name}")
                previous_counter = {"session": prior["session_id"], "bytes": stopped_bytes}
                snapshots = snapshots[1:]
                break
    for elapsed, offset, _ in snapshots:
        if not prefix <= offset <= length:
            raise ValueError(f"Invalid RTCM prefix {offset} after {prefix} in {session.name}")
        if offset != prefix:
            prefix = offset
            prefix_events += 1
            events.append((elapsed, 2, f"R {prefix}\n"))

    products = []
    for item in manifest.get("gim_archived_products", []):
        path = session / item["path"]
        with path.open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != item["sha256"]:
                raise ValueError(f"IONEX archive hash mismatch in {path}")
        week, tow = item["first_gps_week"], item["first_gps_tow"]
        matches = [row for row in epochs.values() if int(row["gps_week"]) == week
                   and abs(float(row["gps_tow_seconds"]) - tow) < 1e-6]
        if len(matches) != 1:
            raise ValueError(f"No unique first-use solve for {path}")
        elapsed = int(matches[0]["native_batch_started_elapsed_ns"])
        events.append((elapsed, 3, f"PRODUCT {archive_path(path, root, replay_root)}\n"))
        products.append(item["sha256"])

    matched = 0
    with (work / f"{name}.input.bin").open("rb") as source, (work / f"{name}.solver.bin").open("rb") as result:
        for time, bias, elapsed, bias_ns, segment, ref, hz in index:
            _, raw_count, _, _, _, _, _, _, _, _ = CLOCK.unpack(source.read(CLOCK.size))
            channels = {}
            for _ in range(raw_count):
                measurement = RAW.unpack(source.read(RAW.size))
                system, sv, carrier = measurement[0], measurement[1], measurement[9]
                if system == 3 and 1 <= sv <= 24 and carrier > 0:
                    channels[sv] = carrier
            week, tow_ns = divmod(time - bias, 604800000000000)
            context = f"C {week} {tow_ns * 1e-9:.12f} {elapsed} {len(channels)}\n"
            context += "".join(f"G {sv} {carrier:.17g}\n" for sv, carrier in sorted(channels.items()))
            events.append((elapsed, 0, context))
            count, _, _, _, ref_code, _, common = EPOCH.unpack(result.read(EPOCH.size))
            signals = [OBS.unpack(result.read(OBS.size)) for _ in range(count)]
            row = epochs.get((time, bias, elapsed))
            if row is None:
                continue
            hash_value = observation_hash(signals)
            if count != int(row["normalized_slots"]) or hash_value != row["candidate_observation_hash"]:
                raise ValueError(f"Observation identity mismatch at {session.name} epoch {row['epoch_sequence']}")
            seed = [row[field] or "nan" for field in ("seed_x_m", "seed_y_m", "seed_z_m")]
            cutoff = int(row["native_batch_started_elapsed_ns"])
            fields = (row["epoch_sequence"], row["gps_week"], row["gps_tow_seconds"], count,
                      time, bias, bias_ns - common, segment, ref, ref_code, hz,
                      *seed, hash_value, row["solved_at_utc_ms"])
            event = "E " + " ".join(map(str, fields)) + "\n"
            events.append((cutoff, 4, event + "".join(map(observation_line, signals))))
            matched += 1
        if source.read(1) or result.read(1):
            raise ValueError(f"Trailing callbacks in {name}")
    if matched != len(epochs):
        raise ValueError(f"Unpaired native solve epochs in {session.name}: {matched}/{len(epochs)}")

    model = manifest["device_model"].upper()
    events.sort(key=lambda event: event[:2])
    with (output / f"{name}.txt").open("x", encoding="utf-8", newline="\n") as target:
        target.write(f"INGRESS 2\nPROFILE {profile}\n")
        target.write(f"RTCM {archive_path(binary, root, replay_root) if length else '-'}\n")
        target.write(f"CONFIG {manifest['snr_mask_db_hz']} {manifest['elevation_mask_deg']} "
                     f"{int(model in ('23078RKD5C', 'REDMI K60 ULTRA'))} {rows[0]['gps_week']}\n")
        for elapsed, category, event in events:
            if category in (2, 3):
                target.write(f"AT {elapsed}\n")
            elif category == 4:
                target.write(f"T {elapsed}\n")
            target.write(event)
    return {"capture": name, "session": session.name, "solve_epochs": matched,
            "nav_types": nav_types, "rtcm_prefix_events": prefix_events,
            "rtcm_prefix_bytes": prefix, "rtcm_archive_bytes": length,
            "excluded_previous_rtcm_counter": previous_counter, "ionex_sha256": products}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw_epoch_work", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--replay-root", required=True, help="Checkout path as seen by the replay executable")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    inputs = json.loads((args.raw_epoch_work / "inputs.json").read_text(encoding="utf-8"))
    args.output.mkdir(parents=True)
    results = [build_session(capture, args.raw_epoch_work, args.output, root, args.replay_root)
               for capture in inputs]
    (args.output / "inputs.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
