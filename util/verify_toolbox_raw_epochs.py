"""Rebuild recorded callbacks for the C++ raw-epochs command and compare Android metadata."""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import re
import struct


CLOCK = struct.Struct("<4i2q2d2i")
RAW = struct.Struct("<6i2q10d")
EPOCH = struct.Struct("<6id")
OBS = struct.Struct("<8i6f11d")
FLOAT = struct.Struct("<f")
ISB = ("FullInterSignalBiasNanos", "FullInterSignalBiasUncertaintyNanos",
       "SatelliteInterSignalBiasNanos", "SatelliteInterSignalBiasUncertaintyNanos")


def attribute(value):
    value = value.strip().upper()
    return 0 if not value else ord(value) if len(value) == 1 else -1


def android_float(value):
    return FLOAT.unpack(FLOAT.pack(value))[0]


def callbacks(path):
    with path.open(encoding="utf-8-sig") as log:
        rows = []
        elapsed = None
        for line in log:
            if line.startswith("# Version:"):
                match = re.search(r"Platform: (.+?) Manufacturer: (.+?) Model: (.+)$", line.strip())
                platform, manufacturer, model = match.groups()
                device = 0
                if manufacturer.lower() in ("xiaomi", "redmi"):
                    device = {"MI 8": 1, "23078RKD5C": 2, "REDMI K60 ULTRA": 2}.get(model.upper(), 0)
            elif line.startswith("# Raw,"):
                columns = line[2:].rstrip("\r\n").split(",")
            elif line.startswith("RawIngress,"):
                if rows:
                    yield elapsed, device, platform, rows
                elapsed = int(line.split(",")[3])
                rows = []
            elif line.startswith("Raw,"):
                if elapsed is None:
                    raise ValueError(f"Missing RawIngress in {path}")
                rows.append(dict(zip(columns, line.rstrip("\r\n").split(","), strict=True)))
        if rows:
            yield elapsed, device, platform, rows


def prepare(root, work):
    work.mkdir(parents=True)
    manifest = []
    for log in sorted(root.rglob("gnss_log*.txt")):
        name = f"capture-{len(manifest) + 1}"
        index = []
        row_count = 0
        with (work / f"{name}.input.bin").open("wb") as target:
            for elapsed, device, platform, rows in callbacks(log):
                clock = rows[0]
                time, bias = (int(clock[k]) for k in ("TimeNanos", "FullBiasNanos"))
                ref = int(clock["IsbReferenceConstellationType"] or 0)
                hz = float(clock["IsbReferenceCarrierFrequencyHz"] or "NaN")
                index.append([time, bias, elapsed, float(clock["BiasNanos"] or 0),
                              int(clock["HardwareClockDiscontinuityCount"]), ref, str(hz)])
                target.write(CLOCK.pack(1, len(rows), int(clock["LeapSecond"] or 18), device,
                                        time, bias, float(clock["BiasNanos"] or 0), hz, ref,
                                        attribute(clock["IsbReferenceCodeType"])))
                for row in rows:
                    integer = lambda k: int(row[k] or 0)
                    real = lambda k: float(row[k] or "NaN")
                    fields = ("ReceivedSvTimeNanos", "ReceivedSvTimeUncertaintyNanos",
                              "PseudorangeRateMetersPerSecond", *ISB)
                    mask = sum(bool(row[k]) << i for i, k in enumerate(fields))
                    isb = [real(k) for k in ISB]
                    # Android 16 logs absent ISB uncertainties as blank. On these
                    # captures the paired value exists and the getter returns zero
                    # in the epoch archive. Keep the uncertainty presence bit clear.
                    if platform == "16":
                        for value, sigma in ((0, 1), (2, 3)):
                            if row[ISB[value]] and not row[ISB[sigma]]:
                                isb[sigma] = 0.0
                    target.write(RAW.pack(integer("ConstellationType"), integer("Svid"), integer("State"),
                                          integer("AccumulatedDeltaRangeState"), attribute(row["CodeType"]),
                                          mask, integer(fields[0]), integer(fields[1]),
                                          real("TimeOffsetNanos"), android_float(real("CarrierFrequencyHz")),
                                          real("AccumulatedDeltaRangeMeters"), real(fields[2]),
                                          real("PseudorangeRateUncertaintyMetersPerSecond"),
                                          real("Cn0DbHz"), *isb))
                row_count += len(rows)
        (work / f"{name}.index.json").write_text(json.dumps(index), encoding="utf-8")
        manifest.append({"name": name, "log": str(log.resolve()), "callbacks": len(index), "raw_rows": row_count})
    if not manifest:
        raise ValueError("No GNSS logs found")
    (work / "inputs.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")


def references(root):
    result = {}
    for path in root.rglob("raw_observation_metadata.jsonl"):
        with path.open(encoding="utf-8-sig") as stream:
            for line in stream:
                item = json.loads(line)
                payload = item["payload"]
                if hashlib.sha256(payload.encode("utf-8")).hexdigest() != item["sha256"]:
                    raise ValueError(f"Metadata hash mismatch in {path}")
                record = json.loads(payload)
                if record["version"] != 1:
                    raise ValueError(f"Unsupported metadata version in {path}")
                key = tuple(record[k] for k in ("time_ns", "full_bias_ns", "callback_elapsed_ns"))
                if key in result:
                    raise ValueError(f"Ambiguous callback {key}")
                result[key] = record
    return result


def observations(stream, count):
    for _ in range(count):
        (system, sv, slot, code, ps_state, present, align, _, cn0, ps, doppler,
         rate_sigma, align_sigma, _, pr, phase, hz, offset, rate, full, full_sigma,
         satellite, satellite_sigma, _, _) = OBS.unpack(stream.read(OBS.size))
        yield (system, sv, slot, code, pr, phase, doppler, rate_sigma, cn0, ps,
               ps_state, align_sigma, full, full_sigma, satellite, satellite_sigma,
               present, hz, offset, rate, align)


def compare(root, work):
    reference = references(root)
    manifest = json.loads((work / "inputs.json").read_text(encoding="utf-8"))
    errors = []
    error_count = 0
    errors_by_field = Counter()
    numeric_max = {}

    def check(key, name, actual, expected, tolerance=0):
        nonlocal error_count
        if actual == expected:
            return
        expected = float(expected)
        if math.isfinite(actual) and math.isfinite(expected):
            delta = abs(actual - expected)
            if delta:
                numeric_max[name] = max(numeric_max.get(name, 0), delta)
            if delta <= tolerance:
                return
        elif actual == expected or (math.isnan(actual) and math.isnan(expected)):
            return
        error_count += 1
        errors_by_field[name] += 1
        if len(errors) < 40:
            errors.append([key, name, str(actual), str(expected)])

    for capture in manifest:
        name = capture["name"]
        index = json.loads((work / f"{name}.index.json").read_text(encoding="utf-8"))
        capture.update(matched_callbacks=0, compared_observations=0, unarchived_with_output=0)
        with (work / f"{name}.output.bin").open("rb") as stream:
            for time, bias, elapsed, bias_ns, segment, ref, hz in index:
                key = (time, bias, elapsed)
                count, _, _, _, ref_code, _, common = EPOCH.unpack(stream.read(EPOCH.size))
                output = list(observations(stream, count))
                record = reference.pop(key, None)
                if record is None:
                    capture["unarchived_with_output"] += bool(count)
                    continue
                capture["matched_callbacks"] += 1
                check(key, "bias_ns", bias_ns, record["bias_ns"])
                check(key, "clock_segment", segment, record["clock_segment"])
                check(key, "aligned", bool(count), record["aligned"])
                check(key, "common_offset_ns", common, record["common_offset_ns"])
                check(key, "ref_constellation", ref, record["ref_constellation"])
                check(key, "ref_code", ref_code, record["ref_code"])
                check(key, "ref_hz", float(hz), record["ref_hz"])
                check(key, "observation_count", count, len(record["observations"]))
                if count != len(record["observations"]):
                    continue
                capture["compared_observations"] += count
                columns = record["columns"].split(",")
                for actual, expected in zip(output, record["observations"], strict=True):
                    for field, a, b in zip(columns, actual, expected, strict=True):
                        check(key, field, a, b)
            if stream.read(1):
                raise ValueError(f"Trailing output in {name}")
    report = {"captures": manifest, "unmatched_metadata": len(reference), "mismatches": error_count,
              "max_abs_delta": numeric_max, "mismatches_by_field": errors_by_field, "first_mismatches": errors,
              "archive_assumptions": "Empty leap second uses 18 s for the 2026 recordings. "
                                     "Android 16 absent ISB uncertainties with a reported value "
                                     "use the archived getter default 0 with presence bits clear. "
                                     "Carrier Hz is reconstructed from Android float text."}
    (work / "parity.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: v for k, v in report.items() if k != "first_mismatches"}, ensure_ascii=False))
    return bool(reference or error_count)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("prepare", "compare"))
    parser.add_argument("root", type=Path)
    parser.add_argument("work", type=Path)
    args = parser.parse_args()
    if args.operation == "prepare":
        prepare(args.root, args.work)
        return 0
    return compare(args.root, args.work)


if __name__ == "__main__":
    raise SystemExit(main())
