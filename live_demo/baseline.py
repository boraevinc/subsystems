import csv
import json
import statistics

DATA_FILE = "../data/tuning_testing/tuning_nofaults.csv"   # clean data (tuning part only)
OUT_FILE = "baseline.json"


def make_features(row):
    features = {}
    features["temp_err"] = row["temp"] - row["temp_sp"]
    features["heater_eff"] = row["heater_energy"] / max(row["heater_pwm"], 0.05)
    return features


def read_rows(filename):
    rows = []
    with open(filename, newline="") as f:
        for raw in csv.DictReader(f):
            row = {}
            for key, value in raw.items():
                if key == "faults":
                    row[key] = value
                else:
                    row[key] = float(value)
            rows.append(row)
    return rows


if __name__ == "__main__":
    rows = read_rows(DATA_FILE)
    print(f"Loaded {len(rows)} rows\n")

    feature_rows = []
    for row in rows:
        feature_rows.append(make_features(row))

    baseline = {}
    for name in feature_rows[0]:
        values = []
        for features in feature_rows:
            values.append(features[name])

        median = statistics.median(values)

        distances = []
        for value in values:
            distances.append(abs(value - median))
        mad = statistics.median(distances)

        baseline[name] = {"median": median, "mad": mad}
        print(f"{name:11s} median = {median:12.6f}   MAD = {mad:10.6f}")

    with open(OUT_FILE, "w") as f:
        json.dump(baseline, f, indent=2)
    print(f"\nSaved to {OUT_FILE}")
