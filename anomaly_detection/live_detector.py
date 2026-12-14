import csv
import json
import sys
import time

import paho.mqtt.client as mqtt

from detector import Detector, FLAG_TO_FAULT, scores, clock

BROKER = "engf0001.cs.ucl.ac.uk"
PORT = 1883

# columns from data stream
COLUMNS = ["time", "samples",
           "temp", "temp_min", "temp_max",
           "pH", "pH_min", "pH_max",
           "rpm", "rpm_min", "rpm_max",
           "heater_pwm", "motor_pwm", "acid_pwm", "base_pwm",
           "acid_dose", "base_dose", "heater_energy", "photoevents",
           "temp_sp", "pH_sp", "rpm_sp", "faults"]


def message_to_row(data):
    row = {
        "time": data["window"]["start"],
        "samples": data["window"]["samples"],
        "temp": data["temperature_C"]["mean"],
        "temp_min": data["temperature_C"]["min"],
        "temp_max": data["temperature_C"]["max"],
        "pH": data["pH"]["mean"],
        "pH_min": data["pH"]["min"],
        "pH_max": data["pH"]["max"],
        "rpm": data["rpm"]["mean"],
        "rpm_min": data["rpm"]["min"],
        "rpm_max": data["rpm"]["max"],
        "heater_pwm": data["actuators_avg"]["heater_pwm"],
        "motor_pwm": data["actuators_avg"]["motor_pwm"],
        "acid_pwm": data["actuators_avg"]["acid_pwm"],
        "base_pwm": data["actuators_avg"]["base_pwm"],
        "acid_dose": data["dosing_l"]["acid"],
        "base_dose": data["dosing_l"]["base"],
        "heater_energy": data["heater_energy_Wh"],
        "photoevents": data["photoevents"],
        "temp_sp": data["setpoints"]["temperature_C"],
        "pH_sp": data["setpoints"]["pH"],
        "rpm_sp": data["setpoints"]["rpm"],
    }

    # fault labels is missing in an unlabelled data stream
    has_labels = False
    names = []
    if "faults" in data and data["faults"] is not None:
        if "last_active" in data["faults"]:
            has_labels = True
            for fault in data["faults"]["last_active"]:
                names.append(fault["name"])
    #list all actual faults
    row["faults"] = "|".join(names)
    return row, has_labels


class LiveRun:
    def __init__(self, stream, score_on):
        self.score_on = score_on
        self.det = Detector(json.load(open("baseline.json")))
        self.count = 0
        self.labelled = False
        self.was_on = {"therm": False, "heater": False, "pH": False}
        self.started_at = {"therm": None, "heater": None, "pH": None}
        self.found = {"therm": 0, "heater": 0, "pH": 0}
        self.tp = 0
        self.fp = 0
        self.tn = 0
        self.fn = 0
        self.per = {}
        for flag in FLAG_TO_FAULT:
            self.per[flag] = {"tp": 0, "fp": 0, "tn": 0, "fn": 0}
        # save every message to a CSV as it arrives
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.base_name = f"live_{stream}_{stamp}"
        self.csv_file = open(self.base_name + ".csv", "w", newline="")
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(COLUMNS)

    def handle(self, data):
        row, has_labels = message_to_row(data)
        self.count += 1

        values = []
        for column in COLUMNS:
            values.append(row[column])
        self.writer.writerow(values)
        # save to disk immediately
        self.csv_file.flush()

        flags = self.det.update(row)
        for flag, on in flags.items():
            fault = FLAG_TO_FAULT[flag]
            if on and not self.was_on[flag]:
                self.started_at[flag] = row["time"]
                self.found[flag] += 1
                print(f"\r{clock(row['time'])}  FAULT START  {fault}" + " " * 20)
            if not on and self.was_on[flag]:
                start = self.started_at[flag]
                print(f"\r{clock(row['time'])}  FAULT END    {fault}"
                      f"   (lasted {int(row['time'] - start)} s)" + " " * 10)
            self.was_on[flag] = on

        if self.score_on and has_labels:
            self.labelled = True
            self.score(row, flags)

        active = []
        for flag, on in flags.items():
            if on:
                active.append(FLAG_TO_FAULT[flag])
        if len(active) == 0:
            status = "normal"
        else:
            status = "FAULT: " + ", ".join(active)
        print(f"\r{self.count:6d} s  {clock(row['time'])}  {status}" + " " * 20, end="")

    def score(self, row, flags):
        if row["faults"] == "":
            names = set()
        else:
            names = set(row["faults"].split("|"))
        faulty = len(names) > 0
        overall = any(flags.values())

        if faulty and overall:
            self.tp += 1
        elif faulty:
            self.fn += 1
        elif overall:
            self.fp += 1
        else:
            self.tn += 1

        for flag, fault in FLAG_TO_FAULT.items():
            label = fault in names
            guess = flags[flag]
            if label and guess:
                self.per[flag]["tp"] += 1
            elif guess:
                self.per[flag]["fp"] += 1
            elif label:
                self.per[flag]["fn"] += 1
            else:
                self.per[flag]["tn"] += 1

    def finish(self):
        self.csv_file.close()

        print(f"\n\n=== Stopped after {self.count} messages ===")
        print("DETECTED")
        for flag, fault in FLAG_TO_FAULT.items():
            print(f"  {fault:20s} {self.found[flag]:3d} times")
        print(f"  saved: {self.base_name}.csv")

        if not self.labelled:
            print("\n(no fault labels in the stream, so no scores)")
            return

        precision, recall, f1 = scores(self.tp, self.fp, self.tn, self.fn)
        print("\nOVERALL (any flag vs any fault)")
        print(f"  TP = {self.tp:6d}   FN = {self.fn:6d}")
        print(f"  FP = {self.fp:6d}   TN = {self.tn:6d}")
        print(f"  Precision {precision:.3f}  Recall {recall:.3f}  F1 {f1:.3f}")
        print("\nPER FAULT")
        for flag, fault in FLAG_TO_FAULT.items():
            c = self.per[flag]
            if c["tp"] + c["fn"] == 0 and c["fp"] == 0:
                continue
            p, r, f = scores(c["tp"], c["fp"], c["tn"], c["fn"])
            print(f"  {fault:20s} TP {c['tp']:5d}  FP {c['fp']:5d}  FN {c['fn']:5d}  TN {c['tn']:5d}"
                  f"   Precision {p:.3f}  Recall {r:.3f}  F1 {f:.3f}")


def main():
    if len(sys.argv) < 2:
        print("Usage: python live_detector.py <stream name> [--no-score]")
        print("Example: python live_detector.py three_faults")
        return
    stream = sys.argv[1]
    score_on = "--no-score" not in sys.argv
    topic = f"bioreactor_sim/{stream}/telemetry/summary"

    run = LiveRun(stream, score_on)

    def on_connect(client, userdata, flags, reason_code, properties):
        print(f"Connected with reason code: {reason_code}")
        print(f"Listening to {topic}  (Ctrl + C to stop)\n")
        client.subscribe(topic)

    def on_message(client, userdata, msg):
        data = json.loads(msg.payload.decode())
        run.handle(data)

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(BROKER, PORT, 60)

    try:
        client.loop_forever()
    except KeyboardInterrupt:
        pass
    finally:
        run.finish()


if __name__ == "__main__":
    main()
