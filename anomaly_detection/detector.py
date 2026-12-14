import json
import sys
import time
from baseline import make_features, read_rows

# heuristics for flag for therm_voltage_bias 
THERM_Z = 5
TEMP_JUMP_LIMIT = 2.0
TEMP_SAME_JUMP_S = 3
THERM_RECENT_S = 60
THERM_RELEASE_S = 60

# heuristics for flag for heater_power_loss 
HEATER_Z = 5
HEATER_MIN_PWM = 0.05

# heuristics for flag for pH_offset_bias
PH_JUMP_LIMIT = 3.4
PH_START_NEAR = 1.0
PH_LAND_NEAR = 0.6
PH_PUMP_ON = 0.05
PH_FLOOR = 0.02
PH_FLOOR_JUMP = 2.5
PH_FLOOR_LEAVE = 0.1
PH_CROSS = 1.5
PH_MAX_ON_S = 300

FLAG_TO_FAULT = {
    "therm": "therm_voltage_bias",
    "heater": "heater_power_loss",
    "pH": "ph_offset_bias",
}

class pHFlag:
    def __init__(self):
        self.on = False
        self.on_since = None
        self.previous_ph = None
        self.previous_acid = 0.0
        self.previous_base = 0.0

    def update(self, row, t):
        ph = row["pH"]
        ph_min = row["pH_min"]
        ph_max = row["pH_max"]
        setpoint = row["pH_sp"]

        if self.previous_ph is None:
            self.previous_ph = ph
            self.previous_acid = row["acid_pwm"]
            self.previous_base = row["base_pwm"]
            return False
        previous = self.previous_ph
        acid_was_on = self.previous_acid > PH_PUMP_ON
        base_was_on = self.previous_base > PH_PUMP_ON
        self.previous_ph = ph
        self.previous_acid = row["acid_pwm"]
        self.previous_base = row["base_pwm"]

        jump_inside = ph_max - ph_min
        jump_between = abs(ph - previous)
        went_down_by = previous - ph_min
        went_up_by = ph_max - previous
        if went_down_by > went_up_by:
            direction = "down"
        else:
            direction = "up"

        big_jump = False
        if jump_inside > PH_JUMP_LIMIT:
            big_jump = True
        if jump_between > PH_JUMP_LIMIT:
            big_jump = True

        floor_jump = False
        if ph_min <= PH_FLOOR and went_down_by > PH_FLOOR_JUMP:
            floor_jump = True
        if previous <= PH_FLOOR_LEAVE and went_up_by > PH_FLOOR_JUMP:
            floor_jump = True

        sensor_jump = False
        #1st criteria for pH flag
        if big_jump or floor_jump:
            started_near = abs(previous - setpoint) <= PH_START_NEAR
            landed_near = (jump_between > PH_JUMP_LIMIT
                           and abs(ph - setpoint) <= PH_LAND_NEAR)
            if direction == "down":
                pump_pushed_this_way = acid_was_on
            else:
                pump_pushed_this_way = base_was_on

            #2nd criteria for pH flag
            if started_near:
                sensor_jump = True
            elif landed_near:
                sensor_jump = True
            elif not pump_pushed_this_way:
                sensor_jump = True
            elif floor_jump:
                sensor_jump = True
                
        #3rd criteria for pH flag
        if not self.on:
            if ph <= PH_FLOOR_LEAVE:
                self.on = True
                self.on_since = t
            elif sensor_jump and direction == "down":
                self.on = True
                self.on_since = t
        else:
            crossed_back = previous < setpoint and ph_max > setpoint + PH_CROSS
            if sensor_jump and direction == "up":
                self.on = False
                return True
            elif crossed_back:
                self.on = False
                return True
            elif t - self.on_since >= PH_MAX_ON_S:
                self.on = False

        return self.on

class Detector:
    def __init__(self, baseline):
        self.baseline = baseline
        self.t = 0
        self.previous_temp = None
        self.temp_last_jump = None
        self.therm_on = False
        self.therm_start_direction = None
        self.therm_last_switch = None
        self.therm_expect_end = None
        self.therm_normal_for = 0

        #pH flag has its own class
        self.ph_flag = pHFlag()

    def z(self, name, value):
        b = self.baseline[name]
        return (value - b["median"]) / (1.4826 * b["mad"])

    def update(self, row):
        self.t += 1

        #from baseline.py
        features = make_features(row)
        temp_abnormal = abs(self.z("temp_err", features["temp_err"])) > THERM_Z
        heater_abnormal = abs(self.z("heater_eff", features["heater_eff"])) > HEATER_Z

        temp = row["temp"]
        temp_min = row["temp_min"]
        temp_max = row["temp_max"]
        temp_jump = None

        # therm flag
        if self.previous_temp is not None:
            previous = self.previous_temp
            jump_inside = temp_max - temp_min
            jump_between = abs(temp - previous)
            jump_from_previous = max(previous - temp_min, temp_max - previous)
            jump_size = max(jump_inside, jump_between, jump_from_previous)
            if jump_size > TEMP_JUMP_LIMIT:
                went_down_by = previous - temp_min
                went_up_by = temp_max - previous
                if went_down_by > went_up_by:
                    direction = "down"
                else:
                    direction = "up"

                repeat = False
                if self.temp_last_jump is not None:
                    last_time = self.temp_last_jump[0]
                    last_direction = self.temp_last_jump[1]
                    if direction == last_direction and self.t - last_time <= TEMP_SAME_JUMP_S:
                        repeat = True
                if not repeat:
                    self.temp_last_jump = (self.t, direction)
                    temp_jump = direction
        self.previous_temp = temp

        if temp_abnormal:
            self.therm_normal_for = 0
        else:
            self.therm_normal_for = self.therm_normal_for + 1

        therm_report = False
        if not self.therm_on:
            if temp_jump is not None:
                if temp_jump == self.therm_expect_end:
                    self.therm_expect_end = None
                else:
                    # potential start of error
                    self.therm_last_switch = (self.t, temp_jump)

            recent_jump = False
            if self.therm_last_switch is not None:
                jump_time = self.therm_last_switch[0]
                if self.t - jump_time <= THERM_RECENT_S:
                    recent_jump = True

            if temp_abnormal and recent_jump:
                self.therm_on = True
                self.therm_start_direction = self.therm_last_switch[1]
                self.therm_last_switch = None
                self.therm_expect_end = None
        else:
            end_direction = opposite(self.therm_start_direction)
            if temp_jump == end_direction:
                self.therm_on = False
                self.therm_last_switch = None
                therm_report = True
            elif self.therm_normal_for >= THERM_RELEASE_S:
                self.therm_on = False
                self.therm_last_switch = None
                self.therm_expect_end = end_direction

        # heater flag
        if row["heater_pwm"] < HEATER_MIN_PWM:
            heater_on = False      # heater barely on: no reliable evidence this second
        else:
            heater_on = heater_abnormal

        # pH flag
        ph_on = self.ph_flag.update(row, self.t)

        return {"therm": self.therm_on or therm_report, "heater": heater_on, "pH": ph_on}

def opposite(direction):
    """ "up" -> "down", "down" -> "up" """
    if direction == "up":
        return "down"
    else:
        return "up"

def scores(tp, fp, tn, fn):
    if tp + fp == 0:
        precision = 0
    else:
        precision = tp / (tp + fp)

    if tp + fn == 0:
        recall = 0
    else:
        recall = tp / (tp + fn)

    if precision + recall == 0:
        f1 = 0
    else:
        f1 = 2 * precision * recall / (precision + recall)

    return precision, recall, f1

def clock(timestamp):
    """Unix timestamp -> HH:MM:SS (used by live_detector.py)"""
    return time.strftime("%H:%M:%S", time.localtime(timestamp))

def run(filename):
    det = Detector(json.load(open("baseline.json")))
    rows = read_rows(filename)
    has_labels = "faults" in rows[0]

    tp = 0
    fp = 0
    tn = 0
    fn = 0

    per = {}
    for flag in FLAG_TO_FAULT:
        per[flag] = {"tp": 0, "fp": 0, "tn": 0, "fn": 0}


    detections = []
    open_detection = {"therm": None, "heater": None, "pH": None}

    for row in rows:
        flags = det.update(row)

        # record when each flag switches on and off
        for flag, on in flags.items():
            if on and open_detection[flag] is None:
                open_detection[flag] = row["time"]
            if not on and open_detection[flag] is not None:
                detections.append((flag, open_detection[flag], row["time"]))
                open_detection[flag] = None

        if not has_labels:
            continue

        if row["faults"] == "":
            names = set()
        else:
            names = set(row["faults"].split("|"))
        faulty = len(names) > 0
        overall = any(flags.values())

        if faulty and overall:
            tp += 1
        elif faulty:
            fn += 1
        elif overall:
            fp += 1
        else:
            tn += 1

        for flag, fault in FLAG_TO_FAULT.items():
            label = fault in names
            guess = flags[flag]
            if label and guess:
                per[flag]["tp"] += 1
            elif guess:
                per[flag]["fp"] += 1
            elif label:
                per[flag]["fn"] += 1
            else:
                per[flag]["tn"] += 1

    for flag, start in open_detection.items():
        if start is not None:
            detections.append((flag, start, rows[-1]["time"]))
    detections.sort(key=lambda d: d[1])

    print(f"\n=== {filename}  ({len(rows)} seconds) ===")
    print("DETECTED")
    for flag, fault in FLAG_TO_FAULT.items():
        count = 0
        for detection in detections:
            if detection[0] == flag:
                count += 1
        print(f"  {fault:20s} {count:3d} times")

    if not has_labels:
        print("\n(no fault labels in this file, so no scores)")
        return

    total = tp + fp + tn + fn
    precision, recall, f1 = scores(tp, fp, tn, fn)
    print("\nOVERALL (any flag vs any fault)")
    print(f"  TP = {tp:6d}   FN = {fn:6d}")
    print(f"  FP = {fp:6d}   TN = {tn:6d}")
    print(f"  Accuracy {(tp + tn) / total:.3f}  Precision {precision:.3f}  "
          f"Recall {recall:.3f}  F1 {f1:.3f}")

    print("\nPER FAULT (that fault's own flag vs that fault's own label)")
    for flag, fault in FLAG_TO_FAULT.items():
        ftp = per[flag]["tp"]
        ffp = per[flag]["fp"]
        ftn = per[flag]["tn"]
        ffn = per[flag]["fn"]
        # skip faults that never happened in this file and were never flagged
        if ftp + ffn == 0 and ffp == 0:
            continue
        p, r, f = scores(ftp, ffp, ftn, ffn)
        print(f"  {fault:20s} TP {ftp:5d}  FP {ffp:5d}  FN {ffn:5d}  TN {ftn:5d}"
              f"   Precision {p:.3f}  Recall {r:.3f}  F1 {f:.3f}")

if __name__ == "__main__":
    if len(sys.argv) > 1:
        filename = sys.argv[1]
    else:
        filename = "../data/tuning_testing/tuning_three.csv"
    run(filename)
