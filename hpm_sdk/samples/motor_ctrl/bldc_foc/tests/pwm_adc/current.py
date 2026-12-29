"""Replay windows from adcstat; ADC units only. Never send a motor command."""
import csv
import math
import re
import statistics
from pathlib import Path

folder = Path(__file__).resolve().parents[1] / "measurements"

def load(name):
    return (folder / (name + ".txt")).read_text(encoding="utf-8-sig")

def read_windows(*logs):
    data = {}
    for name in logs:
        for line in load(name).splitlines():
            if not line.startswith("STAT "):
                continue
            parts = dict(p.split("=") for p in line.split()[1:])
            i = int(parts["row"])
            assert i not in data
            n = int(parts["n"])
            assert n == (1000 if i == 0 else 4000 if i >= 15 else 2000)
            # Mean / SD are in hundredths of one 16-bit conversion count.
            vals = [[int(x) / 1600 for x in parts[k].split("/")]
                    for k in ("mean16x100", "sd16x100")]
            assert all(len(v) == 4 for v in vals)
            data[i] = (n, *vals)
    return data

def diff(a,b):
    return [x-y for x,y in zip(a,b)]

def mid(name):
    matches = re.findall(r'mid=(\d+)/(\d+)/(\d+)/(\d+)', load(name))
    assert len(set(matches)) == 1
    return list(map(int,matches[0]))

a = read_windows("adc_disconnect","adc_neutral","adc_pair")
assert set(a) == set(range(15))
ref = {int(i):int(v) for i,v in re.findall(r'step=(\d+) ref=(-?\d+)',load("adc_pair_serial"))}
assert all(i in ref for i in range(1,14))
assert [ref[i] for i in (4,10)] == [180,-180]
assert 'fault=0' in load("adc_pair_serial").splitlines()[-1]
baseline = mid("adc_idle_pre_serial")
print("DISCONNECTED minus startup mid", diff(a[14][1], baseline))
print("PWM zero minus OFF", diff(a[0][1],a[14][1]))
resid = []
with (folder / "adc_windows.csv").open("w",newline="",encoding="utf-8") as out:
    w = csv.writer(out)
    w.writerow(("window n id_ref_mA u12 v12 w12 ibus12 sd_u12 sd_v12 sd_w12 sd_ibus12 "
                "delta_u delta_v delta_w delta_ibus uvw_sum_minus_pwm_zero").split())
    for i in [14,0,*range(1,14)]:
        n, mean, sd = a[i]
        delta = diff(mean,a[0][1])
        kcl = sum(delta[:3])
        if 1 <= i <= 13:
            resid.append(kcl)
        w.writerow([i,n,ref[i] if 1 <= i <= 13 else "",*[round(x,5) for x in mean+sd+delta+[kcl]]])
        if i in (4,7,10):
            print("step",i, "delta", [round(x,3) for x in delta], "sum",round(kcl,3))
print("UVW sum relative to PWM zero, 13 steps: max_abs=%.3f rms=%.3f" %
      (max(map(abs,resid)),math.sqrt(statistics.mean(x*x for x in resid))))
print("Half-difference, +/-180mA", [round(x/2,3) for x in diff(a[4][1],a[10][1])])
for run in (1,2,3):
    x = read_windows("adc_cal_stats"+str(run))
    assert set(x) == {14,15,16}
    log = load("adc_cal_boot"+str(run))
    assert 'late=0 tag=0 conflict=0 gap=0' in log and "fault=0" in log
    err = diff(x[14][1],x[16][1])
    print("boot",run,"settled OFF minus zero window", [round(v,3) for v in err])
