"""Verify a complete bench capture and export the raw 16-bit statistics."""
import csv
import math
from pathlib import Path
import sys

folder = Path(__file__).resolve().parent.parent / "measurements"
log = Path(sys.argv[1]) if len(sys.argv) > 1 else folder / "pwm_adc_bench.txt"
cases = {
    "single": [(0,), (10,)],
    "foc": [(0,13,2), (10,15,14)],
    "middle": [(0,13,2), (10,15,14)],
    "swap": [(10,15,14), (0,13,2)],
    "pairI": [(0,10,13)] * 2,
    "pairB": [(15,2,14)] * 2,
    "order": [(2,13,0), (14,15,10)],
    "repeat": [(0,13,2), (10,15,14)],
}
signals = {0:'U',10:'V',13:'W',15:'IBUS',2:'VBUS',14:'NTC'}
run, warm, sample = {}, {}, {}
timer = 0
ended = False
for line in log.read_text(encoding="utf-8-sig").splitlines():
    words = line.split()
    if len(words) < 3:
        continue
    what, name = words[:2]
    if what == "BENCH":
        if name == "outputs=OFF":
            timer = int(dict(kv.split("=") for kv in words[2:])["timer"])
        if name == "END" and "outputs=OFF" in words:
            ended = True
    if what not in ("RUN", "WARM", "CH"):
        continue
    data = dict(kv.split('=') for kv in words[2:])
    assert name in cases
    if what == "RUN":
        assert name not in run
        run[name] = data
    elif what == "WARM":
        assert name not in warm
        warm[name] = data
    else:
        key = (name, int(data["adc"]), int(data["slot"]))
        assert key not in sample
        sample[key] = data

assert timer > 0 and ended and cases.keys() == run.keys() == warm.keys()
rows = []
means = {}
for name, banks in cases.items():
    r = run[name]
    n = int(r["n"])
    rate = timer * (n-1) / int(r["elapsed"])
    assert n == 20000 and abs(rate - 20000) < 1
    assert int(warm[name]["discarded"]) == 32 and int(warm[name]["cycle_zero"]) == 0
    assert all(int(r[k],16) == 0 for k in ("late","stale","tag","gaps","extra")), r
    print(name, 'rate_Hz=%.4f' % rate, 'first_dt_us=%.3f' % (1e6*int(warm[name]['first_dt'])/timer))
    for bank, chs in enumerate(banks):
        for slot, ch in enumerate(chs):
            s = sample[name,bank,slot]
            first = int(s["first"],16)
            assert ch == int(s["ch"]) == (first>>20)&31
            assert first>>31 == 1 and (first>>29)&3 == slot and (first>>25)&15 == 0
            avg = int(s["sum"])/n
            sd = math.sqrt(int(s["ss"])/n - avg*avg)
            assert int(s["min"]) <= avg <= int(s["max"])
            means[name,bank,ch] = avg
            rows.append([name,bank,slot,signals[ch],ch,n,round(rate,4),s["min"],s["max"],
                         round(avg,4),round(sd,4),round(avg/16,4),round(sd/16,4)])
assert len(rows) == len(sample)
for name in ("pairI","pairB"):
    for ch in cases[name][0]:
        print(signals[ch], 'adc0_minus_adc1_raw16=%.4f' % (means[name,0,ch]-means[name,1,ch]))
with log.with_suffix(".csv").open("w",newline="",encoding="utf-8") as f:
    writer = csv.writer(f)
    writer.writerow("case adc slot signal channel frames rate_Hz min16 max16 mean16 std16 mean_equiv12 std_equiv12".split())
    writer.writerows(rows)
print("verified", sum(int(r['n']) for r in run.values()), "frames", sum(r[5] for r in rows), "samples")
