import csv
rows = list(csv.DictReader(open("/tmp/judge_trace.csv")))
i = None
for i, r in enumerate(rows):
    if abs(float(r["d_FL"])) > 0.5:
        print("first bad row", i, {k: r[k] for k in ("t", "x", "y", "s", "u", "d_FL")})
        break
if i:
    for j in range(max(0, i - 150), min(len(rows), i + 50), 10):
        r = rows[j]
        print(r["t"], r["x"], r["y"], r["s"], r["u"], r["d_FL"], r["d_FR"])
