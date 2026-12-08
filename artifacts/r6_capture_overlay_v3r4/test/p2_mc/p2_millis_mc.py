"""ARM-SMOOTH R4 P2 millis check: false-refusal model (pure computation, no device). Codex R4 (12-08) question 3.
Model (candidate fw 50ecafe1): millis (addr 10) is refreshed every 20 ms at a random loop phase; the read request is
processed after a one-way delay u (USB + waiting for the loop). The host stamps each request just BEFORE sending,
reads 3 times 100 ms apart (sleep after the previous read returned). Check: host-30 <= d <= host+30 for both steps.
d - host = delta(u) + quantisation (two 20 ms floors). Latency u = base + jitter: uniform(0, J) and optionally a rare
spike (prob p, +S ms). Values are assumptions, not Pi measurements (real per-packet ~26 ms seen, jitter not measured)."""
import json, random, sys
def run(J, p_spike=0., spike=0., n=200000, seed=1, low=30., high=30.):
    rng = random.Random(seed); bad = 0
    for _ in range(n):
        phase = rng.uniform(0, 20); h = 0.; ms = []; hs = []
        for i in range(3):
            u = 13 + rng.uniform(0, J) + (spike if rng.random() < p_spike else 0.)
            proc = h + u
            ms.append(int((proc - phase) // 20) * 20); hs.append(h)
            h = proc + u + 100 + rng.uniform(0, 2)       # reply back, then sleep 100 ms (+ scheduler)
        ok = all(hs[i] - hs[i - 1] - low <= ms[i] - ms[i - 1] <= hs[i] - hs[i - 1] + high for i in (1, 2))
        bad += not ok
    return bad / n
rows = []
for J in (0, 5, 10, 20, 30, 50):
    rows.append(dict(jitter_ms=J, spike=None, false_refusal=run(J)))
for p, S in ((.01, 30), (.01, 60), (.05, 30)):
    rows.append(dict(jitter_ms=5, spike=dict(prob=p, ms=S), false_refusal=run(5, p, S)))
json.dump(dict(model=__doc__, rows=rows), open('p2_mc_results.json', 'w'), indent=1)
for r in rows: print(r)
