"""ESP32-S3-CAM_PDX DATV Beacon (IZ7PDX, GPL-3.0) - DVB-S2 tables extracted from the standard ETSI EN 302 307-1 V1.4.1.

Reads the text of the standard (extracted from the PDF with pypdf into ref/etsi/en302307.txt), rebuilds the tables of the addresses
of the LDPC parity accumulators (annexes B and C) and saves them in ldpc_tables.json. Every table is verified:
  1. number of rows = k_ldpc / 360;
  2. the rows have two lengths (the first "long" ones, in continuous sequence, then 3, each at the start of a text line);
  3. all the addresses are < n_ldpc - k_ldpc;
  4. normal frames only: every remainder class modulo q receives the same number of addresses (constant degree of the check nodes);
     some short codes are not regular and for them the comparison with an independent encoder applies.

Usage: python etsi_tables.py ../../ref/etsi/en302307.txt
"""
import json
import re
import sys
from pathlib import Path

# (rate, K_bch, N_bch = k_ldpc, t) from tables 5a and 5b of the standard
NORMAL = {
    "1/4": (16008, 16200, 12), "1/3": (21408, 21600, 12), "2/5": (25728, 25920, 12), "1/2": (32208, 32400, 12),
    "3/5": (38688, 38880, 12), "2/3": (43040, 43200, 10), "3/4": (48408, 48600, 12), "4/5": (51648, 51840, 12),
    "5/6": (53840, 54000, 10), "8/9": (57472, 57600, 8), "9/10": (58192, 58320, 8),
}
SHORT = {
    "1/4": (3072, 3240, 12), "1/3": (5232, 5400, 12), "2/5": (6312, 6480, 12), "1/2": (7032, 7200, 12),
    "3/5": (9552, 9720, 12), "2/3": (10632, 10800, 12), "3/4": (11712, 11880, 12), "4/5": (12432, 12600, 12),
    "5/6": (13152, 13320, 12), "8/9": (14232, 14400, 12),
}
RATES_B = ["1/4", "1/3", "2/5", "1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10"]
RATES_C = RATES_B[:-1]

TITLE = re.compile(r"^Table ([BC])\.(\d+): Rate (\d+/\d+) \(nldpc = (64 800|16 200)\)")
NOISE = re.compile(r"^(ETSI|=====PAGE|\s*$)")


def fmt(n: int) -> str:
    """number with the thousands space, as in the standard (48408 -> '48 408')."""
    s = str(n)
    return s if n < 1000 else f"{s[:-3]} {s[-3:]}"


def check_params(text: str) -> None:
    """the parameters written above must appear in tables 5a/5b of the text."""
    for table, frame in ((NORMAL, "5a"), (SHORT, "5b")):
        for rate, (kb, nb, t) in table.items():
            pat = re.compile(rf"^{re.escape(rate)}\s+{fmt(kb)}\s+{fmt(nb)}\s+{t}\b", re.M)
            if not pat.search(text):
                raise SystemExit(f"table {frame}: parameters of {rate} ({kb}, {nb}, t={t}) not found in the text")


# numbers split by the text extraction, verified on the image of the PDF page:
# (annex, rate): [(extracted text rows, corrected row)]
FIXES = {
    ("B", "5/6"): [([[29, 734], [7, 8027]], [29, 7347, 8027])],   # page 48, last row of table B.9
    ("B", "8/9"): [([[10, 534], [8, 5619]], [10, 5348, 5619])],   # page 49, last row of table B.10
    ("B", "9/10"): [([[4, 515], [5, 3858]], [4, 5155, 3858])],    # page 50, third column of table B.11
}


def apply_fixes(out):
    for key, fixes in FIXES.items():
        rows = out.get(key, [])
        for bad, good in fixes:
            n = len(bad)
            hits = [i for i in range(len(rows) - n + 1) if rows[i:i + n] == bad]
            if len(hits) != 1:
                raise SystemExit(f"correction {key} {bad}: found {len(hits)} times (expected 1)")
            rows[hits[0]:hits[0] + n] = [good]
    return out


def collect(lines):
    """numeric rows of every table of annex B and C: {(annex, rate): [[numbers], ...]}."""
    out, cur = {}, None
    for line in lines:
        m = TITLE.match(line.strip())
        if m:
            cur = (m.group(1), m.group(3))
            if cur in out:
                raise SystemExit(f"table {cur} repeated")
            out[cur] = []
            continue
        if line.startswith("Annex") and cur and cur[0] == "C" and cur[1] == "8/9":
            cur = None
        if cur is None or NOISE.match(line):
            continue
        toks = line.split()
        if not toks or not all(t.isdigit() for t in toks):
            if out[cur]:            # end of the table (text after the numbers)
                cur = None
            continue
        out[cur].append([int(t) for t in toks])
    return out


def rebuild(text_lines, rows, long_len):
    """rebuilds rows rows: the first r1 of long_len numbers, then of 3. In the PDF the numbers of the long rows run like
    a single text (the line breaks do not coincide with the end of the rows, see table B.2 on page 41), so the sequence is
    divided in order. The rows of 3 instead are one per text line: there every row must begin at the start of a line.
    None if the division is not consistent."""
    n = sum(len(tl) for tl in text_lines)
    if long_len == 3:                      # table with rows of 3 only (e.g. C.8, rate 4/5 short)
        if n != 3 * rows:
            return None
        r1 = 0
    else:
        r1, rem = divmod(n - 3 * rows, long_len - 3)
        if rem or r1 < 1 or r1 > rows:
            return None
    flat, starts = [], set()
    for tl in text_lines:
        starts.add(len(flat))
        flat += tl
    out, p = [], 0
    for i in range(rows):
        L = long_len if i < r1 else 3
        if i >= r1 and p not in starts:
            return None
        out.append(flat[p:p + L])
        p += L
    return out if p == n else None


def verify(rows, n_k, q, balanced):
    for r in rows:
        for x in r:
            if x >= n_k:
                return f"address {x} >= {n_k}"
    counts = [0] * q
    for r in rows:
        for x in r:
            counts[x % q] += 1
    if balanced and len(set(counts)) != 1:
        return f"unbalanced remainder classes: min {min(counts)} max {max(counts)}"
    return None


def main():
    src = Path(sys.argv[1] if len(sys.argv) > 1 else "../../ref/etsi/en302307.txt")
    text = src.read_text(encoding="utf-8")
    check_params(text)
    raw = apply_fixes(collect(text.splitlines()))
    result = {"source": "ETSI EN 302 307-1 V1.4.1 (2014-11), annex B and C", "normal": {}, "short": {}}
    for annex, rates, frame, params, nldpc in (("B", RATES_B, "normal", NORMAL, 64800), ("C", RATES_C, "short", SHORT, 16200)):
        for rate in rates:
            lines = raw.get((annex, rate))
            if not lines:
                raise SystemExit(f"table {annex} {rate} not found")
            kldpc = params[rate][1]
            n_k = nldpc - kldpc
            q = n_k // 360
            nrows = kldpc // 360
            # the long row is the longest text row of the table; only if that is not enough are all the lengths tried
            sols = []
            for L in [max(len(tl) for tl in lines)] + list(range(3, 20)):
                rows = rebuild(lines, nrows, L)
                if rows is not None and verify(rows, n_k, q, frame == "normal") is None:
                    sols.append((L, rows))
                if len(sols) == 1 and L == max(len(tl) for tl in lines):
                    break
            if len(sols) != 1:
                raise SystemExit(f"table {annex} {rate}: {len(sols)} valid reconstructions (expected 1)")
            L, rows = sols[0]
            r1 = sum(1 for r in rows if len(r) == L)
            counts = [0] * q
            for r in rows:
                for x in r:
                    counts[x % q] += 1
            print(f"{frame:6s} {rate:5s} rows {nrows:3d} ({r1} of {L}, {nrows - r1} of 3)  q {q:3d}  "
                  f"addresses per class {min(counts)}..{max(counts)}  OK")
            kb, nb, t = params[rate]
            result[frame][rate] = {"kbch": kb, "nbch": nb, "t": t, "kldpc": kldpc, "q": q, "rows": rows}
    out = Path(__file__).with_name("ldpc_tables.json")
    out.write_text(json.dumps(result, separators=(",", ":")), encoding="utf-8")
    print(f"written {out} ({out.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
