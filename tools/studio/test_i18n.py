"""PDX Beacon Studio - test of the 12 languages (python test_i18n.py): same keys as Italian, same placeholders,
non-empty texts; then opens the window in every language (without a screen) and looks for keys left untranslated."""
import os
import string
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import i18n  # noqa: E402

fails = 0


def check(name, cond, extra=""):
    global fails
    fails += not cond
    if not cond or extra:
        print(f"{'ok ' if cond else 'ERR'} {name} {extra}")


def fields(s: str) -> set:
    return {f for _, f, _, _ in string.Formatter().parse(s) if f}


ref = i18n.table("it")
for code, name in i18n.LANGS:
    d = i18n.table(code)
    miss, extra = set(ref) - set(d), set(d) - set(ref)
    check(f"{code}: chiavi", not miss and not extra, f"| mancano {sorted(miss)} in più {sorted(extra)}" if miss or extra else "")
    for k, v in d.items():
        if k in ref:
            check(f"{code}.{k}: segnaposto", fields(v) == fields(ref[k]), f"| {fields(v)} invece di {fields(ref[k])}"
                  if fields(v) != fields(ref[k]) else "")
            check(f"{code}.{k}: non vuoto", bool(v.strip()))
    print(f"{code} {name}: {len(d)} testi")

from PySide6.QtWidgets import QAbstractButton, QApplication, QComboBox, QGroupBox, QLabel, QLineEdit, QTabWidget  # noqa: E402
import pdx_studio as s  # noqa: E402

app = QApplication(sys.argv[:1])
keys = set(ref)
for code in i18n.CODES:
    i18n.set_lang(code)
    w = s.MainWindow()
    texts = []
    for wd in w.findChildren(QLabel) + w.findChildren(QAbstractButton):
        texts.append(wd.text())
    texts += [g.title() for g in w.findChildren(QGroupBox)]
    texts += [e.placeholderText() for e in w.findChildren(QLineEdit)]
    for c in w.findChildren(QComboBox):
        texts += [c.itemText(i) for i in range(c.count())]
    for t in w.findChildren(QTabWidget):
        texts += [t.tabText(i) for i in range(t.count())]
    raw = [t for t in texts if t in keys]
    check(f"{code}: finestra senza chiavi grezze", not raw, f"| {raw}" if raw else "")
    w.mono.update_estimate()
    w.deleteLater()

print(f"\n{'TUTTO OK' if not fails else f'{fails} ERRORI'}")
sys.exit(1 if fails else 0)
