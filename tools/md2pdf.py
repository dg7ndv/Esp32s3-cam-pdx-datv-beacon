"""ESP32-S3-CAM_PDX DATV Beacon - PDF of the documentation from the Markdown files of docs/ (same text as the repository).

Uso: python md2pdf.py [-o ../docs/ESP32-S3-CAM_PDX_DATV_Beacon.pdf]     documento completo del progetto
     python md2pdf.py --presentazioni                                   presentazioni, un PDF per lingua
     python md2pdf.py --doc TELECONTROLLO_COMANDI.md                    un solo documento di docs/ (PDF accanto)
Converte docs/PROGETTO.md e le appendici in un HTML da stampa e lo fa stampare in PDF da Microsoft Edge o Google Chrome
senza interfaccia (--headless --print-to-pdf). Il convertitore copre solo il Markdown usato nei documenti del progetto:
titoli, paragrafi, elenchi, tabelle, blocchi di codice, citazioni, grassetto, codice, collegamenti e immagini.
"""
import argparse
import html
import os
import re
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

DOCS = Path(__file__).resolve().parent.parent / "docs"
PARTS = [("PROGETTO.md", None),
         ("MONOSCOPIO.md", "Appendix A"),
         ("TEST_MER_20261030.md", "Appendice B")]

CSS = """
@page { size: A4; margin: 18mm 16mm 18mm 16mm; }
body { font-family: "Segoe UI", Roboto, Arial, sans-serif; font-size: 10.5pt; line-height: 1.45; color: #1b2733; }
h1 { font-size: 21pt; color: #0b4f75; border-bottom: 2px solid #36c2ff; padding-bottom: 4px; margin: 0 0 10px; }
h2 { font-size: 14.5pt; color: #0b4f75; margin: 18px 0 6px; break-after: avoid; }
h3 { font-size: 12pt; color: #14384f; margin: 14px 0 4px; break-after: avoid; }
p { margin: 5px 0 7px; }
ul, ol { margin: 4px 0 8px; padding-left: 20px; } li { margin: 2px 0; }
table { border-collapse: collapse; width: 100%; margin: 6px 0 10px; font-size: 9.5pt; break-inside: avoid; }
th, td { border: 1px solid #c4d0da; padding: 3px 6px; vertical-align: top; }
th { background: #e8f3fa; text-align: left; }
td.r, th.r { text-align: right; }
code { font-family: Consolas, "Courier New", monospace; font-size: 9pt; background: #eef2f5; padding: 0 3px; border-radius: 3px; }
pre { background: #f2f5f8; border: 1px solid #d5dee6; padding: 7px 9px; font-size: 8pt; line-height: 1.3; white-space: pre;
      overflow: hidden; break-inside: avoid; }
pre code { background: none; padding: 0; font-size: inherit; }
blockquote { border-left: 3px solid #36c2ff; margin: 8px 0; padding: 2px 10px; color: #3c4b57; background: #f4f9fc; }
img { max-width: 100%; max-height: 105mm; display: block; margin: 6px auto; border-radius: 3px; }
td img { max-height: 60mm; }
a { color: #0b6fa4; text-decoration: none; }
.part { break-before: page; }
.tag { color: #36a3d9; font-size: 11pt; font-weight: 600; letter-spacing: .08em; text-transform: uppercase; margin-bottom: 2px; }
.cover { height: 250mm; display: flex; flex-direction: column; justify-content: center; text-align: center; }
.cover h1 { border: 0; font-size: 28pt; }
.cover .sub { font-size: 14pt; color: #3c4b57; margin: 6px 0 18px; }
.cover img { max-height: 110mm; }
.cover .who { font-size: 13pt; margin-top: 16px; } .cover .lic { color: #6b7a86; font-size: 10pt; }
"""


def inline(s: str) -> str:
    """bold, code, images, links (text already without HTML)"""
    codes = []

    def keep_code(m):
        codes.append(m.group(1))
        return f"\x00{len(codes) - 1}\x00"

    s = re.sub(r"`([^`]+)`", keep_code, s)
    s = html.escape(s, quote=False)
    s = re.sub(r"!\[([^\]]*)\]\(([^)]+)\)", lambda m: f'<img src="{m.group(2)}" alt="{m.group(1)}">', s)
    s = re.sub(r"\[([^\]]+)\]\(([^)]+)\)", r'<a href="\2">\1</a>', s)
    s = re.sub(r"&lt;(https?://[^&]+)&gt;", r'<a href="\1">\1</a>', s)
    s = re.sub(r"\*\*([^*]+)\*\*", r"<b>\1</b>", s)
    s = re.sub(r"(?<![\w*])\*([^*\s][^*]*)\*(?![\w*])", r"<i>\1</i>", s)
    return re.sub(r"\x00(\d+)\x00", lambda m: f"<code>{html.escape(codes[int(m.group(1))])}</code>", s)


def table(rows: list[str]) -> str:
    cells = [[c.strip() for c in r.strip().strip("|").split("|")] for r in rows]
    align = ["r" if c.endswith(":") and not c.startswith(":") else "" for c in cells[1]]
    out = ["<table>"]
    if any(cells[0]):                                    # empty header ("| | |") = table without headings
        out.append("<tr>" + "".join(f'<th class="{align[i] if i < len(align) else ""}">{inline(c)}</th>'
                                    for i, c in enumerate(cells[0])) + "</tr>")
    for r in cells[2:]:
        out.append("<tr>" + "".join(f'<td class="{align[i] if i < len(align) else ""}">{inline(c)}</td>'
                                    for i, c in enumerate(r)) + "</tr>")
    return "\n".join(out) + "</table>"


def md_to_html(md: str) -> str:
    lines, out, i = md.splitlines(), [], 0
    while i < len(lines):
        ln = lines[i]
        if ln.startswith("```"):
            j = i + 1
            while j < len(lines) and not lines[j].startswith("```"):
                j += 1
            out.append("<pre><code>" + html.escape("\n".join(lines[i + 1:j])) + "</code></pre>")
            i = j + 1
        elif m := re.match(r"(#{1,4}) (.*)", ln):
            n = len(m.group(1))
            out.append(f"<h{n}>{inline(m.group(2))}</h{n}>")
            i += 1
        elif ln.startswith("|"):
            j = i
            while j < len(lines) and lines[j].startswith("|"):
                j += 1
            out.append(table(lines[i:j]))
            i = j
        elif re.match(r"\s*([-*]|\d+\.) ", ln):
            tag = "ol" if re.match(r"\s*\d+\.", ln) else "ul"
            items, j = [], i
            while j < len(lines) and (re.match(r"\s*([-*]|\d+\.) ", lines[j]) or
                                      (lines[j].startswith("  ") and lines[j].strip() and items)):
                if re.match(r"\s*([-*]|\d+\.) ", lines[j]):
                    items.append(re.sub(r"\s*([-*]|\d+\.) ", "", lines[j], count=1))
                else:
                    items[-1] += " " + lines[j].strip()
                j += 1
            out.append(f"<{tag}>" + "".join(f"<li>{inline(t)}</li>" for t in items) + f"</{tag}>")
            i = j
        elif ln.startswith(">"):
            j = i
            while j < len(lines) and lines[j].startswith(">"):
                j += 1
            inner = [x[1:][1:] if x[1:].startswith(" ") else x[1:] for x in lines[i:j]]   # toglie "> " e basta
            out.append("<blockquote>" + md_to_html("\n".join(inner)) + "</blockquote>")
            i = j
        elif not ln.strip():
            i += 1
        else:
            j = i
            while j < len(lines) and lines[j].strip() and not re.match(r"(#{1,4} |\||```|>|\s*([-*]|\d+\.) )", lines[j]):
                j += 1
            text = " ".join(x.strip() for x in lines[i:j])
            img = re.fullmatch(r"!\[([^\]]*)\]\(([^)]+)\)", text)
            out.append(f'<figure>{inline(text)}<figcaption style="text-align:center;font-size:9pt;color:#5a6a76">'
                       f"{html.escape(img.group(1))}</figcaption></figure>" if img and img.group(1)
                       else f"<p>{inline(text)}</p>")
            i = j
    return "\n".join(out)


def find_browser() -> str:
    for p in (r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
              r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
              r"C:\Program Files\Google\Chrome\Application\chrome.exe"):
        if Path(p).exists():
            return p
    for n in ("msedge", "google-chrome", "chromium", "chrome"):
        if shutil.which(n):
            return shutil.which(n)
    raise SystemExit("Microsoft Edge or Google Chrome is needed to print the PDF")


PROJECT = "ESP32-S3-CAM_PDX DATV Beacon"
RTL = {"ar"}
PRES_DIR = DOCS / "presentazione"
# address of the repository in the presentations: environment variable PDX_REPO_URL (until there is one, the proposed name)
REPO_URL = os.environ.get("PDX_REPO_URL", "https://github.com/Photoluis/esp32s3-cam-pdx-datv-beacon")


def print_pdf(page: str, base: Path, output: Path) -> None:
    """prints an HTML page to PDF; base = folder from which the images are resolved"""
    with tempfile.NamedTemporaryFile("w", suffix=".html", dir=base, delete=False, encoding="utf-8") as f:
        f.write(page)
        tmp = Path(f.name)
    output.unlink(missing_ok=True)          # così un PDF vecchio non sembra quello nuovo
    try:
        with tempfile.TemporaryDirectory() as prof:
            # "--headless" e non "--headless=new": con l'Edge del 11/2026 "=new" esce con 0 senza scrivere il PDF.
            # Il browser può tornare prima di aver finito di scrivere: si aspetta che il file compaia e smetta di crescere.
            subprocess.run([find_browser(), "--headless", "--disable-gpu", "--no-first-run", f"--user-data-dir={prof}",
                            "--no-pdf-header-footer", f"--print-to-pdf={output.resolve()}", tmp.as_uri()],
                           check=True, capture_output=True, timeout=180)
            last = -1
            for _ in range(60):
                size = output.stat().st_size if output.exists() else -1
                if size > 0 and size == last:
                    break
                last = size
                time.sleep(0.5)
            else:
                raise RuntimeError(f"il browser non ha scritto {output}")
    finally:
        tmp.unlink(missing_ok=True)
    print(f"{output}: {output.stat().st_size // 1024} KB")


def html_page(body: str, lang: str, title: str) -> str:
    rtl = lang in RTL
    extra = "body{direction:rtl;text-align:right} pre,code{direction:ltr;text-align:left} ul,ol{padding-left:0;padding-right:20px}" \
            " th{text-align:right} blockquote{border-left:0;border-right:3px solid #36c2ff}" if rtl else ""
    return (f'<!doctype html><html lang="{lang}" dir="{"rtl" if rtl else "ltr"}"><head><meta charset="utf-8">'
            f"<title>{html.escape(title)}</title><style>{CSS}{extra}</style></head><body>{body}</body></html>")


def build_project(output: Path) -> None:
    body = ['<div class="cover"><div class="tag">DVB-S2 · 2300–2450 MHz · ESP32-S3</div>'
            f'<h1>{PROJECT}</h1>'
            '<div class="sub">Autonomous DVB-S2 transmitter with camera, on a single board</div>'
            '<img src="img/test_mer_20261030/05_m9.6dB_MER26.0.jpg" alt="">'
            '<div class="who"><b>Luigi D\'Arcangelo, IZ7PDX</b></div><div class="lic">2026 · GPL-3.0</div></div>']
    for name, tag in PARTS:
        md = (DOCS / name).read_text(encoding="utf-8")
        body.append(f'<div class="part">{f"<div class=tag>{tag}</div>" if tag else ""}{md_to_html(md)}</div>')
    print_pdf(html_page("".join(body), "it", PROJECT + " - IZ7PDX"), DOCS, output)


def build_scheda(output: Path) -> None:
    """docs/SCHEDA_v1.2.0.md con copertina: scheda tecnica della versione attuale"""
    body = ['<div class="cover"><div class="tag">DVB-S2 · 2300–2450 MHz · ESP32-S3 · v1.2.0</div>'
            f'<h1>{PROJECT}</h1>'
            '<div class="sub">Scheda tecnica della versione 1.2.0 — con il nuovo modo Parrot</div>'
            '<img src="img/parrot_reply_500k_portsdown.jpg" alt="">'
            '<div class="who"><b>Luigi D\'Arcangelo, IZ7PDX</b></div><div class="lic">7 novembre 2026 · GPL-3.0</div></div>']
    md = (DOCS / "SCHEDA_v1.2.0.md").read_text(encoding="utf-8")
    body.append(f'<div class="part">{md_to_html(md)}</div>')
    css = ("<style>blockquote{background:#fff6e0;border-left:4px solid #e0a020;color:#1b2733;padding:6px 12px}"
           "figure{break-inside:avoid;margin:8px 0} img[src$='.svg']{max-height:235mm}</style>")
    print_pdf(html_page("".join(body), "it", PROJECT + " v1.2.0 - scheda tecnica").replace("</head>", css + "</head>"),
              DOCS, output)


def build_presentations() -> None:
    """docs/presentazione/PRESENTAZIONE_xx.md -> ESP32-S3-CAM_PDX_DATV_Beacon_xx.pdf (one per language)"""
    for md_file in sorted(PRES_DIR.glob("PRESENTAZIONE_*.md")):
        lang = md_file.stem.split("_")[-1].lower()
        md = md_file.read_text(encoding="utf-8").replace("{{REPO}}", REPO_URL)
        print_pdf(html_page(md_to_html(md), lang, f"{PROJECT} ({lang})"), PRES_DIR,
                  PRES_DIR / f"ESP32-S3-CAM_PDX_DATV_Beacon_{lang}.pdf")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--output", default=str(DOCS / "ESP32-S3-CAM_PDX_DATV_Beacon.pdf"))
    ap.add_argument("--presentazioni", action="store_true", help="solo le presentazioni, un PDF per lingua")
    ap.add_argument("--scheda", action="store_true", help="scheda tecnica v1.2.0 (docs/SCHEDA_v1.2.0.md)")
    ap.add_argument("--doc", metavar="NOME.md", help="un solo documento di docs/ (PDF accanto, stesso nome)")
    a = ap.parse_args()
    if a.doc:
        md_file = DOCS / a.doc
        out = md_file.with_suffix(".pdf") if a.output == ap.get_default("output") else Path(a.output)
        print_pdf(html_page(f'<div class="part">{md_to_html(md_file.read_text(encoding="utf-8"))}</div>', "it",
                            md_file.stem + " - " + PROJECT), DOCS, out)
    elif a.scheda:
        build_scheda(DOCS / "ESP32-S3-CAM_PDX_DATV_Beacon_v1.2.0_scheda.pdf" if a.output == ap.get_default("output")
                     else Path(a.output))
    elif a.presentazioni:
        build_presentations()
    else:
        build_project(Path(a.output))


if __name__ == "__main__":
    main()
