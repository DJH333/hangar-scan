"""Build the BOM PDF (landscape, same structure as GMR's sample BOM) from bom/bom_lines.csv.

Usage: python tools/make_bom_pdf.py [--writeup bom/writeup.md] [--out bom/Hangar_Scan_BOM.pdf]
Needs: playwright + a Chromium/Chrome (renders HTML to PDF). The write-up (Markdown) is appended at the end.
"""
import argparse, csv, html, os, re, subprocess, sys, datetime

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def md_to_html(md):
    """Small Markdown subset: headings, paragraphs, bullet and numbered lists, tables, **bold**, `code`."""
    inline = lambda t: re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", re.sub(r"`(.+?)`", r"<code>\1</code>", html.escape(t)))
    out, para, lst, table = [], [], None, []

    def flush():
        nonlocal para, lst, table
        if para:
            out.append("<p>" + " ".join(para) + "</p>"); para = []
        if lst:
            out.append(f"</{lst}>"); lst = None
        if table:
            rows = [r for r in table if not re.fullmatch(r"\|?[\s\-:|]+\|?", r)]
            cells = lambda r: [c.strip() for c in r.strip().strip("|").split("|")]
            h = "".join(f"<th>{inline(c)}</th>" for c in cells(rows[0]))
            body = "".join("<tr>" + "".join(f"<td>{inline(c)}</td>" for c in cells(r)) + "</tr>" for r in rows[1:])
            out.append(f"<table class='res'><tr>{h}</tr>{body}</table>"); table = []

    for line in md.splitlines():
        s = line.rstrip()
        if s.lstrip().startswith("|"):
            if para or lst: flush()
            table.append(s); continue
        if table: flush()
        m = re.match(r"\s*(\d+)\.\s+(.*)", s)
        if s.startswith("#"):
            flush()
            lvl = len(s) - len(s.lstrip("#")); out.append(f"<h{lvl+1}>{inline(s.lstrip('#').strip())}</h{lvl+1}>")
        elif s.lstrip().startswith(("- ", "* ")) or m:
            kind = "ol" if m else "ul"
            if para: out.append("<p>" + " ".join(para) + "</p>"); para = []
            if lst != kind:
                if lst: out.append(f"</{lst}>")
                out.append(f"<{kind}>"); lst = kind
            out.append("<li>" + inline(m.group(2) if m else s.lstrip()[2:]) + "</li>")
        elif not s.strip():
            flush()
        elif lst:                      # continuation line of a list item
            out[-1] = out[-1][:-5] + " " + inline(s.strip()) + "</li>"
        else:
            para.append(inline(s))
    flush()
    return "\n".join(out)


def money(v):
    return f"${v:,.0f}"


def build(rows, writeup_html):
    groups = []
    for r in rows:
        if not groups or groups[-1][0] != r["group"]:
            groups.append((r["group"], []))
        groups[-1][1].append(r)
    tot = sum(int(r["qty"]) * float(r["unit_usd"]) for r in rows)
    lo = sum(int(r["qty"]) * float(r["low_usd"]) for r in rows)
    hi = sum(int(r["qty"]) * float(r["high_usd"]) for r in rows)
    est = [r for r in rows if r["basis"] in ("estimate", "quote")]
    est_val = sum(int(r["qty"]) * float(r["unit_usd"]) for r in est)
    body = []
    for g, rs in groups:
        body.append(f'<tr class="grp"><td colspan="9">{html.escape(g.upper())}</td></tr>')
        sub = sublo = subhi = 0
        for r in rs:
            q = int(r["qty"]); u = float(r["unit_usd"]); e = q * u
            sub += e; sublo += q * float(r["low_usd"]); subhi += q * float(r["high_usd"])
            src = r["source"]
            src_html = f'<a href="{html.escape(src)}">{html.escape(re.sub(r"^https?://(www\\.)?", "", src).split("/")[0])}</a>' if src.startswith("http") else html.escape(src)
            note = html.escape(r["notes"]).replace("Justification:", "<b>Justification:</b>")
            body.append(f"<tr><td>{html.escape(r['item'])}</td><td>{html.escape(r['make_model'])}</td><td class='n'>{q}</td>"
                        f"<td class='n'>{money(u)}<div class='rng'>{money(float(r['low_usd']))} to {money(float(r['high_usd']))}</div></td>"
                        f"<td class='n'>{money(e)}</td><td>{html.escape(r['basis'])}</td><td class='src'>{src_html}</td><td class='notes' colspan='2'>{note}</td></tr>")
        body.append(f'<tr class="sub"><td colspan="4">Subtotal, {html.escape(g.lower())}</td><td class="n">{money(sub)}</td><td colspan="4">Range {money(sublo)} to {money(subhi)}</td></tr>')
    today = datetime.date.today().isoformat()
    return f"""<!DOCTYPE html><html><head><meta charset="utf-8"><style>
@page {{ size: A4 landscape; margin: 12mm 10mm; }}
body {{ font: 8.6pt/1.35 Helvetica, Arial, sans-serif; color:#111; }}
h1 {{ font-size: 15pt; margin: 0 0 3px; }} .lead {{ color:#333; margin: 0 0 8px; max-width: 250mm; }}
.kpis {{ display:flex; gap:10px; margin: 6px 0 10px; }} .kpis div {{ border:1px solid #bbb; border-radius:4px; padding:5px 9px; }}
.kpis b {{ display:block; font-size: 13pt; }} .kpis span {{ color:#555; font-size: 7.5pt; text-transform:uppercase; letter-spacing:.04em; }}
table {{ width:100%; border-collapse:collapse; }} th {{ text-align:left; font-size:7.4pt; text-transform:uppercase; letter-spacing:.04em; border-bottom:1.5px solid #111; padding:3px 4px; }}
td {{ vertical-align:top; padding:3px 4px; border-bottom:0.5px solid #ccc; }} td.n {{ text-align:right; white-space:nowrap; }}
.rng {{ color:#666; font-size:7pt; }} .src {{ font-size:7.5pt; word-break:break-all; max-width:30mm; }} .notes {{ font-size:7.6pt; max-width: 95mm; }}
tr.grp td {{ font-weight:bold; background:#eee; border-bottom:1px solid #999; padding-top:6px; }} tr.sub td {{ font-weight:bold; border-bottom:1.2px solid #111; }}
tr {{ page-break-inside: avoid; }} a {{ color:#0b57d0; text-decoration:none; }}
.wu {{ page-break-before: always; max-width: 250mm; font-size: 9.6pt; line-height:1.45; }} .wu h2 {{ font-size: 13pt; margin: 12px 0 4px; }} .wu h3 {{ font-size: 11pt; margin: 10px 0 3px; }}
.wu table.res {{ border-collapse: collapse; margin: 6px 0 10px; font-size: 8.8pt; }} .wu table.res th, .wu table.res td {{ border: 1px solid #bbb; padding: 3px 7px; text-align: left; }} .wu table.res th {{ background: #eef1f6; }} .wu ol {{ margin: 4px 0 6px 18px; }}
code {{ font-size: 8.5pt; background:#f2f2f2; padding:0 2px; }}
</style></head><body>
<h1>Hangar Scan Challenge: hardware bill of materials</h1>
<p class="lead">Dylan Henry. 10 × Leica BLK360 G2 on the catwalks, 2 × Hesai XT32M2X on the existing overhead crane (trolley + hoisted head),
2 × Clearpath Husky A300 each with a Hesai XT32M2X. Prices in USD: estimates from public sources, not quotes. The Notes column gives the
justification for each item of premium hardware. The system write-up is at the end. Date: {today}.<br>
<b>Live link:</b> https://djh333-hangar-scan.hf.space/ &nbsp;·&nbsp; <b>Code:</b> https://github.com/DJH333/hangar-scan</p>
<div class="kpis"><div><b>{money(tot)}</b><span>Point estimate</span></div><div><b>{money(lo)} to {money(hi)}</b><span>Range</span></div>
<div><b>{len(rows)}</b><span>Line items</span></div><div><b>{len(est)} lines, {100*est_val/tot:.0f}% of value</b><span>Estimate / quote basis</span></div></div>
<table><thead><tr><th>Item</th><th>Make and model</th><th>Qty</th><th>Unit price</th><th>Extended</th><th>Basis</th><th>Source</th><th colspan="2">Notes</th></tr></thead>
<tbody>{''.join(body)}
<tr class="sub"><td colspan="4">TOTAL</td><td class="n">{money(tot)}</td><td colspan="4">Range {money(lo)} to {money(hi)}</td></tr></tbody></table>
<h3>Assumptions and exclusions</h3>
<p>The overhead crane is already in the hangar; the BOM includes only what the system adds to it (position sensors, sensor head, reeving kit, load test).
Excluded: facility power, transport, import duties, sales tax, and integration labour (software, commissioning). EUR prices are converted at 1.1127 USD/EUR
(the ECB reference rate GMR's sample BOM uses). A price from a single distributor carries a ±15% range; lines marked <i>estimate</i> or <i>quote</i>
have no public price and give the basis of the estimate in the notes. Several supporting items reuse the public sources and estimates in GMR's sample BOM and are marked as such.</p>
<div class="wu">{writeup_html}</div>
</body></html>"""


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=os.path.join(ROOT, "bom", "bom_lines.csv"))
    ap.add_argument("--writeup", default=os.path.join(ROOT, "bom", "writeup.md"))
    ap.add_argument("--out", default=os.path.join(ROOT, "bom", "Hangar_Scan_BOM.pdf"))
    ap.add_argument("--chrome", default="/usr/bin/google-chrome")
    a = ap.parse_args()
    rows = list(csv.DictReader(open(a.csv)))
    wu_md = open(a.writeup).read() if os.path.exists(a.writeup) else None
    rt = os.path.join(ROOT, "bom", "results_table.md")       # generated by tools/results_table.py from run outputs
    if wu_md and "RESULTS_TABLE" in wu_md and os.path.exists(rt):
        wu_md = wu_md.replace("RESULTS_TABLE", open(rt).read())
    wu = md_to_html(wu_md) if wu_md else "<h2>System write-up</h2><p><i>(to be added)</i></p>"
    page = build(rows, wu)
    tmp = os.path.splitext(a.out)[0] + ".html"
    open(tmp, "w").write(page)
    from playwright.sync_api import sync_playwright
    with sync_playwright() as p:
        kw = {"executable_path": a.chrome} if os.path.exists(a.chrome) else {}
        b = p.chromium.launch(**kw)
        pg = b.new_page(); pg.goto("file://" + tmp); pg.pdf(path=a.out, format="A4", landscape=True, print_background=True,
                                                              margin={"top": "12mm", "bottom": "12mm", "left": "10mm", "right": "10mm"})
        b.close()
    print("wrote", a.out)
