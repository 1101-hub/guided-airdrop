"""
The demonstrator figure of synopsis.tex, three title-less panels:

    figures/hil_loop.png        (a) what runs where, and what crosses the USB link
    figures/prop_exploded.png   (b) the prop's five layers, in build order
    figures/prop_assembled.png  (c) the finished prop, seen from the audience

The SVG sources are written to demo/figures/; the PNGs are rendered with headless
Microsoft Edge if it is installed.     python paper_figures.py
"""
import os
import shutil
import subprocess
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SVG_DIR = os.path.join(HERE, "figures")
PNG_DIR = os.path.join(HERE, "..", "figures")
EDGE = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"

STYLE = """<style>
  text { font-family: "Segoe UI", Arial, sans-serif; }
  .lab { fill: #16202a; font-size: 12px; font-weight: 500; }
  .b { font-weight: 700; }
  .cap { fill: #586472; font-size: 11.5px; }
  .mid { text-anchor: middle; } .end { text-anchor: end; }
  .frame { fill: #ffffff; stroke: #16202a; stroke-width: 1.4; }
  .frame-mcu { fill: #eef3fb; stroke: #3a78cc; stroke-width: 1.8; }
  .flow { fill: none; stroke: #16202a; stroke-width: 1.6; }
  .ah { fill: #16202a; }
  .canopy { fill: #e9a23b; }
  .stick { stroke: #a07842; stroke-width: 4; stroke-linecap: round; }
  .box { fill: #c79a64; } .lid { fill: #b0865a; }
  .bb { fill: #ebe7dd; stroke: #b9b2a2; stroke-width: 1; }
  .board { fill: #1c2631; }
  .servo { fill: #3a78cc; }
  .arm { stroke: #46545c; stroke-width: 5; stroke-linecap: round; }
  .horn { fill: #ffffff; stroke: #46545c; stroke-width: 1; }
  .brake { fill: none; stroke: #e0721a; stroke-width: 2.2; stroke-dasharray: 5 4; }
  .guide { fill: none; stroke: #586472; stroke-width: 1.3; stroke-dasharray: 3 4; }
  .ground { stroke: #586472; stroke-width: 1.5; }
  .badge { fill: #16202a; } .badge-t { fill: #ffffff; font-size: 11px; font-weight: 700; }
</style>"""

ARROW = ('<defs><marker id="a" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" '
         'markerHeight="7" orient="auto"><path d="M0 0 L8 4 L0 8 Z" class="ah"/></marker></defs>')

# ---- (a) the loop -----------------------------------------------------------------
loop = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 720 196" width="720" height="196">
%s %s
<rect x="10" y="30" width="180" height="120" rx="8" class="frame"/>
<text x="100" y="58" class="lab b mid">Laptop</text>
<text x="100" y="82" class="cap mid">6-DOF parafoil model</text>
<text x="100" y="100" class="cap mid">wind field</text>
<text x="100" y="118" class="cap mid">sensor noise and bias</text>
<rect x="330" y="30" width="170" height="120" rx="8" class="frame-mcu"/>
<text x="415" y="58" class="lab b mid">NodeMCU (ESP8266)</text>
<text x="415" y="82" class="cap mid">merged algorithm</text>
<text x="415" y="100" class="cap mid">single precision</text>
<text x="415" y="118" class="cap mid">80 kB RAM, no FPU</text>
<rect x="580" y="30" width="130" height="120" rx="8" class="frame"/>
<text x="645" y="58" class="lab b mid">Two servos</text>
<text x="645" y="82" class="cap mid">left and right</text>
<text x="645" y="100" class="cap mid">brake lines</text>
<path d="M190 66 H326" class="flow" marker-end="url(#a)"/>
<text x="260" y="44" class="cap mid">position, GNSS velocity,</text>
<text x="260" y="58" class="cap mid">heading, gyro rate</text>
<path d="M330 118 H194" class="flow" marker-end="url(#a)"/>
<text x="260" y="136" class="cap mid">turn command</text>
<path d="M500 90 H576" class="flow" marker-end="url(#a)"/>
<text x="538" y="80" class="cap mid">brake angle</text>
<text x="260" y="178" class="lab mid">USB serial, one exchange every 0.05 s</text>
</svg>""" % (STYLE, ARROW)

# ---- (b), (c) the prop ------------------------------------------------------------


def badge(x, y, n):
    return ('<circle cx="%d" cy="%d" r="10" class="badge"/>'
            '<text x="%d" y="%d" class="badge-t mid">%d</text>' % (x, y, x, y + 4, n))


def label(x, y, lines):
    out = ['<text x="%d" y="%d" class="lab b">%s</text>' % (x, y, lines[0])]
    for k, s in enumerate(lines[1:]):
        out.append('<text x="%d" y="%d" class="cap">%s</text>' % (x, y + 15 * (k + 1), s))
    return "".join(out)


def mini_servo(x, y, side):
    sx = x - 4 if side == "L" else x + 24
    return ('<rect x="%d" y="%d" width="20" height="26" rx="3" class="servo"/>'
            '<line x1="%d" y1="%d" x2="%d" y2="%d" class="arm"/>'
            '<circle cx="%d" cy="%d" r="3" class="horn"/>' % (x, y, sx, y + 10, sx, y - 9, sx, y + 10))


exploded = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="10 40 400 385" width="400" height="385">
%s %s
<g transform="translate(34 0)">
<path d="M145 70 Q250 30 355 70 L350 88 Q250 50 150 88 Z" class="canopy"/>
<line x1="166" y1="118" x2="166" y2="226" class="stick"/><line x1="334" y1="118" x2="334" y2="226" class="stick"/>
<path d="M166 84 V112" class="guide" marker-end="url(#a)"/><path d="M334 84 V112" class="guide" marker-end="url(#a)"/>
%s %s
<rect x="204" y="300" width="42" height="11" rx="2" class="bb"/>
<rect x="254" y="300" width="50" height="11" rx="2" class="board"/>
<path d="M225 314 V330" class="guide" marker-end="url(#a)"/><path d="M279 314 V330" class="guide" marker-end="url(#a)"/>
<rect x="168" y="334" width="164" height="10" rx="2" class="lid"/>
<rect x="172" y="344" width="156" height="66" class="box"/>
<path d="M166 230 V360" class="guide" marker-end="url(#a)"/><path d="M334 230 V360" class="guide" marker-end="url(#a)"/>
<path d="M150 284 V352" class="guide" marker-end="url(#a)"/><path d="M350 284 V352" class="guide" marker-end="url(#a)"/>
<line x1="130" y1="410" x2="370" y2="410" class="ground"/>
</g>
%s %s %s %s %s %s %s %s %s %s
</svg>""" % (STYLE, ARROW, mini_servo(140, 258, "L"), mini_servo(340, 258, "R"),
             badge(30, 62, 5), label(48, 66, ["Canopy", "cloth or card,", "40 &#215; 15 cm"]),
             badge(30, 150, 4), label(48, 154, ["Two sticks", "skewers, taped", "to the side walls"]),
             badge(30, 248, 3), label(48, 252, ["Two servos", "outside the walls,", "arms up"]),
             badge(30, 306, 2), label(48, 310, ["NodeMCU +", "breadboard,", "taped on the lid"]),
             badge(30, 370, 1), label(48, 374, ["Box, lid on", "the payload"]))

assembled = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="412 40 418 385" width="418" height="385">
%s
<line x1="520" y1="380" x2="520" y2="124" class="stick"/><line x1="700" y1="380" x2="700" y2="124" class="stick"/>
<path d="M455 120 Q610 70 765 120 L759 140 Q610 90 461 140 Z" class="canopy"/>
<rect x="526" y="324" width="168" height="10" rx="2" class="lid"/>
<rect x="530" y="334" width="160" height="86" class="box"/>
<rect x="566" y="314" width="40" height="10" rx="2" class="bb"/>
<rect x="614" y="314" width="44" height="10" rx="2" class="board"/>
<rect x="506" y="340" width="20" height="26" rx="3" class="servo"/>
<rect x="694" y="340" width="20" height="26" rx="3" class="servo"/>
<line x1="502" y1="350" x2="502" y2="331" class="arm"/><circle cx="502" cy="350" r="3" class="horn"/>
<line x1="718" y1="350" x2="718" y2="331" class="arm"/><circle cx="718" cy="350" r="3" class="horn"/>
<line x1="463" y1="138" x2="502" y2="331" class="brake"/>
<line x1="757" y1="138" x2="718" y2="331" class="brake"/>
<line x1="430" y1="420" x2="790" y2="420" class="ground"/>
<text x="474" y="250" class="lab end">left brake</text><text x="474" y="264" class="lab end">line</text>
<text x="748" y="250" class="lab">right brake</text><text x="748" y="264" class="lab">line</text>
<text x="610" y="160" class="cap mid">canopy taped on the stick tops</text>
<text x="610" y="306" class="cap mid">NodeMCU + breadboard</text>
</svg>""" % STYLE

os.makedirs(SVG_DIR, exist_ok=True)
for name, svg in (("hil_loop", loop), ("prop_exploded", exploded), ("prop_assembled", assembled)):
    path = os.path.join(SVG_DIR, name + ".svg")
    open(path, "w", encoding="utf-8").write(svg)
    w, h = (int(v) for v in svg.split('width="')[1].split('"')[0:1] + svg.split('height="')[1].split('"')[0:1])
    if os.path.exists(EDGE):
        # Render under the temp folder, each call with its own profile so that one
        # headless Edge does not hand the job to another still shutting down.
        tmp = os.environ.get("PAPERFIG_TMP", tempfile.gettempdir())
        html = os.path.join(tmp, "paperfig_%s.html" % name)
        shot = os.path.join(tmp, "paperfig_%s.png" % name)
        prof = os.path.join(tmp, "paperfig_profile_%s" % name)
        open(html, "w", encoding="utf-8").write(
            '<html><body style="margin:0;background:#fff">%s</body></html>' % svg)
        for _ in range(5):
            subprocess.run([EDGE, "--headless", "--disable-gpu", "--hide-scrollbars",
                            "--user-data-dir=" + prof, "--force-device-scale-factor=3",
                            "--window-size=%d,%d" % (w, h), "--screenshot=" + shot,
                            "file:///" + html.replace("\\", "/")],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120, cwd=tmp)
            time.sleep(2)
            if os.path.exists(shot):
                break
        png = os.path.abspath(os.path.join(PNG_DIR, name + ".png"))
        shutil.move(shot, png)
        os.remove(html)
        shutil.rmtree(prof, ignore_errors=True)
        print("wrote", png)
    else:
        print("wrote", path, "(Edge not found: render the SVG to PNG by hand)")
