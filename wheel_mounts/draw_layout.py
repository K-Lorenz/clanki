"""Draw the dimensions and load path of one wheel mount. Run with matplotlib."""

from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, FancyBboxPatch, FancyArrowPatch

ROOT = Path(__file__).resolve().parent
INK = "#172b3b"
MUTED = "#455b6d"
BLUE = "#4e8cc6"
ORANGE = "#c76621"
GREEN = "#39806c"
PAPER = "#f6f8fa"


def block(ax, x0, x1, y0, y1, color, **props):
    ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, facecolor=color,
                           edgecolor=INK, lw=0.85, **props))


def callout(ax, label, target, position, color=INK):
    ax.annotate(label, xy=target, xytext=position, color=color, size=9.5,
                ha="center", va="center", linespacing=1.35,
                arrowprops=dict(arrowstyle="-", color=color, lw=1.0, shrinkA=4, shrinkB=4))


def dimension(ax, x0, x1, y0, label):
    ax.add_patch(FancyArrowPatch((x0, y0), (x1, y0), arrowstyle="<->",
                                color=MUTED, mutation_scale=10, lw=0.9))
    ax.text((x0+x1)/2, y0-2.7, label, color=MUTED, size=8.5, ha="center", va="top")


fig = plt.figure(figsize=(14, 6.8), facecolor=PAPER)
fig.text(.045, .932, "Clanki | Bearing-supported wheel mount", color=INK, size=23, weight="bold")
fig.text(.046, .881, "One 60 mm wheel module  •  Dimensions in mm  •  Section through the axle",
         color=MUTED, size=11.5)
left = fig.add_axes((.043, .20, .608, .64), facecolor=PAPER)
left.set(xlim=(-86, 88), ylim=(-43, 48), aspect="equal")
left.axis("off")

for y0, y1 in [(-23,-10), (10,23)]:
    block(left, 0, 9, y0, y1, BLUE)
    block(left, 29, 38, y0, y1, BLUE)
    block(left, 38, 41.5, y0, y1, "#a4c7e6")
for y0, y1 in [(-11,-4), (4,11)]:
    block(left, 0.15, 7.15, y0, y1, "#b3c2cf")
    block(left, 30.85, 37.85, y0, y1, "#b3c2cf")
    for xc in (3.65, 34.35):
        left.add_patch(Circle((xc, (y0+y1)/2), 1.65, color="#556c81", zorder=4))
for y0, y1 in [(-24,-9.6), (9.6,37)]:
    block(left, -3, 0, y0, y1, "#84929e")
for y0, y1 in [(-19,-14), (14,19)]:
    block(left, 9, 29, y0, y1, "#a2abb2")
    left.plot([-6, 43], [(y0+y1)/2]*2, color=INK, lw=1.0, zorder=5)
for x0,x1 in [(7.15,10.15), (27.85,30.85), (37.85,42.85), (-4.85,.15)]:
    block(left, x0, x1, -5.25, 5.25, "#9ba9b5")
for x0,x1 in [(10.15,17.65), (20.35,27.85)]:
    block(left, x0, x1, -8.0, 8.0, "#657b8c")
block(left, -14.05, 56.0, -4, 4, "#ccd2da", zorder=5)
for x0,x1,r in [(-14.05,-9.05,12.7),(-9.05,-4.85,7),(42.85,47.05,7),(47.05,52.05,12.7)]:
    for y0,y1 in [(-r,-4), (4,r)]:
        block(left, x0, x1, y0, y1, "#a1aeb7")

block(left, -42, -37.75, -9.98, 9.98, "#9eaeb9")
block(left, -76, -42, -12.4, 12.4, "#384959")
block(left, -37.75, -27.45, -14.5, 14.5, "#eab681")
block(left, -24.35, -14.05, -14.5, 14.5, "#eab681")
block(left, -27.45, -24.35, -10.0, 10.0, ORANGE)
block(left, 52.05, 58.55, -26.65, 26.65, BLUE)
for sign in (-1, 1):
    block(left, 58.55, 76.05, *sorted((sign*22,sign*26.65)), BLUE)
    block(left, 52.05, 76.05, *sorted((sign*26.65,sign*30)), "#35404c")

left.hlines(0,-84,83,linestyle=(0,(7,4)),color=MUTED,lw=.65,zorder=6,alpha=.7)
callout(left, "C044 servo", (-59,12), (-67,25))
callout(left, "Oldham coupling", (-26,10), (-26,25), ORANGE)
callout(left, "Chassis side panel", (-1.5,31), (-2,44))
callout(left, "Two 608 bearings", (34.35,8.5), (29,37))
callout(left, "8 mm steel axle", (18,3), (14,-37))
callout(left, "Metal hub", (49.0,9), (57,42))
callout(left, "TPU tire and\naxle wheel core", (67,27), (78,37))
left.annotate("Floor reaction", xy=(66,-29.5), xytext=(66,-40), ha="center", va="top",
              color=GREEN, size=8.5, weight="bold", arrowprops=dict(arrowstyle="->",color=GREEN,lw=2))
dimension(left, 0, 41.5, -25.5, "41.5 from panel to keeper face")

right = fig.add_axes((.668,.236,.30,.57), facecolor=PAPER)
right.set(xlim=(-61,40),ylim=(-35,39),aspect="equal")
right.axis("off")
right.text(-59,35,"Panel holes",size=13,weight="bold",color=INK)
right.add_patch(FancyBboxPatch((-25,-23),50,46,boxstyle="round,pad=0,rounding_size=5",
                               ec=BLUE,fc="#e7f0f9",lw=1.0))
right.add_patch(Circle((0,0),9.7,ec=INK,fc="white",lw=1.1))
right.text(0,0,"Ø19–19.6",color=INK,ha="center",va="center",size=7.8)
for a in (-18,18):
    for b in (-16.5,16.5):
        right.add_patch(Circle((a,b),2.75,ec=INK,fc=BLUE,lw=0.8))
for a in (-45,31):
    for b in (-18.5,18.5):
        right.add_patch(Circle((a,b),2.75,ec=INK,fc="white",lw=1.0))
right.text(-58,-30,"●  M5 carrier bolts: 36 × 33 pattern", size=9, color=INK)
right.text(-58,-35,"○  Servo cradle standoffs: 76 × 37 pattern", size=9, color=INK)

fig.text(.045,.133,"LOAD PATH",size=10,weight="bold",color=GREEN)
fig.text(.148,.133,"Tire → wheel core → metal hub → steel axle → two bearings → chassis",size=11,color=INK)
fig.text(.045,.076,"DRIVE PATH",size=10,weight="bold",color=ORANGE)
fig.text(.148,.076,"Servo horn → floating coupling → inboard metal hub → steel axle → wheel",size=11,color=INK)
fig.savefig(ROOT / "wheel_mount_layout.png", dpi=150, facecolor=PAPER)
