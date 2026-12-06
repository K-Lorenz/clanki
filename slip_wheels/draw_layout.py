"""Draw the assembly section and the template for the two chassis slots."""

from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyArrowPatch

ROOT = Path(__file__).resolve().parent
PAPER = "#f6f7fa"
INK = "#1c2a3a"
MUTED = "#4e6174"
FRAME = "#acb8c5"
HOLDER = "#acc9e2"
CORE = "#4485b8"
AXLE = "#a56b3d"
KEY = "#b87336"


def block(ax, x0, x1, y0, y1, color, **props):
    ax.add_patch(Rectangle((x0,y0), x1-x0, y1-y0, facecolor=color,
                           edgecolor=INK, lw=.85, **props))


def callout(ax, label, dest, text, color=INK):
    ax.annotate(label, xy=dest, xytext=text, ha="center", va="center", fontsize=9.7, color=color,
                linespacing=1.30, arrowprops={"arrowstyle":"-", "lw":1, "color":color,
                                             "shrinkA":4, "shrinkB":4})


def dim(ax, a, b, text, position, rotation=0):
    ax.add_patch(FancyArrowPatch(a,b,arrowstyle="<->",color=MUTED,mutation_scale=9,lw=1))
    ax.text(*position,text,ha="center",va="center",fontsize=9,color=MUTED,rotation=rotation)


fig = plt.figure(figsize=(14,7), facecolor=PAPER)
fig.text(.042,.926,"Clanki | Printed wheel mount",fontsize=25,weight="bold",color=INK)
fig.text(.044,.875,"60 mm wheel  •  Two printed sliding journals  •  Stock Feetech horn and screws",
         fontsize=11.6,color=MUTED)

left = fig.add_axes((.043,.18,.60,.66),facecolor=PAPER)
left.set(xlim=(-88,55),ylim=(-40,67),aspect="equal")
left.axis("off")
block(left,-68,37,33.5,41.5,HOLDER)
block(left,-83,-44,41.5,45.5,FRAME,zorder=2)
block(left,-63,-55,41.5,55.8,HOLDER,zorder=3)
block(left,-66,-51.5,45.8,50.2,KEY,zorder=4)

for x0,x1 in [(-9.3,-1.3),(25.3,33.3)]:
    for z0,z1 in [(-13.5,-8.3),(8.3,33.5)]:
        block(left,x0,x1,z0,z1,HOLDER)
    block(left,x0,x1,33.5,50.5,HOLDER,zorder=3)
    block(left,x0-3,x1+3.4,42,46.4,KEY,zorder=4)
for x0,x1 in [(-1.3,-.5),(24.5,25.3)]:
    for z0,z1 in [(-11.5,-8.3),(8.3,11.5)]:
        block(left,x0,x1,z0,z1,HOLDER)

block(left,0,6.5,-27,27,CORE)
block(left,6.5,24,-11.1,11.1,CORE)
for sign in (-1,1):
    block(left,6.5,24,*sorted((sign*22,sign*27)),CORE)
    block(left,0,24,*sorted((sign*27,sign*30)),"#374250")
block(left,-10,40,-8,8,AXLE,zorder=3)
block(left,-13,-10,-1.7,1.7,AXLE,zorder=3)
for z0,z1 in [(-11,-6.4),(6.4,11)]:
    block(left,33.6,36,z0,z1,KEY,zorder=4)

block(left,-54.2,-19.2,-12.3,12.3,"#344555")
block(left,-20,-17.5,-10,10,FRAME,zorder=3)
for z0,z1 in [(-13.6,-2.1),(2.1,13.6)]:
    block(left,-17.5,-10.5,z0,z1,"#e9b97d",zorder=2)
left.plot([-21,-21,-17.2], [12.5,33.5,41.5], color=MUTED, lw=1.3, linestyle="--")
left.hlines(0,-62,43,color=MUTED,linestyle=(0,(5,4)),lw=.7,zorder=5)

callout(left,"Flat frame deck",(-75,44),(-76,58))
callout(left,"Printed frame key",(-57,48),(-46,61),"#8e4c1f")
callout(left,"Shared roof",(14,39),(11,58))
callout(left,"Two printed cheeks",(29,20),(37,57))
callout(left,"C044 servo",(-39,-11),(-49,-26))
callout(left,"Stock horn and\nprinted drive adapter",(-14,-10),(-27,-34))
callout(left,"Keyed axle",(4,-4),(6,-37))
callout(left,"TPU tire",(18,-29),(31,-35))
callout(left,"Printed axle clip",(35,8.5),(43,23))

right = fig.add_axes((.666,.23,.293,.54),facecolor=PAPER)
right.set(xlim=(-36,45),ylim=(-41,44),aspect="equal")
right.axis("off")
right.text(-33,40,"Frame connection",fontsize=13.7,weight="bold",color=INK)
block(right,-32,0,-31,31,"#e3eaf1")
right.plot([0,0],[-32,33],color=INK,lw=1.25,linestyle="--")
for y in (-19,19):
    block(right,-19.34,-10.66,y-6.34,y+6.34,"white")
    right.hlines(y,-24,36,linestyle=":",color=MUTED,lw=.7)
dim(right,(26,-19),(26,19),"38 mm",(32,0),90)
dim(right,(-15,-29),(0,-29),"15 mm",(-7.5,-35))
right.text(3,29,"Deck ends here",fontsize=9,color=INK)
right.text(3,-30,"Wheel side →",fontsize=9,color=INK)
right.text(-32,-40,"Two 8.7 × 12.7 mm slots in a flat deck",fontsize=9.2,color=INK)

fig.text(.045,.107,"SUPPORT",fontsize=9.6,weight="bold",color=CORE)
fig.text(.128,.107,"Wheel → printed axle → two cheeks → roof → chassis",fontsize=10.4,color=INK)
fig.text(.045,.056,"DRIVE",fontsize=9.6,weight="bold",color=KEY)
fig.text(.128,.056,"C044 → metal horn → drive adapter → keyed axle → wheel",fontsize=10.4,color=INK)
fig.savefig(ROOT / "printed_wheel_mount.png",dpi=150,facecolor=PAPER)
