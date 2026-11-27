# -*- coding: utf-8 -*-
"""生成 Q2 讲解用图 2：换观察者（同一场景，两种视角）。"""
import os
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Rectangle, Circle

plt.rcParams['axes.unicode_minus'] = False


def setup_font():
    """优先用系统中文字体；找不到就退回 DejaVu（中文会缺字）。"""
    for path in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                 '/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc',
                 '/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc'):
        if os.path.exists(path):
            try:
                fm.fontManager.addfont(path)
            except Exception:
                pass
    available = {f.name for f in fm.fontManager.ttflist}
    for name in ('Noto Sans CJK SC', 'Noto Sans CJK JP',
                 'Droid Sans Fallback', 'DejaVu Sans'):
        if name in available:
            plt.rcParams['font.sans-serif'] = [name]
            return


setup_font()
HERE = os.path.dirname(os.path.abspath(__file__))

C_BASE, C_GRIP, C_OBJ, C_TEXT = '#3D5A80', '#E8883C', '#3F9E63', '#243447'
BOX = dict(boxstyle='round,pad=0.18', fc='white', ec='none', alpha=0.95)
XLIM, YLIM = (-1.05, 5.15), (-1.00, 2.95)

P_G = (2.55, 1.55)          # 夹爪在底盘系里的位置
P_O = (3.95, 0.55)          # 物体在底盘系里的位置
ANG = math.radians(35.0)    # 夹爪相对底盘的朝向
CENTER = (3.15, 1.10)       # 图 ② 里把夹爪画在哪

fig, axes = plt.subplots(1, 2, figsize=(15, 5.8), dpi=200)
fig.patch.set_facecolor('white')


def arrow(ax, p, q, color, lw=1.8, ls='solid', ms=14, alpha=1.0):
    ax.annotate('', xy=q, xytext=p,
                arrowprops=dict(arrowstyle='-|>', color=color, lw=lw,
                                linestyle=ls, shrinkA=0, shrinkB=0,
                                mutation_scale=ms, alpha=alpha))


def frame(ax, o, ang, scale, xlabel, ylabel, color, lw=2.0, alpha=1.0, dashed=False):
    """画一个坐标系：原点 + x/y 两根箭头 + 轴名。"""
    c, s = math.cos(ang), math.sin(ang)
    ex = (o[0] + scale * c, o[1] + scale * s)
    ey = (o[0] - scale * s, o[1] + scale * c)
    ls = (0, (4, 3)) if dashed else 'solid'
    arrow(ax, o, ex, color, lw=lw, ls=ls, alpha=alpha)
    arrow(ax, o, ey, color, lw=lw, ls=ls, alpha=alpha)
    ax.text(ex[0] + 0.18 * (c + s), ex[1] + 0.18 * (s - c), xlabel,
            color=color, fontsize=10.5, ha='center', va='center',
            alpha=min(1.0, alpha + 0.2), bbox=BOX)
    ax.text(ey[0] - 0.18 * (c + s), ey[1] + 0.18 * (c - s), ylabel,
            color=color, fontsize=10.5, ha='center', va='center',
            alpha=min(1.0, alpha + 0.2), bbox=BOX)
    ax.add_patch(Circle(o, 0.06, facecolor=color, edgecolor='white',
                        lw=1.2, zorder=6, alpha=alpha))


def obj_marker(ax, p, size=0.24, label_dy=-0.33):
    ax.add_patch(Rectangle((p[0] - size/2, p[1] - size/2), size, size,
                           facecolor=C_OBJ, edgecolor='white', lw=1.4, zorder=5))
    ax.text(p[0], p[1] + label_dy, '物体', color=C_OBJ, fontsize=10.5,
            ha='center', va='center')


# ---------------- ① 站在底盘上看 ----------------
ax = axes[0]
ax.set_aspect('equal', adjustable='datalim')
ax.set_xlim(*XLIM); ax.set_ylim(*YLIM); ax.axis('off')
ax.text(0.0, 1.12, '① 站在底盘上看', fontsize=15.5, color=C_TEXT,
        fontweight='medium', va='bottom', transform=ax.transAxes)
ax.text(0.0, 1.045, '夹爪在一个位置，物体在另一个位置', fontsize=10.5,
        color='#6B7684', va='top', transform=ax.transAxes)

frame(ax, (0, 0), 0.0, 1.05, 'x_b', 'y_b', C_BASE)
ax.text(0.05, -0.40, 'base_footprint', color=C_BASE, fontsize=10.5,
        ha='center', va='center', bbox=BOX)

frame(ax, P_G, ANG, 0.85, 'x_g', 'y_g', C_GRIP)
ax.text(P_G[0] + 0.62, P_G[1] - 0.28, 'gripper_link', color=C_GRIP,
        fontsize=10.5, ha='left', va='center', bbox=BOX)

arrow(ax, (0, 0), P_G, C_BASE, lw=1.5, ls=(0, (5, 3)), ms=12)
ax.text(1.02, 1.06, r'$t_{link}$', color=C_BASE, fontsize=13.5, ha='center', bbox=BOX)

arrow(ax, (0, 0), P_O, C_BASE, lw=1.5, ls=(0, (5, 3)), ms=12)
ax.text(1.96, 0.50, r'$t_{obj}$', color=C_BASE, fontsize=13.5, ha='center', bbox=BOX)

arrow(ax, P_G, P_O, C_OBJ, lw=2.2, ls=(0, (2.4, 2.2)), ms=15)
ax.text(4.10, 1.62, '这个怎么算？', color=C_OBJ, fontsize=11.5,
        ha='center', va='center', bbox=BOX)
obj_marker(ax, P_O)

# ---------------- ② 站在夹爪上看 ----------------
ax = axes[1]
ax.set_aspect('equal', adjustable='datalim')
ax.set_xlim(*XLIM); ax.set_ylim(*YLIM); ax.axis('off')
ax.text(0.0, 1.12, '② 站到夹爪上看', fontsize=15.5, color=C_TEXT,
        fontweight='medium', va='bottom', transform=ax.transAxes)
ax.text(0.0, 1.045, '夹爪成了原点，底盘反而斜过来', fontsize=10.5,
        color='#6B7684', va='top', transform=ax.transAxes)

c, s = math.cos(-ANG), math.sin(-ANG)


def to_view(p):
    """把底盘系里的点，搬到“夹爪为原点”的视角里。"""
    dx, dy = p[0] - P_G[0], p[1] - P_G[1]
    return (CENTER[0] + c * dx - s * dy, CENTER[1] + s * dx + c * dy)


G_BASE = to_view((0.0, 0.0))
G_OBJ = to_view(P_O)

frame(ax, CENTER, 0.0, 1.05, 'x_g', 'y_g', C_GRIP)
ax.text(CENTER[0] - 0.14, CENTER[1] + 0.52, 'gripper_link（原点）',
        color=C_GRIP, fontsize=10.5, ha='right', va='center', bbox=BOX)

frame(ax, G_BASE, -ANG, 0.95, 'x_b', 'y_b', C_BASE, lw=1.5, alpha=0.65, dashed=True)
ax.text(G_BASE[0] - 0.05, G_BASE[1] - 0.50, '原来的底盘系（斜着看）',
        color=C_BASE, fontsize=9.8, ha='center', va='center', alpha=0.9, bbox=BOX)

arrow(ax, CENTER, G_OBJ, C_OBJ, lw=2.4, ms=16)
mid = ((CENTER[0] + G_OBJ[0]) / 2, (CENTER[1] + G_OBJ[1]) / 2)
ax.text(mid[0] - 0.20, mid[1] + 0.12, r'$R_{link}^{T}\,(t_{obj}-t_{link})$',
        color=C_OBJ, fontsize=13.5, ha='right', va='center', bbox=BOX)
obj_marker(ax, G_OBJ)

fig.text(0.5, 0.055, '物体没动，是观察者动了 —— 同一个场景，两种坐标',
         ha='center', va='center', fontsize=13.5, color='#4A5563')

plt.subplots_adjust(left=0.015, right=0.985, top=0.845, bottom=0.155, wspace=0.03)
plt.savefig(os.path.join(HERE, 'q2_view.png'), facecolor='white')
print('saved q2_view.png')
