# -*- coding: utf-8 -*-
"""生成 Q2 讲解用图 1：关节链（base_footprint → objects_link）。"""
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import FancyBboxPatch, Circle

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

C_MOVE, C_PRIS, C_FIX = '#E8883C', '#3F9E63', '#B9C2CF'
C_LINK, C_EDGE, C_TEXT = '#F7FAFD', '#8A97A8', '#243447'
C_GRIP = '#E6F2EA'

rows = [
    ('base_footprint', 'base_joint', 'fixed', ''),
    ('base_link', 'lift_base_joint', 'fixed', ''),
    ('lift_base_link', 'lift_joint', 'prismatic', '0~0.44 m'),
    ('lift_link', 'arm_base_joint', 'fixed', ''),
    ('arm_base_link', 'joint1', 'revolute', '+X'),
    ('arm1_link', 'joint2', 'revolute', '-Y'),
    ('arm2_link', 'joint3', 'revolute', '+Y'),
    ('arm3_link', 'joint4', 'revolute', '+X'),
    ('arm4_link', 'joint5', 'revolute', '-Y'),
    ('arm5_link', 'joint6', 'revolute', '+Z'),
    ('arm6_link', 'gripper_joint', 'fixed', ''),
    ('gripper_link', 'object_joint', 'fixed', ''),
    ('objects_link', None, None, ''),
]

fig, ax = plt.subplots(figsize=(16, 4.6), dpi=200)
ax.set_xlim(0, 16); ax.set_ylim(0.55, 5.15); ax.axis('off')
fig.patch.set_facecolor('white')

x0, x1 = 0.78, 15.22
xs = [x0 + i * (x1 - x0) / (len(rows) - 1) for i in range(len(rows))]
Y = 2.45
BW, BH = 0.96, 0.52


def split_name(name):
    i = name.rfind('_')
    if i <= 0 or len(name) <= 8:
        return name
    return name[:i + 1] + '\n' + name[i + 1:]


for x, (link, jn, jt, detail) in zip(xs, rows):
    fc = C_GRIP if link in ('gripper_link', 'objects_link') else C_LINK
    ax.add_patch(FancyBboxPatch((x - BW/2, Y - BH/2), BW, BH,
                                boxstyle='round,pad=0.015,rounding_size=0.10',
                                linewidth=1.4, edgecolor=C_EDGE,
                                facecolor=fc, zorder=3))
    ax.text(x, Y, split_name(link), ha='center', va='center',
            fontsize=9.2, color=C_TEXT, zorder=4, linespacing=1.15)

badge = 0
for i, (link, jn, jt, detail) in enumerate(rows):
    if jn is None:
        continue
    xa, xb = xs[i] + BW/2 + 0.01, xs[i + 1] - BW/2 - 0.01
    if jt == 'fixed':
        ax.annotate('', xy=(xb, Y), xytext=(xa, Y),
                    arrowprops=dict(arrowstyle='-|>', color=C_FIX, lw=1.3,
                                    linestyle=(0, (2.5, 2.2)), shrinkA=0, shrinkB=0))
        col = '#7C8794'
    elif jt == 'prismatic':
        ax.annotate('', xy=(xb, Y), xytext=(xa, Y),
                    arrowprops=dict(arrowstyle='-|>', color=C_PRIS, lw=3.6,
                                    shrinkA=0, shrinkB=0))
        col = C_PRIS
    else:
        ax.annotate('', xy=(xb, Y), xytext=(xa, Y),
                    arrowprops=dict(arrowstyle='-|>', color=C_MOVE, lw=2.6,
                                    shrinkA=0, shrinkB=0))
        col = C_MOVE

    xm = (xa + xb) / 2
    ax.text(xm, Y + 0.08, jn, rotation=90, ha='center', va='bottom',
            fontsize=8.8, color=col, zorder=6)

    if jt != 'fixed':
        badge += 1
        ax.add_patch(Circle((xm, Y - 0.40), 0.155, facecolor=col,
                            edgecolor='white', lw=1.2, zorder=6))
        ax.text(xm, Y - 0.40, str(badge), ha='center', va='center',
                fontsize=9, color='white', fontweight='bold', zorder=7)
        if detail:
            ax.text(xm, Y - 0.70, detail, ha='center', va='center',
                    fontsize=7.6, color=col, zorder=6)

ax.text(0.78, 4.72, 'Q2 只需要这一条链：base_footprint → objects_link',
        fontsize=16, color=C_TEXT, fontweight='medium')
ax.text(0.78, 4.36, '13 个连杆、12 个关节，其中 7 个可动（升降 1 个 + 六轴 6 个）',
        fontsize=11.5, color='#6B7684')

ax.annotate('题二输出：objects_link\n在 base_footprint 下的位姿',
            xy=(xs[-1], Y + 0.30), xytext=(xs[-1] - 0.15, 3.62),
            ha='center', va='center', fontsize=9.5, color='#4A5563',
            arrowprops=dict(arrowstyle='-', color='#8A97A8', lw=1.1,
                            connectionstyle='arc3,rad=0.2'))

items = [('固定 fixed（5 个）', C_FIX, (0, (2.5, 2.2)), 1.4),
         ('转动 revolute（6 个）', C_MOVE, 'solid', 2.6),
         ('移动 prismatic（1 个）', C_PRIS, 'solid', 3.6)]
for k, (lab, c, ls, lw) in enumerate(items):
    x = 0.78 + k * 3.4
    ax.plot([x, x + 0.55], [1.05, 1.05], color=c, lw=lw, linestyle=ls)
    ax.text(x + 0.70, 1.05, lab, fontsize=10, va='center', color='#4A5563')

plt.tight_layout(pad=0.15)
plt.savefig(os.path.join(HERE, 'q2_chain.png'), facecolor='white')
print('saved q2_chain.png')
