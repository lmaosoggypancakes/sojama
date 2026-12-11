"""Latency diagram for the video (Optimization 2, 3:40-4:00).

Where the anti-noise's ~2 ms goes, from the reference mic to the ear, and the race it
runs against the noise's own path. Numbers:
  - 8-sample DMA blocks in and out: 2 x 0.17 ms = 0.33 ms, processing inside that (main.c)
  - ~2 ms total: the speaker -> error mic delay measured at calibration (path_delay,
    ~99 samples). It passes through the same stages (buffers, codec filters, speaker,
    air), so it is also the anti-noise's latency; the codec / speaker / air share is
    that total minus the buffers, not measured on its own.
  - 2 ms of sound in air = 343 m/s x 2 ms = ~70 cm.
Run: python3 docs/video/latency_diagram.py  ->  docs/video/latency_diagram.png
"""
import os

import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

plt.rcParams.update({"font.weight": "bold", "font.size": 12})

TOTAL_MS = 2.06          # 99 samples at 48 kHz
BUF_MS = 16 / 48.0       # 2 blocks of 8 samples
DIGITAL = "#4a76a8"
ANALOG = "#8c8c8c"
NOISE = "#e05555"

fig = plt.figure(figsize=(16, 8.2), dpi=150)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 16)
ax.set_ylim(0, 8.2)
ax.axis("off")

ax.text(8, 7.75, "Anti-noise latency: about 2 ms from reference mic to ear",
        ha="center", va="center", fontsize=20)


def box(x, y, w, h, text, color, sub=None):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.03,rounding_size=0.12",
                                fc=color, ec="black", lw=1.2, alpha=0.9))
    ax.text(x + w / 2, y + h / 2 + (0.17 if sub else 0), text, ha="center", va="center",
            color="white", fontsize=12.5)
    if sub:
        ax.text(x + w / 2, y + h / 2 - 0.24, sub, ha="center", va="center", color="white",
                fontsize=10.5)


def arrow(x0, y0, x1, y1, color="black", style="-|>", lw=2.0, ls="-"):
    ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), arrowstyle=style, mutation_scale=18,
                                 color=color, lw=lw, linestyle=ls))


# The anti-noise chain.
y, h = 5.0, 1.1
stages = [
    ("Reference\nmic", ANALOG, None),
    ("Codec ADC", ANALOG, "filter"),
    ("Input DMA\nbuffer", DIGITAL, "8 samples"),
    ("FxLMS\n(CPU)", DIGITAL, "in the block"),
    ("Output DMA\nbuffer", DIGITAL, "8 samples"),
    ("Codec DAC", ANALOG, "filter"),
    ("Speaker", ANALOG, None),
    ("Air", ANALOG, None),
    ("Error\nmic (ear)", ANALOG, None),
]
w, gap, x0 = 1.38, 0.32, 0.35
xs = [x0 + i * (w + gap) for i in range(len(stages))]
for x, (text, color, sub) in zip(xs, stages):
    box(x, y, w, h, text, color, sub)
for a, b in zip(xs[:-1], xs[1:]):
    arrow(a + w, y + h / 2, b, y + h / 2)

# Colour key: what is digital (known) and what is the rest (measured total minus it).
ky = y + h + 0.55
ax.add_patch(plt.Rectangle((3.0, ky - 0.17), 0.34, 0.34, fc=DIGITAL, ec="black"))
ax.text(3.45, ky, "buffers + processing: 0.33 ms", va="center", color=DIGITAL, fontsize=13)
ax.add_patch(plt.Rectangle((8.4, ky - 0.17), 0.34, 0.34, fc=ANALOG, ec="black"))
ax.text(8.85, ky, "mics, codec filters, speaker, air: ~1.7 ms", va="center",
        color="#5c5c5c", fontsize=13)

# The noise's own path, racing the chain.
ax.text(0.35 + w / 2, 3.55, "Noise\n(snore)", ha="center", va="center", color=NOISE, fontsize=14)
arrow(0.35 + w / 2, 3.95, 0.35 + w / 2, y - 0.05, color=NOISE)
arrow(0.35 + w + 0.15, 3.55, xs[8] + w / 2, 3.55, color=NOISE, ls="--")
arrow(xs[8] + w / 2, 3.55, xs[8] + w / 2, y - 0.05, color=NOISE)
ax.text(8.2, 3.85, "the noise's own path through the air to the ear", ha="center",
        va="center", color=NOISE, fontsize=13)
ax.text(8.2, 3.22, "random noise: must take longer than ~2 ms (about 70 cm of air)   |   "
        "periodic snoring: predicted from earlier cycles", ha="center", va="center",
        color="black", fontsize=11.5)

# Where the 2 ms goes, to scale.
bx, bw, by, bh = 1.5, 13.0, 1.15, 0.6
scale = bw / TOTAL_MS
ax.add_patch(plt.Rectangle((bx, by), BUF_MS * scale, bh, fc=DIGITAL, ec="black"))
ax.add_patch(plt.Rectangle((bx + BUF_MS * scale, by), (TOTAL_MS - BUF_MS) * scale, bh,
                           fc=ANALOG, ec="black"))
ax.text(bx + BUF_MS * scale / 2, by + bh / 2, "0.33 ms", ha="center", va="center",
        color="white", fontsize=12)
ax.text(bx + (BUF_MS + (TOTAL_MS - BUF_MS) / 2) * scale, by + bh / 2,
        "~1.7 ms: codec filters, speaker, air", ha="center", va="center", color="white",
        fontsize=12)
for t in (0, 0.5, 1.0, 1.5, 2.0):
    ax.plot([bx + t * scale] * 2, [by - 0.08, by], color="black", lw=1.2)
    ax.text(bx + t * scale, by - 0.3, f"{t:g} ms", ha="center", va="center", fontsize=11)
ax.text(8, by + bh + 0.35, "Where the ~2 ms goes (to scale; total measured at calibration)",
        ha="center", va="center", fontsize=14)

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "latency_diagram.png")
fig.savefig(out, dpi=150)
print("wrote", out)
