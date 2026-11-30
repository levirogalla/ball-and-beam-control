r"""
Generate the Lab 3 Final Controller Control System Block Diagram
for the MTE 484 Ball-and-Beam Control System.

Outputs (in the same directory as this script):
  - lab3_block_diagram.pdf  (vector, ideal for LaTeX \includegraphics)
  - lab3_block_diagram.png  (250 DPI high-resolution raster)
  - lab3_block_diagram.svg  (editable vector graphic)

Based directly on the current Arduino implementation:
  - main/main.ino            (APP_STATE_BALL_CONTROL, USE_CUSTOM_BALL_CONTROLLER=1, ISR_PERIOD_US=500)
  - main/src/transfer.cpp    (LPF, custom 2nd-order ball controller, 1st-order motor controller, sensor scaling)
  - main/src/motor.cpp       (angle saturation, stiction compensation, voltage/PWM saturation, 24 kHz PWM drive)
  - main/src/position.cpp    (14-bit ADC with 3-sample averaging)
  - report/lab2 & lab3       (P_mot(s), K2, K3/s^2 plant model)
"""

from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch


# ---------------------------------------------------------------------------
# Color & Typography Palette (high-contrast, print-friendly)
# ---------------------------------------------------------------------------
COL_DIGITAL_LINE = "#1D4ED8"     # Blue dashed  -> Digital / Discrete-Time
COL_ANALOG_LINE  = "#B91C1C"     # Red solid    -> Analog / Continuous-Time
COL_SUPER_LINE   = "#475569"     # Slate dotted -> Supervisory E-stop link

# Block fills & borders
SW_FILL,  SW_EDGE  = "#EFF6FF", "#1D4ED8"   # Arduino digital software blocks
NL_FILL,  NL_EDGE  = "#FFFBEB", "#D97706"   # Nonlinear effect blocks
IF_FILL,  IF_EDGE  = "#F5F3FF", "#7C3AED"   # Interface blocks (ZOH/PWM, Sampler/ADC)
APP_FILL, APP_EDGE = "#ECFDF5", "#15803D"   # Physical apparatus blocks

# Container backgrounds
ARD_BG, ARD_BORDER = "#F8FAFC", "#2563EB"   # Arduino UNO R4 container
APP_BG, APP_BORDER = "#F0FDF4", "#15803D"   # Physical apparatus container

TEXT_DARK  = "#0F172A"
TEXT_MUTED = "#334155"
CODE_COLOR = "#1E293B"


def setup_matplotlib():
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "mathtext.fontset": "stix",
        "axes.edgecolor": "none",
        "figure.facecolor": "white",
        "savefig.facecolor": "white",
    })


def draw_block(ax, cx, cy, w, h, title, body_lines, fill, edge,
               title_size=12.0, body_size=11.0, code_line=None, code_size=9.2,
               lw=2.0, radius=0.15, header_h=0.48, body_span=0.62, zorder=4):
    """Draw a rounded-rectangle control block with header strip, centered body, and optional code footer."""
    x0, y0 = cx - w / 2.0, cy - h / 2.0
    box = FancyBboxPatch(
        (x0, y0), w, h,
        boxstyle=f"round,pad=0.0,rounding_size={radius}",
        facecolor=fill, edgecolor=edge, linewidth=lw, zorder=zorder
    )
    ax.add_patch(box)

    # Subtle header band at top
    header = FancyBboxPatch(
        (x0, y0 + h - header_h), w, header_h,
        boxstyle=f"round,pad=0.0,rounding_size={radius}",
        facecolor=edge, edgecolor="none", alpha=0.13, zorder=zorder + 0.1
    )
    ax.add_patch(header)
    ax.plot([x0 + 0.04, x0 + w - 0.04], [y0 + h - header_h, y0 + h - header_h],
            color=edge, lw=0.9, alpha=0.5, zorder=zorder + 0.2)

    # Title in header
    ax.text(cx, y0 + h - header_h / 2.0, title,
            ha="center", va="center", fontsize=title_size, fontweight="bold",
            color=TEXT_DARK, zorder=zorder + 1)

    # Body region
    body_top = y0 + h - header_h
    body_bot = y0 + (0.36 if code_line else 0.08)
    body_cy = (body_top + body_bot) / 2.0

    if body_lines:
        n = len(body_lines)
        if n == 1:
            line = body_lines[0]
            if isinstance(line, tuple):
                txt, fsz, col = line
                ax.text(cx, body_cy, txt, ha="center", va="center",
                        fontsize=fsz, color=col, zorder=zorder + 1)
            else:
                ax.text(cx, body_cy, line, ha="center", va="center",
                        fontsize=body_size, color=TEXT_DARK, zorder=zorder + 1)
        else:
            span = (body_top - body_bot) * body_span
            ys = [body_cy + span / 2.0 - i * (span / (n - 1)) for i in range(n)]
            for y_pos, line in zip(ys, body_lines):
                if isinstance(line, tuple):
                    txt, fsz, col = line
                    if txt:
                        ax.text(cx, y_pos, txt, ha="center", va="center",
                                fontsize=fsz, color=col, zorder=zorder + 1)
                else:
                    if line:
                        ax.text(cx, y_pos, line, ha="center", va="center",
                                fontsize=body_size, color=TEXT_DARK, zorder=zorder + 1)

    # Optional Arduino code/variable footer
    if code_line:
        ax.text(cx, y0 + 0.20, code_line,
                ha="center", va="center", fontsize=code_size,
                family="DejaVu Sans Mono", color=CODE_COLOR,
                zorder=zorder + 1)

    return {"left": (x0, cy), "right": (x0 + w, cy),
            "top": (cx, y0 + h), "bottom": (cx, y0),
            "x0": x0, "y0": y0, "w": w, "h": h}


def draw_saturation_icon(ax, cx, cy, size=0.36, color=NL_EDGE, zorder=6):
    """Draw a standard control-theory saturation characteristic curve icon."""
    s = size
    ax.plot([cx - s, cx + s], [cy, cy], color=TEXT_MUTED, lw=1.0, zorder=zorder)
    ax.plot([cx, cx], [cy - s * 0.78, cy + s * 0.78], color=TEXT_MUTED, lw=1.0, zorder=zorder)
    ax.plot([cx - s * 0.92, cx - s * 0.42, cx + s * 0.42, cx + s * 0.92],
            [cy - s * 0.60, cy - s * 0.60, cy + s * 0.60, cy + s * 0.60],
            color=color, lw=2.3, solid_capstyle="round", zorder=zorder + 0.5)


def draw_offset_icon(ax, cx, cy, size=0.30, color=NL_EDGE, zorder=6):
    """Draw a piecewise-offset (stiction compensation) characteristic icon."""
    s = size
    ax.plot([cx - s, cx + s], [cy, cy], color=TEXT_MUTED, lw=0.9, zorder=zorder)
    ax.plot([cx, cx], [cy - s * 0.80, cy + s * 0.80], color=TEXT_MUTED, lw=0.9, zorder=zorder)
    ax.plot([cx - s * 0.88, cx - 0.04], [cy - s * 0.76, cy - s * 0.34],
            color=color, lw=2.2, zorder=zorder + 0.5)
    ax.plot([cx + 0.04, cx + s * 0.88], [cy - s * 0.08, cy + s * 0.62],
            color=color, lw=2.2, zorder=zorder + 0.5)
    ax.plot(cx, cy, marker="o", markersize=4.0, color=color, zorder=zorder + 0.8)


def draw_sampler_icon_rtl(ax, cx, cy, w=0.72, color=IF_EDGE, zorder=6):
    """
    Draw a classic discrete-time ideal sampler switch for RIGHT-to-LEFT feedback flow:
      - Right lead: Analog continuous-time input (red solid)
      - Left lead:  Digital discrete-time output (blue dashed)
    """
    x_l, x_r = cx - w / 2.0, cx + w / 2.0
    # Analog input on RIGHT, Digital output on LEFT
    ax.plot([x_r, x_r + 0.24], [cy, cy], color=COL_ANALOG_LINE, lw=2.4, zorder=zorder)
    ax.plot([x_l - 0.24, x_l], [cy, cy], color=COL_DIGITAL_LINE, lw=2.2, ls=(0, (4, 2.5)), zorder=zorder)
    # Switch blade hinged at right (analog) terminal, closing downward onto left (digital) terminal
    ax.plot([x_r, x_l + 0.06], [cy, cy + 0.28], color=color, lw=2.3, zorder=zorder + 0.5)
    ax.plot(x_r, cy, marker="o", markersize=4.8, color=COL_ANALOG_LINE, zorder=zorder + 0.8)
    ax.plot(x_l, cy, marker="o", markersize=4.8, color=COL_DIGITAL_LINE, zorder=zorder + 0.8)
    # Curved sampling arrow showing periodic closure every Ts
    arc = FancyArrowPatch(
        (cx - 0.04, cy + 0.34), (cx - 0.18, cy + 0.05),
        connectionstyle="arc3,rad=0.35",
        arrowstyle="-|>,head_length=5.5,head_width=3.2",
        color=color, lw=1.4, zorder=zorder + 0.6
    )
    ax.add_patch(arc)


def draw_sum(ax, cx, cy, r=0.34, label=r"$\Sigma$", sign_left="+", sign_bot="−",
             edge=COL_DIGITAL_LINE, zorder=5):
    """Draw a circular summing junction with clear +/- signs."""
    circ = Circle((cx, cy), r, facecolor="white", edgecolor=edge, linewidth=2.3, zorder=zorder)
    ax.add_patch(circ)
    ax.text(cx, cy, label, ha="center", va="center", fontsize=14.5,
            fontweight="bold", color=TEXT_DARK, zorder=zorder + 1)
    if sign_left:
        ax.text(cx - r - 0.16, cy - 0.24, sign_left, ha="center", va="center",
                fontsize=14.5, fontweight="bold", color=TEXT_DARK, zorder=zorder + 1)
    if sign_bot:
        ax.text(cx + 0.26, cy - r - 0.20, sign_bot, ha="center", va="center",
                fontsize=16.0, fontweight="bold", color=TEXT_DARK, zorder=zorder + 1)
    return {"left": (cx - r, cy), "right": (cx + r, cy),
            "top": (cx, cy + r), "bottom": (cx, cy - r)}


def draw_signal_arrow(ax, p1, p2, kind="digital", label=None, label_pos=None,
                      ha="center", va="bottom", lw=2.3, zorder=3,
                      label_size=10.2, label_bg=True):
    """Draw a straight signal arrow styled for digital (blue dashed) or analog (red solid)."""
    if kind == "digital":
        color, ls = COL_DIGITAL_LINE, (0, (6, 3.5))
    elif kind == "analog":
        color, ls = COL_ANALOG_LINE, "-"
        lw = max(lw, 2.7)
    else:
        color, ls = COL_SUPER_LINE, ":"
        lw = 1.7

    arrow = FancyArrowPatch(
        p1, p2,
        arrowstyle="-|>,head_length=8.5,head_width=4.8",
        color=color, linewidth=lw, linestyle=ls,
        shrinkA=0, shrinkB=0, zorder=zorder
    )
    ax.add_patch(arrow)

    if label:
        lx, ly = label_pos if label_pos else ((p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0 + 0.20)
        bbox_kw = dict(boxstyle="round,pad=0.14", facecolor="white", edgecolor="none", alpha=0.88) if label_bg else None
        ax.text(lx, ly, label, ha=ha, va=va, fontsize=label_size,
                color=color, bbox=bbox_kw, zorder=zorder + 2)


def draw_polyline_arrow(ax, pts, kind="digital", lw=2.3, zorder=3):
    """Draw a multi-segment orthogonal signal path with arrowhead on the last segment."""
    if kind == "digital":
        color, ls = COL_DIGITAL_LINE, (0, (6, 3.5))
    elif kind == "analog":
        color, ls = COL_ANALOG_LINE, "-"
        lw = max(lw, 2.7)
    else:
        color, ls = COL_SUPER_LINE, ":"
        lw = 1.7

    if len(pts) > 2:
        xs = [p[0] for p in pts[:-1]]
        ys = [p[1] for p in pts[:-1]]
        ax.plot(xs, ys, color=color, lw=lw, ls=ls, solid_joinstyle="miter", zorder=zorder)

    arrow = FancyArrowPatch(
        pts[-2], pts[-1],
        arrowstyle="-|>,head_length=8.5,head_width=4.8",
        color=color, linewidth=lw, linestyle=ls,
        shrinkA=0, shrinkB=0, zorder=zorder
    )
    ax.add_patch(arrow)


def build_diagram(out_dir: Path):
    """Build the publication-grade Lab 3 Final Controller Block Diagram."""
    setup_matplotlib()

    # Vertical tracks
    y_main   = 10.75   # Straight Left -> Right main forward path
    y_in_fb  = 6.40    # Inner feedback loop (motor angle)
    y_out_fb = 2.85    # Outer feedback loop (ball position)

    # Sequential horizontal placement so EVERY gap is guaranteed generous & overlap-free
    x = 0.85
    def place_box(w):
        nonlocal x
        cx = x + w / 2.0
        x += w
        return cx

    def place_gap(g):
        nonlocal x
        x += g

    cx_ref   = place_box(2.85); place_gap(1.35)
    cx_lpf   = place_box(3.05); place_gap(1.45)
    cx_sout  = place_box(0.68); place_gap(1.05)
    cx_cball = place_box(4.55); place_gap(1.50)
    cx_tsat  = place_box(2.25); place_gap(1.55)
    x_inner_start = x - 0.55
    cx_sin   = place_box(0.68); place_gap(1.05)
    cx_cmot  = place_box(3.75); place_gap(1.15)
    cx_stick = place_box(3.15); place_gap(1.10)
    cx_vsat  = place_box(2.25); place_gap(1.20)
    cx_zoh   = place_box(2.50)

    ard_x0 = 0.45
    ard_right = x + 0.45
    ard_w = ard_right - ard_x0

    app_x0 = ard_right + 1.00
    x = app_x0 + 0.45
    cx_pmot  = place_box(3.20); place_gap(1.20)
    cx_k2    = place_box(2.15); place_gap(1.10)
    cx_k3    = place_box(2.70)

    x_tap_y   = x + 0.42
    app_right = x_tap_y + 0.42
    app_w     = app_right - app_x0

    W = app_right + 2.85
    H = 16.4
    fig, ax = plt.subplots(figsize=(W, H))
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.set_aspect("equal")
    ax.axis("off")

    # -----------------------------------------------------------------------
    # Title Banner
    # -----------------------------------------------------------------------
    ax.text(
        0.55, H - 0.52,
        "MTE 484 Lab 3 — Ball-and-Beam Cascaded Digital Control System Block Diagram (Final Controller Design)",
        ha="left", va="center", fontsize=23.5, fontweight="bold", color=TEXT_DARK
    )
    ax.text(
        0.55, H - 1.08,
        r"Final Arduino code:  APP_STATE_BALL_CONTROL,  USE_CUSTOM_BALL_CONTROLLER = 1,  "
        r"ISR period $T_s = 0.5\ \mathrm{ms}$ ($f_s = 2\ \mathrm{kHz}$),  14-bit ADC (3-sample avg),  24 kHz PWM drive",
        ha="left", va="center", fontsize=13.8, color=TEXT_MUTED
    )

    # -----------------------------------------------------------------------
    # Structural Containers: Arduino UNO R4 (Left) | Physical Apparatus (Right)
    # -----------------------------------------------------------------------
    ard_y0, ard_h = 0.95, 13.65
    ard_box = FancyBboxPatch(
        (ard_x0, ard_y0), ard_w, ard_h,
        boxstyle="round,pad=0.0,rounding_size=0.26",
        facecolor=ARD_BG, edgecolor=ARD_BORDER, linewidth=2.4,
        linestyle=(0, (9, 4.5)), zorder=0.5
    )
    ax.add_patch(ard_box)
    ax.text(
        ard_x0 + 0.35, ard_y0 + ard_h - 0.38,
        r"ARDUINO UNO R4 — DIGITAL CONTROL SYSTEM  (Discrete-Time ISR:  interval_control_code(),  $T_s = 0.5\ \mathrm{ms}$,  $f_s = 2\ \mathrm{kHz}$)",
        ha="left", va="center", fontsize=14.2, fontweight="bold", color=ARD_BORDER, zorder=1
    )

    app_y0, app_h = 0.95, 13.65
    app_box = FancyBboxPatch(
        (app_x0, app_y0), app_w, app_h,
        boxstyle="round,pad=0.0,rounding_size=0.26",
        facecolor=APP_BG, edgecolor=APP_BORDER, linewidth=2.8,
        linestyle="-.", zorder=0.5
    )
    ax.add_patch(app_box)
    ax.text(
        app_x0 + 0.32, app_y0 + app_h - 0.38,
        "APPARATUS — PHYSICAL PLANT & SENSORS (Analog)",
        ha="left", va="center", fontsize=13.8, fontweight="bold", color=APP_BORDER, zorder=1
    )

    # Inner-loop dotted grouping zone inside Arduino (starts cleanly AFTER Angle Saturation)
    inner_bg = FancyBboxPatch(
        (x_inner_start, 4.85), (ard_right - 0.25) - x_inner_start, 8.55,
        boxstyle="round,pad=0.0,rounding_size=0.20",
        facecolor="#E0F2FE", edgecolor="#0284C7", linewidth=1.4,
        linestyle=":", alpha=0.40, zorder=0.8
    )
    ax.add_patch(inner_bg)
    ax.text(
        x_inner_start + 0.30, 13.08,
        "Inner Loop: Motor Angle Control",
        ha="left", va="center", fontsize=12.2, fontweight="bold", color="#0369A1", zorder=1.2
    )
    ax.text(
        0.85, 13.08,
        "Outer Loop: Ball Position Control",
        ha="left", va="center", fontsize=12.2, fontweight="bold", color="#1D4ED8", zorder=1.2
    )

    # -----------------------------------------------------------------------
    # FORWARD PATH BLOCKS (Strict Left -> Right Sequence)
    # -----------------------------------------------------------------------
    # 1. System Input (Reference Set Point)
    b_ref = draw_block(
        ax, cx=cx_ref, cy=y_main, w=2.85, h=2.45,
        title="System Input (Ref)",
        body_lines=[
            ("Desired Ball Position", 11.2, TEXT_DARK),
            (r"Square: $0.10 \leftrightarrow 0.25\ \mathrm{m}$", 11.4, TEXT_DARK),
            (r"$T = 20\ \mathrm{s}$, 50% duty", 10.4, TEXT_MUTED),
        ],
        code_line="pos_desired_set()",
        title_size=12.2, code_size=9.5, body_span=0.68,
        fill=SW_FILL, edge=SW_EDGE
    )

    # 2. Input Low-Pass Pre-Filter
    b_lpf = draw_block(
        ax, cx=cx_lpf, cy=y_main, w=3.05, h=2.45,
        title="Input Low-Pass Filter",
        body_lines=[
            (r"$H_{\mathrm{LPF}}(z) = \dfrac{z + 1}{3061\,z - 3059}$", 14.0, TEXT_DARK),
            (r"Tustin of $\frac{1}{0.765s + 1}$", 10.6, TEXT_MUTED),
        ],
        code_line="input_lowpass_filter()",
        title_size=12.2, code_size=9.2, body_span=0.58,
        fill=SW_FILL, edge=SW_EDGE
    )

    # 3. Outer Summing Junction
    s_outer = draw_sum(ax, cx=cx_sout, cy=y_main, r=0.34, sign_left="+", sign_bot="−")

    # 4. Outer Ball Position Controller (2nd-Order)
    b_cball = draw_block(
        ax, cx=cx_cball, cy=y_main, w=4.55, h=2.50,
        title="Outer Ball Controller (2nd-Order)",
        body_lines=[
            (r"$C_{\mathrm{ball}}(z) = \dfrac{-3.0135\,z^2 - 0.001337\,z + 3.0122}{z^2 - 1.9658\,z + 0.9661}$", 12.6, TEXT_DARK),
            (r"States: state0, state1  ($T_s = 0.5\ \mathrm{ms}$)", 10.0, TEXT_MUTED),
        ],
        code_line="custom_ball_controller_...()",
        title_size=12.2, code_size=9.2, body_span=0.58,
        fill=SW_FILL, edge=SW_EDGE
    )

    # 5. Desired Angle Saturation (Nonlinear)
    b_tsat = draw_block(
        ax, cx=cx_tsat, cy=y_main, w=2.25, h=2.45,
        title="Angle Saturation",
        body_lines=[
            ("", 8.0, TEXT_DARK),
            ("", 8.0, TEXT_DARK),
            (r"$\pm 0.7\ \mathrm{rad}$", 12.4, TEXT_DARK),
        ],
        code_line="THETA_DESIRED_MAX",
        title_size=11.8, code_size=8.8, body_span=0.66,
        fill=NL_FILL, edge=NL_EDGE
    )
    draw_saturation_icon(ax, cx=cx_tsat, cy=y_main + 0.22, size=0.38)

    # 6. Inner Summing Junction
    s_inner = draw_sum(ax, cx=cx_sin, cy=y_main, r=0.34, sign_left="+", sign_bot="−")

    # 7. Inner Motor Controller (1st-Order)
    b_cmot = draw_block(
        ax, cx=cx_cmot, cy=y_main, w=3.75, h=2.50,
        title="Inner Motor Controller",
        body_lines=[
            (r"$C_{\mathrm{mot}}(z) = \dfrac{-4.9717\,z + 4.8363}{2.012475\,z - 1.987525}$", 13.4, TEXT_DARK),
            (r"Tustin of $\frac{-2.452s - 135.4}{s + 24.95}$", 10.6, TEXT_MUTED),
        ],
        code_line="motor_controller_theta_to_volt_1()",
        title_size=12.2, code_size=8.6, body_span=0.58,
        fill=SW_FILL, edge=SW_EDGE
    )

    # 8. Stiction Compensation & E-Stop (Nonlinear Offset)
    b_stick = draw_block(
        ax, cx=cx_stick, cy=y_main, w=3.15, h=2.60,
        title="Stiction Comp. & E-Stop",
        body_lines=[
            ("", 6.0, TEXT_DARK),
            ("", 6.0, TEXT_DARK),
            (r"$u>0:\ u - 0.1034\ \mathrm{V}$", 10.5, TEXT_DARK),
            (r"$u<0:\ u - 0.5763\ \mathrm{V}$", 10.5, TEXT_DARK),
            (r"$u=0$ or E-Stop: $0\ \mathrm{V}$", 10.2, "#B91C1C"),
        ],
        code_line="motor_voltage_no_stick_set()",
        title_size=11.8, code_size=8.4, body_span=0.76,
        fill=NL_FILL, edge=NL_EDGE
    )
    draw_offset_icon(ax, cx=cx_stick, cy=y_main + 0.52, size=0.25)

    # 9. Voltage & PWM Saturation (Nonlinear)
    b_vsat = draw_block(
        ax, cx=cx_vsat, cy=y_main, w=2.25, h=2.45,
        title="Volt / Duty Sat.",
        body_lines=[
            ("", 7.0, TEXT_DARK),
            ("", 7.0, TEXT_DARK),
            (r"$\pm 6.0\ \mathrm{V},\ \leq 99.2\%$", 11.0, TEXT_DARK),
        ],
        code_line="motor_voltage_set()",
        title_size=11.8, code_size=8.6, body_span=0.66,
        fill=NL_FILL, edge=NL_EDGE
    )
    draw_saturation_icon(ax, cx=cx_vsat, cy=y_main + 0.22, size=0.38)

    # 10. ZOH & PWM Driver (Digital -> Analog Interface)
    b_zoh = draw_block(
        ax, cx=cx_zoh, cy=y_main, w=2.50, h=2.45,
        title="ZOH / PWM Drive",
        body_lines=[
            (r"$G_{\mathrm{ZOH}}(s) = \dfrac{1-e^{-sT_s}}{s}$", 12.2, TEXT_DARK),
            (r"$24\ \mathrm{kHz}$ PWM", 10.4, TEXT_MUTED),
        ],
        code_line="D9 (PWM), D8 (DIR)",
        title_size=11.6, code_size=8.8, body_span=0.58,
        fill=IF_FILL, edge=IF_EDGE
    )

    # -----------------------------------------------------------------------
    # PHYSICAL APPARATUS BLOCKS (Continuous-Time / Analog)
    # -----------------------------------------------------------------------
    # 11. Motor & Gearbox Plant
    b_pmot = draw_block(
        ax, cx=cx_pmot, cy=y_main, w=3.20, h=2.50,
        title="DC Motor & Gear",
        body_lines=[
            (r"$P_{\mathrm{mot}}(s) = \dfrac{-1.8906}{0.018107\,s^2 + s}$", 13.2, TEXT_DARK),
            (r"$K_1 = -1.8906,\ \tau = 0.0181\ \mathrm{s}$", 9.8, TEXT_MUTED),
        ],
        code_line="incl. physical stiction",
        title_size=12.2, code_size=9.2, body_span=0.58,
        fill=APP_FILL, edge=APP_EDGE
    )

    # 12. Gear-to-Beam Linkage Gain K2
    b_k2 = draw_block(
        ax, cx=cx_k2, cy=y_main, w=2.15, h=2.35,
        title="Linkage Gain",
        body_lines=[
            (r"$\dfrac{\Phi(s)}{\Theta(s)} = K_2$", 12.6, TEXT_DARK),
            (r"$K_2 = 0.0609$", 12.0, TEXT_DARK),
        ],
        code_line="[rad / rad]",
        title_size=11.8, code_size=9.4, body_span=0.58,
        fill=APP_FILL, edge=APP_EDGE
    )

    # 13. Ball-on-Beam Plant K3 / s^2
    b_k3 = draw_block(
        ax, cx=cx_k3, cy=y_main, w=2.70, h=2.50,
        title="Ball & Beam",
        body_lines=[
            (r"$\dfrac{Y(s)}{\Phi(s)} = \dfrac{K_3}{s^2} = \dfrac{-4.25}{s^2}$", 13.0, TEXT_DARK),
            (r"Stops: $0.030\text{–}0.389\ \mathrm{m}$", 10.0, TEXT_MUTED),
        ],
        code_line="[m / (rad s^2)]",
        title_size=12.2, code_size=9.0, body_span=0.58,
        fill=APP_FILL, edge=APP_EDGE
    )

    # -----------------------------------------------------------------------
    # INNER FEEDBACK LOOP (Motor Angle Measurement: Right -> Left)
    # -----------------------------------------------------------------------
    cx_adc = cx_zoh - 1.35
    cx_scale_mot = (cx_sin + cx_adc) / 2.0 - 0.15

    # 14. Motor Angle Potentiometer (inside Apparatus)
    b_pot = draw_block(
        ax, cx=cx_pmot + 0.55, cy=y_in_fb, w=3.25, h=2.05,
        title="Motor Potentiometer",
        body_lines=[
            ("Analog Angle Sensor", 11.2, TEXT_DARK),
            (r"$\theta(t)\ [\mathrm{rad}] \rightarrow v_\theta(t)\ [\mathrm{V}]$", 11.2, TEXT_MUTED),
        ],
        code_line="MOT_PIN = A0",
        title_size=12.0, code_size=9.6, body_span=0.52,
        fill=APP_FILL, edge=APP_EDGE
    )

    # 15. Inner Sampler & 14-bit ADC (Analog -> Digital Interface)
    b_adc_mot = draw_block(
        ax, cx=cx_adc, cy=y_in_fb, w=3.45, h=2.20,
        title="Sampler & 14-bit ADC",
        body_lines=[
            ("", 7.0, TEXT_DARK),
            ("", 7.0, TEXT_DARK),
            (r"$T_s = 0.5\ \mathrm{ms}$, 3-sample avg", 10.6, TEXT_DARK),
        ],
        code_line="pot_angle_populate()",
        title_size=12.0, code_size=9.4, body_span=0.66,
        fill=IF_FILL, edge=IF_EDGE
    )
    draw_sampler_icon_rtl(ax, cx=cx_adc, cy=y_in_fb + 0.22, w=0.72)

    # 16. Angle Sensor Scaling & Offset (Digital)
    b_scale_mot = draw_block(
        ax, cx=cx_scale_mot, cy=y_in_fb, w=4.80, h=2.20,
        title="Angle Sensor Scaling & Offset",
        body_lines=[
            (r"$\mathrm{angle} = -3.6630\times 10^{-4}\cdot\mathrm{raw} + 1.7962$", 12.2, TEXT_DARK),
            (r"Units: $[\mathrm{rad}]$  (14-bit: $0\text{–}16383$ counts)", 10.2, TEXT_MUTED),
        ],
        code_line="pot_angle_read_eng()",
        title_size=12.0, code_size=9.5, body_span=0.52,
        fill=SW_FILL, edge=SW_EDGE
    )

    # -----------------------------------------------------------------------
    # OUTER FEEDBACK LOOP (Ball Position Measurement: Right -> Left)
    # -----------------------------------------------------------------------
    cx_scale_bal = (cx_sout + cx_adc) / 2.0 - 0.55

    # 17. Ball Position Sensor (inside Apparatus)
    b_bsens = draw_block(
        ax, cx=cx_k2, cy=y_out_fb, w=3.70, h=2.05,
        title="Ball Position Sensor",
        body_lines=[
            ("Resistive Track on Beam", 11.2, TEXT_DARK),
            (r"$y(t)\ [\mathrm{m}] \rightarrow v_y(t)\ [\mathrm{V}]$", 11.2, TEXT_MUTED),
        ],
        code_line="BAL_PIN = A1",
        title_size=12.0, code_size=9.6, body_span=0.52,
        fill=APP_FILL, edge=APP_EDGE
    )

    # 18. Outer Sampler & 14-bit ADC (Analog -> Digital Interface)
    b_adc_bal = draw_block(
        ax, cx=cx_adc, cy=y_out_fb, w=3.45, h=2.20,
        title="Sampler & 14-bit ADC",
        body_lines=[
            ("", 7.0, TEXT_DARK),
            ("", 7.0, TEXT_DARK),
            (r"$T_s = 0.5\ \mathrm{ms}$, 3-sample avg", 10.6, TEXT_DARK),
        ],
        code_line="sense_distance_populate()",
        title_size=12.0, code_size=9.0, body_span=0.66,
        fill=IF_FILL, edge=IF_EDGE
    )
    draw_sampler_icon_rtl(ax, cx=cx_adc, cy=y_out_fb + 0.22, w=0.72)

    # 19. Ball Position Scaling & Offset (Digital)
    b_scale_bal = draw_block(
        ax, cx=cx_scale_bal, cy=y_out_fb, w=5.40, h=2.20,
        title="Ball Position Scaling & Offset",
        body_lines=[
            (r"$\mathrm{position} = 2.4464\times 10^{-5}\cdot\mathrm{raw} + 5.2481\times 10^{-3}$", 12.1, TEXT_DARK),
            (r"Units: $[\mathrm{m}]$  (14-bit: $0\text{–}16383$ counts)", 10.2, TEXT_MUTED),
        ],
        code_line="sense_distance_read_eng()",
        title_size=12.0, code_size=9.5, body_span=0.52,
        fill=SW_FILL, edge=SW_EDGE
    )

    # -----------------------------------------------------------------------
    # SIGNAL ARROWS — FORWARD PATH
    # -----------------------------------------------------------------------
    # Digital signals (blue dashed)
    draw_signal_arrow(
        ax, b_ref["right"], b_lpf["left"], kind="digital",
        label="pos_desired\n" + r"$r[k]$ [m]",
        label_pos=((b_ref["right"][0] + b_lpf["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.8
    )
    draw_signal_arrow(
        ax, b_lpf["right"], s_outer["left"], kind="digital",
        label="dist_target_filt\n" + r"$r_f[k]$ [m]",
        label_pos=((b_lpf["right"][0] + s_outer["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.6
    )
    draw_signal_arrow(
        ax, s_outer["right"], b_cball["left"], kind="digital",
        label="err\n" + r"$e_y[k]$ [m]",
        label_pos=((s_outer["right"][0] + b_cball["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.8
    )
    draw_signal_arrow(
        ax, b_cball["right"], b_tsat["left"], kind="digital",
        label="angle_desired\n" + r"$\theta_{\mathrm{des}}[k]$ [rad]",
        label_pos=((b_cball["right"][0] + b_tsat["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.6
    )
    draw_signal_arrow(
        ax, b_tsat["right"], s_inner["left"], kind="digital",
        label="theta_desired\n" + r"$\theta_{\mathrm{sat}}[k]$ [rad]",
        label_pos=((b_tsat["right"][0] + s_inner["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.6
    )
    draw_signal_arrow(
        ax, s_inner["right"], b_cmot["left"], kind="digital",
        label="err\n" + r"$e_\theta[k]$ [rad]",
        label_pos=((s_inner["right"][0] + b_cmot["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.8
    )
    draw_signal_arrow(
        ax, b_cmot["right"], b_stick["left"], kind="digital",
        label="u\n" + r"$v_{\mathrm{ctrl}}[k]$ [V]",
        label_pos=((b_cmot["right"][0] + b_stick["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.8
    )
    draw_signal_arrow(
        ax, b_stick["right"], b_vsat["left"], kind="digital",
        label="volts\n[V]",
        label_pos=((b_stick["right"][0] + b_vsat["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.8
    )
    draw_signal_arrow(
        ax, b_vsat["right"], b_zoh["left"], kind="digital",
        label="duty [%]\nDIR",
        label_pos=((b_vsat["right"][0] + b_zoh["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=9.6
    )

    # Analog signals (red solid) — starts at ZOH / PWM Drive output!
    draw_signal_arrow(
        ax, b_zoh["right"], b_pmot["left"], kind="analog",
        label=r"$v_m(t)$" + "\n[V]",
        label_pos=((b_zoh["right"][0] + b_pmot["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=10.4
    )

    # Motor angle theta(t) between P_mot and K2 (with tap node)
    x_tap_theta = (b_pmot["right"][0] + b_k2["left"][0]) / 2.0
    draw_signal_arrow(
        ax, b_pmot["right"], b_k2["left"], kind="analog",
        label=r"$\theta(t)$" + "\n[rad]",
        label_pos=(x_tap_theta, y_main + 0.22),
        va="bottom", label_size=10.4
    )
    ax.plot(x_tap_theta, y_main, marker="o", markersize=7.0, color=COL_ANALOG_LINE, zorder=6)

    # Beam angle phi(t) between K2 and K3/s^2
    draw_signal_arrow(
        ax, b_k2["right"], b_k3["left"], kind="analog",
        label=r"$\phi(t)$" + "\n[rad]",
        label_pos=((b_k2["right"][0] + b_k3["left"][0]) / 2.0, y_main + 0.22),
        va="bottom", label_size=10.4
    )

    # SYSTEM OUTPUT y(t) (Right-most arrow extending cleanly out of Apparatus!)
    draw_signal_arrow(
        ax, b_k3["right"], (W - 0.30, y_main), kind="analog",
        label=None
    )
    ax.plot(x_tap_y, y_main, marker="o", markersize=7.0, color=COL_ANALOG_LINE, zorder=6)
    ax.text(
        app_right + 1.35, y_main + 0.36,
        r"$y(t)$ [m]" + "\nSystem Output\n(Ball Position)",
        ha="center", va="bottom", fontsize=11.0, fontweight="bold",
        color=COL_ANALOG_LINE,
        bbox=dict(boxstyle="round,pad=0.28", facecolor="white", edgecolor=COL_ANALOG_LINE, lw=1.5, alpha=0.98),
        zorder=7
    )

    # -----------------------------------------------------------------------
    # SIGNAL ARROWS — INNER FEEDBACK LOOP (Motor Angle)
    # -----------------------------------------------------------------------
    draw_polyline_arrow(
        ax,
        [(x_tap_theta, y_main), (x_tap_theta, y_in_fb + 1.55), (b_pot["top"][0], y_in_fb + 1.55), b_pot["top"]],
        kind="analog"
    )
    ax.text(
        x_tap_theta - 0.18, 8.70,
        r"$\theta(t)$ [rad]", ha="right", va="center", fontsize=10.2, color=COL_ANALOG_LINE,
        bbox=dict(boxstyle="round,pad=0.14", facecolor=APP_BG, edgecolor="none", alpha=0.92), zorder=5
    )

    # Analog: Motor Potentiometer -> Inner Sampler/ADC
    draw_signal_arrow(
        ax, b_pot["left"], b_adc_mot["right"], kind="analog",
        label=r"$v_\theta(t)$ [V] (analog)",
        label_pos=((b_pot["left"][0] + b_adc_mot["right"][0]) / 2.0, y_in_fb + 0.22),
        va="bottom", label_size=10.2
    )

    # Digital: Inner Sampler/ADC -> Angle Sensor Scaling & Offset
    draw_signal_arrow(
        ax, b_adc_mot["left"], b_scale_mot["right"], kind="digital",
        label="s_angle_raw\n[ADC counts]",
        label_pos=((b_adc_mot["left"][0] + b_scale_mot["right"][0]) / 2.0, y_in_fb + 0.22),
        va="bottom", label_size=10.0
    )

    # Digital: Angle Sensor Scaling & Offset -> Inner Summing Junction (-)
    draw_polyline_arrow(
        ax,
        [b_scale_mot["left"], (s_inner["bottom"][0], y_in_fb), s_inner["bottom"]],
        kind="digital"
    )
    ax.text(
        s_inner["bottom"][0] - 0.22, 8.35,
        "angle\n" + r"$\theta[k]$ [rad]",
        ha="right", va="center", fontsize=10.2, color=COL_DIGITAL_LINE,
        bbox=dict(boxstyle="round,pad=0.14", facecolor="#EFF6FF", edgecolor="none", alpha=0.92), zorder=5
    )

    # Supervisory E-Stop connection: angle -> Stiction Comp & E-Stop (bottom)
    x_estop_tap = s_inner["bottom"][0]
    y_estop_bus = 8.40
    ax.plot(x_estop_tap, y_estop_bus, marker="o", markersize=5.2, color=COL_SUPER_LINE, zorder=6)
    draw_polyline_arrow(
        ax,
        [(x_estop_tap, y_estop_bus), (b_stick["bottom"][0], y_estop_bus), b_stick["bottom"]],
        kind="supervisory"
    )
    ax.text(
        (x_estop_tap + b_stick["bottom"][0]) / 2.0, y_estop_bus + 0.14,
        r"E-Stop monitor: $|\mathrm{angle}| > 0.8\ \mathrm{rad} \Rightarrow v = 0\ \mathrm{V}$",
        ha="center", va="bottom", fontsize=9.8, style="italic", color=COL_SUPER_LINE,
        bbox=dict(boxstyle="round,pad=0.12", facecolor="#EFF6FF", edgecolor="none", alpha=0.92), zorder=5
    )

    # -----------------------------------------------------------------------
    # SIGNAL ARROWS — OUTER FEEDBACK LOOP (Ball Position)
    # -----------------------------------------------------------------------
    draw_polyline_arrow(
        ax,
        [(x_tap_y, y_main), (x_tap_y, y_out_fb), b_bsens["right"]],
        kind="analog"
    )
    ax.text(
        x_tap_y - 0.20, 6.20,
        r"$y(t)$ [m]", ha="right", va="center", fontsize=10.4, color=COL_ANALOG_LINE,
        bbox=dict(boxstyle="round,pad=0.14", facecolor=APP_BG, edgecolor="none", alpha=0.92), zorder=5
    )

    # Analog: Ball Position Sensor -> Outer Sampler/ADC
    draw_signal_arrow(
        ax, b_bsens["left"], b_adc_bal["right"], kind="analog",
        label=r"$v_y(t)$ [V] (analog)",
        label_pos=((b_bsens["left"][0] + b_adc_bal["right"][0]) / 2.0, y_out_fb + 0.22),
        va="bottom", label_size=10.2
    )

    # Digital: Outer Sampler/ADC -> Ball Position Scaling & Offset
    draw_signal_arrow(
        ax, b_adc_bal["left"], b_scale_bal["right"], kind="digital",
        label="s_position_raw\n[ADC counts]",
        label_pos=((b_adc_bal["left"][0] + b_scale_bal["right"][0]) / 2.0, y_out_fb + 0.22),
        va="bottom", label_size=10.2
    )

    # Digital: Ball Position Scaling & Offset -> Outer Summing Junction (-)
    draw_polyline_arrow(
        ax,
        [b_scale_bal["left"], (s_outer["bottom"][0], y_out_fb), s_outer["bottom"]],
        kind="digital"
    )
    ax.text(
        s_outer["bottom"][0] - 0.22, 6.30,
        "position (dist)\n" + r"$y[k]$ [m]",
        ha="right", va="center", fontsize=10.4, color=COL_DIGITAL_LINE,
        bbox=dict(boxstyle="round,pad=0.14", facecolor=ARD_BG, edgecolor="none", alpha=0.92), zorder=5
    )

    # -----------------------------------------------------------------------
    # LEGEND & CONTINUOUS-TIME REFERENCE PANEL (bottom-left inside Arduino)
    # -----------------------------------------------------------------------
    leg_x0, leg_y0, leg_w, leg_h = 0.90, 1.40, 7.80, 6.75
    leg_box = FancyBboxPatch(
        (leg_x0, leg_y0), leg_w, leg_h,
        boxstyle="round,pad=0.0,rounding_size=0.18",
        facecolor="white", edgecolor="#94A3B8", linewidth=1.6, zorder=3
    )
    ax.add_patch(leg_box)
    ax.text(
        leg_x0 + 0.30, leg_y0 + leg_h - 0.42,
        "Legend — Signal & Block Conventions",
        ha="left", va="center", fontsize=12.8, fontweight="bold", color=TEXT_DARK, zorder=4
    )
    ax.plot([leg_x0 + 0.25, leg_x0 + leg_w - 0.25],
            [leg_y0 + leg_h - 0.74, leg_y0 + leg_h - 0.74],
            color="#CBD5E1", lw=1.2, zorder=4)

    y_l = leg_y0 + leg_h - 1.18
    draw_signal_arrow(ax, (leg_x0 + 0.32, y_l), (leg_x0 + 1.65, y_l), kind="digital", lw=2.6, zorder=4)
    ax.text(leg_x0 + 1.85, y_l, r"Digital (Discrete-Time) Signal  [$T_s = 0.5\ \mathrm{ms}$]",
            ha="left", va="center", fontsize=10.8, color=TEXT_DARK, zorder=4)

    y_l -= 0.64
    draw_signal_arrow(ax, (leg_x0 + 0.32, y_l), (leg_x0 + 1.65, y_l), kind="analog", lw=2.8, zorder=4)
    ax.text(leg_x0 + 1.85, y_l, "Analog (Continuous-Time) Physical Signal",
            ha="left", va="center", fontsize=10.8, color=TEXT_DARK, zorder=4)

    y_l -= 0.64
    draw_signal_arrow(ax, (leg_x0 + 0.32, y_l), (leg_x0 + 1.65, y_l), kind="supervisory", lw=1.9, zorder=4)
    ax.text(leg_x0 + 1.85, y_l, "Supervisory Safety / E-Stop Interlock",
            ha="left", va="center", fontsize=10.8, color=TEXT_DARK, zorder=4)

    swatch_items = [
        (SW_FILL,  SW_EDGE,  "Digital Software / Linear Control Block"),
        (NL_FILL,  NL_EDGE,  "Nonlinear Effect Block (Sat. / Offset / Cutoff)"),
        (IF_FILL,  IF_EDGE,  "A/D & D/A Interface (Sampler+ADC, ZOH+PWM)"),
        (APP_FILL, APP_EDGE, "Physical Apparatus Block (Plant & Sensors)"),
    ]
    y_l -= 0.76
    for fl, ed, desc in swatch_items:
        sw = FancyBboxPatch(
            (leg_x0 + 0.38, y_l - 0.19), 1.18, 0.38,
            boxstyle="round,pad=0.0,rounding_size=0.07",
            facecolor=fl, edgecolor=ed, linewidth=1.9, zorder=4
        )
        ax.add_patch(sw)
        ax.text(leg_x0 + 1.85, y_l, desc,
                ha="left", va="center", fontsize=10.7, color=TEXT_DARK, zorder=4)
        y_l -= 0.66

    ax.plot([leg_x0 + 0.25, leg_x0 + leg_w - 0.25],
            [leg_y0 + 0.88, leg_y0 + 0.88],
            color="#E2E8F0", lw=1.0, zorder=4)
    ax.text(
        leg_x0 + 0.32, leg_y0 + 0.44,
        r"Outer controller continuous equivalent:  $C_{\mathrm{ball}}(s) = \frac{-12260\,s - 10878.8}{s^2 + 68.923\,s + 1216.98}$",
        ha="left", va="center", fontsize=10.2, color=TEXT_MUTED, zorder=4
    )

    # Save outputs
    out_dir.mkdir(parents=True, exist_ok=True)
    pdf_path = out_dir / "lab3_block_diagram.pdf"
    png_path = out_dir / "lab3_block_diagram.png"
    svg_path = out_dir / "lab3_block_diagram.svg"

    fig.savefig(pdf_path, bbox_inches="tight", pad_inches=0.20)
    fig.savefig(png_path, dpi=220, bbox_inches="tight", pad_inches=0.20)
    fig.savefig(svg_path, bbox_inches="tight", pad_inches=0.20)
    plt.close(fig)

    print(f"Saved:\n  {pdf_path}\n  {png_path}\n  {svg_path}")


if __name__ == "__main__":
    script_dir = Path(__file__).resolve().parent
    build_diagram(script_dir)
