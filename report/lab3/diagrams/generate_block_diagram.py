"""
Generate the Lab 3 Final Controller Control System Block Diagram
for the MTE 484 Ball-and-Beam Control System.

Outputs (in the same directory as this script):
  - lab3_block_diagram.pdf  (vector, ideal for LaTeX \includegraphics)
  - lab3_block_diagram.png  (300 DPI high-resolution raster)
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
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch, Rectangle
import matplotlib.lines as mlines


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
               title_size=10.5, body_size=9.2, code_line=None, code_size=8.0,
               lw=1.8, radius=0.14, zorder=4):
    """Draw a clean rounded-rectangle control block with header strip & centered math/text."""
    x0, y0 = cx - w / 2.0, cy - h / 2.0
    box = FancyBboxPatch(
        (x0, y0), w, h,
        boxstyle=f"round,pad=0.0,rounding_size={radius}",
        facecolor=fill, edgecolor=edge, linewidth=lw, zorder=zorder
    )
    ax.add_patch(box)

    # Subtle header band at top of block
    header_h = min(0.42, h * 0.28)
    header = FancyBboxPatch(
        (x0, y0 + h - header_h), w, header_h,
        boxstyle=f"round,pad=0.0,rounding_size={radius}",
        facecolor=edge, edgecolor="none", alpha=0.12, zorder=zorder + 0.1
    )
    ax.add_patch(header)
    ax.plot([x0 + 0.04, x0 + w - 0.04], [y0 + h - header_h, y0 + h - header_h],
            color=edge, lw=0.8, alpha=0.45, zorder=zorder + 0.2)

    # Title in header
    ax.text(cx, y0 + h - header_h / 2.0, title,
            ha="center", va="center", fontsize=title_size, fontweight="bold",
            color=TEXT_DARK, zorder=zorder + 1)

    # Body region
    body_top = y0 + h - header_h
    body_bot = y0 + (0.30 if code_line else 0.05)
    body_cy = (body_top + body_bot) / 2.0

    if body_lines:
        n = len(body_lines)
        if n == 1:
            ax.text(cx, body_cy, body_lines[0],
                    ha="center", va="center", fontsize=body_size,
                    color=TEXT_DARK, zorder=zorder + 1)
        else:
            span = (body_top - body_bot) * 0.78
            ys = [body_cy + span / 2.0 - i * (span / (n - 1)) for i in range(n)]
            for y_pos, line in zip(ys, body_lines):
                if isinstance(line, tuple):
                    txt, fsz, col = line
                    ax.text(cx, y_pos, txt, ha="center", va="center",
                            fontsize=fsz, color=col, zorder=zorder + 1)
                else:
                    ax.text(cx, y_pos, line, ha="center", va="center",
                            fontsize=body_size, color=TEXT_DARK, zorder=zorder + 1)

    # Optional Arduino code/variable footer
    if code_line:
        ax.text(cx, y0 + 0.16, code_line,
                ha="center", va="center", fontsize=code_size,
                family="DejaVu Sans Mono", color=CODE_COLOR,
                zorder=zorder + 1)

    return {"left": (x0, cy), "right": (x0 + w, cy),
            "top": (cx, y0 + h), "bottom": (cx, y0),
            "x0": x0, "y0": y0, "w": w, "h": h}


def draw_saturation_icon(ax, cx, cy, size=0.28, color=NL_EDGE, zorder=6):
    """Draw a standard control-theory saturation characteristic curve icon."""
    s = size
    # Axes
    ax.plot([cx - s, cx + s], [cy, cy], color=TEXT_MUTED, lw=0.8, zorder=zorder)
    ax.plot([cx, cx], [cy - s * 0.78, cy + s * 0.78], color=TEXT_MUTED, lw=0.8, zorder=zorder)
    # Saturation curve
    ax.plot([cx - s * 0.9, cx - s * 0.42, cx + s * 0.42, cx + s * 0.9],
            [cy - s * 0.58, cy - s * 0.58, cy + s * 0.58, cy + s * 0.58],
            color=color, lw=2.0, solid_capstyle="round", zorder=zorder + 0.5)


def draw_offset_icon(ax, cx, cy, size=0.28, color=NL_EDGE, zorder=6):
    """Draw a piecewise-offset (stiction compensation) characteristic icon."""
    s = size
    ax.plot([cx - s, cx + s], [cy, cy], color=TEXT_MUTED, lw=0.8, zorder=zorder)
    ax.plot([cx, cx], [cy - s * 0.78, cy + s * 0.78], color=TEXT_MUTED, lw=0.8, zorder=zorder)
    # Negative branch shifted down further, positive branch shifted down slightly, origin dot
    ax.plot([cx - s * 0.85, cx - 0.03], [cy - s * 0.72, cy - s * 0.32],
            color=color, lw=1.9, zorder=zorder + 0.5)
    ax.plot([cx + 0.03, cx + s * 0.85], [cy - s * 0.08, cy + s * 0.58],
            color=color, lw=1.9, zorder=zorder + 0.5)
    ax.plot(cx, cy, marker="o", markersize=3.2, color=color, zorder=zorder + 0.8)


def draw_sampler_icon(ax, cx, cy, w=0.58, color=IF_EDGE, zorder=6):
    """Draw a classic discrete-time ideal sampler switch symbol inside an ADC block."""
    x_l, x_r = cx - w / 2.0, cx + w / 2.0
    # Leads
    ax.plot([x_l - 0.14, x_l], [cy, cy], color=COL_ANALOG_LINE, lw=1.8, zorder=zorder)
    ax.plot([x_r, x_r + 0.14], [cy, cy], color=COL_DIGITAL_LINE, lw=1.8, ls="--", zorder=zorder)
    # Switch blade angled open from right terminal towards left (signal flows R->L in feedback!)
    ax.plot([x_r, x_l + 0.06], [cy, cy + 0.22], color=color, lw=2.0, zorder=zorder + 0.5)
    # Terminals
    ax.plot(x_r, cy, marker="o", markersize=4.0, color=color, zorder=zorder + 0.8)
    ax.plot(x_l, cy, marker="o", markersize=4.0, color=color, zorder=zorder + 0.8)
    # Curved sampling arrow
    arc = FancyArrowPatch(
        (cx - 0.06, cy + 0.27), (cx - 0.16, cy + 0.05),
        connectionstyle="arc3,rad=0.35",
        arrowstyle="-|>,head_length=4.5,head_width=2.8",
        color=color, lw=1.2, zorder=zorder + 0.6
    )
    ax.add_patch(arc)


def draw_sum(ax, cx, cy, r=0.28, label=r"$\Sigma$", sign_left="+", sign_bot="−",
             edge=COL_DIGITAL_LINE, zorder=5):
    """Draw a circular summing junction with clear +/- signs."""
    circ = Circle((cx, cy), r, facecolor="white", edgecolor=edge, linewidth=2.0, zorder=zorder)
    ax.add_patch(circ)
    ax.text(cx, cy, label, ha="center", va="center", fontsize=12.5,
            fontweight="bold", color=TEXT_DARK, zorder=zorder + 1)
    # Signs outside the circle on incoming arms
    if sign_left:
        ax.text(cx - r - 0.16, cy + 0.21, sign_left, ha="center", va="center",
                fontsize=12.5, fontweight="bold", color=TEXT_DARK, zorder=zorder + 1)
    if sign_bot:
        ax.text(cx + 0.22, cy - r - 0.17, sign_bot, ha="center", va="center",
                fontsize=13.5, fontweight="bold", color=TEXT_DARK, zorder=zorder + 1)
    return {"left": (cx - r, cy), "right": (cx + r, cy),
            "top": (cx, cy + r), "bottom": (cx, cy - r)}


def draw_signal_arrow(ax, p1, p2, kind="digital", label=None, label_pos=None,
                      ha="center", va="bottom", lw=2.0, zorder=3,
                      label_size=8.4, label_bg=True):
    """Draw a straight signal arrow styled for digital (blue dashed) or analog (red solid)."""
    if kind == "digital":
        color, ls = COL_DIGITAL_LINE, (0, (5, 3))
    elif kind == "analog":
        color, ls = COL_ANALOG_LINE, "-"
        lw = max(lw, 2.3)
    else:
        color, ls = COL_SUPER_LINE, ":"
        lw = 1.4

    arrow = FancyArrowPatch(
        p1, p2,
        arrowstyle="-|>,head_length=7.5,head_width=4.2",
        color=color, linewidth=lw, linestyle=ls,
        shrinkA=0, shrinkB=0, zorder=zorder
    )
    ax.add_patch(arrow)

    if label:
        lx, ly = label_pos if label_pos else ((p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0 + 0.12)
        bbox_kw = dict(boxstyle="round,pad=0.14", facecolor="white", edgecolor="none", alpha=0.88) if label_bg else None
        ax.text(lx, ly, label, ha=ha, va=va, fontsize=label_size,
                color=color, bbox=bbox_kw, zorder=zorder + 2)


def draw_polyline_arrow(ax, pts, kind="digital", lw=2.0, zorder=3):
    """Draw a multi-segment orthogonal signal path with arrowhead on the last segment."""
    if kind == "digital":
        color, ls = COL_DIGITAL_LINE, (0, (5, 3))
    elif kind == "analog":
        color, ls = COL_ANALOG_LINE, "-"
        lw = max(lw, 2.3)
    else:
        color, ls = COL_SUPER_LINE, ":"
        lw = 1.4

    xs = [p[0] for p in pts[:-1]]
    ys = [p[1] for p in pts[:-1]]
    # Draw segments up to second-to-last point
    if len(pts) > 2:
        ax.plot(xs, ys, color=color, lw=lw, ls=ls, solid_joinstyle="miter", zorder=zorder)
    # Last segment with arrowhead
    arrow = FancyArrowPatch(
        pts[-2], pts[-1],
        arrowstyle="-|>,head_length=7.5,head_width=4.2",
        color=color, linewidth=lw, linestyle=ls,
        shrinkA=0, shrinkB=0, zorder=zorder
    )
    ax.add_patch(arrow)


def build_diagram(out_dir: Path):
    setup_matplotlib()

    # Canvas geometry (units = inches)
    W, H = 31.5, 13.6
    fig, ax = plt.subplots(figsize=(W, H))
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.set_aspect("equal")
    ax.axis("off")

    # -----------------------------------------------------------------------
    # Title Banner
    # -----------------------------------------------------------------------
    ax.text(
        0.55, H - 0.48,
        "MTE 484 Lab 3 — Cascaded Ball-and-Beam Digital Control System Block Diagram (Final Controller Design)",
        ha="left", va="center", fontsize=17.5, fontweight="bold", color=TEXT_DARK
    )
    ax.text(
        0.55, H - 0.90,
        r"Final code configuration:  APP_STATE_BALL_CONTROL,  USE_CUSTOM_BALL_CONTROLLER = 1,  "
        r"ISR period $T_s = 0.5\ \mathrm{ms}$ ($f_s = 2\ \mathrm{kHz}$),  14-bit ADC (3-sample average),  24 kHz PWM drive",
        ha="left", va="center", fontsize=10.5, color=TEXT_MUTED
    )

    # -----------------------------------------------------------------------
    # Major Structural Containers (Arduino Digital System vs Physical Apparatus)
    # -----------------------------------------------------------------------
    y_main = 8.95   # Main horizontal forward path centerline
    y_in_fb = 5.45  # Inner feedback loop centerline (motor angle)
    y_out_fb = 2.45 # Outer feedback loop centerline (ball position)

    # Arduino UNO R4 Container (Digital Control System + Hardware Interfaces)
    ard_x0, ard_y0, ard_w, ard_h = 0.40, 0.95, 22.15, 11.15
    ard_box = FancyBboxPatch(
        (ard_x0, ard_y0), ard_w, ard_h,
        boxstyle="round,pad=0.0,rounding_size=0.22",
        facecolor=ARD_BG, edgecolor=ARD_BORDER, linewidth=2.0,
        linestyle=(0, (8, 4)), zorder=0.5
    )
    ax.add_patch(ard_box)
    ax.text(
        ard_x0 + 0.28, ard_y0 + ard_h - 0.30,
        r"ARDUINO UNO R4 — DIGITAL CONTROL SYSTEM  (Discrete-Time ISR:  interval_control_code(),  $T_s = 0.5\ \mathrm{ms}$,  $f_s = 2\ \mathrm{kHz}$)",
        ha="left", va="center", fontsize=11.0, fontweight="bold", color=ARD_BORDER, zorder=1
    )

    # Physical Apparatus Container (Plant + Physical Sensors — Continuous-Time / Analog)
    app_x0, app_y0, app_w, app_h = 23.05, 0.95, 8.05, 11.15
    app_box = FancyBboxPatch(
        (app_x0, app_y0), app_w, app_h,
        boxstyle="round,pad=0.0,rounding_size=0.22",
        facecolor=APP_BG, edgecolor=APP_BORDER, linewidth=2.4,
        linestyle="-.", zorder=0.5
    )
    ax.add_patch(app_box)
    ax.text(
        app_x0 + 0.25, app_y0 + app_h - 0.30,
        "APPARATUS — PHYSICAL PLANT & SENSORS (Analog / Continuous-Time)",
        ha="left", va="center", fontsize=10.8, fontweight="bold", color=APP_BORDER, zorder=1
    )

    # Subtle inner-loop highlight box inside Arduino (visual grouping only)
    inner_bg = FancyBboxPatch(
        (11.75, 4.15), 10.50, 6.95,
        boxstyle="round,pad=0.0,rounding_size=0.18",
        facecolor="#E0F2FE", edgecolor="#0284C7", linewidth=1.1,
        linestyle=":", alpha=0.35, zorder=0.8
    )
    ax.add_patch(inner_bg)
    ax.text(
        11.95, 10.88,
        "Inner Motor-Angle Control Loop",
        ha="left", va="center", fontsize=9.2, fontweight="bold", color="#0369A1", zorder=1.2
    )

    # -----------------------------------------------------------------------
    # FORWARD PATH BLOCKS (Strict Left -> Right Sequence)
    # -----------------------------------------------------------------------
    # 1. System Input (Reference Set Point)
    b_ref = draw_block(
        ax, cx=1.70, cy=y_main, w=2.25, h=1.85,
        title="Reference Input",
        body_lines=[
            ("Desired Ball Position", 9.0, TEXT_DARK),
            (r"Square Wave: $0.10 \leftrightarrow 0.25\ \mathrm{m}$", 9.2, TEXT_DARK),
            (r"$T = 20\ \mathrm{s}$, 50% duty", 8.6, TEXT_MUTED),
        ],
        code_line="pos_desired_set()",
        fill=SW_FILL, edge=SW_EDGE
    )

    # 2. Input Low-Pass Pre-Filter
    b_lpf = draw_block(
        ax, cx=4.95, cy=y_main, w=2.35, h=1.85,
        title="Input Low-Pass Filter",
        body_lines=[
            (r"$H_{\mathrm{LPF}}(z) = \dfrac{z + 1}{3061\,z - 3059}$", 11.2, TEXT_DARK),
            (r"(Tustin of $\frac{1}{0.765s+1}$)", 8.4, TEXT_MUTED),
        ],
        code_line="input_lowpass_filter()",
        fill=SW_FILL, edge=SW_EDGE
    )

    # 3. Outer Summing Junction (ball position error)
    s_outer = draw_sum(ax, cx=7.18, cy=y_main, r=0.28, sign_left="+", sign_bot="−")

    # 4. Outer-Loop Ball Position Controller (2nd order)
    b_cball = draw_block(
        ax, cx=9.55, cy=y_main, w=3.20, h=1.95,
        title="Outer Ball Controller (2nd-Order)",
        body_lines=[
            (r"$C_{\mathrm{ball}}(z) = \dfrac{-3.0135\,z^2 - 0.001337\,z + 3.0122}{z^2 - 1.9658\,z + 0.9661}$", 10.0, TEXT_DARK),
            (r"States: state0, state1  ($T_s = 0.5\ \mathrm{ms}$)", 8.0, TEXT_MUTED),
        ],
        code_line="custom_ball_controller_...()",
        fill=SW_FILL, edge=SW_EDGE
    )

    # 5. Desired Motor Angle Saturation (Nonlinear)
    b_tsat = draw_block(
        ax, cx=12.90, cy=y_main, w=1.75, h=1.85,
        title="Angle Saturation",
        body_lines=[
            ("", 8.0, TEXT_DARK),
            ("", 8.0, TEXT_DARK),
            (r"$\pm 0.7\ \mathrm{rad}$", 9.6, TEXT_DARK),
        ],
        code_line="THETA_DESIRED_MAX",
        fill=NL_FILL, edge=NL_EDGE
    )
    draw_saturation_icon(ax, cx=12.90, cy=y_main + 0.14, size=0.30)

    # 6. Inner Summing Junction (motor angle error)
    s_inner = draw_sum(ax, cx=14.68, cy=y_main, r=0.28, sign_left="+", sign_bot="−")

    # 7. Inner-Loop Motor Controller (1st order)
    b_cmot = draw_block(
        ax, cx=16.85, cy=y_main, w=2.70, h=1.95,
        title="Inner Motor Controller",
        body_lines=[
            (r"$C_{\mathrm{mot}}(z) = \dfrac{-4.9717\,z + 4.8363}{2.012475\,z - 1.987525}$", 10.6, TEXT_DARK),
            (r"(Tustin of $\frac{-2.452s - 135.4}{s + 24.95}$)", 8.3, TEXT_MUTED),
        ],
        code_line="motor_controller_theta_to_volt_1()",
        code_size=7.4,
        fill=SW_FILL, edge=SW_EDGE
    )

    # 8. Stiction Compensation & E-Stop Cutoff (Nonlinear Offset)
    b_stick = draw_block(
        ax, cx=19.85, cy=y_main, w=2.35, h=2.05,
        title="Stiction Comp. & E-Stop",
        body_lines=[
            ("", 7.0, TEXT_DARK),
            (r"$u>0:\ u - 0.1034\ \mathrm{V}$", 8.5, TEXT_DARK),
            (r"$u<0:\ u - 0.5763\ \mathrm{V}$", 8.5, TEXT_DARK),
            (r"$u=0$ or $|\theta|>0.8\ \mathrm{rad}: 0\ \mathrm{V}$", 8.0, "#B91C1C"),
        ],
        code_line="motor_voltage_no_stick_set()",
        code_size=7.5,
        fill=NL_FILL, edge=NL_EDGE
    )
    draw_offset_icon(ax, cx=19.85, cy=y_main + 0.44, size=0.22)

    # Put Voltage Saturation + ZOH/PWM cleanly in column? No, keep straight left-to-right!
    # Wait: let's check x coordinates! b_stick right edge is 19.85 + 1.175 = 21.025!
    # Let's check remaining width in Arduino vs Apparatus!
    # Ah! We want Voltage Sat AND ZOH/PWM Driver BEFORE Apparatus starts!
    # Let's adjust the x-positions neatly so everything fits with generous spacing on W=35.0!
    plt.close(fig)


def build_diagram_full(out_dir: Path):
    """Build the properly spaced full-width left-to-right block diagram."""
    setup_matplotlib()

    # Generous landscape canvas so every single block & equation has crisp spacing
    W, H = 37.0, 14.2
    fig, ax = plt.subplots(figsize=(W, H))
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.set_aspect("equal")
    ax.axis("off")

    # -----------------------------------------------------------------------
    # Title Banner
    # -----------------------------------------------------------------------
    ax.text(
        0.55, H - 0.46,
        "MTE 484 Lab 3 — Ball-and-Beam Cascaded Digital Control System Block Diagram (Final Controller Design)",
        ha="left", va="center", fontsize=19.0, fontweight="bold", color=TEXT_DARK
    )
    ax.text(
        0.55, H - 0.90,
        r"Active Arduino configuration:  APP_STATE_BALL_CONTROL,  USE_CUSTOM_BALL_CONTROLLER = 1,  "
        r"ISR period $T_s = 0.5\ \mathrm{ms}$ ($f_s = 2\ \mathrm{kHz}$),  14-bit ADC (3-sample average),  24 kHz PWM drive",
        ha="left", va="center", fontsize=11.0, color=TEXT_MUTED
    )

    # Vertical tracks
    y_main   = 9.35   # Straight Left -> Right forward path
    y_in_fb  = 5.65   # Inner loop feedback (motor angle)
    y_out_fb = 2.55   # Outer loop feedback (ball position)

    # -----------------------------------------------------------------------
    # Structural Containers: Arduino UNO R4 (Left) | Apparatus (Right)
    # -----------------------------------------------------------------------
    ard_x0, ard_y0, ard_w, ard_h = 0.45, 0.90, 26.75, 11.75
    ard_box = FancyBboxPatch(
        (ard_x0, ard_y0), ard_w, ard_h,
        boxstyle="round,pad=0.0,rounding_size=0.24",
        facecolor=ARD_BG, edgecolor=ARD_BORDER, linewidth=2.1,
        linestyle=(0, (8, 4)), zorder=0.5
    )
    ax.add_patch(ard_box)
    ax.text(
        ard_x0 + 0.30, ard_y0 + ard_h - 0.32,
        r"ARDUINO UNO R4 — DIGITAL CONTROL SYSTEM  (Discrete-Time ISR:  interval_control_code(),  $T_s = 0.5\ \mathrm{ms}$,  $f_s = 2\ \mathrm{kHz}$)",
        ha="left", va="center", fontsize=11.5, fontweight="bold", color=ARD_BORDER, zorder=1
    )

    app_x0, app_y0, app_w, app_h = 27.80, 0.90, 8.75, 11.75
    app_box = FancyBboxPatch(
        (app_x0, app_y0), app_w, app_h,
        boxstyle="round,pad=0.0,rounding_size=0.24",
        facecolor=APP_BG, edgecolor=APP_BORDER, linewidth=2.5,
        linestyle="-.", zorder=0.5
    )
    ax.add_patch(app_box)
    ax.text(
        app_x0 + 0.28, app_y0 + app_h - 0.32,
        "APPARATUS — PHYSICAL PLANT & SENSORS (Analog)",
        ha="left", va="center", fontsize=11.3, fontweight="bold", color=APP_BORDER, zorder=1
    )

    # Subtle inner-loop grouping zone inside Arduino
    inner_bg = FancyBboxPatch(
        (13.85, 4.30), 13.05, 7.25,
        boxstyle="round,pad=0.0,rounding_size=0.18",
        facecolor="#E0F2FE", edgecolor="#0284C7", linewidth=1.2,
        linestyle=":", alpha=0.38, zorder=0.8
    )
    ax.add_patch(inner_bg)
    ax.text(
        14.10, 11.30,
        "Inner Loop: Motor Angle Control",
        ha="left", va="center", fontsize=9.8, fontweight="bold", color="#0369A1", zorder=1.2
    )

    # Subtle outer-loop label inside Arduino
    ax.text(
        0.80, 11.30,
        "Outer Loop: Ball Position Control",
        ha="left", va="center", fontsize=9.8, fontweight="bold", color="#1D4ED8", zorder=1.2
    )

    # -----------------------------------------------------------------------
    # FORWARD PATH BLOCKS (Left -> Right)
    # -----------------------------------------------------------------------
    # 1. Reference Input (System Input)
    b_ref = draw_block(
        ax, cx=1.80, cy=y_main, w=2.30, h=2.05,
        title="System Input (Ref)",
        body_lines=[
            ("Desired Ball Position", 9.4, TEXT_DARK),
            (r"Square Wave: $0.10 \leftrightarrow 0.25\ \mathrm{m}$", 9.4, TEXT_DARK),
            (r"Period $20\ \mathrm{s}$, 50% duty", 8.8, TEXT_MUTED),
        ],
        code_line="pos_desired_set()",
        fill=SW_FILL, edge=SW_EDGE
    )

    # 2. Input Low-Pass Pre-Filter
    b_lpf = draw_block(
        ax, cx=5.20, cy=y_main, w=2.45, h=2.05,
        title="Input Low-Pass Filter",
        body_lines=[
            (r"$H_{\mathrm{LPF}}(z) = \dfrac{z + 1}{3061\,z - 3059}$", 11.5, TEXT_DARK),
            (r"Tustin of $\frac{1}{0.765s + 1}$", 8.8, TEXT_MUTED),
        ],
        code_line="input_lowpass_filter()",
        fill=SW_FILL, edge=SW_EDGE
    )

    # 3. Outer Summing Junction
    s_outer = draw_sum(ax, cx=7.65, cy=y_main, r=0.29, sign_left="+", sign_bot="−")

    # 4. Outer Ball Position Controller
    b_cball = draw_block(
        ax, cx=10.35, cy=y_main, w=3.45, h=2.10,
        title="Outer Ball Controller (2nd-Order)",
        body_lines=[
            (r"$C_{\mathrm{ball}}(z) = \dfrac{-3.0135\,z^2 - 0.001337\,z + 3.0122}{z^2 - 1.9658\,z + 0.9661}$", 10.4, TEXT_DARK),
            (r"States: state0, state1  ($T_s = 0.5\ \mathrm{ms}$)", 8.4, TEXT_MUTED),
        ],
        code_line="custom_ball_controller_...()",
        fill=SW_FILL, edge=SW_EDGE
    )

    # 5. Desired Angle Saturation (Nonlinear)
    b_tsat = draw_block(
        ax, cx=13.95, cy=y_main, w=1.75, h=2.05,
        title="Angle Saturation",
        body_lines=[
            ("", 8.0, TEXT_DARK),
            ("", 8.0, TEXT_DARK),
            (r"$\pm 0.7\ \mathrm{rad}$", 10.0, TEXT_DARK),
        ],
        code_line="THETA_DESIRED_MAX",
        code_size=7.6,
        fill=NL_FILL, edge=NL_EDGE
    )
    draw_saturation_icon(ax, cx=13.95, cy=y_main + 0.16, size=0.31)

    # 6. Inner Summing Junction
    s_inner = draw_sum(ax, cx=15.95, cy=y_main, r=0.29, sign_left="+", sign_bot="−")

    # 7. Inner Motor Controller
    b_cmot = draw_block(
        ax, cx=18.25, cy=y_main, w=2.80, h=2.10,
        title="Inner Motor Controller",
        body_lines=[
            (r"$C_{\mathrm{mot}}(z) = \dfrac{-4.9717\,z + 4.8363}{2.012475\,z - 1.987525}$", 10.9, TEXT_DARK),
            (r"Tustin of $\frac{-2.452s - 135.4}{s + 24.95}$", 8.6, TEXT_MUTED),
        ],
        code_line="motor_controller_theta_to_volt_1()",
        code_size=7.4,
        fill=SW_FILL, edge=SW_EDGE
    )

    # 8. Stiction Compensation & E-Stop (Nonlinear Offset)
    b_stick = draw_block(
        ax, cx=21.45, cy=y_main, w=2.30, h=2.15,
        title="Stiction Comp. & E-Stop",
        body_lines=[
            ("", 6.0, TEXT_DARK),
            (r"$u>0:\ u - 0.1034\ \mathrm{V}$", 8.6, TEXT_DARK),
            (r"$u<0:\ u - 0.5763\ \mathrm{V}$", 8.6, TEXT_DARK),
            (r"$u=0$ or $|\theta|>0.8:\ 0\ \mathrm{V}$", 8.2, "#B91C1C"),
        ],
        code_line="motor_voltage_no_stick_set()",
        code_size=7.2,
        fill=NL_FILL, edge=NL_EDGE
    )
    draw_offset_icon(ax, cx=21.45, cy=y_main + 0.48, size=0.22)

    # 9. Voltage & PWM Saturation (Nonlinear)
    b_vsat = draw_block(
        ax, cx=24.15, cy=y_main, w=1.80, h=2.05,
        title="Volt / Duty Sat.",
        body_lines=[
            ("", 7.0, TEXT_DARK),
            ("", 7.0, TEXT_DARK),
            (r"$\pm 6.0\ \mathrm{V}$, $\leq 99.2\%$", 9.0, TEXT_DARK),
        ],
        code_line="motor_voltage_set()",
        code_size=7.5,
        fill=NL_FILL, edge=NL_EDGE
    )
    draw_saturation_icon(ax, cx=24.15, cy=y_main + 0.16, size=0.30)

    # 10. ZOH & PWM Driver (Digital -> Analog Interface)
    b_zoh = draw_block(
        ax, cx=26.20, cy=y_main, w=1.70, h=2.05,
        title="ZOH / PWM Drive",
        body_lines=[
            (r"$G_{\mathrm{ZOH}}(s) = \dfrac{1-e^{-sT_s}}{s}$", 9.6, TEXT_DARK),
            (r"$24\ \mathrm{kHz}$ PWM", 8.5, TEXT_MUTED),
        ],
        code_line="D9 (PWM), D8 (DIR)",
        code_size=7.5,
        fill=IF_FILL, edge=IF_EDGE
    )

    # -----------------------------------------------------------------------
    # PHYSICAL APPARATUS BLOCKS (Right side, Continuous-Time / Analog)
    # -----------------------------------------------------------------------
    # 11. Motor & Gearbox Plant (inside Apparatus)
    b_pmot = draw_block(
        ax, cx=29.25, cy=y_main, w=2.45, h=2.10,
        title="DC Motor & Gear",
        body_lines=[
            (r"$P_{\mathrm{mot}}(s) = \dfrac{-1.8906}{0.018107\,s^2 + s}$", 10.8, TEXT_DARK),
            (r"($K_1=-1.8906,\ \tau=0.0181\ \mathrm{s}$)", 8.0, TEXT_MUTED),
        ],
        code_line="incl. physical stiction",
        code_size=7.6,
        fill=APP_FILL, edge=APP_EDGE
    )

    # 12. Gear-to-Beam Linkage Gain K2 (inside Apparatus)
    b_k2 = draw_block(
        ax, cx=32.25, cy=y_main, w=1.65, h=1.85,
        title="Linkage Gain",
        body_lines=[
            (r"$\dfrac{\Phi(s)}{\Theta(s)} = K_2$", 10.2, TEXT_DARK),
            (r"$K_2 = 0.0609$", 9.8, TEXT_DARK),
        ],
        code_line="[rad / rad]",
        code_size=7.8,
        fill=APP_FILL, edge=APP_EDGE
    )

    # 13. Ball-on-Beam Plant K3 / s^2 (inside Apparatus)
    b_k3 = draw_block(
        ax, cx=34.85, cy=y_main, w=2.05, h=2.10,
        title="Ball & Beam",
        body_lines=[
            (r"$\dfrac{Y(s)}{\Phi(s)} = \dfrac{K_3}{s^2} = \dfrac{-4.25}{s^2}$", 10.6, TEXT_DARK),
            (r"Stops: $0.030\text{–}0.389\ \mathrm{m}$", 8.2, TEXT_MUTED),
        ],
        code_line="[m / (rad s^2)]",
        code_size=7.5,
        fill=APP_FILL, edge=APP_EDGE
    )

    # -----------------------------------------------------------------------
    # INNER FEEDBACK LOOP (Motor Angle Measurement: Right -> Left)
    # -----------------------------------------------------------------------
    # 14. Motor Angle Potentiometer (inside Apparatus)
    b_pot = draw_block(
        ax, cx=29.65, cy=y_in_fb, w=2.55, h=1.65,
        title="Motor Potentiometer",
        body_lines=[
            ("Analog Angle Sensor", 9.2, TEXT_DARK),
            (r"$\theta(t)\ [\mathrm{rad}] \rightarrow v_\theta(t)\ [\mathrm{V}]$", 9.0, TEXT_MUTED),
        ],
        code_line="MOT_PIN = A0",
        fill=APP_FILL, edge=APP_EDGE
    )

    # 15. Inner Sampler & 14-bit ADC (Analog -> Digital Interface)
    b_adc_mot = draw_block(
        ax, cx=24.30, cy=y_in_fb, w=2.75, h=1.85,
        title="Sampler & 14-bit ADC",
        body_lines=[
            ("", 7.0, TEXT_DARK),
            ("", 7.0, TEXT_DARK),
            (r"$T_s = 0.5\ \mathrm{ms}$, 3-sample avg", 8.6, TEXT_DARK),
        ],
        code_line="pot_angle_populate()",
        code_size=7.8,
        fill=IF_FILL, edge=IF_EDGE
    )
    draw_sampler_icon(ax, cx=24.30, cy=y_in_fb + 0.14, w=0.60)

    # 16. Angle Sensor Scaling & Offset (Digital)
    b_scale_mot = draw_block(
        ax, cx=19.25, cy=y_in_fb, w=3.75, h=1.85,
        title="Angle Sensor Scaling & Offset",
        body_lines=[
            (r"$\mathrm{angle} = -3.6630\times 10^{-4}\cdot\mathrm{raw} + 1.7962$", 9.8, TEXT_DARK),
            (r"Units: $[\mathrm{rad}]$  (14-bit: $0\text{–}16383$ counts)", 8.4, TEXT_MUTED),
        ],
        code_line="pot_angle_read_eng()",
        fill=SW_FILL, edge=SW_EDGE
    )

    # -----------------------------------------------------------------------
    # OUTER FEEDBACK LOOP (Ball Position Measurement: Right -> Left)
    # -----------------------------------------------------------------------
    # 17. Ball Position Sensor (inside Apparatus)
    b_bsens = draw_block(
        ax, cx=31.95, cy=y_out_fb, w=2.95, h=1.65,
        title="Ball Position Sensor",
        body_lines=[
            ("Resistive Track on Beam", 9.2, TEXT_DARK),
            (r"$y(t)\ [\mathrm{m}] \rightarrow v_y(t)\ [\mathrm{V}]$", 9.0, TEXT_MUTED),
        ],
        code_line="BAL_PIN = A1",
        fill=APP_FILL, edge=APP_EDGE
    )

    # 18. Outer Sampler & 14-bit ADC (Analog -> Digital Interface)
    b_adc_bal = draw_block(
        ax, cx=24.30, cy=y_out_fb, w=2.75, h=1.85,
        title="Sampler & 14-bit ADC",
        body_lines=[
            ("", 7.0, TEXT_DARK),
            ("", 7.0, TEXT_DARK),
            (r"$T_s = 0.5\ \mathrm{ms}$, 3-sample avg", 8.6, TEXT_DARK),
        ],
        code_line="sense_distance_populate()",
        code_size=7.4,
        fill=IF_FILL, edge=IF_EDGE
    )
    draw_sampler_icon(ax, cx=24.30, cy=y_out_fb + 0.14, w=0.60)

    # 19. Ball Position Scaling & Offset (Digital)
    b_scale_bal = draw_block(
        ax, cx=15.30, cy=y_out_fb, w=4.25, h=1.85,
        title="Ball Position Scaling & Offset",
        body_lines=[
            (r"$\mathrm{position} = 2.4464\times 10^{-5}\cdot\mathrm{raw} + 5.2481\times 10^{-3}$", 9.7, TEXT_DARK),
            (r"Units: $[\mathrm{m}]$  (14-bit: $0\text{–}16383$ counts)", 8.4, TEXT_MUTED),
        ],
        code_line="sense_distance_read_eng()",
        fill=SW_FILL, edge=SW_EDGE
    )

    # -----------------------------------------------------------------------
    # SIGNAL ARROWS — FORWARD PATH
    # -----------------------------------------------------------------------
    # Digital signals (blue dashed)
    draw_signal_arrow(
        ax, b_ref["right"], b_lpf["left"], kind="digital",
        label="pos_desired\n" + r"$r[k]$ [m]",
        label_pos=((b_ref["right"][0] + b_lpf["left"][0]) / 2.0, y_main + 0.18),
        va="bottom", label_size=8.2
    )
    draw_signal_arrow(
        ax, b_lpf["right"], s_outer["left"], kind="digital",
        label="dist_target_filt\n" + r"$r_f[k]$ [m]",
        label_pos=((b_lpf["right"][0] + s_outer["left"][0]) / 2.0 - 0.05, y_main + 0.18),
        va="bottom", label_size=7.8
    )
    draw_signal_arrow(
        ax, s_outer["right"], b_cball["left"], kind="digital",
        label="err\n" + r"$e_y[k]$ [m]",
        label_pos=((s_outer["right"][0] + b_cball["left"][0]) / 2.0, y_main + 0.18),
        va="bottom", label_size=8.1
    )
    draw_signal_arrow(
        ax, b_cball["right"], b_tsat["left"], kind="digital",
        label="angle_desired\n" + r"$\theta_{\mathrm{des}}[k]$ [rad]",
        label_pos=((b_cball["right"][0] + b_tsat["left"][0]) / 2.0, y_main + 0.18),
        va="bottom", label_size=7.8
    )
    draw_signal_arrow(
        ax, b_tsat["right"], s_inner["left"], kind="digital",
        label="theta_desired\n" + r"$\theta_{\mathrm{sat}}[k]$ [rad]",
        label_pos=((b_tsat["right"][0] + s_inner["left"][0]) / 2.0 - 0.06, y_main + 0.18),
        va="bottom", label_size=7.8
    )
    draw_signal_arrow(
        ax, s_inner["right"], b_cmot["left"], kind="digital",
        label="err\n" + r"$e_\theta[k]$ [rad]",
        label_pos=((s_inner["right"][0] + b_cmot["left"][0]) / 2.0, y_main + 0.18),
        va="bottom", label_size=8.0
    )
    draw_signal_arrow(
        ax, b_cmot["right"], b_stick["left"], kind="digital",
        label="u\n" + r"$v_{\mathrm{ctrl}}[k]$ [V]",
        label_pos=((b_cmot["right"][0] + b_stick["left"][0]) / 2.0, y_main + 0.18),
        va="bottom", label_size=8.0
    )
    draw_signal_arrow(
        ax, b_stick["right"], b_vsat["left"], kind="digital",
        label="volts\n[V]",
        label_pos=((b_stick["right"][0] + b_vsat["left"][0]) / 2.0, y_main + 0.18),
        va="bottom", label_size=8.0
    )
    draw_signal_arrow(
        ax, b_vsat["right"], b_zoh["left"], kind="digital",
        label="duty [%]\nDIR",
        label_pos=((b_vsat["right"][0] + b_zoh["left"][0]) / 2.0, y_main + 0.18),
        va="bottom", label_size=7.8
    )

    # Analog signals (red solid) — starting at ZOH / PWM output!
    draw_signal_arrow(
        ax, b_zoh["right"], b_pmot["left"], kind="analog",
        label=r"$v_m(t)$" + "\n[V]",
        label_pos=((b_zoh["right"][0] + b_pmot["left"][0]) / 2.0 + 0.02, y_main + 0.18),
        va="bottom", label_size=8.6
    )

    # Motor angle theta(t) between P_mot and K2 (with tap node)
    x_tap_theta = (b_pmot["right"][0] + b_k2["left"][0]) / 2.0
    draw_signal_arrow(
        ax, b_pmot["right"], b_k2["left"], kind="analog",
        label=r"$\theta(t)$" + "\n[rad]",
        label_pos=(x_tap_theta, y_main + 0.18),
        va="bottom", label_size=8.6
    )
    ax.plot(x_tap_theta, y_main, marker="o", markersize=6.0, color=COL_ANALOG_LINE, zorder=6)

    # Beam angle phi(t) between K2 and K3/s^2
    draw_signal_arrow(
        ax, b_k2["right"], b_k3["left"], kind="analog",
        label=r"$\phi(t)$" + "\n[rad]",
        label_pos=((b_k2["right"][0] + b_k3["left"][0]) / 2.0, y_main + 0.18),
        va="bottom", label_size=8.6
    )

    # SYSTEM OUTPUT y(t) (Right-most arrow!)
    x_tap_y = b_k3["right"][0] + 0.38
    x_out_end = W - 0.18
    # Actually keep output arrow cleanly extending right out of Apparatus box!
    draw_signal_arrow(
        ax, b_k3["right"], (W - 0.15, y_main), kind="analog",
        label=None
    )
    ax.plot(x_tap_y, y_main, marker="o", markersize=6.0, color=COL_ANALOG_LINE, zorder=6)
    ax.text(
        b_k3["right"][0] + 0.42, y_main + 0.28,
        r"$y(t)$ [m]" + "\nSystem Output\n(Ball Position)",
        ha="center", va="bottom", fontsize=9.0, fontweight="bold",
        color=COL_ANALOG_LINE,
        bbox=dict(boxstyle="round,pad=0.18", facecolor="white", edgecolor=COL_ANALOG_LINE, lw=1.0, alpha=0.95),
        zorder=7
    )

    # -----------------------------------------------------------------------
    # SIGNAL ARROWS — INNER FEEDBACK LOOP (theta(t) -> Pot -> ADC -> Scaling -> Inner Sum)
    # -----------------------------------------------------------------------
    # Analog: tap theta(t) down to Motor Potentiometer right side (wait: tap x is 30.95, Pot cx is 29.65, right is 30.925!)
    # Let's make sure the vertical tap goes cleanly into top or right of Potentiometer!
    # Pot cx=29.65, w=2.55 => right=30.925, x_tap_theta = (30.475 + 31.425)/2 = 30.95 -> route cleanly to right edge of Pot?
    # Better: move x_tap_theta vertically down to y_in_fb, then left into Pot right!
    # Wait: 30.95 is very close to 30.925, so let's connect to the RIGHT of b_pot by placing b_pot at cx=29.35 (right=30.625)
    # Actually let's check: b_pot was already drawn at cx=29.65 (top=(29.65, 6.475), right=(30.925, 5.65)).
    # Going from (x_tap_theta=30.95, y_main) down to (30.95, y_in_fb + 1.25) then left to (29.65, y_in_fb + 1.25) then down to b_pot["top"] is super clean!
    draw_polyline_arrow(
        ax,
        [(x_tap_theta, y_main), (x_tap_theta, y_in_fb + 1.30), (b_pot["top"][0], y_in_fb + 1.30), b_pot["top"]],
        kind="analog"
    )
    ax.text(
        x_tap_theta - 0.16, 7.55,
        r"$\theta(t)$ [rad]", ha="right", va="center", fontsize=8.4, color=COL_ANALOG_LINE,
        bbox=dict(boxstyle="round,pad=0.12", facecolor=APP_BG, edgecolor="none", alpha=0.9), zorder=5
    )

    # Analog: Motor Potentiometer -> Inner Sampler/ADC (crosses Apparatus -> Arduino boundary)
    draw_signal_arrow(
        ax, b_pot["left"], b_adc_mot["right"], kind="analog",
        label=r"$v_\theta(t)$ [V] (analog)",
        label_pos=((b_pot["left"][0] + b_adc_mot["right"][0]) / 2.0, y_in_fb + 0.18),
        va="bottom", label_size=8.4
    )

    # Digital: Inner Sampler/ADC -> Angle Scaling & Offset
    draw_signal_arrow(
        ax, b_adc_mot["left"], b_scale_mot["right"], kind="digital",
        label="s_angle_raw\n[ADC counts]",
        label_pos=((b_adc_mot["left"][0] + b_scale_mot["right"][0]) / 2.0, y_in_fb + 0.18),
        va="bottom", label_size=8.2
    )

    # Digital: Angle Scaling & Offset -> Inner Summing Junction (-)
    draw_polyline_arrow(
        ax,
        [b_scale_mot["left"], (s_inner["bottom"][0], y_in_fb), s_inner["bottom"]],
        kind="digital"
    )
    ax.text(
        s_inner["bottom"][0] - 0.18, 7.25,
        "angle\n" + r"$\theta[k]$ [rad]",
        ha="right", va="center", fontsize=8.4, color=COL_DIGITAL_LINE,
        bbox=dict(boxstyle="round,pad=0.14", facecolor="#EFF6FF", edgecolor="none", alpha=0.92), zorder=5
    )

    # Subtle supervisory E-stop connection: angle -> Stiction Comp & E-Stop (bottom)
    # Tap from inner feedback line at x=16.55 -> right to x=21.45 at y=7.15 -> up to b_stick["bottom"]
    # Wait: is there anything between y=7.15 and y_in_fb=5.65? Only b_scale_mot top is at 5.65+0.925 = 6.575,
    # and b_cmot bottom is at 9.35-1.05 = 8.30! So y=7.25 is a wide-open horizontal corridor!
    x_estop_tap = s_inner["bottom"][0]
    y_estop_bus = 7.30
    ax.plot(x_estop_tap, y_estop_bus, marker="o", markersize=4.2, color=COL_SUPER_LINE, zorder=6)
    draw_polyline_arrow(
        ax,
        [(x_estop_tap, y_estop_bus), (b_stick["bottom"][0], y_estop_bus), b_stick["bottom"]],
        kind="supervisory"
    )
    ax.text(
        (x_estop_tap + b_stick["bottom"][0]) / 2.0 + 0.1, y_estop_bus + 0.11,
        r"E-Stop monitor: if $|\mathrm{angle}| > 0.8\ \mathrm{rad} \Rightarrow v = 0\ \mathrm{V}$",
        ha="center", va="bottom", fontsize=7.8, style="italic", color=COL_SUPER_LINE,
        bbox=dict(boxstyle="round,pad=0.10", facecolor="#EFF6FF", edgecolor="none", alpha=0.9), zorder=5
    )

    # -----------------------------------------------------------------------
    # SIGNAL ARROWS — OUTER FEEDBACK LOOP (y(t) -> Ball Sensor -> ADC -> Scaling -> Outer Sum)
    # -----------------------------------------------------------------------
    # Analog: tap y(t) down along right side inside Apparatus -> into Ball Position Sensor right edge
    draw_polyline_arrow(
        ax,
        [(x_tap_y, y_main), (x_tap_y, y_out_fb), b_bsens["right"]],
        kind="analog"
    )
    ax.text(
        x_tap_y - 0.18, 5.10,
        r"$y(t)$ [m]", ha="right", va="center", fontsize=8.6, color=COL_ANALOG_LINE,
        bbox=dict(boxstyle="round,pad=0.12", facecolor=APP_BG, edgecolor="none", alpha=0.9), zorder=5
    )

    # Analog: Ball Position Sensor -> Outer Sampler/ADC (crosses Apparatus -> Arduino boundary)
    draw_signal_arrow(
        ax, b_bsens["left"], b_adc_bal["right"], kind="analog",
        label=r"$v_y(t)$ [V] (analog)",
        label_pos=((b_bsens["left"][0] + b_adc_bal["right"][0]) / 2.0, y_out_fb + 0.18),
        va="bottom", label_size=8.4
    )

    # Digital: Outer Sampler/ADC -> Ball Position Scaling & Offset
    draw_signal_arrow(
        ax, b_adc_bal["left"], b_scale_bal["right"], kind="digital",
        label="s_position_raw\n[ADC counts]",
        label_pos=((b_adc_bal["left"][0] + b_scale_bal["right"][0]) / 2.0, y_out_fb + 0.18),
        va="bottom", label_size=8.4
    )

    # Digital: Ball Position Scaling & Offset -> Outer Summing Junction (-)
    draw_polyline_arrow(
        ax,
        [b_scale_bal["left"], (s_outer["bottom"][0], y_out_fb), s_outer["bottom"]],
        kind="digital"
    )
    ax.text(
        s_outer["bottom"][0] - 0.18, 5.50,
        "position (dist)\n" + r"$y[k]$ [m]",
        ha="right", va="center", fontsize=8.5, color=COL_DIGITAL_LINE,
        bbox=dict(boxstyle="round,pad=0.14", facecolor=ARD_BG, edgecolor="none", alpha=0.92), zorder=5
    )

    # -----------------------------------------------------------------------
    # LEGEND & KEY EQUATIONS SUMMARY PANEL (bottom-left inside Arduino empty space)
    # -----------------------------------------------------------------------
    leg_x0, leg_y0, leg_w, leg_h = 0.85, 1.30, 5.95, 5.35
    leg_box = FancyBboxPatch(
        (leg_x0, leg_y0), leg_w, leg_h,
        boxstyle="round,pad=0.0,rounding_size=0.16",
        facecolor="white", edgecolor="#94A3B8", linewidth=1.3, zorder=3
    )
    ax.add_patch(leg_box)
    ax.text(
        leg_x0 + 0.25, leg_y0 + leg_h - 0.34,
        "Legend — Signal & Block Conventions",
        ha="left", va="center", fontsize=10.5, fontweight="bold", color=TEXT_DARK, zorder=4
    )
    ax.plot([leg_x0 + 0.20, leg_x0 + leg_w - 0.20],
            [leg_y0 + leg_h - 0.60, leg_y0 + leg_h - 0.60],
            color="#CBD5E1", lw=1.0, zorder=4)

    # Signal line legend entries
    y_l = leg_y0 + leg_h - 0.96
    draw_signal_arrow(ax, (leg_x0 + 0.28, y_l), (leg_x0 + 1.35, y_l), kind="digital", lw=2.2, zorder=4)
    ax.text(leg_x0 + 1.52, y_l, r"Digital (Discrete-Time) Signal  [$T_s = 0.5\ \mathrm{ms}$]",
            ha="left", va="center", fontsize=8.8, color=TEXT_DARK, zorder=4)

    y_l -= 0.52
    draw_signal_arrow(ax, (leg_x0 + 0.28, y_l), (leg_x0 + 1.35, y_l), kind="analog", lw=2.4, zorder=4)
    ax.text(leg_x0 + 1.52, y_l, "Analog (Continuous-Time) Physical Signal",
            ha="left", va="center", fontsize=8.8, color=TEXT_DARK, zorder=4)

    y_l -= 0.52
    draw_signal_arrow(ax, (leg_x0 + 0.28, y_l), (leg_x0 + 1.35, y_l), kind="supervisory", lw=1.6, zorder=4)
    ax.text(leg_x0 + 1.52, y_l, "Supervisory Safety / E-Stop Interlock",
            ha="left", va="center", fontsize=8.8, color=TEXT_DARK, zorder=4)

    # Block color legend entries
    swatch_items = [
        (SW_FILL,  SW_EDGE,  "Digital Software / Linear Control Block (Arduino)"),
        (NL_FILL,  NL_EDGE,  "Nonlinear Effect Block (Saturation / Offset / Cutoff)"),
        (IF_FILL,  IF_EDGE,  "A/D & D/A Interface (Sampler+ADC, ZOH+PWM)"),
        (APP_FILL, APP_EDGE, "Physical Apparatus Block (Plant & Sensors)"),
    ]
    y_l -= 0.62
    for fl, ed, desc in swatch_items:
        sw = FancyBboxPatch(
            (leg_x0 + 0.32, y_l - 0.16), 0.96, 0.32,
            boxstyle="round,pad=0.0,rounding_size=0.06",
            facecolor=fl, edgecolor=ed, linewidth=1.6, zorder=4
        )
        ax.add_patch(sw)
        ax.text(leg_x0 + 1.52, y_l, desc,
                ha="left", va="center", fontsize=8.7, color=TEXT_DARK, zorder=4)
        y_l -= 0.54

    # Footer note inside legend
    ax.text(
        leg_x0 + 0.28, leg_y0 + 0.38,
        r"Outer controller continuous form: $C_{\mathrm{ball}}(s) = \frac{-12260\,s - 10878.8}{s^2 + 68.923\,s + 1216.98}$",
        ha="left", va="center", fontsize=8.4, color=TEXT_MUTED, zorder=4
    )

    # Save outputs
    out_dir.mkdir(parents=True, exist_ok=True)
    pdf_path = out_dir / "lab3_block_diagram.pdf"
    png_path = out_dir / "lab3_block_diagram.png"
    svg_path = out_dir / "lab3_block_diagram.svg"

    fig.savefig(pdf_path, bbox_inches="tight", pad_inches=0.18)
    fig.savefig(png_path, dpi=250, bbox_inches="tight", pad_inches=0.18)
    fig.savefig(svg_path, bbox_inches="tight", pad_inches=0.18)
    plt.close(fig)

    print(f"Saved:\n  {pdf_path}\n  {png_path}\n  {svg_path}")


if __name__ == "__main__":
    script_dir = Path(__file__).resolve().parent
    build_diagram_full(script_dir)
