# MTE 484 Lab 3 — Final Controller Control System Block Diagram

![Lab 3 Final Controller Block Diagram](lab3_block_diagram.png)

## Files in This Folder

- **`lab3_block_diagram.pdf`** — Vector graphic (recommended for `\includegraphics` in `report/lab3/main.tex`).
- **`lab3_block_diagram.png`** — High-resolution (220 DPI) raster export for quick preview or Word/Slides.
- **`lab3_block_diagram.svg`** — Editable vector graphic.
- **`generate_block_diagram.py`** — Python (`matplotlib`) script that generates all three outputs directly from the Lab 3 final controller parameters. Run `python generate_block_diagram.py` to regenerate after any edits.

## LaTeX Inclusion Snippet (Full-Page Landscape in `report/lab3/main.tex`)

```latex
\begin{figure}[H]
  \centering
  \includegraphics[angle=90, height=0.80\textheight, width=\textwidth, keepaspectratio]{diagrams/lab3_block_diagram.pdf}
  \caption{Cascaded digital control system block diagram for the final Lab~3 ball-and-beam controller.}
  \label{fig:lab3-block-diagram}
\end{figure}
```

*(Use `angle=270` instead of `angle=90` if you want the same rotation direction as Lab 2.)*

---

## System & Code Reference Summary

Configuration represented: `APP_STATE_BALL_CONTROL` with `#define USE_CUSTOM_BALL_CONTROLLER 1` in `main/main.ino`, control ISR `interval_control_code()` at $T_s = 500\,\mu\mathrm{s}$ ($f_s = 2\,\mathrm{kHz}$), 14-bit ADC (`analogReadResolution(14)`), and 24 kHz PWM drive.

### Forward Path Blocks (Left $\to$ Right)

| Block | Domain | Code Symbol / File | Equation / Parameters | Output Variable & Units |
| :--- | :--- | :--- | :--- | :--- |
| **System Input (Ref)** | Digital | `pos_desired_set()` (`main.ino`) | Square wave $0.175 \pm 0.075\,\mathrm{m}$ ($0.10 \leftrightarrow 0.25\,\mathrm{m}$, $T=20\,\mathrm{s}$, 50% duty) | `pos_desired` ($r[k]$) [m] |
| **Input Low-Pass Filter** | Digital | `input_lowpass_filter()` (`transfer.cpp`) | $H_{\mathrm{LPF}}(z) = \dfrac{z + 1}{3061z - 3059}$ (Tustin of $\dfrac{1}{0.765s + 1}$) | `dist_target_filt` ($r_f[k]$) [m] |
| **Outer Summing Junction** | Digital | `custom_ball_controller_...()` (`transfer.cpp`) | `err = dist_target_filt - dist` ($+$ ref, $-$ feedback) | `err` ($e_y[k]$) [m] |
| **Outer Ball Controller** | Digital | `custom_ball_controller_position_to_motor_angle()` (`transfer.cpp`) | $C_{\mathrm{ball}}(z) = \dfrac{-3.0135z^2 - 0.001337z + 3.0122}{z^2 - 1.9658z + 0.9661}$ | `angle_desired` ($\theta_{\mathrm{des}}[k]$) [rad] |
| **Angle Saturation** *(Nonlinear)* | Digital | `theta_desired_saturated_get()` (`motor.cpp`) | $\mathrm{sat}_{\pm 0.7}(\theta_{\mathrm{des}})$ (`THETA_DESIRED_MAX = 0.7f`) | `theta_desired` ($\theta_{\mathrm{sat}}[k]$) [rad] |
| **Inner Summing Junction** | Digital | `motor_controller_theta_to_volt_1()` (`transfer.cpp`) | `err = theta_target - theta` ($+$ ref, $-$ feedback) | `err` ($e_\theta[k]$) [rad] |
| **Inner Motor Controller** | Digital | `motor_controller_theta_to_volt_1()` (`transfer.cpp`) | $C_{\mathrm{mot}}(z) = \dfrac{-4.9717z + 4.8363}{2.012475z - 1.987525}$ (Tustin of $\dfrac{-2.452s - 135.4}{s + 24.95}$) | `u` ($v_{\mathrm{ctrl}}[k]$) [V] |
| **Stiction Comp. & E-Stop** *(Nonlinear)* | Digital | `motor_voltage_no_stick_set()` (`motor.cpp`, `main.ino`) | $u>0:\ u - 0.1034\,\mathrm{V}$; $u<0:\ u - 0.5763\,\mathrm{V}$; $u=0$ or $\|\mathrm{angle}\| > 0.8\,\mathrm{rad}:\ 0\,\mathrm{V}$ | `volts` (`s_motor_last_set_voltage`) [V] |
| **Voltage & Duty Saturation** *(Nonlinear)* | Digital | `motor_voltage_set()` (`motor.cpp`) | $\|v\| \le 6.0\,\mathrm{V}$ (`VMAX`), $\mathrm{duty} = \min(\|v\|/6 \cdot 100\%,\, 99.2\%)$ (`DUTY_MAX`) | `duty` [%], `DIR_PIN` (`D8`) |
| **ZOH / PWM Drive** *(D/A Interface)* | Digital $\to$ Analog | `PwmOut` (`PWM_PIN = D9`, `DIR_PIN = D8`) | $G_{\mathrm{ZOH}}(s) = \dfrac{1 - e^{-sT_s}}{s}$, $24\,\mathrm{kHz}$ PWM H-bridge drive | $v_m(t)$ [V] *(Analog)* |
| **DC Motor & Gear** *(Apparatus)* | Analog | Physical motor + gearbox (incl. physical stiction) | $P_{\mathrm{mot}}(s) = \dfrac{\Theta(s)}{V_m(s)} = \dfrac{K_1}{s(\tau s + 1)} = \dfrac{-1.8906}{0.018107s^2 + s}$ | $\theta(t)$ [rad] *(Analog)* |
| **Gear-to-Beam Linkage** *(Apparatus)* | Analog | Physical mechanical linkage | $\dfrac{\Phi(s)}{\Theta(s)} = K_2 = 0.0609\ \mathrm{[rad/rad]}$ | $\phi(t)$ [rad] *(Analog)* |
| **Ball & Beam** *(Apparatus)* | Analog | Physical beam + rolling ball (stops $0.030\text{–}0.389\,\mathrm{m}$) | $\dfrac{Y(s)}{\Phi(s)} = \dfrac{K_3}{s^2} = \dfrac{-4.25}{s^2}\ \mathrm{[m/(rad\cdot s^2)]}$ | $y(t)$ [m] *(Analog, System Output)* |

### Feedback Loop Blocks (Right $\to$ Left)

| Loop | Block | Domain | Code Symbol / File | Equation / Parameters | Output Variable & Units |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Inner** | **Motor Potentiometer** *(Apparatus)* | Analog | `MOT_PIN = A0` | Physical rotary potentiometer $\theta(t) \to v_\theta(t)$ | $v_\theta(t)$ [V] *(Analog)* |
| **Inner** | **Sampler & 14-bit ADC** *(A/D)* | Analog $\to$ Digital | `pot_angle_populate()` (`position.cpp`) | $T_s = 0.5\,\mathrm{ms}$ ($2\,\mathrm{kHz}$), 14-bit ADC, 3-sample mean | `s_angle_raw` [ADC counts] |
| **Inner** | **Angle Scaling & Offset** | Digital | `pot_angle_read_eng()` (`transfer.cpp`) | $\mathrm{angle} = -3.6630\times 10^{-4}\cdot\mathrm{raw} + 1.7962$ | `angle` ($\theta[k]$) [rad] |
| **Outer** | **Ball Position Sensor** *(Apparatus)* | Analog | `BAL_PIN = A1` | Resistive linear track on beam $y(t) \to v_y(t)$ | $v_y(t)$ [V] *(Analog)* |
| **Outer** | **Sampler & 14-bit ADC** *(A/D)* | Analog $\to$ Digital | `sense_distance_populate()` (`position.cpp`) | $T_s = 0.5\,\mathrm{ms}$ ($2\,\mathrm{kHz}$), 14-bit ADC, 3-sample mean | `s_position_raw` [ADC counts] |
| **Outer** | **Ball Position Scaling & Offset** | Digital | `sense_distance_read_eng()` (`transfer.cpp`) | $\mathrm{position} = 2.4464\times 10^{-5}\cdot\mathrm{raw} + 5.2481\times 10^{-3}$ | `position` / `dist` ($y[k]$) [m] |
