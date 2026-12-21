"""把 sim_motor 输出的 CSV 画成曲线图（转速 + 油门）。

用法：python plot_sim.py <输出目录>
"""
import csv
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

# 中文标签：依次尝试系统里可能存在的字体
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Arial Unicode MS", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

# (转速列, 油门列, 图例文字, 颜色, 是否画成半透明——摆动剧烈的曲线让路)
SERIES = [
    ("speed_p_only", "duty_p_only", "只有 Kp（差一点）", "tab:orange", False),
    ("speed_kp_ki", "duty_kp_ki", "Kp + 合适的 Ki（刚好）", "tab:green", False),
    ("speed_kp_big", "duty_kp_big", "Kp 过大（忽快忽慢）", "tab:red", True),
]

LOAD_START_S = 10.2   # 与 sim_motor.c 的 LOAD_START_S / LOAD_END_S 一致
LOAD_END_S = 10.8


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else "."
    with open(os.path.join(out_dir, "sim_track.csv"), encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    t = [float(r["t_s"]) for r in rows]
    target = [float(r["target_hz"]) for r in rows]

    fig, (ax_speed, ax_duty) = plt.subplots(2, 1, figsize=(11, 7.5), sharex=True)

    ax_speed.plot(t, target, color="black", linestyle="--", linewidth=2, label="目标转速")
    for speed_col, duty_col, label, color, faint in SERIES:
        speed = [float(r[speed_col]) for r in rows]
        duty = [float(r[duty_col]) for r in rows]
        ax_speed.plot(t, speed, color=color, linewidth=1.1 if faint else 1.8,
                      alpha=0.5 if faint else 1.0, label=label)
        ax_duty.plot(t, duty, color=color, linewidth=0.7 if faint else 1.8,
                     alpha=0.22 if faint else 1.0, zorder=1 if faint else 3)

    ax_speed.set_ylabel("转速（转速脉冲频率，Hz）")
    ax_speed.set_title("假电机速度闭环仿真：同一目标，三组 Kp / Ki")
    ax_speed.grid(True, alpha=0.3)

    ax_duty.set_ylabel("油门（‰）")
    ax_duty.set_xlabel("时间（s）")
    ax_duty.grid(True, alpha=0.3)

    # 标出加负载的时段
    for ax in (ax_speed, ax_duty):
        ax.axvspan(LOAD_START_S, LOAD_END_S, color="grey", alpha=0.15)
    y0, y1 = ax_speed.get_ylim()
    ax_speed.text((LOAD_START_S + LOAD_END_S) / 2, y0 + (y1 - y0) * 0.05,
                  "加负载", ha="center", va="bottom", color="dimgray")

    fig.legend(loc="upper center", ncol=4, frameon=False)
    fig.subplots_adjust(top=0.9, hspace=0.12)

    path = os.path.join(out_dir, "sim_track.png")
    fig.savefig(path, dpi=130)
    print("已写出 " + path)


if __name__ == "__main__":
    main()
