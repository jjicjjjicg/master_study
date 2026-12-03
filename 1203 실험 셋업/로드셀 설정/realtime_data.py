
import serial
import time
import csv
import os
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
from datetime import datetime

# ===== 사용자 설정 =====
PORT = "COM4"       # 실제 COM 포트로 변경
BAUD_RATE = 115200
WINDOW = 10        # 그래프 표시 시간 [s]
SAVE_DIR = "./Loadcell_Data"
# =======================

os.makedirs(SAVE_DIR, exist_ok=True)

filename = datetime.now().strftime(
    "Loadcell_%Y%m%d_%H%M%S.csv"
)

filepath = os.path.join(SAVE_DIR, filename)

# 시리얼 연결
ser = serial.Serial(PORT, BAUD_RATE, timeout=0)
time.sleep(2)
ser.reset_input_buffer()

# CSV 파일 생성
csv_file = open(filepath, "w", newline="")
writer = csv.writer(csv_file)

writer.writerow(["Time_s", "Delta_mV"])

# 실시간 그래프 데이터
time_data = deque(maxlen=3000)
voltage_data = deque(maxlen=3000)

start_time = time.perf_counter()
buffer = ""
sample_count = 0

# 그래프 설정
fig, ax = plt.subplots(figsize=(12, 5))

line, = ax.plot([], [], color="blue", linewidth=1.5)

ax.set_title("Real-time Load Cell Measurement")
ax.set_xlabel("Time [s]")
ax.set_ylabel("Voltage Change [mV]")
ax.set_xlim(0, WINDOW)
ax.set_ylim(-1, 1)
ax.grid(True)

value_text = ax.text(
    0.02, 0.95, "",
    transform=ax.transAxes,
    verticalalignment="top"
)

def update(frame):
    global buffer, sample_count

    if ser.in_waiting:
        buffer += ser.read(ser.in_waiting).decode(
            "ascii", errors="ignore"
        )

    while "\n" in buffer:
        data, buffer = buffer.split("\n", 1)

        try:
            voltage = float(data.strip())
        except ValueError:
            continue

        elapsed = time.perf_counter() - start_time

        # 그래프 데이터 추가
        time_data.append(elapsed)
        voltage_data.append(voltage)

        # CSV 파일에 실시간 저장
        writer.writerow([
            round(elapsed, 6),
            voltage
        ])

        sample_count += 1

    csv_file.flush()

    if time_data:
        line.set_data(time_data, voltage_data)

        latest_time = time_data[-1]

        ax.set_xlim(
            max(0, latest_time - WINDOW),
            max(WINDOW, latest_time)
        )

        # Y축 자동 조절
        v_min = min(voltage_data)
        v_max = max(voltage_data)

        margin = max((v_max - v_min) * 0.1, 0.1)

        ax.set_ylim(
            v_min - margin,
            v_max + margin
        )

        value_text.set_text(
            f"Voltage: {voltage_data[-1]:.3f} mV\n"
            f"Samples: {sample_count}\n"
            f"Time: {latest_time:.2f} s"
        )

    return line, value_text

ani = FuncAnimation(
    fig,
    update,
    interval=30,
    cache_frame_data=False
)

print("Measurement started.")
print(f"Saving to: {os.path.abspath(filepath)}")

try:
    plt.tight_layout()
    plt.show()

finally:
    ser.close()
    csv_file.close()

    print("Measurement finished.")
    print(f"Total samples: {sample_count}")
    print(f"Saved file: {os.path.abspath(filepath)}")
