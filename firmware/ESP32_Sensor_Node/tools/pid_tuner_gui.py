#!/usr/bin/env python3
import math
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    raise SystemExit("Thieu thu vien pyserial. Cai dat bang: sudo apt install python3-serial")


class AutoPidTunerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("ESP32 Auto-Tune PID (Nhận dạng động cơ & Tính PID tự động)")
        self.root.geometry("1080x650")
        self.root.configure(bg="#0d1117")

        self.ser = None
        self.reading = False
        self.sim_active = False
        self.samples = []      # [(t, ref_or_pwm, pvL, pvR)]
        self.plot_mode = "OPEN"
        self.last_rec_pid = (470.15, 8286.83, 0.0)

        self._build_ui()
        self.refresh_ports()
        self.root.after(40, self._draw_loop)

    def _build_ui(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TCombobox", fieldbackground="#161b22", background="#1c222b", foreground="#f0f6fc")

        top = tk.Frame(self.root, bg="#161b22", padx=12, pady=8)
        top.pack(fill="x")
        tk.Label(top, text="ESP32 AUTO-TUNE PID (USB TYPE-C)", fg="#38bdf8", bg="#161b22",
                 font=("Segoe UI", 12, "bold")).pack(side="left")

        self.lbl_conn = tk.Label(top, text="  Chưa cắm USB  ", fg="#f59e0b", bg="#1f2937",
                                 font=("Segoe UI", 9, "bold"), padx=6, pady=2)
        self.lbl_conn.pack(side="left", padx=10)

        bar = tk.Frame(top, bg="#161b22")
        bar.pack(side="right")
        self.port_var = tk.StringVar()
        self.cmb_port = ttk.Combobox(bar, textvariable=self.port_var, width=16, state="readonly")
        self.cmb_port.pack(side="left", padx=3)
        tk.Button(bar, text="↻ Quét", command=self.refresh_ports, bg="#1c222b", fg="#f0f6fc",
                  relief="flat", padx=8, pady=4).pack(side="left", padx=2)
        self.btn_conn = tk.Button(bar, text="🔌 KẾT NỐI USB", command=self.toggle_serial,
                                  bg="#0284c7", fg="#ffffff", font=("Segoe UI", 9, "bold"),
                                  relief="flat", padx=10, pady=4)
        self.btn_conn.pack(side="left", padx=4)
        tk.Button(bar, text="■ DỪNG KHẨN", command=self.stop_all, bg="#dc2626", fg="#ffffff",
                  font=("Segoe UI", 9, "bold"), relief="flat", padx=10, pady=4).pack(side="left", padx=4)

        body = tk.Frame(self.root, bg="#0d1117", padx=10, pady=10)
        body.pack(fill="both", expand=True)

        left = tk.Frame(body, bg="#161b22", width=370, padx=12, pady=10)
        left.pack(side="left", fill="y", padx=(0, 10))
        left.pack_propagate(False)

        right = tk.Frame(body, bg="#161b22", padx=12, pady=10)
        right.pack(side="left", fill="both", expand=True)

        tk.Label(left, text="1. CẤU HÌNH BÀI TEST ĐỘNG CƠ", fg="#38bdf8", bg="#161b22",
                 font=("Segoe UI", 9, "bold")).pack(anchor="w")

        self.src_var = tk.StringVar(value="ESP32 thật (USB Type-C)")
        self._row_combo(left, "Nguồn chạy:", self.src_var, ["ESP32 thật (USB Type-C)", "Mô phỏng nội bộ (Demo)"])

        self.pwm_var = tk.IntVar(value=140)
        self._row_entry(left, "Xung PWM cấp thử (80..220):", self.pwm_var)

        self.dur_var = tk.DoubleVar(value=2.0)
        self._row_entry(left, "Thời gian đo đáp ứng (giây):", self.dur_var)

        self.style_var = tk.StringVar(value="Cân bằng chuẩn (SIMC)")
        self._row_combo(left, "Đặc tính bộ PID:", self.style_var,
                        ["Êm mượt (Ít vọt lố)", "Cân bằng chuẩn (SIMC)", "Đáp ứng nhanh"])

        tk.Button(left, text="▶ ĐO ĐÁP ỨNG & TỰ TÍNH PID", command=self.run_autotune,
                  bg="#10b981", fg="#090c10", font=("Segoe UI", 10, "bold"),
                  relief="flat", pady=8).pack(fill="x", pady=(10, 5))

        self.btn_verify = tk.Button(left, text="▶ Chạy thử bộ PID vừa tính (0.12 m/s)",
                                    command=self.run_verify, bg="#1c222b", fg="#38bdf8",
                                    font=("Segoe UI", 9, "bold"), relief="flat", pady=6)
        self.btn_verify.pack(fill="x", pady=(0, 10))

        tk.Label(left, text="2. KẾT QUẢ BỘ PID ĐỀ XUẤT (TỰ ĐỘNG TÍNH)", fg="#38bdf8", bg="#161b22",
                 font=("Segoe UI", 9, "bold")).pack(anchor="w")

        self.txt_result = tk.Text(left, height=16, bg="#090c10", fg="#e2e8f0",
                                  font=("Consolas", 9), relief="flat", padx=8, pady=8)
        self.txt_result.pack(fill="both", expand=True, pady=(4, 0))
        self._set_result("Sẵn sàng.\n1. Kê cao 2 bánh xe khỏi mặt bàn.\n2. Cắm ESP32 qua cáp Type-C (APP_MODE 4).\n3. Bấm 'ĐO ĐÁP ỨNG & TỰ TÍNH PID'.")

        self.lbl_plot = tk.Label(right, text="ĐỒ THỊ ĐÁP ỨNG VẬN TỐC BÁNH XE (m/s):  ■ Bánh trái (Xanh lá)   ■ Bánh phải (Xanh dương)",
                                 fg="#8b949e", bg="#161b22", font=("Segoe UI", 9, "bold"))
        self.lbl_plot.pack(anchor="w", pady=(0, 6))

        self.canvas = tk.Canvas(right, bg="#090c10", highlightthickness=1, highlightbackground="#30363d")
        self.canvas.pack(fill="both", expand=True)

    def _row_combo(self, parent, label, var, values):
        r = tk.Frame(parent, bg="#161b22")
        r.pack(fill="x", pady=3)
        tk.Label(r, text=label, fg="#f0f6fc", bg="#161b22", font=("Segoe UI", 9)).pack(side="left")
        ttk.Combobox(r, textvariable=var, values=values, width=21, state="readonly").pack(side="right")

    def _row_entry(self, parent, label, var):
        r = tk.Frame(parent, bg="#161b22")
        r.pack(fill="x", pady=3)
        tk.Label(r, text=label, fg="#f0f6fc", bg="#161b22", font=("Segoe UI", 9)).pack(side="left")
        tk.Entry(r, textvariable=var, width=9, bg="#090c10", fg="#f0f6fc",
                 insertbackground="#f0f6fc", relief="flat", font=("Consolas", 9)).pack(side="right")

    def _set_result(self, text: str):
        self.txt_result.delete("1.0", "end")
        self.txt_result.insert("1.0", text)

    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.cmb_port["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_serial(self):
        if self.ser and self.ser.is_open:
            self.reading = False
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.lbl_conn.config(text="  Đã ngắt USB  ", fg="#f59e0b")
            self.btn_conn.config(text="🔌 KẾT NỐI USB")
            return

        port = self.port_var.get()
        if not port:
            messagebox.showwarning("Chưa thấy cổng USB", "Hãy cắm ESP32 qua cáp Type-C rồi bấm Quét!")
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.1)
            time.sleep(0.2)
            self.src_var.set("ESP32 thật (USB Type-C)")
            self.lbl_conn.config(text=f"  Đã kết nối {port}  ", fg="#10b981")
            self.btn_conn.config(text="⏏ NGẮT USB")
            self.reading = True
            threading.Thread(target=self._reader_thread, daemon=True).start()
        except Exception as e:
            messagebox.showerror("Lỗi mở cổng USB", str(e))

    def _reader_thread(self):
        while self.reading and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("D,"):
                    p = line.split(",")
                    if len(p) >= 6:
                        self.samples.append((float(p[2]), float(p[3]), float(p[4]), float(p[5])))
                elif line == "DONE_STEP":
                    self.root.after(0, self._analyze_and_compute_pid)
            except Exception:
                break

    def stop_all(self):
        self.sim_active = False
        if self.ser and self.ser.is_open:
            self.ser.write(b"STOP\n")

    def run_autotune(self):
        self.samples.clear()
        self.sim_active = False
        self.plot_mode = "OPEN"
        pwm = max(60, min(230, int(self.pwm_var.get())))
        dur = max(1.0, min(5.0, float(self.dur_var.get())))

        self.lbl_plot.config(text=f"ĐANG ĐO ĐÁP ỨNG HỞ MẠCH (PWM = {pwm}/255 trong {dur:.1f}s)...")
        self._set_result(f"Đang cấp xung PWM = {pwm} cho 2 động cơ trong {dur:.1f} giây...\nVui lòng chờ xe quay xong để tính toán...")

        if self.src_var.get().startswith("ESP32"):
            if not (self.ser and self.ser.is_open):
                messagebox.showwarning("Chưa kết nối", "Hãy bấm KẾT NỐI USB trước, hoặc chọn 'Mô phỏng nội bộ'!")
                return
            self.ser.write(f"STEP,{pwm},{dur:.2f}\n".encode("utf-8"))
        else:
            self.sim_active = True
            threading.Thread(target=self._sim_open_step, args=(pwm, dur), daemon=True).start()

    def _sim_open_step(self, pwm, dur):
        t = vl = vr = 0.0
        dt = 0.02
        while self.sim_active and t <= dur:
            t += dt
            if t > 0.02:
                vl += (dt / 0.062) * (0.00196 * pwm - vl)
                vr += (dt / 0.066) * (0.00192 * pwm - vr)
            self.samples.append((t, float(pwm), vl, vr))
            time.sleep(dt)
        if self.sim_active:
            self.sim_active = False
            self.root.after(0, self._analyze_and_compute_pid)

    @staticmethod
    def _identify_fopdt(t_arr, u_pwm, y_arr):
        n = len(y_arr)
        if n < 15:
            return None
        ss_idx = max(5, int(n * 0.65))
        y_ss_signed = sum(y_arr[ss_idx:]) / len(y_arr[ss_idx:])
        y_ss = abs(y_ss_signed)
        if y_ss <= 0.015:
            return None

        sign = 1.0 if y_ss_signed >= 0 else -1.0
        y_abs = [sign * v for v in y_arr]
        K = y_ss / abs(u_pwm)
        y_sm = [sum(y_abs[max(0, i - 1):min(n, i + 2)]) / (min(n, i + 2) - max(0, i - 1)) for i in range(n)]

        def cross(frac):
            target = frac * y_ss
            for i in range(n):
                if y_sm[i] >= target:
                    if i == 0:
                        return t_arr[0] * (target / max(y_sm[0], 1e-6))
                    y0, y1 = y_sm[i - 1], y_sm[i]
                    t0, t1 = t_arr[i - 1], t_arr[i]
                    return t0 + ((target - y0) / max(y1 - y0, 1e-6)) * (t1 - t0)
            return t_arr[-1]

        t1, t2 = cross(0.283), cross(0.632)
        tau = max(0.015, 1.5 * (t2 - t1))
        L = max(0.005, min(0.25, t2 - tau))
        return K, tau, L, y_ss_signed

    def _compute_gains(self, K, tau, L):
        st = self.style_var.get()
        factor = 1.20 if "Êm" in st else (0.50 if "nhanh" in st else 0.75)
        tau_c = max(L, factor * tau)

        kp_pi = (1.0 / K) * (tau / (tau_c + L))
        ti_pi = min(tau, 4.0 * (tau_c + L))
        ki_pi = kp_pi / ti_pi

        tau_c_pid = max(0.8 * L, 0.65 * factor * tau)
        kp_pid = (1.0 / K) * ((tau + 0.5 * L) / (tau_c_pid + 0.5 * L))
        ti_pid = min(tau + 0.5 * L, 4.0 * (tau_c_pid + 0.5 * L))
        td_pid = (tau * L) / (2.0 * tau + L)
        return (kp_pi, ki_pi, 0.0), (kp_pid, kp_pid / ti_pid, kp_pid * td_pid)

    def _analyze_and_compute_pid(self):
        pts = list(self.samples)
        if len(pts) < 15:
            self._set_result(f"Lỗi: Chỉ nhận được {len(pts)} mẫu từ ESP32.\nKiểm tra kết nối USB Type-C!")
            return
        t_arr = [p[0] for p in pts]
        u_pwm = pts[-1][1]
        vl_arr = [p[2] for p in pts]
        vr_arr = [p[3] for p in pts]
        id_l = self._identify_fopdt(t_arr, u_pwm, vl_arr)
        id_r = self._identify_fopdt(t_arr, u_pwm, vr_arr)
        if not id_l or not id_r:
            avg_l = sum(vl_arr[-10:]) / min(10, len(vl_arr))
            avg_r = sum(vr_arr[-10:]) / min(10, len(vr_arr))
            self._set_result(
                f"Lỗi đọc Encoder (Số mẫu={len(pts)}):\n"
                f"- Vận tốc đo bánh Trái: {avg_l:.4f} m/s\n"
                f"- Vận tốc đo bánh Phải: {avg_r:.4f} m/s\n\n"
                f"Kiểm tra dây tín hiệu Encoder hoặc cấp nguồn 3.3V cho Encoder!"
            )
            return

        pi_l, pid_l = self._compute_gains(*id_l[:3])
        pi_r, pid_r = self._compute_gains(*id_r[:3])
        avg_pi = tuple(0.5 * (pi_l[i] + pi_r[i]) for i in range(3))
        avg_pid = tuple(0.5 * (pid_l[i] + pid_r[i]) for i in range(3))
        self.last_rec_pid = avg_pi

        warn = ""
        if id_l[3] < 0 or id_r[3] < 0:
            warn = "\n[Lưu ý] Một bánh đang quay ngược chiều (+ / - trái dấu).\n"

        self.lbl_plot.config(text="KẾT QUẢ ĐO ĐÁP ỨNG BẬC THANG (m/s):  ■ Bánh trái (Xanh lá)   ■ Bánh phải (Xanh dương)")
        report = (
            f"=== 1. NHẬN DẠNG ĐỘNG CƠ (PWM={u_pwm:.0f}) ===\n"
            f"Bánh Trái: v_ss={id_l[3]:+.3f} m/s | K={id_l[0]:.5f} | tau={id_l[1]*1000:.0f}ms\n"
            f"Bánh Phải: v_ss={id_r[3]:+.3f} m/s | K={id_r[0]:.5f} | tau={id_r[1]*1000:.0f}ms{warn}\n"
            f"=== 2. BỘ PI ĐỀ XUẤT (Khuyên dùng - Không nhiễu D) ===\n"
            f"Bánh Trái : Kp = {pi_l[0]:.2f},  Ki = {pi_l[1]:.2f},  Kd = 0.0\n"
            f"Bánh Phải : Kp = {pi_r[0]:.2f},  Ki = {pi_r[1]:.2f},  Kd = 0.0\n"
            f"Trung bình: Kp = {avg_pi[0]:.2f},  Ki = {avg_pi[1]:.2f},  Kd = 0.0\n\n"
            f"=== 3. BỘ PID ĐẦY ĐỦ (Có khâu D) ===\n"
            f"Trung bình: Kp = {avg_pid[0]:.2f},  Ki = {avg_pid[1]:.2f},  Kd = {avg_pid[2]:.2f}\n\n"
            f"--- Mã C++ tham khảo cho main.cpp ---\n"
            f"RobotPID pidLeft({pi_l[0]:.2f}, {pi_l[1]:.2f}, 0.0, -255.0, 255.0);\n"
            f"RobotPID pidRight({pi_r[0]:.2f}, {pi_r[1]:.2f}, 0.0, -255.0, 255.0);"
        )
        self._set_result(report)

    def run_verify(self):
        kp, ki, kd = self.last_rec_pid
        self.samples.clear()
        self.sim_active = False
        self.plot_mode = "CLOSED"
        self.lbl_plot.config(text=f"KIỂM CHỨNG VÒNG KÍN (SP=0.12 m/s | Kp={kp:.1f}, Ki={ki:.1f}):  ■ Đặt (Cam)  ■ Trái  ■ Phải")

        if self.src_var.get().startswith("ESP32"):
            if not (self.ser and self.ser.is_open):
                messagebox.showwarning("Chưa kết nối", "Hãy bấm KẾT NỐI USB trước!")
                return
            self.ser.write(f"TEST,{kp:.2f},{ki:.2f},{kd:.2f},0.12,2.2\n".encode("utf-8"))
        else:
            self.sim_active = True
            threading.Thread(target=self._sim_closed, args=(kp, ki, kd), daemon=True).start()

    def _sim_closed(self, kp, ki, kd):
        t = vl = vr = il = ir = el0 = er0 = 0.0
        dt = 0.02
        while self.sim_active and t <= 2.6:
            t += dt
            sp = 0.12 if t <= 2.2 else 0.0
            el, er = sp - vl, sp - vr
            il = max(-255 / max(ki, 1), min(255 / max(ki, 1), il + el * dt))
            ir = max(-255 / max(ki, 1), min(255 / max(ki, 1), ir + er * dt))
            ul = max(-255, min(255, kp * el + ki * il + kd * (el - el0) / dt))
            ur = max(-255, min(255, kp * er + ki * ir + kd * (er - er0) / dt))
            el0, er0 = el, er
            vl += (dt / 0.062) * (0.00196 * ul - vl)
            vr += (dt / 0.066) * (0.00192 * ur - vr)
            self.samples.append((t, sp, vl, vr))
            time.sleep(dt)
        self.sim_active = False

    def _draw_loop(self):
        cv = self.canvas
        cv.delete("all")
        w, h = cv.winfo_width(), cv.winfo_height()
        if w > 80 and h > 60:
            pts = list(self.samples)
            all_vals = [0.0, 0.16] + [v for p in pts for v in (p[1], p[2], p[3])]
            y_max = max(all_vals) * 1.15
            y_min = min(all_vals) * 1.15 if min(all_vals) < -0.005 else 0.0
            span = max(y_max - y_min, 0.05)

            for g in range(5):
                y = 14 + (g / 4.0) * (h - 28)
                cv.create_line(56, y, w - 12, y, fill="#1e293b")
                val = y_max - (g / 4.0) * span
                cv.create_text(52, y, text=f"{val:+.3f}" if y_min < 0 else f"{val:.3f}",
                               fill="#64748b", anchor="e", font=("Consolas", 8))

            if len(pts) >= 2:
                x0, pw, ph = 60, w - 72, h - 28
                n = len(pts)
                series = [(2, "#10b981"), (3, "#38bdf8")]
                if self.plot_mode == "CLOSED":
                    series.insert(0, (1, "#f59e0b"))
                for col, color in series:
                    coords = []
                    for i, pt in enumerate(pts):
                        x = x0 + (i / max(n - 1, 1)) * pw
                        norm = (pt[col] - y_min) / span
                        y = 14 + (1.0 - max(0.0, min(1.0, norm))) * ph
                        coords.extend((x, y))
                    cv.create_line(*coords, fill=color, width=2)
        self.root.after(40, self._draw_loop)


if __name__ == "__main__":
    root = tk.Tk()
    AutoPidTunerApp(root)
    root.mainloop()