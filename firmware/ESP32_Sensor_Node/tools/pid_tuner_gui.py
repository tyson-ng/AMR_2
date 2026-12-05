#!/usr/bin/env python3
import math
import statistics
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
        self.root.geometry("1120x690")
        self.root.configure(bg="#0d1117")

        self.ser = None
        self.reading = False
        self.sim_active = False
        self.batch_active = False
        self.batch_mode = None          # "OPEN" hoặc "CLOSED"
        self.batch_total = 1
        self.batch_current = 0
        self.batch_results = []         # Lưu kết quả từng lần chạy

        self.samples = []               # [(t, ref_or_pwm, pvL, pvR)]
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

        left = tk.Frame(body, bg="#161b22", width=390, padx=12, pady=10)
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
        self._row_entry(left, "Thời gian đo mỗi lần (giây):", self.dur_var)

        self.runs_var = tk.IntVar(value=5)
        self._row_entry(left, "Số lần chạy lặp lấy TB (1..20):", self.runs_var)

        self.style_var = tk.StringVar(value="Cân bằng chuẩn (SIMC)")
        self._row_combo(left, "Đặc tính bộ PID:", self.style_var,
                        ["Êm mượt (Ít vọt lố)", "Cân bằng chuẩn (SIMC)", "Đáp ứng nhanh"])

        tk.Button(left, text="▶ ĐO ĐÁP ỨNG & TỰ TÍNH PID", command=self.run_autotune,
                  bg="#10b981", fg="#090c10", font=("Segoe UI", 10, "bold"),
                  relief="flat", pady=8).pack(fill="x", pady=(10, 5))

        self.btn_verify = tk.Button(left, text="▶ Chạy thử vòng kín (0.12 m/s)",
                                    command=self.run_verify, bg="#1c222b", fg="#38bdf8",
                                    font=("Segoe UI", 9, "bold"), relief="flat", pady=6)
        self.btn_verify.pack(fill="x", pady=(0, 10))

        tk.Label(left, text="2. KẾT QUẢ BỘ PID & THỐNG KÊ TRUNG BÌNH", fg="#38bdf8", bg="#161b22",
                 font=("Segoe UI", 9, "bold")).pack(anchor="w")

        self.txt_result = tk.Text(left, height=16, bg="#090c10", fg="#e2e8f0",
                                  font=("Consolas", 9), relief="flat", padx=8, pady=8)
        self.txt_result.pack(fill="both", expand=True, pady=(4, 0))
        self._set_result("Sẵn sàng.\n1. Kê cao 2 bánh xe khỏi mặt bàn.\n2. Cắm ESP32 qua cáp Type-C (APP_MODE 4).\n3. Chọn số lần chạy và bấm 'ĐO ĐÁP ỨNG & TỰ TÍNH PID'.")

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
                    self.root.after(0, self._on_single_open_done)
                elif line == "DONE_TEST":
                    self.root.after(0, self._on_single_closed_done)
            except Exception:
                break

    def stop_all(self):
        self.batch_active = False
        self.sim_active = False
        if self.ser and self.ser.is_open:
            self.ser.write(b"STOP\n")
        self.lbl_plot.config(text="ĐÃ DỪNG KHẨN CẤP.")

    def _get_run_count(self) -> int:
        try:
            return max(1, min(20, int(self.runs_var.get())))
        except Exception:
            self.runs_var.set(1)
            return 1

    def run_autotune(self):
        if self.src_var.get().startswith("ESP32") and not (self.ser and self.ser.is_open):
            messagebox.showwarning("Chưa kết nối", "Hãy bấm KẾT NỐI USB trước, hoặc chọn 'Mô phỏng nội bộ'!")
            return

        self.batch_active = True
        self.batch_mode = "OPEN"
        self.batch_total = self._get_run_count()
        self.batch_current = 0
        self.batch_results.clear()
        self._start_next_open_run()

    def _start_next_open_run(self):
        if not self.batch_active:
            return
        self.batch_current += 1
        self.samples.clear()
        self.sim_active = False
        self.plot_mode = "OPEN"

        pwm = max(60, min(230, int(self.pwm_var.get())))
        dur = max(1.0, min(5.0, float(self.dur_var.get())))

        self.lbl_plot.config(
            text=f"ĐANG ĐO HỞ MẠCH LẦN {self.batch_current}/{self.batch_total} (PWM = {pwm}/255, {dur:.1f}s)..."
        )
        self._set_result(
            f"Đang chạy lần {self.batch_current}/{self.batch_total} (PWM = {pwm} trong {dur:.1f}s)...\n"
            f"Hệ thống tự nghỉ 1.5s giữa các lần để bánh xe dừng hẳn."
        )

        if self.src_var.get().startswith("ESP32"):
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
            self.root.after(0, self._on_single_open_done)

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

    def _on_single_open_done(self):
        pts = list(self.samples)
        if len(pts) < 15:
            self.batch_active = False
            self._set_result(f"Lỗi lần {self.batch_current}: Chỉ nhận được {len(pts)} mẫu từ ESP32.")
            return

        t_arr = [p[0] for p in pts]
        u_pwm = pts[-1][1]
        vl_arr = [p[2] for p in pts]
        vr_arr = [p[3] for p in pts]
        id_l = self._identify_fopdt(t_arr, u_pwm, vl_arr)
        id_r = self._identify_fopdt(t_arr, u_pwm, vr_arr)

        if not id_l or not id_r:
            self.batch_active = False
            avg_l = sum(vl_arr[-10:]) / min(10, len(vl_arr))
            avg_r = sum(vr_arr[-10:]) / min(10, len(vr_arr))
            self._set_result(
                f"Lỗi đọc Encoder ở lần {self.batch_current} (Mẫu={len(pts)}):\n"
                f"- Vận tốc đo bánh Trái: {avg_l:.4f} m/s\n"
                f"- Vận tốc đo bánh Phải: {avg_r:.4f} m/s"
            )
            return

        pi_l, _ = self._compute_gains(*id_l[:3])
        pi_r, _ = self._compute_gains(*id_r[:3])
        run_rec = {
            "run": self.batch_current,
            "pwm": u_pwm,
            "vL": id_l[3], "KL": id_l[0], "tauL": id_l[1] * 1000.0, "LL": id_l[2] * 1000.0,
            "kpL": pi_l[0], "kiL": pi_l[1],
            "vR": id_r[3], "KR": id_r[0], "tauR": id_r[1] * 1000.0, "LR": id_r[2] * 1000.0,
            "kpR": pi_r[0], "kiR": pi_r[1],
        }
        self.batch_results.append(run_rec)
        print(
            f"[HỞ MẠCH #{run_rec['run']}/{self.batch_total}] "
            f"Trái: v_ss={run_rec['vL']:+.4f} m/s, K={run_rec['KL']:.5f}, tau={run_rec['tauL']:.1f}ms, Kp={run_rec['kpL']:.2f}, Ki={run_rec['kiL']:.2f} | "
            f"Phải: v_ss={run_rec['vR']:+.4f} m/s, K={run_rec['KR']:.5f}, tau={run_rec['tauR']:.1f}ms, Kp={run_rec['kpR']:.2f}, Ki={run_rec['kiR']:.2f}",
            flush=True
        )

        if self.batch_active and self.batch_current < self.batch_total:
            self.lbl_plot.config(
                text=f"XONG LẦN {self.batch_current}/{self.batch_total} — Đang nghỉ 1.5s trước lần kế tiếp..."
            )
            self.root.after(1500, self._start_next_open_run)
        else:
            self.batch_active = False
            self._finalize_open_batch()

    def _finalize_open_batch(self):
        rows = self.batch_results
        n = len(rows)

        def mean_sd(vals):
            m = statistics.mean(vals)
            sd = statistics.stdev(vals) if len(vals) > 1 else 0.0
            return m, sd

        vL_m, vL_sd = mean_sd([r["vL"] for r in rows])
        KL_m, KL_sd = mean_sd([r["KL"] for r in rows])
        tauL_m, tauL_sd = mean_sd([r["tauL"] for r in rows])
        kpL_m, kpL_sd = mean_sd([r["kpL"] for r in rows])
        kiL_m, kiL_sd = mean_sd([r["kiL"] for r in rows])

        vR_m, vR_sd = mean_sd([r["vR"] for r in rows])
        KR_m, KR_sd = mean_sd([r["KR"] for r in rows])
        tauR_m, tauR_sd = mean_sd([r["tauR"] for r in rows])
        kpR_m, kpR_sd = mean_sd([r["kpR"] for r in rows])
        kiR_m, kiR_sd = mean_sd([r["kiR"] for r in rows])

        avg_kp = 0.5 * (kpL_m + kpR_m)
        avg_ki = 0.5 * (kiL_m + kiR_m)
        self.last_rec_pid = (avg_kp, avg_ki, 0.0)

        self.lbl_plot.config(
            text=f"HOÀN TẤT {n} LẦN ĐO HỞ MẠCH:  ■ Bánh trái (Xanh lá)   ■ Bánh phải (Xanh dương)"
        )

        report = (
            f"=== THỐNG KÊ TRUNG BÌNH ({n} LẦN, PWM={rows[-1]['pwm']:.0f}) ===\n"
            f"[Bánh Trái]\n"
            f"  v_ss = {vL_m:+.4f} ± {vL_sd:.4f} m/s\n"
            f"  K    = {KL_m:.5f} ± {KL_sd:.5f}\n"
            f"  tau  = {tauL_m:.1f} ± {tauL_sd:.1f} ms\n"
            f"  PI   : Kp = {kpL_m:.2f} (±{kpL_sd:.2f}), Ki = {kiL_m:.2f} (±{kiL_sd:.2f})\n\n"
            f"[Bánh Phải]\n"
            f"  v_ss = {vR_m:+.4f} ± {vR_sd:.4f} m/s\n"
            f"  K    = {KR_m:.5f} ± {KR_sd:.5f}\n"
            f"  tau  = {tauR_m:.1f} ± {tauR_sd:.1f} ms\n"
            f"  PI   : Kp = {kpR_m:.2f} (±{kpR_sd:.2f}), Ki = {kiR_m:.2f} (±{kiR_sd:.2f})\n\n"
            f"--- Mã C++ chuẩn (Trung bình {n} lần) ---\n"
            f"RobotPID pidLeft({kpL_m:.2f}, {kiL_m:.2f}, 0.0, -255.0, 255.0);\n"
            f"RobotPID pidRight({kpR_m:.2f}, {kiR_m:.2f}, 0.0, -255.0, 255.0);"
        )
        self._set_result(report)
        print(f"\n{report}\n", flush=True)

    def run_verify(self):
        if self.src_var.get().startswith("ESP32") and not (self.ser and self.ser.is_open):
            messagebox.showwarning("Chưa kết nối", "Hãy bấm KẾT NỐI USB trước!")
            return

        self.batch_active = True
        self.batch_mode = "CLOSED"
        self.batch_total = self._get_run_count()
        self.batch_current = 0
        self.batch_results.clear()
        self._start_next_closed_run()

    def _start_next_closed_run(self):
        if not self.batch_active:
            return
        self.batch_current += 1
        kp, ki, kd = self.last_rec_pid
        self.samples.clear()
        self.sim_active = False
        self.plot_mode = "CLOSED"

        self.lbl_plot.config(
            text=f"KIỂM CHỨNG VÒNG KÍN LẦN {self.batch_current}/{self.batch_total} (SP=0.12 m/s | Kp={kp:.1f}, Ki={ki:.1f})"
        )
        self._set_result(
            f"Đang chạy thử vòng kín lần {self.batch_current}/{self.batch_total}...\n"
            f"SP = 0.12 m/s | Kp = {kp:.2f}, Ki = {ki:.2f}"
        )

        if self.src_var.get().startswith("ESP32"):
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
        if self.sim_active:
            self.sim_active = False
            self.root.after(0, self._on_single_closed_done)

    def _on_single_closed_done(self):
        pts = list(self.samples)
        active = [p for p in pts if p[1] > 0.01]
        if len(active) >= 10:
            sp = active[-1][1]
            tail = active[int(len(active) * 0.5):]
            mean_l = sum(abs(p[2]) for p in tail) / len(tail)
            mean_r = sum(abs(p[3]) for p in tail) / len(tail)
            max_l = max(abs(p[2]) for p in active)
            max_r = max(abs(p[3]) for p in active)
            os_l = max(0.0, (max_l - sp) / sp * 100.0)
            os_r = max(0.0, (max_r - sp) / sp * 100.0)
            err_l = abs(sp - mean_l)
            err_r = abs(sp - mean_r)

            rec = {
                "run": self.batch_current, "sp": sp,
                "meanL": mean_l, "errL": err_l, "osL": os_l,
                "meanR": mean_r, "errR": err_r, "osR": os_r,
            }
            self.batch_results.append(rec)
            print(
                f"[VÒNG KÍN #{rec['run']}/{self.batch_total}] SP={sp:.3f} m/s | "
                f"Trái: TB={mean_l:.4f} m/s (Sai số={err_l:.4f}, Vọt lố={os_l:.1f}%) | "
                f"Phải: TB={mean_r:.4f} m/s (Sai số={err_r:.4f}, Vọt lố={os_r:.1f}%)",
                flush=True
            )

        if self.batch_active and self.batch_current < self.batch_total:
            self.lbl_plot.config(
                text=f"XONG VÒNG KÍN {self.batch_current}/{self.batch_total} — Nghỉ 1.5s trước lần kế tiếp..."
            )
            self.root.after(1500, self._start_next_closed_run)
        else:
            self.batch_active = False
            self._finalize_closed_batch()

    def _finalize_closed_batch(self):
        rows = self.batch_results
        n = len(rows)
        if not rows:
            return

        def mean_sd(vals):
            m = statistics.mean(vals)
            sd = statistics.stdev(vals) if len(vals) > 1 else 0.0
            return m, sd

        mL_m, mL_sd = mean_sd([r["meanL"] for r in rows])
        eL_m, eL_sd = mean_sd([r["errL"] for r in rows])
        oL_m, oL_sd = mean_sd([r["osL"] for r in rows])

        mR_m, mR_sd = mean_sd([r["meanR"] for r in rows])
        eR_m, eR_sd = mean_sd([r["errR"] for r in rows])
        oR_m, oR_sd = mean_sd([r["osR"] for r in rows])

        kp, ki, _ = self.last_rec_pid
        self.lbl_plot.config(
            text=f"HOÀN TẤT {n} LẦN KIỂM CHỨNG VÒNG KÍN (SP=0.12 m/s):  ■ Đặt (Cam)  ■ Trái  ■ Phải"
        )
        report = (
            f"=== THỐNG KÊ VÒNG KÍN ({n} LẦN, SP=0.12 m/s) ===\n"
            f"Tham số nạp: Kp = {kp:.2f}, Ki = {ki:.2f}, Kd = 0.0\n\n"
            f"[Bánh Trái]\n"
            f"  Vận tốc xác lập = {mL_m:.4f} ± {mL_sd:.4f} m/s\n"
            f"  Sai số xác lập  = {eL_m:.4f} ± {eL_sd:.4f} m/s\n"
            f"  Độ vọt lố       = {oL_m:.1f} ± {oL_sd:.1f} %\n\n"
            f"[Bánh Phải]\n"
            f"  Vận tốc xác lập = {mR_m:.4f} ± {mR_sd:.4f} m/s\n"
            f"  Sai số xác lập  = {eR_m:.4f} ± {eR_sd:.4f} m/s\n"
            f"  Độ vọt lố       = {oR_m:.1f} ± {oR_sd:.1f} %"
        )
        self._set_result(report)
        print(f"\n{report}\n", flush=True)

    def _draw_loop(self):
        cv = self.canvas
        cv.delete("all")
        w, h = cv.winfo_width(), cv.winfo_height()
        if w > 100 and h > 80:
            pts = list(self.samples)

            # Auto-scale sát theo biên độ tín hiệu thực tế (không bị ép bởi ngưỡng cứng 0.16)
            vals = []
            for p in pts:
                vals.extend([p[2], p[3]])
                if self.plot_mode == "CLOSED":
                    vals.append(p[1])

            if vals:
                raw_max = max(vals)
                raw_min = min(vals)
                data_span = max(raw_max - raw_min, 0.005)
                pad = data_span * 0.14
                y_max = raw_max + pad
                y_min = raw_min - pad if raw_min < -0.002 else 0.0
            else:
                y_max, y_min = 0.25, 0.0

            span = max(y_max - y_min, 0.005)
            x0, x1 = 64, w - 16
            y0, y1 = 16, h - 24
            pw, ph = x1 - x0, y1 - y0

            # Lưới ngang & nhãn trục Y tự động chia 5 mức
            for g in range(5):
                y = y0 + (g / 4.0) * ph
                cv.create_line(x0, y, x1, y, fill="#1e293b")
                val = y_max - (g / 4.0) * span
                cv.create_text(x0 - 6, y, text=f"{val:+.3f}" if y_min < 0 else f"{val:.3f}",
                               fill="#94a3b8", anchor="e", font=("Consolas", 8))

            # Đường mốc 0 m/s nếu có giá trị âm
            if y_min < 0 < y_max:
                y_zero = y0 + (1.0 - (0.0 - y_min) / span) * ph
                cv.create_line(x0, y_zero, x1, y_zero, fill="#475569", dash=(4, 3))

            # Lưới dọc theo thời gian thực (giây)
            t_max = max((pts[-1][0] if pts else 2.0), 0.5)
            for gx in range(5):
                x = x0 + (gx / 4.0) * pw
                cv.create_line(x, y0, x, y1, fill="#161f2c")
                t_val = (gx / 4.0) * t_max
                cv.create_text(x, y1 + 11, text=f"{t_val:.1f}s", fill="#64748b", font=("Consolas", 8))

            if len(pts) >= 2:
                series = [(2, "#10b981"), (3, "#38bdf8")]
                if self.plot_mode == "CLOSED":
                    series.insert(0, (1, "#f59e0b"))
                for col, color in series:
                    coords = []
                    for pt in pts:
                        x = x0 + (pt[0] / t_max) * pw
                        norm = (pt[col] - y_min) / span
                        y = y0 + (1.0 - max(0.0, min(1.0, norm))) * ph
                        coords.extend((x, y))
                    cv.create_line(*coords, fill=color, width=2.2)
        self.root.after(40, self._draw_loop)


if __name__ == "__main__":
    root = tk.Tk()
    AutoPidTunerApp(root)
    root.mainloop()
