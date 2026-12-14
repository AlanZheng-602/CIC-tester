"""Tk waveform tab using the same renderer as the CIC command-line tool."""

import math
import tkinter as tk
from argparse import ArgumentTypeError
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from types import SimpleNamespace

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

from plot_cic import (current_ua, draw_compare, draw_single, load_cic, parse_window,
                      save_waveform_csv, sense_resistance)


class WaveformPane(ttk.Frame):
    def __init__(self, master):
        super().__init__(master, padding=10)
        self.paths = []
        self.columns = None
        self.options = {}
        self.last_files = {}
        self.note = tk.StringVar(value="打开 BIN，或从测试记录中选择已接收的波形。")

        actions = ttk.Frame(self)
        actions.pack(fill="x")
        ttk.Button(actions, text="打开 BIN…", command=self.open_bins).pack(side="left")
        ttk.Button(actions, text="绘图", command=self.draw).pack(side="left", padx=6)
        self.csv_button = ttk.Button(actions, text="导出波形 CSV…", command=self.export_csv, state="disabled")
        self.csv_button.pack(side="left")
        ttk.Label(actions, textvariable=self.note).pack(side="left", padx=10)

        settings = ttk.LabelFrame(self, text="绘图设置", padding=6)
        settings.pack(fill="x", pady=7)
        definitions = (
            ("zero", "零点 (mV)", "1650"), ("vref", "满量程 (mV)", "3300"),
            ("rsense", "采样电阻 (Ω，留空自动)", ""), ("unit", "电压单位", "mV"),
            ("pulse", "单脉冲序号 (从 1 起)", ""), ("last", "末尾 N 个脉冲", ""),
            ("pre", "预触发 (ms)", ""), ("duration", "刺激后 (ms)", ""),
            ("window", "时间窗 (如 -1,3)", ""),
        )
        for index, (key, label, default) in enumerate(definitions):
            var = self.options[key] = tk.StringVar(value=default)
            row, column = divmod(index, 5)
            ttk.Label(settings, text=label).grid(row=row, column=column * 2, padx=(5, 3), pady=3, sticky="w")
            if key == "unit":
                widget = ttk.Combobox(settings, textvariable=var, values=("mV", "V"), width=5, state="readonly")
            else:
                widget = ttk.Entry(settings, textvariable=var, width=8)
                widget.bind("<Return>", lambda _: self.draw())
            widget.grid(row=row, column=column * 2 + 1, sticky="w")

        self.figure = Figure(figsize=(9, 5), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.figure, master=self)
        self.toolbar = NavigationToolbar2Tk(self.canvas, self, pack_toolbar=False)
        self.toolbar.pack(side="bottom", fill="x")
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    def open_bins(self):
        paths = filedialog.askopenfilenames(parent=self, title="打开 CIC 波形", filetypes=[("CIC 数据", "*.BIN"), ("所有文件", "*.*")])
        if paths:
            self.show([Path(path) for path in paths])

    def show(self, paths):
        self.paths = paths
        self.last_files.clear()
        self.options["pulse"].set("")
        self.draw()

    def _settings(self):
        def optional(key, convert):
            text = self.options[key].get().strip()
            return convert(text) if text else None

        pulse = optional("pulse", int)
        last = optional("last", int)
        pre, duration = optional("pre", float), optional("duration", float)
        zero, vref = (float(self.options[key].get()) for key in ("zero", "vref"))
        rsense = optional("rsense", float)
        if (not all(math.isfinite(v) for v in (zero, vref)) or vref <= 0
                or (rsense is not None and (not math.isfinite(rsense) or rsense <= 0))):
            raise ValueError("满量程和采样电阻必须大于零，校准值须为有限数字。")
        if any(v is not None and v < 1 for v in (pulse, last)):
            raise ValueError("脉冲序号和末尾脉冲数从 1 起。")
        if any(v is not None and (not math.isfinite(v) or v < 0) for v in (pre, duration)):
            raise ValueError("预触发和刺激后时长须为非负数。")
        window = optional("window", parse_window)
        if window and (not all(map(math.isfinite, window)) or window[0] >= window[1]):
            raise ValueError("时间窗需要两个不同的有限数字。")
        if len(self.paths) > 1 and pulse is not None:
            raise ValueError("单脉冲序号用于单文件绘图，多文件对比使用平均波形。")
        return SimpleNamespace(pulse=pulse - 1 if pulse else None, last=last, pre=pre,
                               duration=duration, window=window, zero=zero, vref=vref,
                               rsense=rsense, unit=self.options["unit"].get().lower())

    def _events_only(self, files, args):
        self.figure.clear()
        axis = self.figure.subplots()
        for file in files:
            events = file.pulses[args.pulse or 0][0]
            zero = events[0][0]
            time = [(event[0] - zero) * 1000 / file.fs for event in events]
            mid = file.dac_ref or events[-1][3]
            rsense = sense_resistance(file, args.rsense)
            currents = [current_ua(event[3], mid, args.vref, rsense) for event in events]
            before = args.pre if args.pre is not None else 0.3
            after = args.duration if args.duration is not None else time[-1] + 0.3
            axis.step([-before, *time, max(after, time[-1])], [0, *currents, 0], where="post",
                      label=f"{file.path.name}  {file.i_safe_ua:g} uA")
        axis.set(title="DAC command waveform (event records)", xlabel="Time from phase-1 onset (ms)", ylabel="Current (uA)")
        if args.window or args.pre is not None or args.duration is not None:
            axis.set_xlim(*(args.window or (-before, after)))
        axis.legend()
        axis.grid(True, ls=":", alpha=0.4)
        self.figure.tight_layout()

    def draw(self):
        if not self.paths:
            return
        try:
            args = self._settings()
            files = []
            for path in self.paths:
                if path not in self.last_files:
                    self.last_files[path] = load_cic(path)
                files.append(self.last_files[path])
            raw = [file for file in files if file.flags & 1]
            if args.pulse is not None and args.pulse >= files[0].n_pulses:
                raise ValueError(f"该文件只有 {files[0].n_pulses} 个脉冲。")
            self.columns = None
            if not raw:
                self._events_only(files, args)
                detail = "仅保存了 DAC 事件，无原始 ADC"
            elif len(files) == 1:
                self.columns = draw_single(self.figure, raw[0], args)
                detail = f"{files[0].path.name} · {files[0].n_pulses} 个脉冲"
            else:
                draw_compare(self.figure, raw, args)
                detail = f"{len(raw)} 份电压波形" + (f" · 跳过 {len(files) - len(raw)} 份仅事件文件" if len(raw) != len(files) else "")
            self.note.set(detail)
            self.csv_button.configure(state="normal" if self.columns is not None else "disabled")
            self.toolbar.update()
            self.canvas.draw_idle()
        except (OSError, ValueError, IndexError, ArithmeticError, ArgumentTypeError) as exc:
            messagebox.showerror("绘图失败", str(exc), parent=self)

    def export_csv(self):
        if self.columns is None:
            return
        path = filedialog.asksaveasfilename(parent=self, defaultextension=".csv",
                                            initialfile=self.paths[0].stem + "_waveform.csv",
                                            filetypes=[("CSV", "*.csv")])
        if path:
            try:
                save_waveform_csv(path, self.columns)
            except OSError as exc:
                messagebox.showerror("导出失败", str(exc), parent=self)
