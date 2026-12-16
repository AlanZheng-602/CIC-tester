"""Desktop controls and test records for the STM32 CIC tester."""

import json
import os
import re
import tkinter as tk
from datetime import datetime
from decimal import Decimal, InvalidOperation
from pathlib import Path
from queue import Empty, Queue
from tkinter import filedialog, messagebox, simpledialog, ttk

from serial.tools import list_ports

from cic_serial import BAUD, POINTS, SerialWorker
from statistics import linear_regression, mean
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator
from waveforms import WaveformPane

PARAMETERS = (
    ("AREA", "电极面积 (mm²)", 1, 1000000), ("TP", "阴极脉宽 TP (µs)", 50, 2000),
    ("TD", "相间隔 TD (µs)", 0, 1000), ("N", "每点脉冲数", 1, 100),
    ("ISTART", "起始电流 (µA)", 1, 719), ("ISTEP", "搜索步进 (µA)", 1, 50),
    ("IMAX", "搜索上限 (µA)", 10, 719), ("IMAN", "手动电流 (µA)", 1, 719),
    ("EMC", "阴极限值 E_mc (mV)", -1000, 0), ("EMA", "阳极限值 E_ma (mV)", 0, 1500),
    ("MODE", "测试模式", 0, 1), ("FREQ", "脉冲频率 (Hz)", 1, 100),
    ("POL", "ADC 电压极性", 0, 1), ("RAW", "保存原始 ADC", 0, 1),
)
LABELS = {key: label for key, label, _, _ in PARAMETERS}
CHOICES = {"MODE": ("自动搜索", "手动单点"), "POL": ("正常", "反相"), "RAW": ("是", "否，仅保存事件")}
ERRORS = {"BUSY": "仪器正在测试", "OLED_EDIT": "请先退出仪器的 OLED 参数编辑页",
          "CMD": "固件不支持此命令，请更新 CIC-v2 固件。", "CAL_OFF": "校准已超时或仪器已重启，请重新进入。",
          "CAL_RANGE": "仪器拒绝了校准值，请核对两路读数。",
          "FIT_ADC": "ADC 采样失败，仪器已退出校准并回零。",
          "PARAM": "仪器拒绝了参数，请检查范围", "FLASH": "仪器 Flash 写入失败",
          "FILE": "SD 卡或指定文件无法读取", "FILE_IO": "SD 文件读取失败"}


def device_error(code):
    fields = code.split()
    if len(fields) == 4 and fields[0] == 'FLASH':
        _, stage, error, detail = fields
        stages = {'SIZE': ('参数长度异常', '字节数'), 'UNLOCK': ('解锁失败', 'SR'),
                  'BLANK': ('擦除后仍有数据', '字节偏移'),
                  'ERASE': ('擦除失败', '页号'), 'WRITE': ('写入失败', '字节偏移'),
                  'VERIFY': ('读回不一致', '字节偏移')}
        name, label = stages.get(stage, (stage, '详情'))
        if error.isdecimal():
            return f'仪器 Flash {name} · {stage} · HAL 0x{int(error):08X} · {label} {detail}'
    return ERRORS.get(code, f'仪器返回错误 · {code}')


def adc_settings(texts):
    try:
        resistance, full, zero, gain = map(float, texts)
    except ValueError:
        raise ValueError('请填写负载阻值 (Ω)、满量程、零输入电压和增益。') from None
    if not (0 < resistance < float('inf') and 0 < zero < full < float('inf') and 1 <= gain < float('inf')):
        raise ValueError('阻值须为正，零输入电压应在满量程内，增益须 ≥ 1。')
    return resistance, full, zero, gain


def adc_reading(sample, settings):
    pol, count, total, low, high = sample
    resistance, full, zero, gain = settings
    mv = (total / count / 4096 * full - zero) / gain * (-1 if pol else 1)
    ripple = (high - low) / 4096 * full / gain
    ua = mv / resistance * 1000
    reason = ''
    if low <= 1 or high >= 4094:
        reason = 'ADC 贴轨'
    elif not -999.9999 <= ua <= 999.9999:
        reason = '换算电流超限'
    return mv, ua, ripple, reason


def current_value(text):
    text = text.strip().replace('−', '-')
    return float(text) if re.fullmatch(r'[+-]?\d{1,3}(?:\.\d{1,4})?', text) else None


def fit_current(texts, slope):
    y = [current_value(t) for t in texts]
    if len(y) != len(POINTS) or None in y:
        raise ValueError('请填齐 13 个带符号的读数，最多四位小数。')
    if any(a >= b for a, b in zip(y, y[1:])):
        raise ValueError('读数应随设定值递增，请检查符号、接线和量程。')
    k, b = linear_regression(POINTS, y) if slope else (1., mean(y) - mean(POINTS))
    residuals = [v - (k*x + b) for x, v in zip(POINTS, y)]
    return round(k*1000000), round(b*1000), residuals


def calibration(dac, ref):
    values = []
    for text in (dac.strip(), ref.strip()):
        if not re.fullmatch(r"1(?:\.[0-9]{1,4})?", text) or not 15000 <= (value := int(Decimal(text) * 10000)) <= 18000:
            raise ValueError("请输入 1.5000 至 1.8000 V，最多四位小数。")
        values.append(value)
    a, b = values
    if abs(a - b) > 500:
        raise ValueError("两路相差超过 50 mV，请核对测量点和读数。")
    return a, b, (2048 * b + a // 2) // a


def now():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def params_for_record(values):
    record = dict(zip((field[0] for field in PARAMETERS), values))
    record["AREA_mm2"] = record.pop("AREA") / 1000
    record["TA"] = record["TP"]
    return record


class CicApp:
    def __init__(self, root):
        self.root = root
        root.title("CIC 测试仪上位机")
        root.geometry("1100x740")
        root.minsize(970, 685)
        root.protocol("WM_DELETE_WINDOW", self.close)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure(".", background="#f4f7fa", foreground="#20364a", font=("Microsoft YaHei UI", 9),
                        bordercolor="#d3dfe7", lightcolor="#f4f7fa", darkcolor="#d3dfe7")
        style.configure("TButton", padding=(8, 5), background="white", relief="flat")
        style.map("TButton", background=[("active", "#e1eff5")])
        style.configure("TLabelframe.Label", font=("Microsoft YaHei UI", 10, "bold"), foreground="#155d79")
        style.configure("TNotebook.Tab", padding=(18, 7))
        style.map("TNotebook.Tab", background=[("selected", "#155d79")], foreground=[("selected", "white")])
        style.configure("Treeview.Heading", background="#e3edf3", padding=5, font=("Microsoft YaHei UI", 9, "bold"))
        style.configure("Horizontal.TProgressbar", background="#108978", troughcolor="#e1e9ef", thickness=7)
        style.configure("Zero.TLabel", foreground="#087665", font=("Microsoft YaHei UI", 12, "bold"))
        style.configure("Primary.TButton", background="#155d79", foreground="white", padding=(13, 6))
        style.map("Primary.TButton", background=[("disabled", "#d6dde0"), ("active", "#1b7294")],
                  foreground=[("disabled", "#596870")])
        style.configure("Treeview", rowheight=28, background="white", fieldbackground="white")
        style.configure("Heading.TLabel", font=("Microsoft YaHei UI", 14, "bold"), foreground="#15374a")
        style.configure("Muted.TLabel", foreground="#405763")

        self.events = Queue()
        self.worker = None
        self.phase = "offline"
        self.waiting = None
        self.cal_window = None
        self.cal_timer = None
        self.cal_cancel = False
        self.exiting = False
        self.run_dir = None
        self.record = None
        self.download_dir = None
        self.download_run = False
        self.deferred_run_events = []
        self.file_errors = 0
        self.files = {}
        self.port_map = {}
        self.sd_text = tk.StringVar(value="SD 卡 · 未知")
        self.status = tk.StringVar(value="选择 CH340 串口并连接，或直接打开 BIN 绘图。")
        self.readout = tk.StringVar(value="等待测试")
        self.port = tk.StringVar()
        self.directory = tk.StringVar(value=str(Path.home() / "Documents" / "CIC 数据"))
        self.vars = {key: tk.StringVar() for key, _, _, _ in PARAMETERS}
        self.ta = tk.StringVar()
        self.progress = tk.DoubleVar()
        self.param_widgets = {}

        outer = ttk.Frame(root, padding=12)
        outer.pack(fill="both", expand=True)
        top = ttk.Frame(outer)
        top.pack(fill="x", pady=(0, 10))
        ttk.Label(top, text="CIC 测试仪", style="Heading.TLabel").pack(side="left", padx=(0, 18))
        self.port_picker = ttk.Combobox(top, textvariable=self.port, state="readonly", width=36)
        self.port_picker.pack(side="left", padx=(0, 6))
        self.refresh_button = ttk.Button(top, text="刷新", command=self.refresh_ports)
        self.refresh_button.pack(side="left")
        self.connect_button = ttk.Button(top, text="连接", command=self.connect)
        self.connect_button.pack(side="left", padx=6)
        self.cal_button = ttk.Menubutton(top, text="仪器校准")
        menu = tk.Menu(self.cal_button, tearoff=False)
        menu.add_command(label="零点校准", command=self.begin_cal)
        menu.add_command(label="电流校准 · 13 点拟合", command=self.begin_dc)
        self.cal_button.configure(menu=menu)
        self.cal_button.pack(side="left", padx=5)
        ttk.Label(top, textvariable=self.sd_text, style="Muted.TLabel").pack(side="right")

        self.tabs = ttk.Notebook(outer)
        self.tabs.pack(fill="both", expand=True)
        dashboard = ttk.Frame(self.tabs, padding=10)
        self.tabs.add(dashboard, text="测试控制")
        self.waves = WaveformPane(self.tabs)
        self.tabs.add(self.waves, text="波形分析")
        ttk.Label(outer, textvariable=self.status, style="Muted.TLabel", wraplength=920).pack(fill="x", pady=(8, 0))
        self._dashboard(dashboard)
        self.vars["TP"].trace_add("write", lambda *_: self.ta.set(self.vars["TP"].get()))
        self.vars["MODE"].trace_add("write", lambda *_: self.update_controls())
        self.refresh_ports()
        self.update_controls()
        self.root.after(35, self.poll)

    def _dashboard(self, parent):
        settings = ttk.LabelFrame(parent, text="测试参数", padding=8)
        settings.pack(fill="x")
        order = ("MODE", "AREA", "FREQ", "N", "TP", "TD", "TA", "RAW",
                 "ISTART", "ISTEP", "IMAX", "IMAN", "EMC", "EMA", "POL")
        for index, key in enumerate(order):
            row, column = divmod(index, 4)
            ttk.Label(settings, text=LABELS.get(key, "阳极脉宽 TA (µs)")).grid(
                row=row, column=column * 2, padx=(4, 5), pady=5, sticky="w")
            if key == "TA":
                widget = ttk.Entry(settings, textvariable=self.ta, width=12, state="readonly")
            elif key in CHOICES:
                widget = ttk.Combobox(settings, textvariable=self.vars[key], values=CHOICES[key], width=12)
            else:
                widget = ttk.Entry(settings, textvariable=self.vars[key], width=12)
            widget.grid(row=row, column=column * 2 + 1, padx=(0, 7), sticky="ew")
            settings.columnconfigure(column * 2 + 1, weight=1)
            if key != "TA":
                self.param_widgets[key] = widget

        controls = ttk.Frame(parent)
        controls.pack(fill="x", pady=8)
        self.read_button = ttk.Button(controls, text="读取参数", command=lambda: self.send("PARAMS"))
        self.apply_button = ttk.Button(controls, text="应用参数", command=lambda: self.set_params("APPLY"))
        self.flash_button = ttk.Button(controls, text="保存到仪器", command=lambda: self.set_params("FLASH"))
        self.start_button = ttk.Button(controls, text="开始测试", style="Primary.TButton", command=lambda: self.set_params("START"))
        self.stop_button = ttk.Button(controls, text="停止测试", command=self.stop)
        for widget in (self.read_button, self.apply_button, self.flash_button, self.start_button, self.stop_button):
            widget.pack(side="left", padx=(0, 6))

        storage = ttk.Frame(parent)
        storage.pack(fill="x", pady=(0, 8))
        ttk.Label(storage, text="保存目录").pack(side="left", padx=(0, 6))
        self.dir_entry = ttk.Entry(storage, textvariable=self.directory)
        self.dir_entry.pack(side="left", fill="x", expand=True)
        self.dir_button = ttk.Button(storage, text="选择…", command=self.pick_dir)
        self.dir_button.pack(side="left", padx=5)
        ttk.Button(storage, text="打开目录", command=self.open_dir).pack(side="left")

        result = ttk.LabelFrame(parent, text="测试记录", padding=8)
        result.pack(fill="both", expand=True)
        ttk.Label(result, textvariable=self.readout).pack(fill="x")
        ttk.Progressbar(result, variable=self.progress, maximum=100).pack(fill="x", pady=(6, 8))
        table = ttk.Frame(result)
        table.pack(fill="both", expand=True)
        columns = ("trial", "file", "current", "n", "emc", "ema", "limit", "state")
        self.table = ttk.Treeview(table, columns=columns, show="headings", height=6)
        for key, title, width in zip(columns, ("电流点", "SD 文件", "电流 (µA)", "脉冲数", "E_mc (mV)",
                                                "E_ma (mV)", "限值", "文件状态"),
                                     (60, 115, 92, 72, 95, 95, 65, 150)):
            self.table.heading(key, text=title)
            self.table.column(key, width=width, minwidth=55, anchor="center")
        scroll = ttk.Scrollbar(table, orient="vertical", command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.table.pack(side="left", fill="both", expand=True)
        self.table.bind("<Double-1>", lambda _: self.plot_selection())
        footer = ttk.Frame(result)
        footer.pack(fill="x", pady=(6, 0))
        ttk.Button(footer, text="绘制所选文件", command=self.plot_selection).pack(side="left")
        self.receive_button = ttk.Button(footer, text="按编号接收 SD 文件…", command=self.manual_download)
        self.receive_button.pack(side="left", padx=6)

    def begin_dc(self):
        if self.phase == "idle" and not self.waiting:
            self.cal_cancel = False
            self.send("CAL FIT BEGIN")

    def show_dc(self):
        self.phase = "dc"
        self.dc_pending = None
        win = self.cal_window = tk.Toplevel(self.root)
        win.title("CIC · 双向电流校准")
        win.transient(self.root)
        win.protocol("WM_DELETE_WINDOW", self.cancel_cal)
        win.bind("<Escape>", lambda _: self.cancel_cal())
        panel = ttk.Frame(win, padding=(14, 10))
        panel.pack(side='left', fill='y')
        right = ttk.Frame(win, padding=(0, 12, 14, 12))
        right.pack(side='right', fill='both', expand=True)
        self.fit_chart(right)
        self.dc_label = ttk.Label(panel, style="Heading.TLabel", width=38)
        self.dc_label.pack(anchor="w")
        ttk.Label(panel, text="仅接台架假负载，断开电极。请用万用表核对实际电流。",
                  style="Muted.TLabel").pack(anchor="w", pady=(3, 5))
        self.dc_stored = ttk.Label(panel, style='Muted.TLabel')
        self.dc_stored.pack(anchor='w')
        self.use_adc = tk.BooleanVar(value=False)
        self.adc_noisy = set()
        self.adc_inputs = [tk.StringVar(value=x) for x in ('', '3300', '1650', '1')]
        controls = ttk.Frame(right)
        controls.pack(fill='x')
        self.adc_toggle = ttk.Checkbutton(controls, text='ADC 自动测压', variable=self.use_adc,
                                          command=self.select_dc_source)
        self.adc_toggle.grid(row=0, column=0, columnspan=2, sticky='w')
        self.adc_widgets = []
        for var, label, (row, col) in zip(self.adc_inputs, ('负载 Ω', '满量程 mV', '零输入 mV', '仪放增益'),
                                          ((0, 2), (1, 0), (1, 2), (1, 4))):
            ttk.Label(controls, text=label).grid(row=row, column=col, padx=3)
            entry = ttk.Entry(controls, textvariable=var, width=8, state='disabled')
            entry.grid(row=row, column=col+1, pady=2)
            self.adc_widgets.append(entry)
            var.trace_add('write', self.reset_adc_points)
        self.adc_note = ttk.Label(right, wraplength=450, foreground='#155d79')
        self.adc_note.pack(anchor='w', pady=3)
        table = ttk.Frame(panel)
        table.pack(fill='x', pady=4)
        style = ttk.Style(win)
        style.configure('Point.TButton', padding=(4, 2))
        style.configure('Active.Point.TButton', background='#155d79', foreground='white')
        style.map('Active.Point.TButton', background=[('active', '#1b7294')])
        self.dc_buttons = []
        self.dc_values, self.dc_errors = [], []
        self.dc_entries, self.adc_currents, self.adc_volts = [], [], []
        for col, title in enumerate(('原始输出', '电压 (mV)', '实测值 (µA)', '残差 (µA)', '补偿复测')):
            table.columnconfigure(col, weight=1)
            heading = ttk.Label(table, text=title, anchor='center')
            heading.grid(row=0, column=col, pady=4)
            if col == 1:
                self.adc_heading = heading
        for i, ua in enumerate(POINTS, 1):
            for col, mode in ((0, 'RAW'), (4, 'CHECK')):
                label = f'{ua:+d} µA' if ua else '0 µA'
                button = ttk.Button(table, text=label, style='Point.TButton', command=lambda m=mode, x=ua: self.set_dc(m, x))
                button.grid(row=i, column=col, padx=4, pady=1, sticky='ew')
                self.dc_buttons.append(button)
            value = tk.StringVar()
            voltage = ttk.Label(table, width=10, anchor='e')
            voltage.grid(row=i, column=1)
            self.adc_volts.append(voltage)
            self.adc_currents.append(tk.StringVar())
            entry = ttk.Entry(table, textvariable=value, justify='right', width=11, font=('Consolas', 11))
            entry.grid(row=i, column=2, padx=4)
            self.dc_entries.append(entry)
            self.dc_values.append(value)
            value.trace_add('write', self.preview_fit)
            error = ttk.Label(table, width=10, anchor='center')
            error.grid(row=i, column=3)
            self.dc_errors.append(error)
        modes = ttk.Frame(panel)
        modes.pack(fill='x', pady=4)
        self.dc_slope = tk.BooleanVar(value=True)
        for flag, label in ((False, '仅拟合 b（k = 1）'), (True, '拟合 k 和 b')):
            ttk.Radiobutton(modes, text=label, variable=self.dc_slope, value=flag,
                            command=self.preview_fit).pack(side='left', padx=8)
        self.fit_label = ttk.Label(right, style='Zero.TLabel')
        self.fit_label.pack(anchor='w', pady=4)
        self.fit_note = ttk.Label(panel, style='Muted.TLabel', wraplength=410)
        self.fit_note.pack(anchor='w', pady=(0, 10))
        row = ttk.Frame(panel)
        row.pack(fill='x')
        self.dc_zero = ttk.Button(row, text="回零", command=lambda: self.set_dc('ZERO', 0))
        self.dc_zero.pack(side="left")
        self.dc_save = ttk.Button(row, text='保存拟合', style='Primary.TButton', command=self.save_fit)
        self.dc_save.pack(side='left', padx=6)
        self.dc_reset = ttk.Button(row, text='清除补偿', command=lambda: self.save_fit(True))
        self.dc_reset.pack(side='left')
        ttk.Button(row, text="回零并退出", command=self.cancel_cal).pack(side="right")
        win.update_idletasks()
        win.minsize(panel.winfo_reqwidth() + 485, panel.winfo_reqheight() + 6)
        self.select_dc_source()
        self.center_cal(win)

    def select_dc_source(self):
        auto = self.use_adc.get()
        for widget in self.adc_widgets:
            widget.configure(state='normal' if auto else 'disabled')
        for label in (self.adc_heading, *self.adc_volts):
            label.grid() if auto else label.grid_remove()
        for i, entry in enumerate(self.dc_entries):
            entry.configure(textvariable=(self.adc_currents if auto else self.dc_values)[i],
                            state='readonly' if auto else 'normal')
        self.adc_note.configure(text='WE 与 CE 接电阻，RE 接 CE。' if auto else '', foreground='#155d79')
        self.preview_fit()

    def reset_adc_points(self, *_):
        self.adc_noisy.clear()
        for label, current in zip(self.adc_volts, self.adc_currents):
            label.configure(text='')
            current.set('')
        self.adc_note.configure(text='换算参数已修改，请重新采点。')
        self.preview_fit()

    def record_adc(self, current, check, sample):
        settings = adc_settings(v.get() for v in self.adc_inputs)
        mv, ua, ripple, reason = adc_reading(sample, settings)
        noisy = ripple > 50
        color = '#ae3417' if reason or noisy else '#155d79'
        if not check:
            i = POINTS.index(current)
            self.adc_noisy.discard(current)
            if noisy:
                self.adc_noisy.add(current)
            self.adc_volts[i].configure(text=f'{mv:+.3f}', foreground=color)
            self.adc_currents[i].set('' if reason else f'{ua:.4f}')
        result = f'{reason}，读数无效' if reason else f'{ua:+.3f} µA'
        mode = '复测' if check else '原始'
        self.adc_note.configure(text=f'{mode} {current:+d} µA  ·  {mv:+.3f} mV  ·  {ripple:.1f} mVpp  ·  {result}',
                                foreground=color)

    def dc_readings(self):
        return [v.get() for v in (self.adc_currents if self.use_adc.get() else self.dc_values)]

    def fit_chart(self, parent):
        self.plot_key = None
        self.plot_count = ttk.Label(parent, style='Heading.TLabel')
        self.plot_count.pack(anchor='w')
        fig = Figure(figsize=(5, 4.8), dpi=100, facecolor='white')
        fig.subplots_adjust(left=.19, right=.95, top=.90, bottom=.11, hspace=.22)
        top, bottom = fig.subplots(2, 1, sharex=True, gridspec_kw={'height_ratios': [2.4, 1]})
        self.fit_axes = top, bottom
        font = {'fontfamily': 'Microsoft YaHei', 'fontsize': 10, 'color': '#314e60'}
        for ax in self.fit_axes:
            ax.grid(color='#e4ebef', linewidth=.8)
            ax.set_axisbelow(True)
            ax.spines[:].set_visible(False)
            ax.tick_params(colors='#526a77', labelsize=9, length=0, pad=5)
            ax.axhline(0, color='#9bafb9', lw=1)
            ax.axvline(0, color='#9bafb9', lw=1)
        top.set_xlim(-330, 330)
        top.set_xticks(POINTS[::2])
        top.set_ylabel('实测电流 (µA)', **font)
        bottom.set_ylabel('残差 (µA)', **font)
        bottom.set_xlabel('设定电流 (µA)', **font)
        bottom.yaxis.set_major_locator(MaxNLocator(nbins=4, symmetric=True))
        top.plot(POINTS, POINTS, '--', color='#8b9da9', lw=1.5, label='理想值')
        self.fit_line, = top.plot([], [], color='#087665', lw=2, label='拟合线')
        self.fit_dots, = top.plot([], [], 'o', color='#175eaa', mec='white', ms=7, label='实测值')
        top.legend(loc='lower center', bbox_to_anchor=(.5, 1.01), ncol=3, frameon=False,
                   prop={'family': 'Microsoft YaHei', 'size': 9})
        self.bars = bottom.bar(POINTS, [0]*len(POINTS), width=28)
        self.fit_canvas = FigureCanvasTkAgg(fig, master=parent)
        self.fit_canvas.get_tk_widget().pack(side='bottom', fill='both', expand=True)

    def plot_fit(self, texts, fit=None):
        key = (tuple(texts), self.dc_slope.get())
        if self.plot_key == key:
            return
        self.plot_key = key
        points = [(x, y) for x, text in zip(POINTS, texts) if (y := current_value(text)) is not None]
        self.plot_count.configure(text=f'双向电流响应     {len(points)} / 13')
        self.fit_dots.set_data([x for x, _ in points], [y for _, y in points])
        line, errors = [], [0]*len(POINTS)
        if fit:
            gain, bias, errors = fit
            line = [x*gain/1e6 + bias/1000 for x in POINTS]
        self.fit_line.set_data(POINTS if line else [], line)
        limit = max([320, *(abs(y) for _, y in points), *map(abs, line)]) * 1.05
        self.fit_axes[0].set_ylim(-limit, limit)
        span = max(.1, *map(abs, errors)) * 1.2
        self.fit_axes[1].set_ylim(-span, span)
        for bar, error in zip(self.bars, errors):
            bar.set_height(error)
            bar.set_color('#087665' if error >= 0 else '#c35b32')
        self.fit_canvas.draw_idle()

    def preview_fit(self, *_):
        self.dc_save.configure(state='disabled')
        texts = self.dc_readings()
        try:
            gain, bias, residuals = fit_current(texts, self.dc_slope.get())
        except ValueError as exc:
            self.plot_fit(texts)
            for label in self.dc_errors:
                label.configure(text='·')
            self.fit_label.configure(text='实测 = k × 设定 + b')
            self.fit_note.configure(text=str(exc))
            return
        self.plot_fit(texts, (gain, bias, residuals))
        for label, residual in zip(self.dc_errors, residuals):
            label.configure(text=f'{residual:+.2f}')
        rms = mean(r*r for r in residuals)**0.5
        self.fit_label.configure(text=f'k = {gain/1e6:.6f}    b = {bias/1000:+.3f} µA    RMSE {rms:.2f} µA')
        if not 700000 <= gain <= 1300000 or abs(bias) > 30000:
            self.fit_note.configure(text='超出写入范围，要求 k 在 0.7 至 1.3，|b| ≤ 30 µA。')
            return
        if self.use_adc.get() and self.adc_noisy:
            self.fit_note.configure(text=f'{len(self.adc_noisy)} 个点波动超过 50 mVpp，建议排查振荡后重测。')
        else:
            self.fit_note.configure(text='回零后可保存。复测列使用仪器已保存的系数。')
        if self.dc_idle and not self.waiting:
            self.dc_save.configure(state='normal')

    def save_fit(self, reset=False):
        if self.waiting or not self.dc_idle:
            return
        if not reset and self.use_adc.get() and self.adc_noisy:
            if not messagebox.askyesno('采样波动较大', '存在超过 50 mVpp 的读数，均值可能失真。仍要写入仪器吗？',
                                       parent=self.cal_window, default='no'):
                return
            if self.waiting or not self.cal_window:
                return
        gain, bias = (1000000, 0) if reset else fit_current(self.dc_readings(), self.dc_slope.get())[:2]
        self.dc_request('CAL FIT SAVE', gain, bias)

    def set_dc(self, mode, current):
        if self.waiting == "CAL DC PING" and not self.cal_cancel:
            self.dc_pending = (mode, current)
            return
        if self.waiting or self.cal_cancel:
            return
        if self.use_adc.get() and mode != 'ZERO':
            try:
                adc_settings(v.get() for v in self.adc_inputs)
            except ValueError as exc:
                self.adc_note.configure(text=str(exc), foreground='#ae3417')
                return
            mode = 'ADC ' + mode
        self.dc_request('CAL FIT ' + ('CHECK' if mode == 'ZERO' else mode), current)

    def dc_request(self, command, *args):
        for widget in (self.adc_toggle, *self.adc_widgets):
            widget.configure(state='disabled')
        for button in (*self.dc_buttons, self.dc_save, self.dc_reset):
            button.configure(state='disabled')
        self.dc_zero.configure(state="disabled")
        if self.cal_timer:
            self.root.after_cancel(self.cal_timer)
            self.cal_timer = None
        self.send(command, *args)

    def begin_cal(self):
        if messagebox.askokcancel("零点校准", "两路将持续输出 2048 码，请先断开电极或负载。\n保存电压零点将清除原电流拟合系数。", parent=self.root):
            if self.phase == "idle" and not self.waiting:
                self.cal_cancel = False
                self.send("CAL BEGIN")

    def show_cal(self, dac, ref, mid):
        self.phase = "calibrating"
        win = self.cal_window = tk.Toplevel(self.root)
        win.title("CIC · 零点校准")
        win.transient(self.root)
        win.resizable(False, False)
        win.protocol("WM_DELETE_WINDOW", self.cancel_cal)
        win.bind("<Escape>", lambda _: self.cancel_cal())
        panel = ttk.Frame(win, padding=24)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="双通道输出中   ·   2048 码", style="Heading.TLabel").pack(anchor="w")
        ttk.Label(panel, text=f"理论 1.6500 V    |    原零点 {mid} 码    |    原读数 {dac/10000:.4f} / {ref/10000:.4f} V",
                  style="Muted.TLabel").pack(anchor="w", pady=(6, 16))
        self.readings = []
        for label in ("CH1   PA4   刺激端", "CH2   PA5   参考端"):
            row = ttk.Frame(panel)
            row.pack(fill="x", pady=5)
            ttk.Label(row, text=label, width=22).pack(side="left")
            value = tk.StringVar()
            self.readings.append(value)
            entry = ttk.Entry(row, textvariable=value, width=12, font=("Consolas", 14), justify="right")
            entry.pack(side="left", expand=True, fill="x")
            if len(self.readings) == 1:
                entry.focus_set()
            ttk.Label(row, text="V").pack(side="left", padx=(8, 0))
            value.trace_add("write", self.preview_cal)
        self.preview = ttk.Label(panel, style="Zero.TLabel")
        self.preview.pack(anchor="w", pady=14)
        self.cal_note = ttk.Label(panel, text="分别测量两路对地电压，单位为 V。", style="Muted.TLabel")
        self.cal_note.pack(anchor="w")
        buttons = ttk.Frame(panel)
        buttons.pack(fill="x", pady=(18, 0))
        self.cal_save = ttk.Button(buttons, text="保存到仪器并退出", style="Primary.TButton", command=self.save_cal)
        self.cal_save.pack(side="right")
        ttk.Button(buttons, text="取消校准", command=self.cancel_cal).pack(side="right", padx=8)
        self.preview_cal()
        self.center_cal(win)
        self.status.set("校准中 · CH1 / CH2 均为 2048 码")

    def center_cal(self, win):
        win.update_idletasks()
        x = self.root.winfo_rootx() + (self.root.winfo_width() - win.winfo_reqwidth()) // 2
        y = self.root.winfo_rooty() + (self.root.winfo_height() - win.winfo_reqheight()) // 2
        win.geometry(f"+{max(0, x)}+{max(0, y)}")
        win.grab_set()

    def preview_cal(self, *_):
        try:
            a, b, mid = calibration(*(v.get() for v in self.readings))
        except ValueError as exc:
            self.preview.configure(text="新零点   —", style="Zero.TLabel")
            self.cal_note.configure(text=str(exc))
            self.cal_save.configure(state="disabled")
            return
        self.preview.configure(text=f"CH1 新零点   {mid} 码     ·     修正 {mid-2048:+d} 码")
        self.cal_note.configure(text=f"实测压差 CH1 − CH2   {(a-b)/10:+.1f} mV    |    CH2 保持 2048 码")
        self.cal_save.configure(state="disabled" if self.waiting else "normal")

    def save_cal(self):
        if not self.waiting:
            a, b, _ = calibration(*(v.get() for v in self.readings))
            self.cal_save.configure(state="disabled")
            self.send("CAL SAVE", a, b)

    def cancel_cal(self):
        self.cal_cancel = True
        if not self.waiting:
            self.send("CAL END")

    def ping_cal(self):
        self.cal_timer = None
        if self.cal_window and not self.waiting:
            if self.phase == "dc":
                self.send("CAL DC PING")
                return
            self.cal_save.configure(state="disabled")
            self.send("CAL PING")

    def finish_cal(self):
        if self.cal_timer:
            self.root.after_cancel(self.cal_timer)
            self.cal_timer = None
        if self.cal_window:
            self.cal_window.destroy()
            self.cal_window = None
            self.phase = "idle"

    def refresh_ports(self):
        ports = sorted(list_ports.comports(), key=lambda p: (p.vid != 0x1A86, p.device))
        self.port_map = {f"{p.device}  ·  {p.description}": p.device for p in ports}
        self.port_picker["values"] = list(self.port_map)
        if self.port.get() not in self.port_map:
            self.port.set(next(iter(self.port_map), ""))
        if not ports:
            self.status.set("未发现 COM 口。连接 CH340 后点击刷新。")

    def connect(self):
        if self.worker:
            self.worker.closing.set()
            return
        port = self.port_map.get(self.port.get())
        if not port:
            self.status.set("请先选择串口。")
            return
        self.phase = "connecting"
        self.status.set(f"正在连接 {port} · {BAUD} 8N1")
        self.worker = SerialWorker(port, self.events)
        self.worker.start()
        self.update_controls()

    def update_controls(self):
        idle = self.phase == "idle" and self.waiting is None
        self.cal_button.configure(state="normal" if idle else "disabled")
        for widget in (self.read_button, self.apply_button, self.flash_button, self.start_button, self.receive_button):
            widget.configure(state="normal" if idle else "disabled")
        mode = self.vars["MODE"].get()
        for key, widget in self.param_widgets.items():
            editable = idle and not (key == "IMAN" and mode == CHOICES["MODE"][0])
            editable = editable and not (key in ("ISTART", "ISTEP", "IMAX") and mode == CHOICES["MODE"][1])
            widget.configure(state=("readonly" if key in CHOICES else "normal") if editable else "disabled")
        running = self.phase in ("running", "downloading")
        self.stop_button.configure(text="取消接收" if self.phase == "downloading" else "停止测试",
                                   state="normal" if running and self.waiting != "STOP" else "disabled")
        offline = self.phase == "offline"
        self.port_picker.configure(state="readonly" if offline else "disabled")
        self.refresh_button.configure(state="normal" if offline else "disabled")
        self.connect_button.configure(text="连接" if offline else "断开",
                                      state="normal" if offline or idle else "disabled")
        can_select_dir = offline or idle
        self.dir_entry.configure(state="normal" if can_select_dir else "readonly")
        self.dir_button.configure(state="normal" if can_select_dir else "disabled")

    def root_directory(self):
        text = self.directory.get().strip()
        if not text:
            raise ValueError("请选择保存目录。")
        return Path(text).expanduser()

    def pick_dir(self):
        path = filedialog.askdirectory(parent=self.root)
        if path:
            self.directory.set(path)

    def open_dir(self):
        try:
            path = self.run_dir if self.run_dir and self.run_dir.is_dir() else self.root_directory()
            path.mkdir(parents=True, exist_ok=True)
            os.startfile(path.resolve())
        except (OSError, ValueError) as exc:
            messagebox.showerror("打开目录失败", str(exc), parent=self.root)

    def new_directory(self, prefix):
        path = self.root_directory() / datetime.now().strftime(prefix + "_%Y%m%d_%H%M%S_%f")
        path.mkdir(parents=True)
        return path

    def get_form(self):
        values = []
        for key, label, low, high in PARAMETERS:
            text = self.vars[key].get().strip()
            try:
                if key == "AREA":
                    area = Decimal(text)
                    if not Decimal("0.001") <= area <= Decimal("1000"):
                        raise ValueError
                    scaled = area * 1000
                    if scaled != scaled.to_integral_value():
                        raise ValueError
                    value = int(scaled)
                elif key in CHOICES:
                    value = CHOICES[key].index(text)
                    if key == "RAW":
                        value = 1 - value
                else:
                    value = int(text)
                if not low <= value <= high:
                    raise ValueError
            except (ValueError, InvalidOperation):
                limits = "0.001–1000，步进 0.001" if key == "AREA" else f"{low}–{high} 的整数"
                raise ValueError(f"请检查 {label}（{limits}）。") from None
            values.append(value)
        return values

    def set_form(self, values):
        for (key, _, low, high), value in zip(PARAMETERS, values):
            if not low <= value <= high:
                self.vars[key].set("")
            elif key == "AREA":
                self.vars[key].set(f"{value / 1000:.3f}")
            elif key in CHOICES:
                self.vars[key].set(CHOICES[key][1 - value if key == "RAW" else value])
            else:
                self.vars[key].set(str(value))

    def send(self, command, *args):
        if not self.worker:
            return
        self.waiting = command
        self.worker.submit(command, *args)
        self.update_controls()

    def set_params(self, command):
        try:
            values = self.get_form()
            if command == "START":
                # Check that the selected destination can be created before arming the test.
                self.root_directory().mkdir(parents=True, exist_ok=True)
        except (OSError, ValueError) as exc:
            messagebox.showerror("无法执行", str(exc), parent=self.root)
            return
        self.status.set({"START": "正在发送参数并启动测试…", "APPLY": "正在应用参数…", "FLASH": "正在写入仪器参数…"}[command])
        self.send(command, *values)

    def stop(self):
        if self.phase == "downloading":
            self.worker.cancel_transfer.set()
            self.status.set("正在取消接收…")
        elif self.phase == "running":
            if self.waiting == "STOP":
                return
            self.status.set("正在请求停止测试…")
            self.send("STOP")

    def start_record(self, sd=None, parameters=None):
        self.phase = "running"
        self.waiting = None
        self.run_dir = None
        self.table.delete(*self.table.get_children())
        self.files.clear()
        self.record = {"started_at": now(), "port": self.worker.port, "status": "running",
                       "sd_ready": bool(sd) if sd is not None else None,
                       "parameters": params_for_record(parameters) if parameters else None, "trials": []}
        self.progress.set(0)
        self.readout.set("测试进行中")
        self.status.set("测试进行中，完成后自动接收 BIN。" if sd else "测试进行中，请查看 SD 状态。")
        try:
            self.run_dir = self.new_directory("CIC")
        except (OSError, ValueError) as exc:
            self.status.set(f"无法创建保存目录 · {exc}")
        self.save_summary()

    def save_summary(self):
        if self.run_dir is None or self.record is None:
            return
        try:
            pending = self.run_dir / "summary.json.tmp"
            pending.write_text(json.dumps(self.record, ensure_ascii=False, indent=2), encoding="utf-8")
            pending.replace(self.run_dir / "summary.json")
        except OSError as exc:
            self.status.set(f"无法写入测试摘要 · {exc}")

    def trial(self, values):
        trial, file_id, current, n, emc, ema, hit = values
        row = f"trial-{trial}"
        name = f"CIC{file_id:04d}.BIN" if file_id else "—"
        self.table.insert("", "end", iid=row, values=(trial, name, current, n, emc, ema,
                                                      "触及" if hit else "—", "待接收" if file_id else "无 SD 文件"))
        self.table.see(row)
        self.record["trials"].append({"number": trial, "file_id": file_id or None, "current_ua": current,
                                      "valid_pulses": n, "emc_mv": emc, "ema_mv": ema, "limit_hit": bool(hit),
                                      "transfer": "pending" if file_id else "no_file"})
        self.save_summary()

    def done(self, values):
        outcome, error, current, emc, ema, charge, cic_milli = values
        result = {0: "completed", 1: "stopped", 2: "error"}.get(outcome, "unknown")
        title = {0: "测试完成", 1: "测试已停止", 2: f"测试错误 E{error:02d}"}.get(outcome, "测试结束")
        if outcome == 2:
            title += {2: " · ADC 超时或采集失败", 3: " · ADC 基线接近量程边界", 4: " · 补偿后超出 DAC 范围，请降低电流"}.get(error, "")
        if current > 0:
            title += f"   {current} µA   |   E_mc {emc} mV   E_ma {ema} mV   |   Q {charge} nC   CIC {cic_milli / 1000:g} µC/cm²"
        elif outcome == 0:
            title += " · 未找到满足限值的电流点"
        self.readout.set(title)
        self.record.update(status=result, ended_at=now(), result={"error_code": error, "current_ua": current,
                            "emc_mv": emc, "ema_mv": ema, "charge_nc": charge, "cic_uc_cm2": cic_milli / 1000})
        self.save_summary()
        ids = [trial["file_id"] for trial in self.record["trials"] if trial["file_id"]]
        self.waiting = None
        if ids and self.run_dir and not self.exiting:
            self.download(ids, self.run_dir, for_run=True)
        else:
            self.phase = "idle"
            self.progress.set(0)
            if not ids:
                self.status.set("无可接收的 BIN。")
            elif not self.exiting:
                self.status.set("请修正保存目录后按 SD 文件编号接收。")

    def download(self, ids, path, for_run=False):
        self.phase = "downloading"
        self.download_run = for_run
        self.download_dir = path
        self.file_errors = 0
        self.progress.set(0)
        self.status.set(f"正在接收 {len(ids)} 份 SD 文件…")
        self.worker.cancel_transfer.clear()
        self.worker.submit("DOWNLOAD", ids, path)
        self.update_controls()

    def manual_download(self):
        file_id = simpledialog.askinteger("接收 SD 文件", "输入 CICxxxx.BIN 的文件编号（1–9999）",
                                          parent=self.root, minvalue=1, maxvalue=9999)
        if file_id is None:
            return
        try:
            path = self.new_directory("SD")
            self.download([file_id], path)
        except (OSError, ValueError) as exc:
            messagebox.showerror("无法创建保存目录", str(exc), parent=self.root)

    def file_state(self, file_id, state, path=None):
        if self.download_run:
            for trial in self.record["trials"]:
                if trial["file_id"] == file_id:
                    row = f"trial-{trial['number']}"
                    self.table.set(row, "state", state)
                    trial["transfer"] = "saved" if path else "failed"
                    if path:
                        trial["file"] = path.name
                    self.save_summary()
                    break
            else:
                return
        else:
            row = f"manual-{file_id}-{self.download_dir.name}"
            self.table.insert("", "end", iid=row,
                              values=("下载", f"CIC{file_id:04d}.BIN", "—", "—", "—", "—", "—", state))
            self.table.see(row)
        if path:
            self.files[row] = path
            if not self.table.selection():
                self.table.selection_set(row)

    def plot_selection(self):
        paths = [self.files[row] for row in self.table.selection() if row in self.files]
        if not paths:
            self.status.set("请选择已接收的文件。可按住 Ctrl 选择多份记录。")
            return
        self.tabs.select(self.waves)
        self.waves.show(paths)

    def set_sd(self, ready):
        self.sd_text.set("SD 卡 · 就绪" if ready else "SD 卡 · 未就绪")

    def handle_event(self, kind, args):
        if self.phase == "downloading" and kind in ("RUN", "PROG", "TRIAL", "DONE"):
            self.deferred_run_events.append((kind, args))
            self.worker.cancel_transfer.set()
            return
        if kind == "CONNECTED":
            active, sd, params = args
            self.phase = "running" if active else "idle"
            self.set_sd(sd)
            self.set_form(params[1:])
            self.status.set(f"已连接 {self.worker.port}" + (" · 仪器正在测试" if active else ""))
        elif kind == "DISCONNECTED":
            dc_lost = self.phase == "dc"
            self.finish_cal()
            if self.phase == "running" and self.record is not None and self.record["status"] == "running":
                self.record.update(status="connection_lost", connection_lost_at=now())
                self.save_summary()
            if self.phase == "downloading" and self.download_run:
                self.record["transfer"] = "interrupted"
                self.save_summary()
            self.worker = None
            self.deferred_run_events.clear()
            self.waiting = None
            self.phase = "offline"
            self.sd_text.set("SD 卡 · 未知")
            self.status.set(f"串口已断开 · {args[0]}" if args[0] else "串口已断开。")
            if dc_lost:
                self.status.set(self.status.get() + " 请等待 10 秒并确认仪器已回零。")
        elif kind == "DC":
            command, current, mid, gain, bias, check, base, *sample = args
            self.waiting = None
            self.dc_idle = bool(check and current == 0)
            if command == "CAL FIT BEGIN":
                self.show_dc()
            if self.cal_cancel:
                self.cancel_cal()
                return
            self.adc_toggle.configure(state='normal')
            for widget in self.adc_widgets:
                widget.configure(state='normal' if self.use_adc.get() else 'disabled')
            if sample:
                self.record_adc(current, check, sample)
            text = f"{'补偿复测' if check else '原始输出'}   {current} µA   ·   零点 {mid if check else base} 码"
            self.dc_stored.configure(text=f'仪器已存    k = {gain/1e6:.6f}    b = {bias/1000:+.3f} µA    |    电压零点 {base} 码')
            self.dc_label.configure(text=text, foreground="#a44414" if current else "#087665")
            self.status.set(text)
            selected = POINTS.index(current) * 2 + check
            for index, button in enumerate(self.dc_buttons):
                button.configure(state='normal', style='Active.Point.TButton' if index == selected else 'Point.TButton')
            self.dc_reset.configure(state='normal' if self.dc_idle else 'disabled')
            self.preview_fit()
            self.dc_zero.configure(state="disabled" if self.dc_idle else "normal")
            self.cal_timer = self.root.after(2000, self.ping_cal)
            if self.dc_pending is not None:
                pending, self.dc_pending = self.dc_pending, None
                self.set_dc(*pending)
        elif kind == "CAL":
            command, dac, ref, mid = args
            self.waiting = None
            if command in ("CAL SAVE", "CAL END"):
                was_dc = self.phase == "dc"
                self.finish_cal()
                action = "校准已保存" if command == "CAL SAVE" else "校准已取消"
                if was_dc:
                    self.status.set('电流校准已结束，已回到补偿零点。')
                    return
                self.status.set(f"{action} · CH1 零点 {mid} 码，CH2 参考 2048 码")
            else:
                if command == "CAL BEGIN":
                    self.show_cal(dac, ref, mid)
                if self.cal_cancel:
                    self.cancel_cal()
                else:
                    self.preview_cal()
                    self.cal_timer = self.root.after(2000, self.ping_cal)
        elif kind == "PARAMS":
            self.set_sd(args[0])
            self.set_form(args[1:])
            self.status.set("已应用参数。" if self.waiting == "APPLY" else "已读取仪器参数。")
            self.waiting = None
        elif kind == "OK":
            if args[0] == "FLASH":
                self.status.set("仪器参数已保存到 Flash。")
                self.waiting = None
            elif self.phase == "running":
                self.status.set("仪器已收到停止命令。")
        elif kind == "REQUEST_ERROR":
            command, code = args
            self.waiting = None
            self.status.set(device_error(code))
            flash_failed = code == 'FLASH' or code.startswith('FLASH ')
            if command == 'FLASH' and flash_failed:
                messagebox.showerror('参数未保存', self.status.get(), parent=self.root)
            if command == "CAL FIT BEGIN" and code == "CAL_OFF":
                self.status.set("请先刷入支持 13 点电流校准的新版 CIC-v2 固件。")
            if command == 'CAL FIT SAVE' and not self.cal_cancel and (flash_failed or code == 'FIT_RANGE'):
                self.cal_timer = self.root.after(2000, self.ping_cal)
                messagebox.showerror('电流校准未保存', self.status.get(), parent=self.cal_window)
                return
            if self.phase == "dc" and command != "CAL END":
                self.cancel_cal()
                if command.startswith('CAL FIT ADC '):
                    messagebox.showerror('ADC 校准失败', device_error(code), parent=self.root)
                return
            if self.cal_window:
                if command == "CAL SAVE" and (flash_failed or code == "CAL_RANGE"):
                    self.preview_cal()
                    if not self.cal_timer:
                        self.cal_timer = self.root.after(2000, self.ping_cal)
                    if self.cal_cancel:
                        self.cancel_cal()
                    else:
                        messagebox.showerror("校准未保存", self.status.get(), parent=self.cal_window)
                else:
                    self.finish_cal()
        elif kind == "RUN":
            self.set_sd(args[0])
            self.set_form(args[1:])
            self.start_record(args[0], args[1:])
        elif kind in ("PROG", "TRIAL", "DONE"):
            if self.record is None or self.record["status"] != "running":
                self.start_record()
            if kind == "PROG":
                trial, current, n, total, emc, ema = args
                self.progress.set(n * 100 / max(total, 1))
                self.readout.set(f"电流点 {trial}   ·   {current} µA   ·   脉冲 {n}/{total}   |   E_mc {emc} mV   E_ma {ema} mV")
            elif kind == "TRIAL":
                self.trial(args)
            else:
                self.done(args)
        elif kind == "TRANSFER":
            file_id, count, size = args
            self.progress.set(count * 100 / size)
            self.status.set(f"接收 CIC{file_id:04d}.BIN · {count / 1024:,.1f} / {size / 1024:,.1f} KiB")
        elif kind == "SAVED":
            file_id, path = args
            self.file_state(file_id, "已接收", path)
        elif kind == "FILE_ERROR":
            file_id, code = args
            self.file_errors += 1
            self.file_state(file_id, f"失败 · {ERRORS.get(code, code)}")
        elif kind == "TRANSFER_END":
            cancelled = args[0]
            if self.download_run:
                self.record["transfer"] = "cancelled" if cancelled else ("partial" if self.file_errors else "complete")
                self.save_summary()
            self.phase = "idle"
            if cancelled:
                self.status.set("接收已取消。可按文件编号重新接收。")
            elif self.file_errors:
                self.status.set(f"{self.file_errors} 份文件接收失败，详情见测试记录。")
            else:
                self.status.set(f"数据已保存 · {self.download_dir}")
            deferred = self.deferred_run_events
            self.deferred_run_events = []
            for event in deferred:
                self.handle_event(*event)

    def poll(self):
        try:
            while True:
                kind, *args = self.events.get_nowait()
                self.handle_event(kind, args)
        except Empty:
            pass
        self.update_controls()
        if self.exiting and (not self.worker or (self.phase == "idle" and not self.waiting)):
            self.destroy()
        else:
            self.root.after(35, self.poll)

    def destroy(self):
        if self.worker:
            self.worker.closing.set()
        self.root.destroy()

    def close(self):
        if self.cal_window or self.waiting in ("CAL BEGIN", "CAL FIT BEGIN"):
            self.exiting = True
            self.cancel_cal()
        elif self.phase == "running" and self.worker:
            self.exiting = True
            self.stop()
        elif self.phase == "downloading" and self.worker:
            self.exiting = True
            self.stop()
        else:
            self.destroy()


def main():
    root = tk.Tk()
    CicApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
