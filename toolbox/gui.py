"""Optional local desktop front end for the IonoRes-Spp command-line executable."""

import argparse
import os
from pathlib import Path
import queue
import shlex
import subprocess
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import webbrowser


ROOT = Path(__file__).resolve().parent.parent
MODES = {
    "Process RINEX": "post",
    "Replay OBS / NAV": "replay-rinex",
    "Convert phone log": "log-to-rinex",
    "Replay timed ingress": "replay",
}
MODELS = ("OFF", "GPSK", "IF12", "IFLC-Auto", "GIM",
          "BDSK", "BDGIM", "NeQuick-G", "NTCM-G", "SBAS")
SYSTEMS = (("GPS", 1), ("GLONASS", 4), ("Galileo", 8),
           ("QZSS", 16), ("BeiDou", 32))
IF12 = (("GPS", {"L1 / L2": 1, "L1 / L5": 2}),
        ("GLONASS", {"G1 / G2": 3}),
        ("Galileo", {"E1 / E5a": 4, "E1 / E5b": 5}),
        ("BeiDou", {"B1I / B2I": 7, "B1I / B3I": 6, "B1C / B2a": 8, "B1I / B2a": 11}),
        ("QZSS", {"L1 / L2": 9, "L1 / L5": 10}))
POST_MODES = ("post", "replay-rinex")


class PathList(tuple):
    """Several paths carried in one CLI argument."""


def job_arguments(mode, fields, model_mask, system_mask, pair_ids):
    def value(name):
        return fields.get(name, "").strip()

    def file(name):
        path = Path(value(name)).expanduser()
        if not value(name) or not path.is_file():
            raise ValueError(f"Select an existing {name} file.")
        return path.resolve()

    if not value("output"):
        raise ValueError("Choose a new output folder.")
    directory = Path(value("output")).expanduser().resolve()
    if directory.exists() or not directory.parent.is_dir():
        raise ValueError("Choose a new output folder inside an existing folder.")

    if mode == "log-to-rinex":
        return [mode, file("log"), directory], directory, ["capture.obs.rnx", "capture.nav.rnx", "capture.obs.rnx.if12meta"]
    if mode == "replay":
        return [mode, file("ingress"), directory / "positions.csv",
                value("limit") or "0", value("replay_mask") or "65535"], directory, ["positions.csv"]
    if not model_mask or not system_mask:
        raise ValueError("Select at least one strategy and one navigation system.")

    args = [mode, "--obs", file("OBS"), "--nav", file("NAV"),
            "--model-mask", hex(model_mask), "--navsys", hex(system_mask),
            "--elevation", value("elevation"), "--if12-pairs", ",".join(map(str, pair_ids)),
            "--if12-policy", value("if12_policy"), "--if-covariance", value("covariance"),
            "--dcb-mode", value("dcb_mode")]
    artifacts = ["positions.csv", "summary.csv", "common-epochs.csv", "plot.svg"]
    for name, flag in (("IONEX", "--ionex"), ("CNAV", "--cnav"), ("SBAS", "--sbas"),
                       ("metadata", "--metadata")):
        if value(name):
            args.extend((flag, file(name)))
    if value("DCB"):
        paths = tuple(Path(path.strip()).expanduser().resolve() for path in value("DCB").split("|"))
        if not all(path.is_file() for path in paths):
            raise ValueError("Every selected DCB file must exist.")
        args.extend(("--dcb", PathList(paths)))
    if value("reference") and value("xyz"):
        raise ValueError("Choose either a reference file or ECEF XYZ.")
    if value("reference"):
        args.extend(("--reference-file", file("reference")))
        if value("station"):
            args.extend(("--reference-station", value("station")))
    elif value("station"):
        raise ValueError("A SINEX station code requires a reference file.")
    if value("xyz"):
        args.extend(("--reference-xyz", value("xyz")))
    if value("reference") or value("xyz"):
        args.extend(("--errors", directory / "errors.csv",
                     "--reference-tolerance", value("tolerance"),
                     "--reference-up", value("up")))
        artifacts.append("errors.csv")
    if value("roti") != "off":
        if model_mask != 0x4 or system_mask != 0x1:
            raise ValueError("ROTI requires IF12 and GPS only.")
        args.extend(("--roti-mode", value("roti"), "--roti-qc", value("qc"),
                     "--roti-weight", value("weight"), "--roti-directory", directory / "roti"))
        if value("Precise ROTI configuration"):
            args.extend(("--roti-config", file("Precise ROTI configuration")))
        artifacts.append("roti")
    for flag, name in (("--output", "positions.csv"), ("--summary", "summary.csv"),
                       ("--common-epochs", "common-epochs.csv"), ("--plot", "plot.svg")):
        args.extend((flag, directory / name))
    return args, directory, artifacts


class Backend:
    def __init__(self, binary, distro=None):
        self.binary = Path(binary).expanduser().resolve()
        self.wsl = ["wsl.exe", "--distribution", distro, "--exec"] if distro else []
        self.window_flag = subprocess.CREATE_NO_WINDOW if self.wsl else 0

    def command(self, arguments):
        if not self.binary.is_file():
            raise ValueError("Build the CLI or select the compiled ionores-spp executable.")
        args = [self.binary, *arguments]
        paths = list(dict.fromkeys(p for arg in args
                                   for p in ((arg,) if isinstance(arg, Path) else
                                             arg if isinstance(arg, PathList) else ())))
        translated = {path: str(path) for path in paths}
        if self.wsl:
            result = subprocess.run(
                [*self.wsl, "sh", "-c", 'for path do wslpath -a "$path" || exit; done',
                 "ionores-spp-paths", *map(str, paths)],
                capture_output=True, encoding="utf-8", errors="replace", timeout=30,
                cwd=ROOT, creationflags=self.window_flag, check=False)
            linux_paths = result.stdout.splitlines()
            if result.returncode or len(linux_paths) != len(paths):
                raise ValueError(result.stderr.strip() or "WSL could not resolve the selected paths.")
            translated = dict(zip(paths, linux_paths))
        return [*self.wsl, *(translated[arg] if isinstance(arg, Path) else
                             "|".join(translated[p] for p in arg) if isinstance(arg, PathList) else arg
                             for arg in args)]

    def start(self, command, workdir):
        return subprocess.Popen(command, cwd=workdir, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, encoding="utf-8",
                                errors="replace", creationflags=self.window_flag)


class ToolboxWindow:
    def __init__(self, root, cli, distro):
        self.root = root
        self.root.title("IonoRes-Spp Toolbox")
        self.root.geometry("1120x760")
        self.root.minsize(820, 680)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("Title.TLabel", font=("Inter", 22, "bold"), foreground="#172b44")
        style.configure("Run.TButton", padding=(15, 6), background="#245fb3", foreground="white")
        style.map("Run.TButton", background=[("disabled", "#7089a8"), ("active", "#164886")])
        style.configure("TNotebook.Tab", padding=(12, 6))
        self.cli = tk.StringVar(value=str(cli))
        self.distro = tk.StringVar(value=distro or "")
        self.mode = tk.StringVar(value=next(iter(MODES)))
        self.status = tk.StringVar(value="Choose inputs and an output folder.")
        self.fields = {key: tk.StringVar(value=value) for key, value in {
            "elevation": "15", "if12_policy": "unified", "covariance": "diagonal", "dcb_mode": "disabled",
            "tolerance": "0.25", "up": "0", "roti": "off", "qc": "2", "weight": "0",
            "limit": "0", "replay_mask": "65535",
        }.items()}
        self.models = [tk.BooleanVar(value=i < 9) for i in range(len(MODELS))]
        self.systems = [tk.BooleanVar(value=True) for _ in SYSTEMS]
        self.pairs = [tk.StringVar(value=next(iter(ids))) for _, ids in IF12]
        self.events = queue.Queue(maxsize=1200)
        self.busy = False
        self.latest_command = ""
        self.result_paths = []
        self._layout()
        self.mode_changed()
        self.root.after(70, self.drain)

    def _layout(self):
        frame = ttk.Frame(self.root, padding=(16, 12))
        frame.pack(fill="both", expand=True)
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(2, weight=1)
        header = ttk.Frame(frame)
        header.grid(row=0, column=0, sticky="ew", pady=(0, 9))
        ttk.Label(header, text="IonoRes-Spp Toolbox", style="Title.TLabel").pack(side="left")
        ttk.Button(header, text="Load TOW2 paper sample", command=self.load_sample).pack(side="right")
        setup = ttk.Frame(frame)
        setup.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        setup.columnconfigure(1, weight=1)
        self.entry(setup, 0, "C++ executable", self.cli, lambda: self.pick(self.cli))
        if os.name == "nt":
            self.entry(setup, 1, "WSL distribution", self.distro)

        body = ttk.Panedwindow(frame, orient="horizontal")
        body.grid(row=2, column=0, sticky="nsew")
        left, right = ttk.Frame(body, padding=(0, 0, 8, 0)), ttk.Frame(body, padding=(8, 0, 0, 0))
        body.add(left, weight=3)
        body.add(right, weight=2)
        left.columnconfigure(0, weight=1)
        left.rowconfigure(1, weight=1)
        self.modes = ttk.Combobox(left, state="readonly", textvariable=self.mode, values=tuple(MODES))
        self.modes.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        self.modes.bind("<<ComboboxSelected>>", self.mode_changed)
        self.tabs = ttk.Notebook(left)
        self.tabs.grid(row=1, column=0, sticky="nsew")
        self.inputs, self.products, self.policy, self.reference = [
            ttk.Frame(self.tabs, padding=12) for _ in range(4)]
        for panel in (self.inputs, self.products, self.policy, self.reference):
            panel.columnconfigure(1, weight=1)
        self.input_rows = ttk.Frame(self.inputs)
        self.input_rows.columnconfigure(1, weight=1)
        self.input_rows.grid(row=0, column=0, columnspan=3, sticky="ew")
        self.entry(self.inputs, 1, "New output folder", self.field("output"), self.pick_output)
        self.tabs.add(self.inputs, text="Input")
        self.tabs.add(self.products, text="Products")
        self.tabs.add(self.policy, text="Strategies")
        self.tabs.add(self.reference, text="Reference / ROTI")

        for index, (name, label) in enumerate((("IONEX", "IONEX"), ("CNAV", "CNAV"),
                ("SBAS", "SBAS"), ("metadata", "OBS companion"), ("DCB", "DCB files"))):
            self.file_row(self.products, index, name, label)
        self.combo(self.products, 5, "DCB source", "dcb_mode", ("disabled", "selected", "auto"))
        models = ttk.LabelFrame(self.policy, text="Ionosphere strategies", padding=6)
        models.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0, 4))
        for i, (name, variable) in enumerate(zip(MODELS, self.models)):
            ttk.Checkbutton(models, text=name, variable=variable).grid(row=i//3, column=i%3, sticky="w")
        systems = ttk.LabelFrame(self.policy, text="Navigation systems", padding=6)
        systems.grid(row=1, column=0, columnspan=3, sticky="ew", pady=4)
        for i, ((name, _), variable) in enumerate(zip(SYSTEMS, self.systems)):
            ttk.Checkbutton(systems, text=name, variable=variable).grid(row=i//3, column=i%3, sticky="w")
        self.entry(self.policy, 2, "Elevation (°)", self.field("elevation"))
        self.combo(self.policy, 3, "IF12 policy", "if12_policy", ("unified", "legacy"))
        self.combo(self.policy, 4, "IF covariance", "covariance", ("diagonal", "upper-bound"))
        for i, ((name, values), variable) in enumerate(zip(IF12, self.pairs), start=5):
            self.combo(self.policy, i, f"{name} pair", variable, tuple(values))

        self.file_row(self.reference, 0, "reference", "RTK / SINEX")
        for i, (key, label) in enumerate((("station", "SINEX station"), ("xyz", "ECEF X,Y,Z (m)"),
                ("tolerance", "RTK tolerance (s)"), ("up", "Reference Up offset (m)")), start=1):
            self.entry(self.reference, i, label, self.field(key))
        self.combo(self.reference, 5, "ROTI mode", "roti", ("off", "monitor", "augment"))
        self.combo(self.reference, 6, "ROTI QC", "qc", ("2", "3", "4", "5", "6"))
        self.combo(self.reference, 7, "ROTI weight", "weight", ("0", "4", "5", "6"))
        self.file_row(self.reference, 8, "Precise ROTI configuration", "Precise ROTI configuration")

        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)
        ttk.Label(right, text="Run log").grid(row=0, column=0, sticky="w", pady=(0, 5))
        self.log = tk.Text(right, bg="#f3f6fa", fg="#182c45", relief="flat",
                           wrap="word", state="disabled", width=42, height=10)
        self.log.grid(row=1, column=0, sticky="nsew")
        scrollbar = ttk.Scrollbar(right, command=self.log.yview)
        scrollbar.grid(row=1, column=1, sticky="ns")
        self.log.configure(yscrollcommand=scrollbar.set)
        ttk.Label(right, text="Output files").grid(row=2, column=0, sticky="w", pady=(9, 4))
        self.results = tk.Listbox(right, height=5, exportselection=False)
        self.results.grid(row=3, column=0, columnspan=2, sticky="ew")
        self.results.bind("<Double-Button-1>", self.open_result)
        ttk.Button(right, text="Open selected output", command=self.open_result).grid(row=4, column=0, sticky="w", pady=(5, 0))

        footer = ttk.Frame(frame)
        footer.grid(row=3, column=0, sticky="ew", pady=(10, 0))
        ttk.Label(footer, textvariable=self.status).pack(side="left")
        self.run_button = ttk.Button(footer, text="Run", style="Run.TButton", command=self.run)
        self.run_button.pack(side="right")
        self.copy_button = ttk.Button(footer, text="Copy CLI command", command=self.copy_command, state="disabled")
        self.copy_button.pack(side="right", padx=8)

    def field(self, key):
        if key not in self.fields:
            self.fields[key] = tk.StringVar()
        return self.fields[key]

    @staticmethod
    def entry(panel, row, label, variable, browse=None):
        ttk.Label(panel, text=label).grid(row=row, column=0, padx=(0, 8), sticky="w", pady=3)
        ttk.Entry(panel, textvariable=variable, width=22).grid(row=row, column=1, sticky="ew", pady=3)
        if browse:
            ttk.Button(panel, text="Browse…", command=browse).grid(row=row, column=2, padx=(6, 0))

    def combo(self, panel, row, label, key, values):
        ttk.Label(panel, text=label).grid(row=row, column=0, sticky="w", pady=2)
        variable = self.field(key) if isinstance(key, str) else key
        ttk.Combobox(panel, textvariable=variable, values=values,
                     state="readonly").grid(row=row, column=1, columnspan=2, sticky="ew", pady=2)

    def file_row(self, panel, row, key, label):
        self.entry(panel, row, label, self.field(key), lambda: self.pick(self.field(key), key == "DCB"))

    def pick(self, variable, multiple=False):
        chosen = filedialog.askopenfilenames(parent=self.root) if multiple else filedialog.askopenfilename(parent=self.root)
        if chosen:
            variable.set("|".join(chosen) if multiple else chosen)
            if multiple and self.field("dcb_mode").get() == "disabled":
                self.field("dcb_mode").set("selected")

    def pick_output(self):
        parent = filedialog.askdirectory(parent=self.root, mustexist=True)
        if parent:
            self.field("output").set(str(Path(parent) / time.strftime("ionores-spp-%Y%m%d-%H%M%S")))

    def mode_changed(self, _event=None):
        mode = MODES[self.mode.get()]
        for control in self.input_rows.winfo_children():
            control.destroy()
        if mode in POST_MODES:
            self.file_row(self.input_rows, 0, "OBS", "RINEX observations")
            self.file_row(self.input_rows, 1, "NAV", "RINEX navigation")
        elif mode == "log-to-rinex":
            self.file_row(self.input_rows, 0, "log", "Phone log")
        else:
            self.file_row(self.input_rows, 0, "ingress", "Timed ingress")
            self.entry(self.input_rows, 1, "Epoch limit (0 = all)", self.field("limit"))
            self.entry(self.input_rows, 2, "Realtime model mask", self.field("replay_mask"))
            self.entry(self.input_rows, 3, "Product path base", self.field("replay_base"), self.pick_replay_base)
        self.tabs.select(self.inputs)
        for panel in (self.products, self.policy, self.reference):
            self.tabs.tab(panel, state="normal" if mode in POST_MODES else "disabled")

    def load_sample(self):
        sample = ROOT / "Sample_data/TOW2/2024/260"
        names = {"OBS": "TOW200AUS_R_20242600000_01D_30S_MO.crx.gz",
                 "NAV": "BRDC00IGS_R_20242600000_01D_MN.rnx.gz",
                 "IONEX": "IGS0OPSFIN_20242600000_01D_02H_GIM.INX.gz",
                 "CNAV": "hour2600.24b_cnav", "SBAS": "M1222600.24b.Z"}
        dcb_names = ("P1P22409_ALL.DCB.Z", "P1C12409_RINEX.DCB.Z", "P2C22409_RINEX.DCB.Z")
        if not all((sample / name).is_file() for name in (*names.values(), *dcb_names)):
            messagebox.showinfo("TOW2 paper sample",
                                "The paper inputs are expected under Sample_data/TOW2/2024/260.",
                                parent=self.root)
            return
        for key, name in names.items():
            self.field(key).set(str(sample / name))
        self.field("DCB").set("|".join(str(sample / name) for name in dcb_names))
        for key, value in {"station": "", "reference": "",
                           "xyz": "-5054583.546192364,3275504.04270635,-2091538.224303127",
                           "metadata": "", "elevation": "15", "dcb_mode": "selected", "roti": "off",
                           "if12_policy": "unified", "covariance": "diagonal", "up": "0"}.items():
            self.field(key).set(value)
        for variable in self.models:
            variable.set(True)
        for variable in self.systems:
            variable.set(True)
        for (_, ids), variable in zip(IF12, self.pairs):
            variable.set(next(iter(ids)))
        self.mode.set("Process RINEX")
        self.mode_changed()
        self.status.set("TOW2 inputs loaded. Use the paper case runner for the nine-method comparison.")

    def pick_replay_base(self):
        folder = filedialog.askdirectory(parent=self.root, mustexist=True)
        if folder:
            self.field("replay_base").set(folder)

    def append(self, text, clear=False):
        self.log.configure(state="normal")
        if clear:
            self.log.delete("1.0", "end")
        self.log.insert("end", text)
        lines = int(self.log.index("end-1c").split(".")[0])
        if lines > 1200:
            self.log.delete("1.0", f"{lines - 1000}.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def run(self):
        if self.busy:
            return
        mode = MODES[self.mode.get()]
        try:
            args, directory, outputs = job_arguments(
                mode, {key: value.get() for key, value in self.fields.items()},
                sum(1 << i for i, flag in enumerate(self.models) if flag.get()),
                sum(bit for (_, bit), flag in zip(SYSTEMS, self.systems) if flag.get()),
                [values[variable.get()] for (_, values), variable in zip(IF12, self.pairs)])
            if not self.cli.get().strip():
                raise ValueError("Select the compiled ionores-spp executable.")
            backend = Backend(self.cli.get().strip(), self.distro.get().strip() or None)
            workdir = ROOT
            if mode == "replay":
                base = self.field("replay_base").get().strip()
                workdir = Path(base).expanduser().resolve() if base else args[1].parent
                if not workdir.is_dir():
                    raise ValueError("Select the folder that contains the relative product paths.")
        except (ValueError, OSError) as error:
            messagebox.showerror("Check inputs", str(error), parent=self.root)
            return
        self.status.set("Running…")
        self.append("", clear=True)
        self.results.delete(0, "end")
        self.result_paths.clear()
        self.run_button.configure(state="disabled")
        self.copy_button.configure(state="disabled")
        self.busy = True
        threading.Thread(target=self._worker, args=(mode, backend, args, directory, outputs, workdir),
                         daemon=True).start()

    def _worker(self, mode, backend, args, directory, outputs, workdir):
        created = False
        try:
            command = backend.command(args)
            if os.name == "nt":
                def quote(value):
                    return "'" + str(value).replace("'", "''") + "'"
                printable = f"Set-Location -LiteralPath {quote(workdir)}\n"
                if mode != "log-to-rinex":
                    printable += f"[IO.Directory]::CreateDirectory({quote(directory)}) | Out-Null\n"
                printable += "& " + " ".join(map(quote, command))
            else:
                printable = "cd " + shlex.quote(str(workdir))
                if mode != "log-to-rinex":
                    printable += " && mkdir -p " + shlex.quote(str(directory))
                printable += " && " + shlex.join(command)
            self.events.put(("command", printable))
            if mode != "log-to-rinex":
                directory.mkdir()
                created = True
            with backend.start(command, workdir) as process:
                for line in process.stdout:
                    self.events.put(("log", line))
                status = process.wait()
            if status:
                self.events.put(("failed", f"IonoRes-Spp exited with code {status}. See the run log."))
            else:
                self.events.put(("done", [directory / name for name in outputs if (directory / name).exists()]))
                return
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            self.events.put(("failed", str(error)))
        if created:
            try:
                directory.rmdir()
            except OSError:
                pass  # Preserve diagnostics from a partial run.

    def drain(self):
        lines = []
        for _ in range(250):
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "log":
                lines.append(value)
            elif kind == "command":
                self.latest_command = value
                self.copy_button.configure(state="normal")
                lines.append(value + "\n\n")
            else:
                self.busy = False
                self.run_button.configure(state="normal")
                if kind == "done":
                    self.result_paths = value
                    for path in value:
                        self.results.insert("end", path.name)
                    self.status.set(f"Finished · {len(value)} outputs")
                else:
                    lines.append(value + "\n")
                    self.status.set("Run failed. See the log.")
        if lines:
            self.append("".join(lines))
        self.root.after(70, self.drain)

    def copy_command(self):
        self.root.clipboard_clear()
        self.root.clipboard_append(self.latest_command)

    def open_result(self, _event=None):
        selected = self.results.curselection()
        if not selected:
            return
        path = self.result_paths[selected[0]]
        try:
            if os.name == "nt":
                os.startfile(path)
            elif not webbrowser.open(path.as_uri()):
                self.status.set(f"Output saved to {path}")
        except OSError as error:
            messagebox.showerror("Open output", str(error), parent=self.root)

    def close(self):
        if self.busy:
            messagebox.showinfo("IonoRes-Spp running", "Wait for the current run to finish before closing.", parent=self.root)
        else:
            self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cli", type=Path,
                        default=ROOT / "build/ionores-spp-toolbox/ionores-spp")
    parser.add_argument("--wsl", metavar="DISTRO",
                        help="Run a Linux build via this WSL distribution from Windows")
    args = parser.parse_args()
    if args.wsl and os.name != "nt":
        parser.error("--wsl is for the Windows launcher.")
    root = tk.Tk()
    ToolboxWindow(root, args.cli, args.wsl or ("Ubuntu" if os.name == "nt" and args.cli.suffix != ".exe" else None))
    root.mainloop()


if __name__ == "__main__":
    main()
