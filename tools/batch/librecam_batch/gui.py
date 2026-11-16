"""A small wizard for making run files: find plates, choose settings, write the file, run it.

Three steps in one window: (1) a folder crawler lists the plates under a folder and lets you tick the
ones to track and set their frame ranges, (2) the tracking, solve and output settings, (3) the run file
as it will be written, with Save and Run. Everything it does is also available on the command line
(``python -m librecam_batch --help``); this window only fills in the same functions.
"""

from __future__ import annotations

import os
import queue
import re
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk
from typing import Optional

from . import jobfile, runner
from .crawl import Sequence, find_sequences, unique_names

_RANGE = re.compile(r"^\s*(-?\d+)\s*[-:–]\s*(-?\d+)\s*$")

#: Common sensor (film back) widths in millimetres, to pick from.
SENSOR_PRESETS = ("36.0 (full frame)", "35.9 (full frame, wide)", "27.99 (large format sensor)", "24.89 (super 35)",
                  "23.6 (APS-C)", "22.3 (APS-C, small)", "17.3 (micro four thirds)", "12.52 (16 mm film)",
                  "8.8 (1 inch sensor)")


def _number(text: str) -> Optional[float]:
    """A number typed into a field, or None when it is blank; ValueError when it is not a number."""
    text = text.strip().split(" ")[0].replace(",", ".")
    return float(text) if text else None


class CameraDialog(tk.Toplevel):
    """Known camera information for some plates: the lens in millimetres with the sensor width, or
    the focal length in pixels. Blank fields mean unknown (the solve estimates it)."""

    def __init__(self, parent, title: str, current: dict) -> None:
        super().__init__(parent)
        self.title(title)
        self.transient(parent)
        self.resizable(False, False)
        self.result: Optional[dict] = None
        self.focal_mm = tk.StringVar(value=str(current.get("focal_mm", "")))
        self.sensor = tk.StringVar(value=str(current.get("sensor_width_mm", "")))
        self.focal_px = tk.StringVar(value=str(current.get("focal_px", "")))
        body = ttk.Frame(self, padding=12)
        body.pack()
        ttk.Label(body, text="What is known about the camera for these plates. Leave a field blank when it is "
                             "not known.", wraplength=380).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 8))
        ttk.Label(body, text="Focal length (mm)").grid(row=1, column=0, sticky="w", pady=2)
        ttk.Entry(body, textvariable=self.focal_mm, width=12).grid(row=1, column=1, sticky="w")
        ttk.Label(body, text="Sensor width (mm)").grid(row=2, column=0, sticky="w", pady=2)
        ttk.Combobox(body, textvariable=self.sensor, values=SENSOR_PRESETS, width=26).grid(row=2, column=1, sticky="w")
        ttk.Label(body, text="or focal length (pixels)").grid(row=3, column=0, sticky="w", pady=(8, 2))
        ttk.Entry(body, textvariable=self.focal_px, width=12).grid(row=3, column=1, sticky="w", pady=(8, 2))
        ttk.Label(body, text="A known camera is held in the solve; it is not re-estimated.", foreground="gray").grid(
            row=4, column=0, columnspan=2, sticky="w", pady=(6, 0))
        buttons = ttk.Frame(body)
        buttons.grid(row=5, column=0, columnspan=2, sticky="e", pady=(10, 0))
        ttk.Button(buttons, text="OK", command=self._ok).pack(side="left", padx=4)
        ttk.Button(buttons, text="Cancel", command=self.destroy).pack(side="left")
        self.bind("<Return>", lambda _e: self._ok())
        self.bind("<Escape>", lambda _e: self.destroy())
        self.grab_set()

    def _ok(self) -> None:
        try:
            mm, sensor, px = _number(self.focal_mm.get()), _number(self.sensor.get()), _number(self.focal_px.get())
        except ValueError:
            messagebox.showerror("Camera", "A field is not a number.", parent=self)
            return
        if mm is not None and (sensor is None or sensor <= 0):
            messagebox.showerror("Camera", "A focal length in millimetres needs the sensor width.", parent=self)
            return
        if mm is not None and px is not None:
            messagebox.showerror("Camera", "Give the focal length once: in millimetres or in pixels.", parent=self)
            return
        out: dict = {}
        if mm is not None:
            out["focal_mm"], out["sensor_width_mm"] = mm, sensor
        elif px is not None:
            out["focal_px"] = px
        self.result = out
        self.destroy()


class Wizard(tk.Tk):
    PAGES = ("1  Find plates", "2  Settings", "3  Review and run")

    def __init__(self) -> None:
        super().__init__()
        self.title("LibreCam batch wizard")
        self.geometry("1020x680")
        self.minsize(820, 560)
        self.sequences: list = []
        self.rows: dict = {}  # tree item id -> {"seq", "use", "name", "first", "last"}
        self.events: queue.Queue = queue.Queue()
        self.stop = threading.Event()
        self.busy = False
        self.page = 0
        self._build()
        self._poll_id = self.after(80, self._poll)

    def destroy(self) -> None:
        if getattr(self, "_poll_id", None) is not None:
            self.after_cancel(self._poll_id)
            self._poll_id = None
        super().destroy()

    # ------------------------------------------------------------------ layout
    def _build(self) -> None:
        style = ttk.Style(self)
        if "vista" in style.theme_names():
            style.theme_use("vista")
        header = ttk.Frame(self, padding=(12, 10))
        header.pack(fill="x")
        self.step_labels = []
        for text in self.PAGES:
            label = ttk.Label(header, text=text, padding=(0, 0, 24, 0))
            label.pack(side="left")
            self.step_labels.append(label)
        ttk.Separator(self).pack(fill="x")

        self.container = ttk.Frame(self, padding=12)
        self.container.pack(fill="both", expand=True)
        self.container.rowconfigure(0, weight=1)
        self.container.columnconfigure(0, weight=1)
        self.frames = [self._page_find(), self._page_settings(), self._page_run()]
        for f in self.frames:
            f.grid(row=0, column=0, sticky="nsew")

        ttk.Separator(self).pack(fill="x")
        nav = ttk.Frame(self, padding=(12, 8))
        nav.pack(fill="x")
        self.back = ttk.Button(nav, text="< Back", command=lambda: self._go(self.page - 1))
        self.next = ttk.Button(nav, text="Next >", command=lambda: self._go(self.page + 1))
        self.status = ttk.Label(nav, text="")
        self.back.pack(side="left")
        self.status.pack(side="left", padx=16)
        self.next.pack(side="right")
        self._go(0)

    def _page_find(self) -> ttk.Frame:
        f = ttk.Frame(self.container)
        f.rowconfigure(2, weight=1)
        f.columnconfigure(0, weight=1)
        ttk.Label(f, text="Pick the folder that holds your plates. Every image sequence found below it is listed; "
                          "tick the ones to track.", wraplength=900).grid(row=0, column=0, sticky="w")
        bar = ttk.Frame(f)
        bar.grid(row=1, column=0, sticky="ew", pady=8)
        bar.columnconfigure(1, weight=1)
        ttk.Label(bar, text="Folder").grid(row=0, column=0, padx=(0, 6))
        self.root_var = tk.StringVar()
        ttk.Entry(bar, textvariable=self.root_var).grid(row=0, column=1, sticky="ew")
        ttk.Button(bar, text="Browse...", command=self._browse_root).grid(row=0, column=2, padx=6)
        self.depth_var = tk.IntVar(value=6)
        self.min_var = tk.IntVar(value=5)
        ttk.Label(bar, text="Depth").grid(row=0, column=3)
        ttk.Spinbox(bar, from_=0, to=30, width=4, textvariable=self.depth_var).grid(row=0, column=4, padx=(4, 10))
        ttk.Label(bar, text="Min frames").grid(row=0, column=5)
        ttk.Spinbox(bar, from_=2, to=1000, width=5, textvariable=self.min_var).grid(row=0, column=6, padx=(4, 10))
        self.scan_button = ttk.Button(bar, text="Scan", command=self._scan)
        self.scan_button.grid(row=0, column=7)

        columns = ("use", "name", "frames", "range", "camera", "folder")
        self.tree = ttk.Treeview(f, columns=columns, show="headings", selectmode="extended")
        for key, text, width in (("use", "Track", 52), ("name", "Name", 150), ("frames", "Frames", 100),
                                 ("range", "Range to use", 110), ("camera", "Known camera", 130), ("folder", "Folder", 400)):
            self.tree.heading(key, text=text)
            self.tree.column(key, width=width, anchor="w" if key != "use" else "center", stretch=key == "folder")
        scroll = ttk.Scrollbar(f, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        self.tree.grid(row=2, column=0, sticky="nsew")
        scroll.grid(row=2, column=1, sticky="ns")
        self.tree.bind("<Button-1>", self._click)
        self.tree.bind("<Double-1>", self._double_click)
        buttons = ttk.Frame(f)
        buttons.grid(row=3, column=0, sticky="w", pady=(8, 0))
        for text, command in (("Tick all", lambda: self._set_all(True)), ("Tick none", lambda: self._set_all(False)),
                              ("Tick selected", lambda: self._set_selected(True)),
                              ("Untick selected", lambda: self._set_selected(False)),
                              ("Rename...", self._rename), ("Range...", self._edit_range),
                              ("Camera...", self._edit_camera)):
            ttk.Button(buttons, text=text, command=command).pack(side="left", padx=(0, 6))
        ttk.Label(f, text="Click the box in the first column to mark a plate for tracking. Double-click a range or a camera "
                          "to change it (several plates at once: select them and use the buttons). The range starts as the "
                          "longest unbroken run, which leaves a stray slate frame out.", foreground="gray",
                  wraplength=900).grid(row=4, column=0, sticky="w", pady=(6, 0))
        return f

    def _page_settings(self) -> ttk.Frame:
        f = ttk.Frame(self.container)
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        self.v = {
            "points": tk.IntVar(value=100),
            "reacquire": tk.BooleanVar(value=True), "backpass": tk.BooleanVar(value=True),
            "vet": tk.BooleanVar(value=True), "vet_px": tk.StringVar(value="auto"),
            "moving": tk.BooleanVar(value=True),
            "solve": tk.BooleanVar(value=True), "lens": tk.BooleanVar(value=True),
            "focal": tk.StringVar(value=""), "focal_mm": tk.StringVar(value=""), "sensor": tk.StringVar(value=""),
            "loss": tk.StringVar(value="cauchy"),
            "iterations": tk.StringVar(value=""),
            "matte": tk.StringVar(value=""),
            "out_dir": tk.StringVar(value=".autotracking"), "out_name": tk.StringVar(value="{name}.librecam.json"),
            "overwrite": tk.BooleanVar(value=False), "format": tk.StringVar(value="json"),
        }
        track = ttk.LabelFrame(f, text="Tracking", padding=10)
        track.grid(row=0, column=0, rowspan=2, sticky="nsew", padx=(0, 8))
        self._row(track, 0, "Points to keep alive", ttk.Spinbox(track, from_=5, to=3000, width=8, textvariable=self.v["points"]))
        ttk.Checkbutton(track, text="Pick features up again after something crosses them",
                        variable=self.v["reacquire"]).grid(row=1, column=0, columnspan=2, sticky="w", pady=2)
        ttk.Checkbutton(track, text="Follow features that begin late back to the start",
                        variable=self.v["backpass"]).grid(row=2, column=0, columnspan=2, sticky="w", pady=2)
        ttk.Checkbutton(track, text="Check each feature against itself, forward and back; switch off the ones that disagree",
                        variable=self.v["vet"]).grid(row=3, column=0, columnspan=2, sticky="w", pady=2)
        self._row(track, 4, "   disagreement allowed (px, or auto)", ttk.Entry(track, textvariable=self.v["vet_px"], width=10))
        ttk.Checkbutton(track, text="Switch off tracks that move by themselves before solving",
                        variable=self.v["moving"]).grid(row=5, column=0, columnspan=2, sticky="w", pady=2)
        matte = ttk.Frame(track)
        ttk.Entry(matte, textvariable=self.v["matte"], width=26).pack(side="left", fill="x", expand=True)
        ttk.Button(matte, text="...", width=3, command=self._browse_matte).pack(side="left", padx=(4, 0))
        self._row(track, 6, "Occluding matte (optional)", matte)

        solve = ttk.LabelFrame(f, text="Solve", padding=10)
        solve.grid(row=0, column=1, sticky="nsew")
        ttk.Checkbutton(solve, text="Solve the camera after tracking", variable=self.v["solve"]).grid(
            row=0, column=0, columnspan=2, sticky="w", pady=2)
        ttk.Checkbutton(solve, text="Estimate lens distortion", variable=self.v["lens"]).grid(
            row=1, column=0, columnspan=2, sticky="w", pady=2)
        self._row(solve, 3, "Loss", ttk.Combobox(solve, textvariable=self.v["loss"], values=("cauchy", "huber", "tukey", "none"),
                                                 width=10, state="readonly"))
        self._row(solve, 4, "Iterations (blank: default)", ttk.Entry(solve, textvariable=self.v["iterations"], width=10))

        camera = ttk.LabelFrame(f, text="Known camera (plates without their own)", padding=10)
        camera.grid(row=1, column=1, sticky="nsew", pady=(8, 0))
        self._row(camera, 0, "Focal length (mm)", ttk.Entry(camera, textvariable=self.v["focal_mm"], width=10))
        self._row(camera, 1, "Sensor width (mm)", ttk.Combobox(camera, textvariable=self.v["sensor"], values=SENSOR_PRESETS, width=24))
        self._row(camera, 2, "or focal length (pixels)", ttk.Entry(camera, textvariable=self.v["focal"], width=10))
        ttk.Label(camera, text="Blank means unknown: the solve estimates it. Known is held. Each plate can have its "
                               "own on page 1.", foreground="gray", wraplength=330).grid(row=3, column=0, columnspan=2,
                                                                                         sticky="w", pady=(4, 0))

        out = ttk.LabelFrame(f, text="Where the projects are saved", padding=10)
        out.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(10, 0))
        out.columnconfigure(1, weight=1)
        self._row(out, 0, "Folder", ttk.Entry(out, textvariable=self.v["out_dir"]))
        self._row(out, 1, "File name", ttk.Entry(out, textvariable=self.v["out_name"]))
        ttk.Label(out, text="A relative folder is taken from each plate's own folder, so the default puts "
                            "<plate folder>/.autotracking/<name>.librecam.json beside it. {name} and {dir} can be used.",
                  foreground="gray", wraplength=900).grid(row=2, column=0, columnspan=2, sticky="w", pady=(4, 0))
        ttk.Checkbutton(out, text="Run again even when the project already exists", variable=self.v["overwrite"]).grid(
            row=3, column=0, columnspan=2, sticky="w", pady=(6, 0))
        fmt = ttk.Frame(out)
        fmt.grid(row=4, column=0, columnspan=2, sticky="w", pady=(6, 0))
        ttk.Label(fmt, text="Run file format").pack(side="left", padx=(0, 8))
        ttk.Radiobutton(fmt, text="JSON", value="json", variable=self.v["format"]).pack(side="left")
        ttk.Radiobutton(fmt, text="XML", value="xml", variable=self.v["format"]).pack(side="left", padx=(8, 0))
        return f

    @staticmethod
    def _row(parent, row, label, widget) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=2, padx=(0, 8))
        widget.grid(row=row, column=1, sticky="ew", pady=2)

    def _page_run(self) -> ttk.Frame:
        f = ttk.Frame(self.container)
        f.rowconfigure(1, weight=1)
        f.rowconfigure(4, weight=1)
        f.columnconfigure(0, weight=1)
        ttk.Label(f, text="The run file as it will be written:").grid(row=0, column=0, sticky="w")
        self.preview = tk.Text(f, height=12, wrap="none", font=("Consolas", 9), state="disabled")
        self.preview.grid(row=1, column=0, sticky="nsew")
        bar = ttk.Frame(f)
        bar.grid(row=2, column=0, sticky="ew", pady=8)
        bar.columnconfigure(1, weight=1)
        ttk.Label(bar, text="librecam program").grid(row=0, column=0, padx=(0, 6))
        self.exe_var = tk.StringVar(value=runner.find_librecam() or "")
        ttk.Entry(bar, textvariable=self.exe_var).grid(row=0, column=1, sticky="ew")
        ttk.Button(bar, text="Browse...", command=self._browse_exe).grid(row=0, column=2, padx=6)
        actions = ttk.Frame(f)
        actions.grid(row=3, column=0, sticky="w")
        ttk.Button(actions, text="Save run file...", command=self._save).pack(side="left", padx=(0, 6))
        self.run_button = ttk.Button(actions, text="Save and run now", command=self._save_and_run)
        self.run_button.pack(side="left", padx=(0, 6))
        self.stop_button = ttk.Button(actions, text="Stop", command=self.stop.set, state="disabled")
        self.stop_button.pack(side="left")
        self.log = tk.Text(f, height=10, wrap="none", font=("Consolas", 9), state="disabled")
        self.log.grid(row=4, column=0, sticky="nsew", pady=(8, 0))
        return f

    # ------------------------------------------------------------------ navigation
    def _go(self, page: int) -> None:
        if page == 1 and not any(r["use"] for r in self.rows.values()):
            messagebox.showinfo("Nothing ticked", "Scan a folder and tick at least one plate first.")
            return
        self.page = max(0, min(2, page))
        self.frames[self.page].tkraise()
        for i, label in enumerate(self.step_labels):
            label.configure(font=("Segoe UI", 10, "bold") if i == self.page else ("Segoe UI", 10))
        self.back.configure(state="normal" if self.page > 0 else "disabled")
        self.next.configure(state="normal" if self.page < 2 else "disabled")
        if self.page == 2:
            self._refresh_preview()

    # ------------------------------------------------------------------ page 1
    def _browse_root(self) -> None:
        folder = filedialog.askdirectory(title="Folder to search for plates", initialdir=self.root_var.get() or None)
        if folder:
            self.root_var.set(folder)

    def _scan(self) -> None:
        root = self.root_var.get().strip()
        if not os.path.isdir(root):
            messagebox.showerror("Scan", "Choose a folder that exists.")
            return
        if self.busy:
            self.stop.set()
            return
        self.busy = True
        self.stop.clear()
        self.scan_button.configure(text="Stop")
        depth, minimum = self.depth_var.get(), self.min_var.get()

        def work() -> None:
            found = find_sequences(root, min_frames=minimum, max_depth=depth,
                                   on_folder=lambda p: self.events.put(("scanning", p)), should_stop=self.stop.is_set)
            self.events.put(("scanned", found))

        threading.Thread(target=work, daemon=True).start()

    def _fill(self, sequences: list) -> None:
        self.sequences = sequences
        self.tree.delete(*self.tree.get_children())
        self.rows.clear()
        for seq, name in zip(sequences, unique_names(sequences)):
            first, last = seq.longest_run()
            iid = self.tree.insert("", "end")
            self.rows[iid] = {"seq": seq, "use": True, "name": name, "first": first, "last": last, "camera": {}}
            self._refresh_row(iid)
        self.status.configure(text="{} plate(s) found".format(len(sequences)))

    def _refresh_row(self, iid: str) -> None:
        r = self.rows[iid]
        seq: Sequence = r["seq"]
        note = "{} ({} missing)".format(seq.count, seq.missing) if seq.missing else str(seq.count)
        folder = os.path.dirname(seq.pattern)
        cam = r["camera"]
        if "focal_mm" in cam:
            camera = "{:g} mm / {:g} mm".format(cam["focal_mm"], cam["sensor_width_mm"])
        elif "focal_px" in cam:
            camera = "{:g} px".format(cam["focal_px"])
        else:
            camera = "-"
        self.tree.item(iid, values=("[x]" if r["use"] else "[ ]", r["name"], note,
                                    "{}-{}".format(r["first"], r["last"]), camera, folder))

    def _click(self, event) -> None:
        if self.tree.identify_region(event.x, event.y) == "cell" and self.tree.identify_column(event.x) == "#1":
            iid = self.tree.identify_row(event.y)
            if iid:
                self.rows[iid]["use"] = not self.rows[iid]["use"]
                self._refresh_row(iid)
                return "break"

    def _double_click(self, event) -> None:
        if self.tree.identify_region(event.x, event.y) == "cell":
            column = self.tree.identify_column(event.x)
            iid = self.tree.identify_row(event.y)
            if iid and column == "#4":
                self._edit_range(iid)
            elif iid and column == "#5":
                self._edit_camera(iid)
            elif iid and column == "#2":
                self._rename(iid)

    def _selected(self) -> list:
        return list(self.tree.selection())

    def _set_all(self, on: bool) -> None:
        for iid in self.rows:
            self.rows[iid]["use"] = on
            self._refresh_row(iid)

    def _set_selected(self, on: bool) -> None:
        for iid in self._selected():
            self.rows[iid]["use"] = on
            self._refresh_row(iid)

    def _rename(self, iid: Optional[str] = None) -> None:
        iid = iid or (self._selected() or [None])[0]
        if iid is None:
            return
        name = simpledialog.askstring("Name", "Name for this plate (it names the project file):",
                                      initialvalue=self.rows[iid]["name"], parent=self)
        if name and name.strip():
            self.rows[iid]["name"] = re.sub(r"[^A-Za-z0-9._-]", "_", name.strip())
            self._refresh_row(iid)

    def _edit_range(self, iid: Optional[str] = None) -> None:
        iid = iid or (self._selected() or [None])[0]
        if iid is None:
            return
        r = self.rows[iid]
        seq: Sequence = r["seq"]
        text = simpledialog.askstring(
            "Frame range", "First-last frame to use (the files run {}-{}):".format(seq.first, seq.last),
            initialvalue="{}-{}".format(r["first"], r["last"]), parent=self)
        if not text:
            return
        m = _RANGE.match(text)
        if not m or int(m.group(1)) > int(m.group(2)):
            messagebox.showerror("Frame range", "Type it as first-last, for example 1001-1100.")
            return
        r["first"], r["last"] = int(m.group(1)), int(m.group(2))
        self._refresh_row(iid)

    def _edit_camera(self, iid: Optional[str] = None) -> None:
        """Known camera information for the double-clicked plate, or for every selected plate."""
        targets = [iid] if isinstance(iid, str) else self._selected()
        if not targets:
            messagebox.showinfo("Camera", "Select one or more plates first.")
            return
        dialog = CameraDialog(self, "Known camera ({} plate(s))".format(len(targets)), self.rows[targets[0]]["camera"])
        self.wait_window(dialog)
        if dialog.result is None:
            return
        for t in targets:
            self.rows[t]["camera"] = dict(dialog.result)
            self._refresh_row(t)

    # ------------------------------------------------------------------ page 2 and 3
    def _browse_matte(self) -> None:
        path = filedialog.askopenfilename(title="Any frame of the occluding matte sequence")
        if path:
            self.v["matte"].set(path)

    def _browse_exe(self) -> None:
        path = filedialog.askopenfilename(title="The librecam program")
        if path:
            self.exe_var.set(path)

    def _defaults(self) -> dict:
        v = self.v
        tracking: dict = {"target_points": int(v["points"].get())}
        flags = (v["reacquire"].get(), v["backpass"].get(), v["vet"].get(), v["moving"].get())
        if all(flags):
            tracking["robust"] = True
            if v["vet_px"].get().strip() not in ("", "auto"):
                tracking["vet_px"] = float(v["vet_px"].get())
        else:  # only the ticked ones
            tracking["robust"] = False
            tracking["reacquire"] = bool(flags[0])
            tracking["back_pass"] = bool(flags[1])
            tracking["moving"] = bool(flags[3])
            if flags[2]:
                text = v["vet_px"].get().strip()
                tracking["vet_px"] = "auto" if text in ("", "auto") else float(text)
        solve: dict = {"enabled": bool(v["solve"].get()), "loss": v["loss"].get()}
        if v["iterations"].get().strip():
            solve["max_iterations"] = int(v["iterations"].get())
        d: dict = {"output_dir": v["out_dir"].get().strip() or ".autotracking", "fit_lens": bool(v["lens"].get()),
                   "tracking": tracking, "solve": solve}
        if v["out_name"].get().strip() and v["out_name"].get().strip() != "{name}.librecam.json":
            d["output_name"] = v["out_name"].get().strip()
        if v["matte"].get().strip():
            d["matte"] = v["matte"].get().strip()
        if v["overwrite"].get():
            d["overwrite"] = True
        return d

    def _default_camera(self) -> dict:
        """The camera typed on page 2, for plates that have none of their own."""
        mm, sensor, px = (_number(self.v["focal_mm"].get()), _number(self.v["sensor"].get()),
                          _number(self.v["focal"].get()))
        if mm is not None and sensor:
            return {"focal_mm": mm, "sensor_width_mm": sensor}
        if px is not None:
            return {"focal_px": px}
        return {}

    def _document(self) -> dict:
        # Each job carries its own camera (its own, or the default), so a default and a plate's own
        # never both give a focal length.
        default_camera = self._default_camera()
        jobs = [jobfile.job_for(r["seq"], name=r["name"], first=r["first"], last=r["last"],
                                **(r["camera"] or default_camera))
                for r in self.rows.values() if r["use"]]
        return jobfile.build_document(jobs, self._defaults())

    def _refresh_preview(self) -> None:
        try:
            text = jobfile.to_text(self._document(), self.v["format"].get())
        except ValueError as e:
            text = "A setting is not a number: {}\n".format(e)
        self.preview.configure(state="normal")
        self.preview.delete("1.0", "end")
        self.preview.insert("1.0", text)
        self.preview.configure(state="disabled")

    def _save(self) -> Optional[str]:
        fmt = self.v["format"].get()
        path = filedialog.asksaveasfilename(
            title="Save the run file", defaultextension=".xml" if fmt == "xml" else ".json",
            filetypes=[("Run file", "*.json *.xml"), ("All files", "*.*")], initialfile="librecam_run." + fmt,
            initialdir=self.root_var.get() or None)
        if not path:
            return None
        try:
            jobfile.write(path, self._document(), "xml" if path.lower().endswith(".xml") else "json")
        except (OSError, ValueError) as e:
            messagebox.showerror("Save", str(e))
            return None
        self.status.configure(text="saved " + path)
        return path

    def _log(self, line: str) -> None:
        self.log.configure(state="normal")
        self.log.insert("end", line + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _save_and_run(self) -> None:
        exe = self.exe_var.get().strip()
        if not exe or not os.path.isfile(exe):
            messagebox.showerror("Run", "Set the librecam program first (the Browse button).")
            return
        path = self._save()
        if not path or self.busy:
            return
        self.busy = True
        self.stop.clear()
        self.run_button.configure(state="disabled")
        self.stop_button.configure(state="normal")
        self._log("--- running {}".format(path))

        def work() -> None:
            code = runner.run_batch(exe, path, on_line=lambda s: self.events.put(("log", s)), should_stop=self.stop.is_set)
            self.events.put(("finished", code))

        threading.Thread(target=work, daemon=True).start()

    # ------------------------------------------------------------------ events from the threads
    def _poll(self) -> None:
        try:
            while True:
                kind, payload = self.events.get_nowait()
                if kind == "scanning":
                    self.status.configure(text="looking in " + payload)
                elif kind == "scanned":
                    self.busy = False
                    self.scan_button.configure(text="Scan")
                    self._fill(payload)
                elif kind == "log":
                    self._log(payload)
                elif kind == "finished":
                    self.busy = False
                    self.run_button.configure(state="normal")
                    self.stop_button.configure(state="disabled")
                    self._log("--- finished (exit code {})".format(payload))
        except queue.Empty:
            pass
        self._poll_id = self.after(80, self._poll)


def main() -> None:
    Wizard().mainloop()


if __name__ == "__main__":
    main()
