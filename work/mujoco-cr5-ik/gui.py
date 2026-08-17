"""Tkinter desktop front end for the MuJoCo dataset generator."""

from __future__ import annotations

import argparse
import json
import os
import queue
import re
import subprocess
import sys
import threading
from pathlib import Path
from typing import Callable, Iterable

import mujoco
import tkinter as tk
from PIL import Image, ImageTk
from tkinter import filedialog, messagebox, ttk

from dataset_capture import CAMERA_PRESETS
from grasp_demo import CR5GraspDemo


ROOT = Path(__file__).resolve().parent
REPOSITORY_ROOT = ROOT.parents[1]
PYTHON = Path(sys.executable).resolve()
PREVIEW_WIDTH = 720
PREVIEW_HEIGHT = 405
PREVIEW_STEPS = 16


def stable_key(value: str) -> str:
    key = re.sub(r"[^a-z0-9_-]+", "-", value.strip().lower()).strip("-_")
    return key or "imported-item"


def discover_objects(root: Path = ROOT) -> tuple[str, ...]:
    keys = {"tennis", "coke", "rubik"}
    catalog = root / "user_objects"
    if catalog.is_dir():
        keys.update(
            directory.name
            for directory in catalog.iterdir()
            if directory.is_dir() and (directory / "metadata.json").is_file()
        )
    preferred = [key for key in ("tennis", "coke", "rubik") if key in keys]
    return tuple(preferred + sorted(keys - set(preferred)))


def discover_robots(root: Path = ROOT) -> tuple[str, ...]:
    catalog = root / "robots"
    if not catalog.is_dir():
        return ()
    return tuple(
        sorted(
            directory.name
            for directory in catalog.iterdir()
            if directory.is_dir() and (directory / "robot_config.json").is_file()
        )
    )


def build_collect_command(
    *,
    object_key: str,
    output: Path,
    episodes: int,
    seed: int,
    randomize: bool,
    grasp_mode: str,
    fps: float,
    width: int,
    height: int,
    modalities: Iterable[str],
    cameras: Iterable[str],
    domain_randomization: bool = False,
    asset_root: Path | None = None,
    camera_config: Path | None = None,
) -> list[str]:
    command = [
        str(PYTHON),
        str(ROOT / "collect_dataset.py"),
        "--object",
        object_key,
        "--output",
        str(output),
        "--episodes",
        str(episodes),
        "--seed",
        str(seed),
        "--grasp-mode",
        grasp_mode,
        "--fps",
        str(fps),
        "--width",
        str(width),
        "--height",
        str(height),
        "--modalities",
        ",".join(modalities),
    ]
    if randomize:
        command.append("--randomize")
    if domain_randomization:
        command.append("--domain-randomization")
    if asset_root is not None:
        command.extend(("--asset-root", str(asset_root)))
    for camera in cameras:
        command.extend(("--camera", camera))
    if camera_config is not None:
        command.extend(("--camera-config", str(camera_config)))
    return command


def write_camera_config(
    output: Path,
    *,
    name: str,
    lookat: tuple[float, float, float],
    distance: float,
    azimuth: float,
    elevation: float,
    fovy: float,
) -> Path:
    output.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "cameras": [
            {
                "name": name,
                "lookat_m": list(lookat),
                "distance_m": distance,
                "azimuth_deg": azimuth,
                "elevation_deg": elevation,
                "vertical_fov_deg": fovy,
            }
        ]
    }
    output.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return output


class DatasetGeneratorApp:
    def __init__(self, window: tk.Tk):
        self.window = window
        self.window.title("MultiModal Dataset Generator")
        self.window.geometry("1380x860")
        self.window.minsize(1160, 720)
        self.window.configure(bg="#e8edf1")

        self.task_queue: queue.Queue[tuple] = queue.Queue()
        self.current_process: subprocess.Popen[str] | None = None
        self.task_callback: Callable[[bool], None] | None = None
        self.preview_demo: CR5GraspDemo | None = None
        self.preview_renderer: mujoco.Renderer | None = None
        self.preview_camera: mujoco.MjvCamera | None = None
        self.preview_after_id: str | None = None
        self.preview_photo: ImageTk.PhotoImage | None = None
        self.preview_running = False

        self._configure_style()
        self._create_variables()
        self._build_ui()
        self.refresh_catalogs()
        self._poll_task_queue()
        self.window.protocol("WM_DELETE_WINDOW", self.close)

    def _configure_style(self) -> None:
        style = ttk.Style(self.window)
        style.theme_use("clam")
        style.configure("TFrame", background="#eef2f5")
        style.configure("Header.TFrame", background="#17212b")
        style.configure("TLabel", background="#eef2f5", foreground="#26313a", font=("Segoe UI", 10))
        style.configure("Muted.TLabel", foreground="#62717d", font=("Segoe UI", 9))
        style.configure("Header.TLabel", background="#17212b", foreground="#f5f7f9", font=("Segoe UI Semibold", 18))
        style.configure("Subheader.TLabel", background="#17212b", foreground="#aebbc5", font=("Segoe UI", 9))
        style.configure("Section.TLabel", font=("Segoe UI Semibold", 11), foreground="#17212b")
        style.configure("TButton", font=("Segoe UI", 9), padding=(10, 6))
        style.configure("Primary.TButton", background="#1769aa", foreground="white")
        style.map("Primary.TButton", background=[("active", "#0f5b97"), ("disabled", "#91a8b8")])
        style.configure("Danger.TButton", foreground="#9f2d2d")
        style.configure("TNotebook", background="#eef2f5", borderwidth=0)
        style.configure("TNotebook.Tab", font=("Segoe UI", 9), padding=(12, 7))
        style.configure("TCheckbutton", background="#eef2f5", font=("Segoe UI", 9))
        style.configure("TRadiobutton", background="#eef2f5", font=("Segoe UI", 9))
        style.configure("Status.TLabel", background="#dce5eb", foreground="#26313a", padding=(8, 5))

    def _create_variables(self) -> None:
        self.urdf_path = tk.StringVar()
        self.robot_key = tk.StringVar()
        self.base_link = tk.StringVar()
        self.tip_link = tk.StringVar()
        self.ik_constraint = tk.StringVar(value="auto")
        self.robot_choice = tk.StringVar()

        self.step_path = tk.StringVar()
        self.object_key = tk.StringVar()
        self.object_mass = tk.StringVar(value="0.10")
        self.object_choice = tk.StringVar(value="tennis")
        self.grasp_mode = tk.StringVar(value="physics")

        self.camera_enabled = {name: tk.BooleanVar(value=name == "front") for name in CAMERA_PRESETS}
        self.custom_camera = tk.BooleanVar(value=False)
        self.camera_name = tk.StringVar(value="custom")
        self.lookat_x = tk.StringVar(value="0.40")
        self.lookat_y = tk.StringVar(value="0.04")
        self.lookat_z = tk.StringVar(value="0.36")
        self.camera_distance = tk.StringVar(value="1.05")
        self.camera_azimuth = tk.StringVar(value="155")
        self.camera_elevation = tk.StringVar(value="-22")
        self.camera_fovy = tk.StringVar(value="45")

        self.episodes = tk.StringVar(value="1")
        self.seed = tk.StringVar(value="42")
        self.randomize = tk.BooleanVar(value=True)
        self.visual_randomization = tk.BooleanVar(value=False)
        self.fps = tk.StringVar(value="10")
        self.capture_width = tk.StringVar(value="640")
        self.capture_height = tk.StringVar(value="480")
        self.modalities = {
            name: tk.BooleanVar(value=True)
            for name in ("rgb", "depth", "seg", "state")
        }
        self.output_path = tk.StringVar(value=str(ROOT / "dataset-output" / "gui-dataset"))

        self.task_status = tk.StringVar(value="Ready")
        self.preview_status = tk.StringVar(value="Select an object and start preview")
        self.preview_phase = tk.StringVar(value="phase: idle")
        self.preview_error = tk.StringVar(value="IK error: --")
        self.preview_contact = tk.StringVar(value="contact: --")
        self.preview_force = tk.StringVar(value="force: --")

    def _build_ui(self) -> None:
        header = ttk.Frame(self.window, style="Header.TFrame")
        header.pack(fill="x")
        ttk.Label(header, text="MultiModal Dataset Generator", style="Header.TLabel").pack(anchor="w", padx=20, pady=(13, 0))
        ttk.Label(
            header,
            text="URDF and STEP import, MuJoCo grasp preview, camera setup, and synchronized capture",
            style="Subheader.TLabel",
        ).pack(anchor="w", padx=20, pady=(1, 13))

        main = ttk.Panedwindow(self.window, orient="horizontal")
        main.pack(fill="both", expand=True, padx=12, pady=12)
        left = ttk.Frame(main, width=430)
        right = ttk.Frame(main)
        main.add(left, weight=0)
        main.add(right, weight=1)

        notebook = ttk.Notebook(left)
        notebook.pack(fill="both", expand=True, padx=(0, 10))
        scene_tab = ttk.Frame(notebook, padding=14)
        camera_tab = ttk.Frame(notebook, padding=14)
        capture_tab = ttk.Frame(notebook, padding=14)
        notebook.add(scene_tab, text="Scene")
        notebook.add(camera_tab, text="Camera")
        notebook.add(capture_tab, text="Capture")
        self._build_scene_tab(scene_tab)
        self._build_camera_tab(camera_tab)
        self._build_capture_tab(capture_tab)
        self._build_preview(right)

        status = ttk.Frame(self.window)
        status.pack(fill="x", padx=12, pady=(0, 10))
        ttk.Label(status, textvariable=self.task_status, style="Status.TLabel").pack(side="left", fill="x", expand=True)
        self.progress = ttk.Progressbar(status, mode="indeterminate", length=180)
        self.progress.pack(side="left", padx=(8, 0))

    def _build_scene_tab(self, parent: ttk.Frame) -> None:
        ttk.Label(parent, text="Robot URDF", style="Section.TLabel").pack(anchor="w")
        self._path_row(parent, self.urdf_path, self.browse_urdf, "Select .urdf")
        grid = ttk.Frame(parent)
        grid.pack(fill="x", pady=(8, 6))
        self._entry_cell(grid, "Key", self.robot_key, 0, 0)
        self._entry_cell(grid, "Base link (optional)", self.base_link, 0, 1)
        self._entry_cell(grid, "TCP link (optional)", self.tip_link, 1, 0)
        ttk.Label(grid, text="IK constraint", style="Muted.TLabel").grid(row=2, column=1, sticky="w", padx=(8, 0))
        ttk.Combobox(
            grid,
            textvariable=self.ik_constraint,
            values=("auto", "position", "full_pose"),
            state="readonly",
        ).grid(row=3, column=1, sticky="ew", padx=(8, 0), pady=(2, 0))
        grid.columnconfigure((0, 1), weight=1)
        ttk.Button(parent, text="Import robot", style="Primary.TButton", command=self.import_robot).pack(fill="x", pady=(4, 12))

        viewer = ttk.Frame(parent)
        viewer.pack(fill="x", pady=(0, 18))
        self.robot_combo = ttk.Combobox(viewer, textvariable=self.robot_choice, state="readonly")
        self.robot_combo.pack(side="left", fill="x", expand=True)
        ttk.Button(viewer, text="Open robot viewer", command=self.open_robot_viewer).pack(side="left", padx=(6, 0))

        ttk.Separator(parent).pack(fill="x", pady=(0, 14))
        ttk.Label(parent, text="Grasp object", style="Section.TLabel").pack(anchor="w")
        self._path_row(parent, self.step_path, self.browse_step, "Select .step or .stp")
        object_grid = ttk.Frame(parent)
        object_grid.pack(fill="x", pady=(8, 6))
        self._entry_cell(object_grid, "Object key", self.object_key, 0, 0)
        self._entry_cell(object_grid, "Mass (kg)", self.object_mass, 0, 1)
        object_grid.columnconfigure((0, 1), weight=1)
        ttk.Button(parent, text="Import STEP", style="Primary.TButton", command=self.import_step).pack(fill="x", pady=(4, 12))

        ttk.Label(parent, text="Active object", style="Muted.TLabel").pack(anchor="w")
        self.object_combo = ttk.Combobox(parent, textvariable=self.object_choice, state="readonly")
        self.object_combo.pack(fill="x", pady=(2, 8))
        mode = ttk.Frame(parent)
        mode.pack(fill="x")
        ttk.Radiobutton(mode, text="Physics", variable=self.grasp_mode, value="physics").pack(side="left")
        ttk.Radiobutton(mode, text="Hybrid", variable=self.grasp_mode, value="hybrid").pack(side="left", padx=(18, 0))

    def _build_camera_tab(self, parent: ttk.Frame) -> None:
        ttk.Label(parent, text="Preset views", style="Section.TLabel").pack(anchor="w")
        presets = ttk.Frame(parent)
        presets.pack(fill="x", pady=(5, 15))
        for index, name in enumerate(CAMERA_PRESETS):
            ttk.Checkbutton(presets, text=name.capitalize(), variable=self.camera_enabled[name]).grid(
                row=index // 2, column=index % 2, sticky="w", padx=(0, 28), pady=3
            )

        ttk.Separator(parent).pack(fill="x", pady=(0, 14))
        ttk.Checkbutton(parent, text="Enable custom camera", variable=self.custom_camera).pack(anchor="w")
        custom = ttk.Frame(parent)
        custom.pack(fill="x", pady=(8, 0))
        self._entry_cell(custom, "Name", self.camera_name, 0, 0)
        self._entry_cell(custom, "Distance (m)", self.camera_distance, 0, 1)
        self._entry_cell(custom, "Look-at X", self.lookat_x, 1, 0)
        self._entry_cell(custom, "Look-at Y", self.lookat_y, 1, 1)
        self._entry_cell(custom, "Look-at Z", self.lookat_z, 2, 0)
        self._entry_cell(custom, "FOV (deg)", self.camera_fovy, 2, 1)
        self._entry_cell(custom, "Azimuth (deg)", self.camera_azimuth, 3, 0)
        self._entry_cell(custom, "Elevation (deg)", self.camera_elevation, 3, 1)
        custom.columnconfigure((0, 1), weight=1)
        ttk.Button(parent, text="Apply to preview", command=self.apply_preview_camera).pack(fill="x", pady=(14, 0))

    def _build_capture_tab(self, parent: ttk.Frame) -> None:
        ttk.Label(parent, text="Dataset run", style="Section.TLabel").pack(anchor="w")
        grid = ttk.Frame(parent)
        grid.pack(fill="x", pady=(5, 12))
        self._entry_cell(grid, "Episodes", self.episodes, 0, 0)
        self._entry_cell(grid, "First seed", self.seed, 0, 1)
        self._entry_cell(grid, "FPS", self.fps, 1, 0)
        self._entry_cell(grid, "Width", self.capture_width, 1, 1)
        self._entry_cell(grid, "Height", self.capture_height, 2, 0)
        grid.columnconfigure((0, 1), weight=1)
        ttk.Checkbutton(parent, text="Randomize object position", variable=self.randomize).pack(anchor="w")
        ttk.Checkbutton(
            parent,
            text="Randomize lighting, background, and materials",
            variable=self.visual_randomization,
        ).pack(anchor="w", pady=(2, 12))

        ttk.Label(parent, text="Modalities", style="Muted.TLabel").pack(anchor="w")
        modalities = ttk.Frame(parent)
        modalities.pack(fill="x", pady=(3, 14))
        for index, name in enumerate(self.modalities):
            ttk.Checkbutton(modalities, text=name.upper(), variable=self.modalities[name]).grid(
                row=0, column=index, sticky="w", padx=(0, 13)
            )

        ttk.Label(parent, text="Output directory", style="Muted.TLabel").pack(anchor="w")
        self._path_row(parent, self.output_path, self.browse_output, "Select output folder", top=3)
        ttk.Button(parent, text="Start capture", style="Primary.TButton", command=self.start_capture).pack(fill="x", pady=(12, 6))
        ttk.Button(parent, text="Stop task", style="Danger.TButton", command=self.stop_task).pack(fill="x")

    def _build_preview(self, parent: ttk.Frame) -> None:
        toolbar = ttk.Frame(parent)
        toolbar.pack(fill="x", pady=(0, 8))
        ttk.Label(toolbar, text="MuJoCo preview", style="Section.TLabel").pack(side="left")
        ttk.Button(toolbar, text="Start preview", style="Primary.TButton", command=self.start_preview).pack(side="right")
        ttk.Button(toolbar, text="Stop", command=self.stop_preview).pack(side="right", padx=(0, 6))

        preview_shell = tk.Frame(parent, bg="#111a22", highlightthickness=1, highlightbackground="#2a3945")
        preview_shell.pack(fill="both", expand=True)
        self.preview_label = tk.Label(
            preview_shell,
            text="MuJoCo scene preview\n\nChoose an object and press Start preview",
            bg="#111a22",
            fg="#aab7c2",
            font=("Segoe UI", 13),
            compound="center",
        )
        self.preview_label.pack(fill="both", expand=True)

        stats = ttk.Frame(parent)
        stats.pack(fill="x", pady=(8, 8))
        for variable in (self.preview_phase, self.preview_error, self.preview_contact, self.preview_force):
            ttk.Label(stats, textvariable=variable, style="Status.TLabel").pack(side="left", padx=(0, 5))
        ttk.Label(stats, textvariable=self.preview_status, style="Status.TLabel").pack(side="right", fill="x", expand=True)

        ttk.Label(parent, text="Task log", style="Section.TLabel").pack(anchor="w", pady=(2, 4))
        log_shell = tk.Frame(parent, bg="#17212b")
        log_shell.pack(fill="x")
        self.log = tk.Text(
            log_shell,
            height=9,
            bg="#17212b",
            fg="#d7e0e6",
            insertbackground="white",
            relief="flat",
            font=("Cascadia Mono", 9),
            wrap="word",
            padx=10,
            pady=8,
        )
        scrollbar = ttk.Scrollbar(log_shell, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=scrollbar.set)
        self.log.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        self._append_log("Ready. Import a model, preview a grasp, or start capture.\n")

    def _path_row(
        self,
        parent: ttk.Frame,
        variable: tk.StringVar,
        command: Callable[[], None],
        button_text: str,
        *,
        top: int = 5,
    ) -> None:
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=(top, 0))
        ttk.Entry(row, textvariable=variable).pack(side="left", fill="x", expand=True)
        ttk.Button(row, text=button_text, command=command).pack(side="left", padx=(5, 0))

    def _entry_cell(
        self,
        parent: ttk.Frame,
        label: str,
        variable: tk.StringVar,
        group_row: int,
        column: int,
    ) -> None:
        ttk.Label(parent, text=label, style="Muted.TLabel").grid(
            row=group_row * 2, column=column, sticky="w", padx=(8 if column else 0, 0), pady=(4, 0)
        )
        ttk.Entry(parent, textvariable=variable).grid(
            row=group_row * 2 + 1,
            column=column,
            sticky="ew",
            padx=(8 if column else 0, 0),
            pady=(2, 2),
        )

    def browse_urdf(self) -> None:
        path = filedialog.askopenfilename(title="Select robot URDF", filetypes=(("URDF", "*.urdf"), ("All files", "*.*")))
        if path:
            self.urdf_path.set(path)
            self.robot_key.set(stable_key(Path(path).stem))

    def browse_step(self) -> None:
        path = filedialog.askopenfilename(title="Select STEP object", filetypes=(("STEP", "*.step *.stp"), ("All files", "*.*")))
        if path:
            self.step_path.set(path)
            self.object_key.set(stable_key(Path(path).stem))

    def browse_output(self) -> None:
        path = filedialog.askdirectory(title="Select dataset output directory")
        if path:
            self.output_path.set(path)

    def refresh_catalogs(self) -> None:
        objects = discover_objects()
        self.object_combo.configure(values=objects)
        if self.object_choice.get() not in objects:
            self.object_choice.set(objects[0])
        robots = discover_robots()
        self.robot_combo.configure(values=robots)
        if robots and self.robot_choice.get() not in robots:
            self.robot_choice.set(robots[0])

    def import_robot(self) -> None:
        source = Path(self.urdf_path.get().strip())
        if not source.is_file():
            messagebox.showerror("Robot import", "Select an existing URDF file.")
            return
        command = [str(PYTHON), str(ROOT / "import_robot.py"), str(source), "--output-root", str(ROOT / "robots")]
        key = self.robot_key.get().strip()
        if key:
            command.extend(("--key", stable_key(key)))
        if self.base_link.get().strip():
            command.extend(("--base-link", self.base_link.get().strip()))
        if self.tip_link.get().strip():
            command.extend(("--tip-link", self.tip_link.get().strip()))
        command.extend(("--ik-constraint", self.ik_constraint.get()))
        self._start_task("Importing robot", command, lambda ok: self.refresh_catalogs() if ok else None)

    def import_step(self) -> None:
        source = Path(self.step_path.get().strip())
        if not source.is_file() or source.suffix.lower() not in {".step", ".stp"}:
            messagebox.showerror("STEP import", "Select an existing STEP or STP file.")
            return
        try:
            mass = float(self.object_mass.get())
            if mass <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("STEP import", "Mass must be a positive number.")
            return
        key = stable_key(self.object_key.get() or source.stem)
        command = [
            str(PYTHON),
            str(ROOT / "import_step.py"),
            str(source),
            "--key",
            key,
            "--mass",
            str(mass),
            "--output",
            str(ROOT / "user_objects"),
        ]

        def complete(ok: bool) -> None:
            if ok:
                self.refresh_catalogs()
                self.object_choice.set(key)

        self._start_task("Importing STEP object", command, complete)

    def open_robot_viewer(self) -> None:
        key = self.robot_choice.get().strip()
        directory = ROOT / "robots" / key
        if not key or not (directory / "robot_config.json").is_file():
            messagebox.showerror("Robot viewer", "Import or select a robot first.")
            return
        self._launch_viewer([str(PYTHON), str(ROOT / "interactive_robot.py"), str(directory)])

    def open_grasp_viewer(self) -> None:
        key = self.object_choice.get()
        command = [
            str(PYTHON),
            str(ROOT / "interactive_grasp.py"),
            "--object",
            key,
            "--grasp-mode",
            self.grasp_mode.get(),
        ]
        asset_root = self._asset_root(key)
        if asset_root is not None:
            command.extend(("--asset-root", str(asset_root)))
        self._launch_viewer(command)

    def _launch_viewer(self, command: list[str]) -> None:
        environment = os.environ.copy()
        environment["PYTHONUTF8"] = "1"
        try:
            subprocess.Popen(command, cwd=ROOT, env=environment)
            self._append_log(f"Opened viewer: {' '.join(command[1:])}\n")
        except OSError as error:
            messagebox.showerror("Viewer", str(error))

    def start_preview(self) -> None:
        self.stop_preview()
        key = self.object_choice.get()
        demo = None
        renderer = None
        try:
            demo = CR5GraspDemo(
                key,
                asset_root=self._asset_root(key),
                randomize=self.randomize.get(),
                seed=int(self.seed.get()),
                grasp_mode=self.grasp_mode.get(),
                domain_randomization=self.visual_randomization.get(),
            )
            renderer = mujoco.Renderer(demo.model, height=PREVIEW_HEIGHT, width=PREVIEW_WIDTH)
            self.preview_demo = demo
            camera = self._selected_preview_camera()
        except Exception as error:
            if renderer is not None:
                renderer.close()
            self.preview_demo = None
            messagebox.showerror("Preview", str(error))
            return
        self.preview_renderer = renderer
        self.preview_camera = camera
        self.preview_running = True
        self.preview_status.set(f"{key} / {self.grasp_mode.get()}")
        self._preview_tick()

    def stop_preview(self) -> None:
        self.preview_running = False
        if self.preview_after_id is not None:
            try:
                self.window.after_cancel(self.preview_after_id)
            except tk.TclError:
                pass
            self.preview_after_id = None
        if self.preview_renderer is not None:
            self.preview_renderer.close()
            self.preview_renderer = None
        self.preview_demo = None

    def _preview_tick(self) -> None:
        if not self.preview_running or self.preview_demo is None or self.preview_renderer is None:
            return
        sample = None
        for _ in range(PREVIEW_STEPS):
            if self.preview_demo.data.time >= 9.8:
                break
            sample = self.preview_demo.step()
        if sample is None:
            self.preview_running = False
            self.preview_status.set("Preview complete")
            return
        self.preview_renderer.update_scene(self.preview_demo.data, camera=self.preview_camera)
        frame = Image.fromarray(self.preview_renderer.render())
        self.preview_photo = ImageTk.PhotoImage(frame)
        self.preview_label.configure(image=self.preview_photo, text="")
        self.preview_phase.set(f"phase: {sample.phase}")
        self.preview_error.set(f"IK error: {sample.error_m * 1000:.2f} mm")
        self.preview_contact.set(
            "contact: bilateral" if sample.left_contact and sample.right_contact else "contact: open"
        )
        self.preview_force.set(f"force: {sample.contact_force_n:.2f} N")
        self.preview_after_id = self.window.after(33, self._preview_tick)

    def apply_preview_camera(self) -> None:
        try:
            self.preview_camera = self._selected_preview_camera()
            if self.preview_demo is not None:
                self.preview_demo.model.vis.global_.fovy = self._custom_camera_values()[5]
            self.preview_status.set("Camera applied")
        except ValueError as error:
            messagebox.showerror("Camera", str(error))

    def _selected_preview_camera(self) -> mujoco.MjvCamera:
        if self.custom_camera.get():
            lookat, distance, azimuth, elevation, _name, fovy = self._custom_camera_values()
        else:
            selected = next((name for name, value in self.camera_enabled.items() if value.get()), "front")
            config = CAMERA_PRESETS[selected]
            lookat, distance, azimuth, elevation, fovy = (
                config.lookat,
                config.distance,
                config.azimuth,
                config.elevation,
                config.fovy,
            )
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        camera.lookat[:] = lookat
        camera.distance = distance
        camera.azimuth = azimuth
        camera.elevation = elevation
        if self.preview_demo is not None:
            self.preview_demo.model.vis.global_.fovy = fovy
        return camera

    def _custom_camera_values(self) -> tuple[tuple[float, float, float], float, float, float, str, float]:
        try:
            lookat = (float(self.lookat_x.get()), float(self.lookat_y.get()), float(self.lookat_z.get()))
            distance = float(self.camera_distance.get())
            azimuth = float(self.camera_azimuth.get())
            elevation = float(self.camera_elevation.get())
            fovy = float(self.camera_fovy.get())
            if distance <= 0 or not 1 <= fovy <= 179:
                raise ValueError
        except ValueError as error:
            raise ValueError("Camera values must be numeric; distance must be positive and FOV 1-179.") from error
        return lookat, distance, azimuth, elevation, stable_key(self.camera_name.get()), fovy

    def start_capture(self) -> None:
        try:
            episodes = int(self.episodes.get())
            seed = int(self.seed.get())
            fps = float(self.fps.get())
            width = int(self.capture_width.get())
            height = int(self.capture_height.get())
            if episodes <= 0 or fps <= 0 or width <= 0 or height <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Capture", "Episodes, FPS, width, and height must be positive numbers.")
            return
        modalities = [name for name, value in self.modalities.items() if value.get()]
        if not modalities:
            messagebox.showerror("Capture", "Select at least one modality.")
            return
        cameras = [name for name, value in self.camera_enabled.items() if value.get()]
        camera_config = None
        if self.custom_camera.get():
            try:
                lookat, distance, azimuth, elevation, name, fovy = self._custom_camera_values()
            except ValueError as error:
                messagebox.showerror("Camera", str(error))
                return
            camera_config = write_camera_config(
                ROOT / "generated" / "gui-camera-config.json",
                name=name,
                lookat=lookat,
                distance=distance,
                azimuth=azimuth,
                elevation=elevation,
                fovy=fovy,
            )
        if not cameras and camera_config is None:
            messagebox.showerror("Capture", "Select a camera preset or enable the custom camera.")
            return
        output = Path(self.output_path.get().strip()).resolve()
        command = build_collect_command(
            object_key=self.object_choice.get(),
            output=output,
            episodes=episodes,
            seed=seed,
            randomize=self.randomize.get(),
            grasp_mode=self.grasp_mode.get(),
            fps=fps,
            width=width,
            height=height,
            modalities=modalities,
            cameras=cameras,
            domain_randomization=self.visual_randomization.get(),
            asset_root=self._asset_root(self.object_choice.get()),
            camera_config=camera_config,
        )
        self._start_task("Collecting dataset", command)

    def _asset_root(self, object_key: str) -> Path | None:
        directory = ROOT / "user_objects" / object_key
        return ROOT / "user_objects" if (directory / "metadata.json").is_file() else None

    def _start_task(
        self,
        label: str,
        command: list[str],
        callback: Callable[[bool], None] | None = None,
    ) -> None:
        if self.current_process is not None:
            messagebox.showwarning("Task running", "Wait for the current task or stop it first.")
            return
        self.task_status.set(label)
        self.task_callback = callback
        self.progress.start(12)
        self._append_log(f"\n> {' '.join(command[1:])}\n")

        def worker() -> None:
            environment = os.environ.copy()
            environment["PYTHONUTF8"] = "1"
            try:
                process = subprocess.Popen(
                    command,
                    cwd=ROOT,
                    env=environment,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    encoding="utf-8",
                    errors="replace",
                    bufsize=1,
                )
                self.current_process = process
                assert process.stdout is not None
                for line in process.stdout:
                    self.task_queue.put(("log", line))
                return_code = process.wait()
                self.task_queue.put(("done", return_code))
            except Exception as error:
                self.task_queue.put(("error", str(error)))

        threading.Thread(target=worker, daemon=True).start()

    def stop_task(self) -> None:
        if self.current_process is not None and self.current_process.poll() is None:
            self.current_process.terminate()
            self._append_log("Task termination requested.\n")

    def _poll_task_queue(self) -> None:
        try:
            while True:
                item = self.task_queue.get_nowait()
                if item[0] == "log":
                    self._append_log(item[1])
                elif item[0] == "done":
                    self._finish_task(item[1] == 0)
                elif item[0] == "error":
                    self._append_log(f"ERROR: {item[1]}\n")
                    self._finish_task(False)
        except queue.Empty:
            pass
        self.window.after(100, self._poll_task_queue)

    def _finish_task(self, success: bool) -> None:
        self.progress.stop()
        self.current_process = None
        self.task_status.set("Completed" if success else "Failed")
        callback = self.task_callback
        self.task_callback = None
        if callback is not None:
            callback(success)
        self._append_log("Task completed.\n" if success else "Task failed. Check the log above.\n")

    def _append_log(self, text: str) -> None:
        self.log.insert("end", text)
        self.log.see("end")

    def close(self) -> None:
        self.stop_preview()
        if self.current_process is not None and self.current_process.poll() is None:
            self.current_process.terminate()
        self.window.destroy()


def capture_window(window: tk.Tk, output: Path) -> None:
    from PIL import ImageGrab

    window.update_idletasks()
    output.parent.mkdir(parents=True, exist_ok=True)
    try:
        image = ImageGrab.grab(window=window.winfo_id())
    except OSError:
        x = window.winfo_rootx()
        y = window.winfo_rooty()
        width = window.winfo_width()
        height = window.winfo_height()
        image = ImageGrab.grab(
            bbox=(x, y, x + width, y + height),
            include_layered_windows=True,
            all_screens=True,
        )
    image.save(output)


def main() -> None:
    parser = argparse.ArgumentParser(description="Open the dataset generator GUI")
    parser.add_argument("--screenshot", type=Path, help="Capture the running GUI and exit")
    args = parser.parse_args()
    window = tk.Tk()
    app = DatasetGeneratorApp(window)
    if args.screenshot is not None:
        window.after(250, app.start_preview)

        def save_and_close() -> None:
            capture_window(window, args.screenshot.resolve())
            app.close()

        window.after(2200, save_and_close)
    window.mainloop()


if __name__ == "__main__":
    main()
