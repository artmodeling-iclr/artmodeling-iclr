#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Portable articulated alignment GUI. Launch with ../run.py."""
from __future__ import annotations

import copy
import sys
import traceback
from pathlib import Path
from typing import Any, Callable

import numpy as np

try:
    from PySide6 import QtCore, QtGui, QtWidgets
    import pyvista as pv
    from pyvistaqt import QtInteractor
except ImportError as exc:
    raise SystemExit(
        "缺少 GUI 依赖。请执行: python -m pip install PySide6 pyvista pyvistaqt open3d scipy\n"
        f"原始错误: {exc}"
    )

import gt_export_core as E
import gt_refine_core as R
import project_config as settings


REAL_STATIC = "#8d8d8d"
GT_STATIC = "#2f7cff"
REAL_DYNAMIC = "#e53935"
GT_DYNAMIC = "#16a34a"
REAL_WHOLE = "#b0b0b0"
GT_WHOLE = "#0ea5e9"
AXIS_POS = "#a855f7"
AXIS_NEG = "#f59e0b"


def pv_mesh(arr: R.MeshArrays) -> pv.PolyData:
    if arr.faces.size:
        faces = np.c_[np.full(len(arr.faces), 3, dtype=np.int64), arr.faces].ravel()
        return pv.PolyData(arr.vertices, faces)
    return pv.PolyData(arr.vertices)


class Worker(QtCore.QObject):
    finished = QtCore.Signal(object)
    failed = QtCore.Signal(str)
    log = QtCore.Signal(str)

    def __init__(self, fn: Callable[..., Any], *args: Any, **kwargs: Any) -> None:
        super().__init__()
        self.fn = fn
        self.args = args
        self.kwargs = kwargs

    @QtCore.Slot()
    def run(self) -> None:
        try:
            self.kwargs["log_cb"] = self.log.emit
            self.finished.emit(self.fn(*self.args, **self.kwargs))
        except Exception:
            self.failed.emit(traceback.format_exc())


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Articulated Alignment — START / END")
        self.resize(1680, 1020)
        self.models: list[R.ModelInfo] = []
        self.model: R.ModelInfo | None = None
        self.usd_path: Path | None = None
        self.joints: list[dict[str, Any]] = []
        self.joint: dict[str, Any] | None = None
        self.params = R.RefineParams()
        self.geom: R.SceneGeometry | None = None
        self.metrics: dict[str, Any] | None = None
        self.saved_ok = False
        self._alignment = None
        self.worker_thread: QtCore.QThread | None = None
        self.worker: Worker | None = None
        self._updating_controls = False
        self._build_ui()
        self.refresh_models()

    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QHBoxLayout(central)
        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        root.addWidget(splitter)

        left = QtWidgets.QWidget()
        left_layout = QtWidgets.QVBoxLayout(left)
        left_layout.setContentsMargins(8, 8, 8, 8)
        splitter.addWidget(left)

        self.plotter = QtInteractor(left)
        left_layout.addWidget(self.plotter.interactor, 1)

        view_bar = QtWidgets.QHBoxLayout()
        self.view_group = QtWidgets.QButtonGroup(self)
        self.view_buttons: dict[str, QtWidgets.QPushButton] = {}
        for key in ("end", "start", "both"):
            btn = QtWidgets.QPushButton(key.upper())
            btn.setCheckable(True)
            if key == "end":
                btn.setChecked(True)
            self.view_group.addButton(btn)
            self.view_buttons[key] = btn
            view_bar.addWidget(btn)
        for label, fn in (
            ("Reset Camera", self.reset_camera),
            ("Fit All", self.fit_all),
            ("Front", lambda: self.plotter.view_yz()),
            ("Back", lambda: self.plotter.view_yz(negative=True)),
            ("Left", lambda: self.plotter.view_xz(negative=True)),
            ("Right", lambda: self.plotter.view_xz()),
            ("Top", lambda: self.plotter.view_xy()),
            ("Screenshot", self.screenshot),
        ):
            btn = QtWidgets.QPushButton(label)
            btn.clicked.connect(fn)
            view_bar.addWidget(btn)
        left_layout.addLayout(view_bar)

        right = QtWidgets.QScrollArea()
        right.setWidgetResizable(True)
        panel = QtWidgets.QWidget()
        right.setWidget(panel)
        form = QtWidgets.QVBoxLayout(panel)
        form.setContentsMargins(10, 10, 10, 10)
        splitter.addWidget(right)
        splitter.setSizes([1120, 560])

        model_box = QtWidgets.QGroupBox("A. Model")
        model_l = QtWidgets.QGridLayout(model_box)
        self.model_combo = QtWidgets.QComboBox()
        self.usd_combo = QtWidgets.QComboBox()
        self.refresh_btn = QtWidgets.QPushButton("Refresh Models")
        self.refresh_btn.clicked.connect(self.refresh_models)
        model_l.addWidget(QtWidgets.QLabel("Model"), 0, 0)
        model_l.addWidget(self.model_combo, 0, 1)
        model_l.addWidget(self.refresh_btn, 0, 2)
        model_l.addWidget(QtWidgets.QLabel("USD"), 1, 0)
        model_l.addWidget(self.usd_combo, 1, 1, 1, 2)
        form.addWidget(model_box)

        joint_box = QtWidgets.QGroupBox("B. Joint")
        joint_l = QtWidgets.QGridLayout(joint_box)
        self.joint_combo = QtWidgets.QComboBox()
        self.preview_btn = QtWidgets.QPushButton("Generate / Refresh Joint Preview")
        self.preview_btn.clicked.connect(self.generate_preview)
        joint_l.addWidget(QtWidgets.QLabel("Selected"), 0, 0)
        joint_l.addWidget(self.joint_combo, 0, 1)
        joint_l.addWidget(self.preview_btn, 1, 0, 1, 2)
        form.addWidget(joint_box)

        auto_box = QtWidgets.QGroupBox("C. Alignment")
        auto_l = QtWidgets.QVBoxLayout(auto_box)
        self.auto_btn = QtWidgets.QPushButton("Fast V7 Auto Align As Initial Guess")
        self.auto_btn.clicked.connect(self.auto_align)
        self.progress = QtWidgets.QProgressBar()
        self.progress.setRange(0, 1)
        self.progress.setValue(0)
        auto_l.addWidget(self.auto_btn)
        auto_l.addWidget(self.progress)
        form.addWidget(auto_box)

        display_box = QtWidgets.QGroupBox("D. Display")
        display_l = QtWidgets.QGridLayout(display_box)
        self.show_static = QtWidgets.QCheckBox("show static")
        self.show_dynamic = QtWidgets.QCheckBox("show dynamic")
        self.show_whole = QtWidgets.QCheckBox("show whole")
        self.show_axis = QtWidgets.QCheckBox("show axis")
        self.wireframe = QtWidgets.QCheckBox("wireframe")
        self.transparency = QtWidgets.QCheckBox("transparency")
        self.show_static.setChecked(True)
        self.show_dynamic.setChecked(True)
        self.show_axis.setChecked(True)
        self.transparency.setChecked(True)
        for i, cb in enumerate((self.show_static, self.show_dynamic, self.show_whole, self.show_axis, self.wireframe, self.transparency)):
            display_l.addWidget(cb, i // 2, i % 2)
            cb.toggled.connect(self.refresh_scene)
        form.addWidget(display_box)

        sim_box = QtWidgets.QGroupBox("E. Global Sim(3)")
        sim_l = QtWidgets.QGridLayout(sim_box)
        self.scale_spin = self.spin(0.1, 10.0, 0.001, 6)
        self.t_spins = [self.spin(-20.0, 20.0, 0.001, 6) for _ in range(3)]
        self.r_spins = [self.spin(-360.0, 360.0, 0.1, 4) for _ in range(3)]
        row = 0
        sim_l.addWidget(QtWidgets.QLabel("Scale"), row, 0)
        sim_l.addWidget(self.scale_spin, row, 1)
        row += 1
        for label, sp in zip(("Tx", "Ty", "Tz"), self.t_spins):
            sim_l.addWidget(QtWidgets.QLabel(label), row, 0)
            sim_l.addWidget(sp, row, 1)
            row += 1
        for label, sp in zip(("Rx", "Ry", "Rz"), self.r_spins):
            sim_l.addWidget(QtWidgets.QLabel(label), row, 0)
            sim_l.addWidget(sp, row, 1)
            row += 1
        self.center_combo = QtWidgets.QComboBox()
        self.center_combo.addItems(["GT bbox center", "selected joint pivot", "GT joint axis", "world origin"])
        sim_l.addWidget(QtWidgets.QLabel("Rotation center"), row, 0)
        sim_l.addWidget(self.center_combo, row, 1)
        form.addWidget(sim_box)

        q_box = QtWidgets.QGroupBox("F. Joint Values")
        q_l = QtWidgets.QGridLayout(q_box)
        self.q_end = self.spin(-10000.0, 10000.0, 0.1, 6)
        self.q_start = self.spin(-10000.0, 10000.0, 0.1, 6)
        self.fit_end_btn = QtWidgets.QPushButton("Auto fit END q")
        self.fit_start_btn = QtWidgets.QPushButton("Auto fit START q")
        self.refine_all_btn = QtWidgets.QPushButton("Joint-aware refine all")
        self.fit_end_btn.clicked.connect(lambda: self.fit_q("end"))
        self.fit_start_btn.clicked.connect(lambda: self.fit_q("start"))
        self.refine_all_btn.clicked.connect(self.refine_all)
        q_l.addWidget(QtWidgets.QLabel("END joint value"), 0, 0)
        q_l.addWidget(self.q_end, 0, 1)
        q_l.addWidget(self.fit_end_btn, 0, 2)
        q_l.addWidget(QtWidgets.QLabel("START joint value"), 1, 0)
        q_l.addWidget(self.q_start, 1, 1)
        q_l.addWidget(self.fit_start_btn, 1, 2)
        q_l.addWidget(self.refine_all_btn, 2, 0, 1, 3)
        form.addWidget(q_box)

        axis_box = QtWidgets.QGroupBox("G. GT Axis Correction")
        axis_l = QtWidgets.QGridLayout(axis_box)
        self.axis_t_spins = [self.spin(-20.0, 20.0, 0.001, 6) for _ in range(3)]
        self.axis_r_spins = [self.spin(-180.0, 180.0, 0.1, 4) for _ in range(3)]
        self.axis_flip_cb = QtWidgets.QCheckBox("flip axis direction")
        row = 0
        for label, sp in zip(("Axis Tx", "Axis Ty", "Axis Tz"), self.axis_t_spins):
            axis_l.addWidget(QtWidgets.QLabel(label), row, 0)
            axis_l.addWidget(sp, row, 1)
            row += 1
        for label, sp in zip(("Axis Rx", "Axis Ry", "Axis Rz"), self.axis_r_spins):
            axis_l.addWidget(QtWidgets.QLabel(label), row, 0)
            axis_l.addWidget(sp, row, 1)
            row += 1
        axis_l.addWidget(self.axis_flip_cb, row, 0, 1, 2)
        form.addWidget(axis_box)

        axis_center_box = QtWidgets.QGroupBox("H. Axis-Centered Rotation")
        axis_center_l = QtWidgets.QGridLayout(axis_center_box)
        self.axis_center_r_spins = [self.spin(-10000.0, 10000.0, 1.0, 4) for _ in range(3)]
        for row, (label, sp) in enumerate(zip(("Axis X rot", "Axis Y rot", "Axis Z rot"), self.axis_center_r_spins)):
            axis_center_l.addWidget(QtWidgets.QLabel(label), row, 0)
            axis_center_l.addWidget(sp, row, 1)
        form.addWidget(axis_center_box)

        dyn_box = QtWidgets.QGroupBox("I. Dynamic Correction")
        dyn_l = QtWidgets.QGridLayout(dyn_box)
        self.dyn_t_spins: dict[str, list[QtWidgets.QDoubleSpinBox]] = {}
        self.dyn_r_spins: dict[str, list[QtWidgets.QDoubleSpinBox]] = {}
        row = 0
        for state, title in (("start", "START dynamic"), ("end", "END dynamic")):
            dyn_l.addWidget(QtWidgets.QLabel(title), row, 0, 1, 2)
            row += 1
            self.dyn_t_spins[state] = [self.spin(-20.0, 20.0, 0.001, 6) for _ in range(3)]
            self.dyn_r_spins[state] = [self.spin(-180.0, 180.0, 0.1, 4) for _ in range(3)]
            for label, sp in zip(("Dyn Tx", "Dyn Ty", "Dyn Tz"), self.dyn_t_spins[state]):
                dyn_l.addWidget(QtWidgets.QLabel(label), row, 0)
                dyn_l.addWidget(sp, row, 1)
                row += 1
            for label, sp in zip(("Dyn Rx", "Dyn Ry", "Dyn Rz"), self.dyn_r_spins[state]):
                dyn_l.addWidget(QtWidgets.QLabel(label), row, 0)
                dyn_l.addWidget(sp, row, 1)
                row += 1
        form.addWidget(dyn_box)

        map_box = QtWidgets.QGroupBox("Mapping")
        map_l = QtWidgets.QHBoxLayout(map_box)
        self.swap_cb = QtWidgets.QCheckBox("Swap real labels")
        self.mapping_label = QtWidgets.QLabel("GT start <- REAL start | GT end <- REAL end")
        self.swap_cb.toggled.connect(self.swap_changed)
        map_l.addWidget(self.swap_cb)
        map_l.addWidget(self.mapping_label, 1)
        form.addWidget(map_box)

        metric_box = QtWidgets.QGroupBox("J. Metrics")
        metric_l = QtWidgets.QVBoxLayout(metric_box)
        self.metrics_text = QtWidgets.QPlainTextEdit()
        self.metrics_text.setReadOnly(True)
        self.metrics_text.setMinimumHeight(230)
        metric_l.addWidget(self.metrics_text)
        form.addWidget(metric_box)

        save_box = QtWidgets.QGroupBox("K/L. Save + Render")
        save_l = QtWidgets.QHBoxLayout(save_box)
        self.save_btn = QtWidgets.QPushButton("Save Refined GT")
        self.render_btn = QtWidgets.QPushButton("Render 100 + 100")
        self.render_btn.setText(f'Render {settings.CONFIG["frames_per_state"]} + {settings.CONFIG["frames_per_state"]}')
        self.render_one_btn = QtWidgets.QPushButton('Render 1 + 1')
        self.render_one_btn.setEnabled(False)
        self.render_btn.setEnabled(False)
        self.save_btn.clicked.connect(self.save_gt)
        self.render_btn.clicked.connect(self.render_gt)
        self.render_one_btn.clicked.connect(lambda: self.render_gt(frames=1))
        save_l.addWidget(self.save_btn)
        save_l.addWidget(self.render_one_btn)
        save_l.addWidget(self.render_btn)
        form.addWidget(save_box)

        self.log_text = QtWidgets.QPlainTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setMinimumHeight(180)
        form.addWidget(self.log_text)
        form.addStretch(1)

        self.model_combo.currentIndexChanged.connect(self.model_changed)
        self.usd_combo.currentIndexChanged.connect(self.usd_changed)
        self.joint_combo.currentIndexChanged.connect(self.joint_changed)
        for sp in [
            self.scale_spin, *self.t_spins, *self.r_spins,
            self.q_start, self.q_end,
            *self.axis_t_spins, *self.axis_r_spins, *self.axis_center_r_spins,
            *self.dyn_t_spins["start"], *self.dyn_r_spins["start"],
            *self.dyn_t_spins["end"], *self.dyn_r_spins["end"],
        ]:
            sp.valueChanged.connect(self.controls_changed)
        self.axis_flip_cb.toggled.connect(self.controls_changed)
        self.view_group.buttonClicked.connect(self.refresh_scene)

    def spin(self, lo: float, hi: float, step: float, decimals: int) -> QtWidgets.QDoubleSpinBox:
        sp = QtWidgets.QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setDecimals(decimals)
        sp.setKeyboardTracking(False)
        return sp

    def append_log(self, text: str) -> None:
        self.log_text.appendPlainText(text)
        bar = self.log_text.verticalScrollBar()
        bar.setValue(bar.maximum())

    def set_busy(self, busy: bool) -> None:
        for w in (self.refresh_btn, self.preview_btn, self.auto_btn, self.save_btn, self.fit_end_btn, self.fit_start_btn, self.refine_all_btn):
            w.setEnabled(not busy)
        self.render_btn.setEnabled((not busy) and self.saved_ok)
        self.render_one_btn.setEnabled((not busy) and self.saved_ok)
        for control in (self.model_combo,self.usd_combo,self.joint_combo):
            control.setEnabled(not busy)
        self.progress.setRange(0, 0 if busy else 1)
        if not busy:
            self.progress.setValue(0)

    def run_worker(self, fn: Callable[..., Any], done: Callable[[Any], None], *args: Any, **kwargs: Any) -> None:
        self.set_busy(True)
        self.worker_thread = QtCore.QThread(self)
        self.worker = Worker(fn, *args, **kwargs)
        self.worker.moveToThread(self.worker_thread)
        self.worker_thread.started.connect(self.worker.run)
        self.worker.log.connect(self.append_log)
        self.worker.finished.connect(done)
        self.worker.finished.connect(lambda _: self.worker_thread.quit())
        self.worker.failed.connect(self.worker_failed)
        self.worker.failed.connect(lambda _: self.worker_thread.quit())
        self.worker_thread.finished.connect(lambda: self.set_busy(False))
        self.worker_thread.finished.connect(self.worker.deleteLater)
        self.worker_thread.finished.connect(self.worker_thread.deleteLater)
        self.worker_thread.start()

    def worker_failed(self, tb: str) -> None:
        self.append_log(tb)
        QtWidgets.QMessageBox.critical(self, "Operation failed", tb.splitlines()[-1] if tb else "failed")

    def refresh_models(self, *_: Any) -> None:
        self.models = R.scan_models()
        self.model_combo.blockSignals(True)
        self.model_combo.clear()
        for m in self.models:
            self.model_combo.addItem(m.name, m)
        self.model_combo.blockSignals(False)
        self.model_changed()

    def model_changed(self, *_: Any) -> None:
        self.model = self.model_combo.currentData()
        self.usd_combo.blockSignals(True)
        self.usd_combo.clear()
        if self.model:
            for p in self.model.usd_paths:
                self.usd_combo.addItem(str(p), p)
        self.usd_combo.blockSignals(False)
        self.usd_changed()

    def usd_changed(self, *_: Any) -> None:
        self.saved_ok=False; self._alignment=None; self.geom=None; self.metrics=None
        self.render_btn.setEnabled(False); self.render_one_btn.setEnabled(False)
        self.plotter.clear()
        self.usd_path = self.usd_combo.currentData()
        self.load_joints()
        if self.model and self.usd_path:
            alignment=E.saved_alignment(self.model,self.usd_path)
            if alignment:
                cfg=alignment['session']['params']
                saved=alignment['session']['selected_joint']
                for i,joint in enumerate(self.joints):
                    if (joint['joint_index'],joint['moving_body'])==(saved['joint_index'],saved['moving_body']):
                        self.joint_combo.setCurrentIndex(i); break
                self.params=R.RefineParams.from_scale_and_rigid(cfg['scale'],cfg['rigid_transform'],
                    q_start=cfg['q_start'],q_end=cfg['q_end'],base_value=cfg['base_value'],swapped=cfg['swapped'],angle_unit=cfg.get('angle_unit','deg'))
                for key in ('axis_translation','axis_rotation_deg','axis_center_rotation_deg','dynamic_translation_start',
                            'dynamic_translation_end','dynamic_rotation_deg_start','dynamic_rotation_deg_end'):
                    setattr(self.params,key,np.asarray(cfg.get(key,[0,0,0]),dtype=float))
                self.params.axis_flipped=cfg.get('axis_flipped',False)
                self.params.whole_rigid_gt=cfg.get('whole_rigid_gt',False)
                self.apply_params_to_controls(); self.update_mapping_label()
                self._alignment=alignment; self.saved_ok=True
                self.render_btn.setEnabled(True); self.render_one_btn.setEnabled(True)
                self.append_log('Loaded saved GT: '+str(alignment['gt']))

    def load_joints(self) -> None:
        self.joints = R.load_joint_legend(self.usd_path) if self.usd_path else []
        self.joint_combo.blockSignals(True)
        self.joint_combo.clear()
        for j in self.joints:
            self.joint_combo.addItem(R.joint_display(j), j)
        self.joint_combo.blockSignals(False)
        self.joint_changed()

    def joint_changed(self, *_: Any) -> None:
        self.saved_ok=False; self._alignment=None; self.geom=None; self.metrics=None
        self.render_btn.setEnabled(False); self.render_one_btn.setEnabled(False)
        self.plotter.clear()
        self.joint = self.joint_combo.currentData()
        if self.joint:
            jt = self.joint.get("joint_type")
            step = 0.1 if jt == "r" else 0.001
            self.q_start.setSingleStep(step)
            self.q_end.setSingleStep(step)
            self.apply_q_limits(self.joint)
            self.set_q_defaults_from_limits(self.joint)

    def apply_q_limits(self, source: dict[str, Any]) -> None:
        self.q_start.setRange(-10000.0, 10000.0)
        self.q_end.setRange(-10000.0, 10000.0)

    def set_q_defaults_from_limits(self, source: dict[str, Any]) -> None:
        try:
            low = float(source["low"])
            up = float(source["up"])
        except (KeyError, TypeError, ValueError):
            return
        if not (np.isfinite(low) and np.isfinite(up)):
            return
        self._updating_controls = True
        self.q_start.setValue(float(low))
        self.q_end.setValue(float(up))
        self._updating_controls = False

    def generate_preview(self) -> None:
        if not self.usd_path:
            return
        self.run_worker(R.generate_joint_preview, self.preview_done, self.usd_path)

    def preview_done(self, rows: list[dict[str, Any]]) -> None:
        self.append_log(f"Joint preview ready: {len(rows)} joints")
        self.load_joints()

    def auto_align(self) -> None:
        if not (self.model and self.usd_path and self.joint):
            QtWidgets.QMessageBox.warning(self, "Missing input", "请选择模型、USD 和 joint。")
            return
        self.saved_ok = False
        self._alignment=None
        self.render_one_btn.setEnabled(False)
        self.render_btn.setEnabled(False)
        self.run_worker(
            R.run_v7_auto_initial_guess,
            self.auto_done,
            self.model,
            self.usd_path,
            self.joint,
            q_start=self.q_start.value(),
            q_end=self.q_end.value(),
            swapped=self.swap_cb.isChecked(),
        )

    def auto_done(self, payload: tuple[R.RefineParams, Path, dict[str, Any], dict[str, Any]]) -> None:
        params, probe_dir, meta, detail = payload
        self.params = params
        assert self.model is not None
        try:
            self.geom = R.load_scene_geometry(self.model, probe_dir, meta)
        finally:
            # The probe PLYs have now been loaded into the GUI geometry object.
            # Remove all temporary probe files; persistent outputs remain in sim/.
            import shutil
            shutil.rmtree(probe_dir, ignore_errors=True)
            try:
                probe_dir.parent.rmdir()
            except OSError:
                pass
        self.apply_q_limits(meta)
        self.append_log("V7 auto initial guess loaded.")
        self.append_log(f"auto detail: {detail}")
        self.apply_params_to_controls()
        self.view_buttons["end"].setChecked(True)
        self.update_mapping_label()
        self.refresh_scene()

    def apply_params_to_controls(self) -> None:
        self._updating_controls = True
        self.scale_spin.setValue(float(self.params.scale))
        for sp, v in zip(self.r_spins, self.params.rotation_deg):
            sp.setValue(float(v))
        for sp, v in zip(self.t_spins, self.params.translation):
            sp.setValue(float(v))
        self.q_start.setValue(float(self.params.q_start))
        self.q_end.setValue(float(self.params.q_end))
        for sp, v in zip(self.axis_t_spins, self.params.axis_translation):
            sp.setValue(float(v))
        for sp, v in zip(self.axis_r_spins, self.params.axis_rotation_deg):
            sp.setValue(float(v))
        self.axis_flip_cb.setChecked(bool(self.params.axis_flipped))
        for sp, v in zip(self.axis_center_r_spins, self.params.axis_center_rotation_deg):
            sp.setValue(float(v))
        for sp, v in zip(self.dyn_t_spins["start"], self.params.dynamic_translation_start):
            sp.setValue(float(v))
        for sp, v in zip(self.dyn_r_spins["start"], self.params.dynamic_rotation_deg_start):
            sp.setValue(float(v))
        for sp, v in zip(self.dyn_t_spins["end"], self.params.dynamic_translation_end):
            sp.setValue(float(v))
        for sp, v in zip(self.dyn_r_spins["end"], self.params.dynamic_rotation_deg_end):
            sp.setValue(float(v))
        self.swap_cb.setChecked(bool(self.params.swapped))
        self._updating_controls = False

    def controls_changed(self, *_: Any) -> None:
        if self._updating_controls:
            return
        old = copy.deepcopy(self.params)
        new = copy.deepcopy(self.params)
        new.scale = self.scale_spin.value()
        new.translation = np.asarray([s.value() for s in self.t_spins], dtype=np.float64)
        new.rotation_deg = np.asarray([s.value() for s in self.r_spins], dtype=np.float64)
        new.q_start = self.q_start.value()
        new.q_end = self.q_end.value()
        new.axis_translation = np.asarray([s.value() for s in self.axis_t_spins], dtype=np.float64)
        new.axis_rotation_deg = np.asarray([s.value() for s in self.axis_r_spins], dtype=np.float64)
        new.axis_flipped = self.axis_flip_cb.isChecked()
        new.axis_center_rotation_deg = np.asarray([s.value() for s in self.axis_center_r_spins], dtype=np.float64)
        new.dynamic_translation_start = np.asarray([s.value() for s in self.dyn_t_spins["start"]], dtype=np.float64)
        new.dynamic_rotation_deg_start = np.asarray([s.value() for s in self.dyn_r_spins["start"]], dtype=np.float64)
        new.dynamic_translation_end = np.asarray([s.value() for s in self.dyn_t_spins["end"]], dtype=np.float64)
        new.dynamic_rotation_deg_end = np.asarray([s.value() for s in self.dyn_r_spins["end"]], dtype=np.float64)
        if self.geom is not None and not np.allclose(old.rotation_deg, new.rotation_deg):
            center = self.rotation_center_source()
            if center is not None:
                before = R.apply_global(center.reshape(1, 3), old)[0]
                after = R.apply_global(center.reshape(1, 3), new)[0]
                new.translation = new.translation + (before - after)
                self._updating_controls = True
                for sp, v in zip(self.t_spins, new.translation):
                    sp.setValue(float(v))
                self._updating_controls = False
        self.params = new
        self.saved_ok = False
        self.render_btn.setEnabled(False)
        self.render_one_btn.setEnabled(False)
        self.refresh_scene()

    def rotation_center_source(self) -> np.ndarray | None:
        if not self.geom:
            return None
        mode = self.center_combo.currentText()
        if mode == "world origin":
            return None
        if mode == "selected joint pivot":
            return np.asarray(self.geom.meta["pivot"], dtype=np.float64)
        gt = np.vstack([self.geom.source_static.vertices, self.geom.source_dynamic.vertices])
        bbox_center = 0.5 * (gt.min(axis=0) + gt.max(axis=0))
        if mode == "GT joint axis":
            pivot = np.asarray(self.geom.meta["pivot"], dtype=np.float64)
            axis = np.asarray(self.geom.meta["axis"], dtype=np.float64)
            axis_norm = float(np.linalg.norm(axis))
            if axis_norm < 1e-12:
                return pivot
            axis = axis / axis_norm
            return pivot + axis * float(np.dot(bbox_center - pivot, axis))
        return bbox_center

    def swap_changed(self, checked: bool) -> None:
        if self._updating_controls:
            return
        self.params.swapped = bool(checked)
        self.saved_ok = False
        self.render_btn.setEnabled(False)
        self.render_one_btn.setEnabled(False)
        self.update_mapping_label()
        self.refresh_scene()

    def update_mapping_label(self) -> None:
        s = R.real_label_for_state("start", self.params.swapped)
        e = R.real_label_for_state("end", self.params.swapped)
        self.mapping_label.setText(f"GT start <- REAL {s} | GT end <- REAL {e}")

    def current_view(self) -> str:
        for key, btn in self.view_buttons.items():
            if btn.isChecked():
                return key
        return "end"

    def refresh_scene(self, *_: Any) -> None:
        if not self.geom:
            return
        self.plotter.clear()
        self.plotter.add_axes()
        states = ("start", "end") if self.current_view() == "both" else (self.current_view(),)
        opacity_static = 0.30 if self.transparency.isChecked() else 1.0
        opacity_dyn = 0.65 if self.transparency.isChecked() else 1.0
        style = "wireframe" if self.wireframe.isChecked() else "surface"
        for state_i, state in enumerate(states):
            label = R.real_label_for_state(state, self.params.swapped)
            gt = R.compose_state_arrays(self.geom, self.params, state)
            offset = np.array([0.0, 0.0, 0.0])
            if self.current_view() == "both":
                offset[0] = state_i * self.metrics_diag() * 1.35
            self.add_state_meshes(state, label, gt, offset, style, opacity_static, opacity_dyn)
        if self.show_axis.isChecked():
            pos, neg = R.axis_geometry(self.geom.meta, self.params, self.metrics_diag())
            self.plotter.add_mesh(pv.Line(pos[0], pos[1]), color=AXIS_POS, line_width=5, label="GT joint axis")
            self.plotter.add_mesh(pv.Line(neg[0], neg[1]), color=AXIS_NEG, line_width=5, label="GT joint axis opposite")
        self.plotter.add_legend(size=(0.22, 0.22), bcolor="white", face="rectangle")
        self.plotter.render()
        self.update_metrics()

    def add_state_meshes(
        self,
        state: str,
        label: str,
        gt: dict[str, R.MeshArrays],
        offset: np.ndarray,
        style: str,
        opacity_static: float,
        opacity_dyn: float,
    ) -> None:
        assert self.geom is not None
        def shifted(arr: R.MeshArrays) -> R.MeshArrays:
            return R.MeshArrays(arr.vertices + offset, arr.faces)

        if self.show_static.isChecked():
            self.plotter.add_mesh(pv_mesh(shifted(self.geom.real[f"{label}_static"])), color=REAL_STATIC, opacity=opacity_static, style=style, label="REAL static")
            self.plotter.add_mesh(pv_mesh(shifted(gt["static"])), color=GT_STATIC, opacity=opacity_static, style=style, label="GT static")
        if self.show_dynamic.isChecked():
            self.plotter.add_mesh(pv_mesh(shifted(self.geom.real[f"{label}_dynamic"])), color=REAL_DYNAMIC, opacity=opacity_dyn, style=style, label="REAL dynamic")
            self.plotter.add_mesh(pv_mesh(shifted(gt["dynamic"])), color=GT_DYNAMIC, opacity=opacity_dyn, style=style, label="GT dynamic")
        if self.show_whole.isChecked():
            self.plotter.add_mesh(pv_mesh(shifted(self.geom.real[f"{label}_whole"])), color=REAL_WHOLE, opacity=0.18 if self.transparency.isChecked() else 0.55, style=style, label="REAL whole")
            self.plotter.add_mesh(pv_mesh(shifted(gt["whole"])), color=GT_WHOLE, opacity=0.18 if self.transparency.isChecked() else 0.55, style=style, label="GT whole")
        if self.current_view() == "both":
            center = offset + np.array([0, 0, self.metrics_diag() * 0.55])
            self.plotter.add_point_labels([center], [state.upper()], font_size=18, text_color="black", shape_opacity=0.25)

    def metrics_diag(self) -> float:
        if self.metrics:
            return float(self.metrics.get("diag", 1.0))
        if self.geom:
            return R.bbox_diag(np.vstack([self.geom.real["start_whole"].vertices, self.geom.real["end_whole"].vertices]))
        return 1.0

    def update_metrics(self) -> None:
        if not self.geom:
            return
        self.metrics = R.compute_metrics(self.geom, self.params)
        self.metrics_text.setPlainText(R.format_metrics(self.metrics))

    def fit_all(self) -> None:
        self.plotter.reset_camera()

    def reset_camera(self) -> None:
        self.plotter.reset_camera()

    def screenshot(self) -> None:
        if not self.model:
            return
        out = self.model.model_dir / "sim" / "screenshots"
        out.mkdir(parents=True, exist_ok=True)
        path = out / f"overlay_{self.current_view()}.png"
        self.plotter.screenshot(str(path))
        self.append_log(f"Screenshot: {path}")

    def fit_q(self, state: str) -> None:
        if not self.geom:
            return
        self.run_worker(R.optimize_single_q, lambda q: self.fit_q_done(state, q), self.geom, copy.deepcopy(self.params), state)

    def fit_q_done(self, state: str, q: float) -> None:
        if state == "start":
            self.q_start.setValue(float(q))
        else:
            self.q_end.setValue(float(q))
        self.refresh_scene()

    def refine_all(self) -> None:
        if not self.geom:
            return
        self.run_worker(R.refine_all_params, self.refine_all_done, self.geom, copy.deepcopy(self.params))

    def refine_all_done(self, params: R.RefineParams) -> None:
        self.params = params
        self.saved_ok=False
        self.render_btn.setEnabled(False); self.render_one_btn.setEnabled(False)
        self.apply_params_to_controls()
        self.refresh_scene()

    def save_gt(self) -> None:
        if not (self.model and self.usd_path and self.joint and self.geom):
            QtWidgets.QMessageBox.warning(self, "Missing input", "请先完成 V7 自动对齐或加载 probe。")
            return
        self.update_metrics()
        self.run_worker(
            E.save_refined_gt,
            self.save_done,
            self.model,
            self.usd_path,
            self.joint,
            copy.deepcopy(self.params),
            copy.deepcopy(self.metrics),
            frames=settings.CONFIG['frames_per_state'],
        )

    def save_done(self, session: dict[str, Any]) -> None:
        self._alignment=E.saved_alignment(self.model,self.usd_path)
        self.saved_ok = True
        self.render_btn.setEnabled(True)
        self.render_one_btn.setEnabled(True)
        self.append_log(f"Session: {session.get('gt')}")
        if session.get("disk_metrics"):
            self.metrics_text.setPlainText(R.format_metrics(session["disk_metrics"]))
            self.append_log("Disk metrics:")
            self.append_log(R.format_metrics(session["disk_metrics"]))
        self.view_buttons["end"].setChecked(True)
        self.refresh_scene()
        QtWidgets.QMessageBox.information(self, "Saved", "Refined GT saved and checked.")

    def render_gt(self, checked=False, *, frames=None) -> None:
        if not (self.model and self.saved_ok):
            return
        self.run_worker(E.render_refined_gt, self.render_done, self.model, alignment=self._alignment,frames=frames)

    def render_done(self, output: Path) -> None:
        QtWidgets.QMessageBox.information(self, "Render", f'Render complete:\n{output}/start/train/rgba\n{output}/end/train/rgba')

    def closeEvent(self,event):
        try:
            if self.worker_thread and self.worker_thread.isRunning():
                event.ignore(); return
        except RuntimeError:
            pass
        super().closeEvent(event)


def main() -> int:
    pv.global_theme.allow_empty_mesh = True
    app = QtWidgets.QApplication([sys.argv[0]])
    win = MainWindow()
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
