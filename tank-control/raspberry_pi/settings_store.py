"""Drive settings the phone app can change while the tank runs, saved to JSON.

The file keeps the same shape as settings.example.json:
    {"drive": {...DriveConfig fields}, "autonomy": {...AutonomyConfig fields}}
Only the "drive" part is edited here; "autonomy" is kept as it was.
"""
from __future__ import annotations

import json
from pathlib import Path
import threading

from .differential_drive import DifferentialDrive


class SettingsStore:
    def __init__(self, drive: DifferentialDrive, path: str | Path | None = None, log=print):
        self.drive = drive
        self.path = Path(path) if path else None
        self.log = log
        self._lock = threading.Lock()

    def get(self) -> dict:
        return self.drive.cfg.to_dict()

    def set(self, changes: dict) -> dict:
        if not isinstance(changes, dict):
            raise ValueError("settings must be a JSON object")
        with self._lock:
            new_cfg = self.drive.cfg.updated(changes)   # raises ValueError if invalid
            self.drive.cfg = new_cfg
            self._save()
        self.log(f"SETTINGS changed: {changes}")
        return self.get()

    def _save(self):
        if self.path is None:
            return
        data = {}
        if self.path.exists():
            try:
                data = json.loads(self.path.read_text())
            except ValueError:
                data = {}
        data["drive"] = self.drive.cfg.to_dict()
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(data, indent=2) + "\n")
        tmp.replace(self.path)
