"""Operator recordings and the active calibration survive CoRig restarts, per Pi address."""
import hashlib
import json
import os
import sqlite3
import uuid
from pathlib import Path
from contextlib import closing

from .weighing import TORQUE_BASIS, fit


class Records:
    def __init__(self, host, path=None):
        self.host = host
        self.path = path or (Path(os.environ.get('LOCALAPPDATA', Path.home())) / 'CoRig' / '夹持称重' / 'samples.sqlite3')

    def connect(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        db = sqlite3.connect(self.path, timeout=2)
        db.execute('CREATE TABLE IF NOT EXISTS trials (id INTEGER PRIMARY KEY, host TEXT NOT NULL, data TEXT NOT NULL)')
        db.execute('CREATE TABLE IF NOT EXISTS calibration_400g (host TEXT PRIMARY KEY, data TEXT NOT NULL)')
        return db

    def trials(self):
        if not self.path.exists():
            return []
        with closing(self.connect()) as db:
            return [dict(json.loads(data), id=rid, token=hashlib.sha256(data.encode()).hexdigest())
                    for rid, data in db.execute('SELECT id,data FROM trials WHERE host=? ORDER BY id', (self.host,))]

    def model(self):
        """Rebuild previously active legacy presets once from their saved raw trials."""
        if not self.path.exists():
            return {}
        with closing(self.connect()) as db, db:
            db.execute('BEGIN IMMEDIATE')
            row = db.execute('SELECT data FROM calibration_400g WHERE host=?', (self.host,)).fetchone()
            models = json.loads(row[0]) if row else {}
            legacy = {pose for pose, model in models.items() if 'torque_basis' not in model}
            if legacy:
                rows = db.execute('SELECT data FROM trials WHERE host=? ORDER BY id', (self.host,))
                trials = [json.loads(raw) for raw, in rows]
                rebuilt = fit([trial for trial in trials if str(trial['pose']) in legacy])
                if rebuilt:
                    models.update(rebuilt)
                    db.execute('UPDATE calibration_400g SET data=? WHERE host=?',
                               (json.dumps(models, allow_nan=False), self.host))
            return {p: m for p, m in models.items() if m.get('torque_basis') == TORQUE_BASIS}

    def save_trial(self, record):
        with closing(self.connect()) as db, db:
            data = json.dumps(dict(record, capture_uuid=uuid.uuid4().hex), allow_nan=False)
            cursor = db.execute('INSERT INTO trials(host,data) VALUES(?,?)', (self.host, data))
            return cursor.lastrowid, hashlib.sha256(data.encode()).hexdigest()

    def calibrate(self):
        """Fit the current committed samples in the same transaction as publishing the model."""
        with closing(self.connect()) as db, db:
            db.execute('BEGIN IMMEDIATE')
            rows = db.execute('SELECT data FROM trials WHERE host=? ORDER BY id', (self.host,))
            models = fit([json.loads(data) for data, in rows])
            if models:
                db.execute('INSERT OR REPLACE INTO calibration_400g VALUES(?,?)',
                           (self.host, json.dumps(models, allow_nan=False)))
            return models

    def delete_trial(self, rid, token):
        """Delete exactly the displayed row and invalidate its preset's calibration atomically."""
        with closing(self.connect()) as db, db:
            db.execute('BEGIN IMMEDIATE')
            row = db.execute('SELECT data FROM trials WHERE host=? AND id=?', (self.host, rid)).fetchone()
            if not row or hashlib.sha256(row[0].encode()).hexdigest() != token:
                return False
            trial = json.loads(row[0])
            db.execute('DELETE FROM trials WHERE host=? AND id=?', (self.host, rid))
            if trial['label'] in (0, 400):
                saved = db.execute('SELECT data FROM calibration_400g WHERE host=?', (self.host,)).fetchone()
                if saved:
                    models = json.loads(saved[0])
                    if models.pop(str(trial['pose']), None) is not None:
                        db.execute('UPDATE calibration_400g SET data=? WHERE host=?',
                                   (json.dumps(models, allow_nan=False), self.host))
            return True
