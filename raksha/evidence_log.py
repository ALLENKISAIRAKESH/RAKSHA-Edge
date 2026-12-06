import os
import sqlite3
import threading
import time


class EvidenceLogger:
    """
    Lightweight local SQLite + JPEG snapshot logger for mission events and
    detected survivor alerts (using Python's built-in sqlite3).
    """

    def __init__(self, base_dir=None):
        root = base_dir or os.path.dirname(os.path.abspath(__file__))
        self.data_dir = os.path.join(root, "data")
        self.snap_dir = os.path.join(self.data_dir, "snapshots")
        os.makedirs(self.snap_dir, exist_ok=True)
        self.db_path = os.path.join(self.data_dir, "raksha_events.db")
        self._lock = threading.Lock()
        self._conn = sqlite3.connect(self.db_path, check_same_thread=False)
        self._conn.execute(
            """
            CREATE TABLE IF NOT EXISTS events (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                created_at REAL NOT NULL,
                event_type TEXT NOT NULL,
                decision TEXT NOT NULL,
                distance_cm REAL,
                tilt_degrees REAL,
                human_count INTEGER DEFAULT 0,
                snapshot_file TEXT
            )
            """
        )
        self._conn.commit()

    def log_event(
        self,
        event_type,
        decision,
        distance_cm=None,
        tilt_degrees=None,
        human_count=0,
        jpeg_bytes=None,
    ):
        ts = time.time()
        snap_name = None
        if jpeg_bytes:
            snap_name = "evt_{}_{}.jpg".format(int(ts * 1000), event_type.lower())
            snap_path = os.path.join(self.snap_dir, snap_name)
            try:
                with open(snap_path, "wb") as f:
                    f.write(jpeg_bytes)
            except Exception:
                snap_name = None

        with self._lock:
            self._conn.execute(
                """
                INSERT INTO events (created_at, event_type, decision, distance_cm, tilt_degrees, human_count, snapshot_file)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                (ts, event_type, decision, distance_cm, tilt_degrees, int(human_count or 0), snap_name),
            )
            self._conn.commit()
        return snap_name

    def recent_events(self, limit=15):
        with self._lock:
            cur = self._conn.execute(
                """
                SELECT id, created_at, event_type, decision, distance_cm, tilt_degrees, human_count, snapshot_file
                FROM events
                ORDER BY id DESC
                LIMIT ?
                """,
                (int(limit),),
            )
            rows = cur.fetchall()
        return [
            {
                "id": r[0],
                "created_at": r[1],
                "event_type": r[2],
                "decision": r[3],
                "distance_cm": r[4],
                "tilt_degrees": r[5],
                "human_count": r[6],
                "snapshot_file": r[7],
            }
            for r in rows
        ]

    def close(self):
        with self._lock:
            try:
                self._conn.close()
            except Exception:
                pass
