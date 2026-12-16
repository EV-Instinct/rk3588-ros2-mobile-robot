from pathlib import Path
import sqlite3
import tempfile
import unittest

from tools.audit import bag, files, summarize


class Audit(unittest.TestCase):
    def test_no_intervals(self):
        for data in ([], [20], [20, 20]):
            self.assertIsNone(summarize(data)["hz"])

    def test_record_times(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bag.db3"
            db = sqlite3.connect(path)
            db.executescript("""
                CREATE TABLE topics(id INTEGER,name TEXT,type TEXT);
                CREATE TABLE messages(topic_id INTEGER,timestamp INTEGER);
                INSERT INTO topics VALUES(1,'/scan','LaserScan'),(2,'/odom','Odometry');
                INSERT INTO messages VALUES(1,200000000),(1,0),(1,100000000);
            """)
            db.commit()
            db.close()
            result = bag(path)
            self.assertEqual(result["/scan"]["LaserScan"]["hz"], 10)
            self.assertEqual(result["/scan"]["LaserScan"]["p95_gap_ms"], 100)
            self.assertEqual(result["/odom"]["Odometry"]["messages"], 0)

    def test_map_files(self):
        with tempfile.TemporaryDirectory() as folder:
            prefix = Path(folder) / "demo.v1"
            for ext in (".yaml", ".pgm", ".posegraph"):
                Path(str(prefix)+ext).write_bytes(b"x")
            data = Path(str(prefix)+".data")
            data.touch()
            self.assertTrue(files(prefix)["raster_pair"])
            self.assertFalse(files(prefix)["graph_pair"])
            data.write_bytes(b"x")
            self.assertTrue(files(prefix)["graph_pair"])
