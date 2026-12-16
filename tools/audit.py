"""Inspect one closed ROS 2 SQLite bag segment or one map prefix, read-only."""
import argparse
import json
import math
from pathlib import Path
import sqlite3


def summarize(times):
    previous = first = last = None
    count = repeats = 0
    gaps = []
    for t in times:
        if first is None:
            first = t
        if previous is not None:
            gaps.append(t - previous)
            repeats += t == previous
        last = previous = t
        count += 1
    gaps.sort()
    return dict(messages=count, repeated_receive_times=repeats,
                hz=round((count-1)*1e9/(last-first), 3) if count and last > first else None,
                p95_gap_ms=round(gaps[math.ceil(.95*len(gaps))-1]/1e6, 3) if gaps else None)


def bag(path):
    result = {}
    db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
    try:
        for name, kind in db.execute("SELECT DISTINCT name, type FROM topics ORDER BY name"):
            query = """SELECT m.timestamp FROM messages m JOIN topics t ON m.topic_id=t.id
                       WHERE t.name=? AND t.type=? ORDER BY m.timestamp"""
            result.setdefault(name, {})[kind] = summarize(row[0] for row in db.execute(query, (name, kind)))
    finally:
        db.close()
    return result


def files(prefix):
    sizes = {}
    for suffix in (".yaml", ".pgm", ".posegraph", ".data"):
        path = prefix.parent / (prefix.name + suffix)
        sizes[suffix] = path.stat().st_size if path.is_file() and not path.is_symlink() else 0
    return dict(bytes=sizes, raster_pair=bool(sizes[".yaml"] and sizes[".pgm"]),
                graph_pair=bool(sizes[".posegraph"] and sizes[".data"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=["bag", "map"])
    parser.add_argument("path", type=Path)
    args = parser.parse_args()
    print(json.dumps((bag if args.kind == "bag" else files)(args.path), indent=2))
