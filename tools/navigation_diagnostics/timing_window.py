"""Export telemetry around an alert. Spy stamps are callback entry, not NIC RX."""
import argparse
from collections import defaultdict
import csv
from pathlib import Path
import sqlite3
import struct

import numpy as np


def compare(records, callbacks, reference):
    """Match header time to a single callback, tolerating float epoch rounding."""
    rx = {round(stamp, 5): received for received, stamp, *_ in callbacks}
    rows = []
    for stamp, spy in records:
        cb = rx.get(round(stamp, 5), np.nan)
        times = (stamp-reference, spy-reference, cb-reference, spy-stamp, cb-spy)
        rows.append(tuple(round(x*1000, 4) if np.isfinite(x) else '' for x in times))
    return rows


def read_window(path, ref):
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    data = defaultdict(list)
    db = sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True)
    try:
        query = """select t.name,m.timestamp,
            substr(m.data,1,case when t.name='/tf' then length(m.data) else 12 end)
            from messages m join topics t on t.id=m.topic_id
            where m.timestamp between ? and ? and t.name in
            ('/tf','/livox/lidar','/livox/imu','/aft_mapped_to_init','/odometry',
             '/serial/gimbal_joint_state','/livox/imu_rotated','/lidar_odometry')
            order by m.id"""
        for topic, ns, blob in db.execute(query, (int((ref-2)*1e9), int((ref+.3)*1e9))):
            if topic == '/tf':
                for tr in deserialize_message(blob, TFMessage).transforms:
                    stamp = tr.header.stamp
                    key = tr.header.frame_id+'>'+tr.child_frame_id
                    data[key].append((stamp.sec+stamp.nanosec*1e-9, ns*1e-9))
            else:
                if blob[:2] != b'\x00\x01':
                    raise ValueError('expected little-endian CDR')
                sec, nsec = struct.unpack_from('<iI', blob, 4)
                data[topic].append((sec+nsec*1e-9, ns*1e-9))
    finally:
        db.close()
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--epoch', type=float, help='default: time from alert file')
    args = parser.parse_args()
    root = args.folder
    t = args.epoch if args.epoch is not None else float((root/'alert').read_text())
    path, = (root/'bag').glob('*.db3')
    data = read_window(path, t)
    keys = {'/livox/lidar': 'scan', 'odom>base_footprint': 'cb_tf',
            '/aft_mapped_to_init': 'cb_lio', '/odometry': 'cb_base',
            '/lidar_odometry': 'cb_lidar'}
    with np.load(root/'samples.npz') as samples, args.output.open('x') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['topic', 'header_rel_ms', 'spy_rel_ms', 'monitor_rel_ms',
                         'spy_age_ms', 'monitor_minus_spy_ms'])
        for name, records in data.items():
            callbacks = samples.get(keys.get(name, ''), [])
            for row in compare(records, callbacks, t):
                writer.writerow([name, *row])


if __name__ == '__main__':
    main()
