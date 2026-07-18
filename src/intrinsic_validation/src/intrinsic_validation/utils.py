from __future__ import division, print_function

import csv
import errno
import json
import os

import cv2
import numpy as np
import yaml


def ensure_dir(path):
    try:
        os.makedirs(path)
    except OSError as exc:
        if exc.errno != errno.EEXIST:
            raise
    return path


def to_serializable(obj):
    """Recursively converts numpy scalars/arrays (and anything holding
    them) into plain Python types so they can be dumped as YAML/JSON."""
    if isinstance(obj, dict):
        return dict((k, to_serializable(v)) for k, v in obj.items())
    if isinstance(obj, (list, tuple)):
        return [to_serializable(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return to_serializable(obj.tolist())
    if isinstance(obj, (np.floating,)):
        return float(obj)
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, (np.bool_,)):
        return bool(obj)
    return obj


def save_yaml(path, data):
    with open(path, 'w') as f:
        yaml.safe_dump(to_serializable(data), f, default_flow_style=False)


def save_json(path, data):
    with open(path, 'w') as f:
        json.dump(to_serializable(data), f, indent=2, sort_keys=True)


def save_csv(path, fieldnames, rows):
    with open(path, 'wb' if _py2() else 'w') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def _py2():
    import sys
    return sys.version_info[0] == 2


def save_image(path, image):
    cv2.imwrite(path, image)


def timestamp_str(ros_time=None):
    import time
    if ros_time is not None:
        return '%.6f' % ros_time.to_sec()
    return time.strftime('%Y%m%d_%H%M%S')


def session_timestamp():
    import time
    return time.strftime('%Y%m%d_%H%M%S')
