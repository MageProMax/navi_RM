#!/usr/bin/env python3
"""Filter a saved PCD by height above a measured tilted floor, preserving fields."""
import argparse
import json
import math
import shutil
from pathlib import Path

import numpy as np
import yaml

from sync_pcd_from_map_edit import digest, read_binary_pcd, write_binary_pcd


def height_selection(points, plane, minimum=.1, maximum=None):
    coefficients = [float(plane[k]) for k in ('a', 'b', 'c_m')]
    if not all(math.isfinite(v) for v in coefficients+[minimum]):
        raise ValueError('Ground plane and minimum height must be finite')
    if maximum is not None and (not math.isfinite(maximum) or maximum < minimum):
        raise ValueError('Maximum height must be finite and at least the minimum')
    x, y, z = [points[k].astype(np.float64) for k in ('x', 'y', 'z')]
    a, b, c = coefficients
    heights = z-a*x-b*y-c
    finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    keep = finite & (heights >= minimum)
    if maximum is not None:
        keep &= heights <= maximum
    return keep, heights, finite


def filter_map(source, plane_file, output, minimum=.1, maximum=None):
    source, plane_file, output = [Path(p).resolve() for p in (source, plane_file, output)]
    if output == source or (output.exists() and any(output.iterdir())):
        raise ValueError('Use a new output directory to preserve the input map')
    plane = yaml.safe_load(plane_file.read_text())
    header, points = read_binary_pcd(source/'map.pcd')
    keep, heights, finite = height_selection(points, plane, minimum, maximum)
    if not keep.any():
        raise ValueError('Height selection would remove the entire cloud')
    source_hash = digest(source/'map.pcd')
    output.mkdir(parents=True, exist_ok=True)
    write_binary_pcd(output/'map.pcd', header, points[keep])
    for name in ('map.pgm', 'map.yaml', 'start_pose.env', 'view_map.launch.py', 'view_map.rviz'):
        if (source/name).is_file():
            shutil.copy2(source/name, output/name)
    shutil.copy2(plane_file, output/'ground_plane.yaml')
    if (source/'edit_metadata.json').is_file():
        shutil.copy2(source/'edit_metadata.json', output/'upstream_edit_metadata.json')
    _, saved = read_binary_pcd(output/'map.pcd')
    if saved.tobytes() != points[keep].tobytes():
        raise RuntimeError('Retained point records changed')
    saved_keep, _, _ = height_selection(saved, plane, minimum, maximum)
    if not saved_keep.all() or digest(source/'map.pcd') != source_hash:
        raise RuntimeError('Height verification or source preservation failed')
    metadata = {
        'source_dir': str(source), 'source_pcd_sha256': source_hash,
        'output_pcd_sha256': digest(output/'map.pcd'),
        'plane': {k: float(plane[k]) for k in ('a', 'b', 'c_m')},
        'height_definition': 'vertical height z - (a*x + b*y + c_m), in metres',
        'minimum_height_m': minimum, 'maximum_height_m': maximum,
        'input_points': len(points), 'retained_points': len(saved),
        'removed_ground_and_below_points': int((finite & (heights < minimum)).sum()),
        'removed_high_points': int((finite & (heights > maximum)).sum()) if maximum is not None else 0,
        'removed_nonfinite_points': int((~finite).sum()),
        'retained_point_bytes_verified': True, 'source_pcd_preserved': True,
        'pgm_unchanged': (source/'map.pgm').read_bytes() == (output/'map.pgm').read_bytes(),
        'coordinates_modified': False,
    }
    (output/'height_filter_metadata.json').write_text(json.dumps(metadata, indent=2)+'\n')
    print(json.dumps(metadata, indent=2))
    return metadata


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir', type=Path, required=True)
    parser.add_argument('--plane-config', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--min-height', type=float, default=.1)
    parser.add_argument('--max-height', type=float)
    args = parser.parse_args()
    filter_map(args.source_dir, args.plane_config, args.output_dir, args.min_height, args.max_height)
