#!/usr/bin/env python3
"""Apply a PGM erasure mask to a binary PCD without losing point fields.

Changed pixels with lower occupancy probability are erasures once they are no
longer occupied. This includes white paint over previously free cells. Pixels
still classified as occupied at antialiased edges retain their PCD points.
All heights are removed unless --z-min/--z-max restrict the selection.
"""
import argparse
import hashlib
import json
import math
import shutil
from pathlib import Path

import numpy as np
from PIL import Image
import yaml


def read_binary_pcd(path):
    header = []
    values = {}
    with Path(path).open('rb') as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('PCD has no DATA header')
            header.append(line)
            words = line.decode('ascii').strip().split()
            if not words or words[0].startswith('#'):
                continue
            values[words[0]] = words[1:]
            if words[0] == 'DATA':
                break
        if values['DATA'] != ['binary']:
            raise ValueError('This tool requires DATA binary PCD; compressed/ASCII inputs are not supported')
        fields = values['FIELDS']
        sizes = list(map(int, values['SIZE']))
        counts = list(map(int, values.get('COUNT', ['1'] * len(fields))))
        types = values['TYPE']
        if not len(fields) == len(sizes) == len(counts) == len(types):
            raise ValueError('Invalid PCD field definitions')
        definitions = []
        used = set()
        for index, (name, size, kind, count) in enumerate(zip(fields, sizes, types, counts)):
            code = {'F': 'f', 'I': 'i', 'U': 'u'}.get(kind)
            if code is None or count < 1:
                raise ValueError('Unsupported PCD field type/count')
            unique = name if name not in used else f'field_{index}_{name}'
            used.add(unique)
            definitions.append((unique, '<' + code + str(size), (count,)) if count > 1
                               else (unique, '<' + code + str(size)))
        dtype = np.dtype(definitions)
        count = int(values.get('POINTS', [str(int(values['WIDTH'][0]) * int(values['HEIGHT'][0]))])[0])
        payload = stream.read()
    if len(payload) != count * dtype.itemsize:
        raise ValueError('PCD payload size does not match its header')
    points = np.frombuffer(payload, dtype=dtype)
    for axis in ['x', 'y', 'z']:
        if axis not in fields or points[axis].ndim != 1:
            raise ValueError('PCD requires scalar x/y/z fields')
    return header, points


def write_binary_pcd(path, header, points):
    replacements = {'WIDTH': str(len(points)), 'HEIGHT': '1', 'POINTS': str(len(points))}
    with Path(path).open('wb') as stream:
        for line in header:
            words = line.decode('ascii').strip().split()
            key = words[0] if words else ''
            stream.write((key + ' ' + replacements[key] + '\n').encode('ascii')
                         if key in replacements else line)
        stream.write(points.tobytes())


def image_probability(image, negate):
    return image.astype(np.float64) / 255 if negate else (255 - image.astype(np.float64)) / 255


def erasure_mask(original, edited, config):
    if original.shape != edited.shape or original.ndim != 2:
        raise ValueError('Original and edited maps must have identical grayscale dimensions')
    if config.get('mode', 'trinary') != 'trinary':
        raise ValueError('Only trinary occupancy maps are supported')
    old = image_probability(original, config.get('negate', 0))
    new = image_probability(edited, config.get('negate', 0))
    old_occupied = old > config['occupied_thresh']
    new_occupied = new > config['occupied_thresh']
    if np.any(new_occupied & ~old_occupied):
        raise ValueError('Edited map adds obstacles; 2-D paint cannot supply matching 3-D geometry')
    return (new < old) & ~new_occupied


def select_points(points, mask, config, z_min=None, z_max=None):
    resolution = float(config['resolution'])
    ox, oy, yaw = map(float, config['origin'])
    if not resolution > 0 or not all(math.isfinite(v) for v in [resolution, ox, oy, yaw]):
        raise ValueError('Invalid map resolution or origin')
    if z_min is not None and not math.isfinite(z_min):
        raise ValueError('Invalid z-min')
    if z_max is not None and not math.isfinite(z_max):
        raise ValueError('Invalid z-max')
    if z_min is not None and z_max is not None and z_min > z_max:
        raise ValueError('z-min exceeds z-max')
    height, width = mask.shape
    result = np.zeros(len(points), dtype=bool)
    indices = np.flatnonzero(np.isfinite(points['x']) & np.isfinite(points['y']))
    dx = points['x'][indices].astype(np.float64) - ox
    dy = points['y'][indices].astype(np.float64) - oy
    c, s = math.cos(yaw), math.sin(yaw)
    col = np.floor((c * dx + s * dy) / resolution).astype(np.int64)
    row = height - 1 - np.floor((-s * dx + c * dy) / resolution).astype(np.int64)
    inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
    result[indices[inside]] = mask[row[inside], col[inside]]
    if z_min is not None:
        result &= points['z'] >= z_min
    if z_max is not None:
        result &= points['z'] <= z_max
    return result


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def sync(source_dir, edited_image, output_dir, z_min=None, z_max=None, original_image=None):
    source_dir, edited_image, output_dir = map(lambda p: Path(p).resolve(),
                                              [source_dir, edited_image, output_dir])
    if output_dir in [source_dir, edited_image.parent]:
        raise ValueError('Use a separate output directory to preserve the inputs')
    if output_dir.exists() and any(output_dir.iterdir()):
        raise ValueError('Output directory must be new or empty')
    config_path = source_dir / 'map.yaml'
    config = yaml.safe_load(config_path.read_text())
    original_image = ((source_dir / config['image']) if original_image is None
                      else Path(original_image).resolve())
    with Image.open(original_image) as image:
        if image.mode != 'L':
            raise ValueError('Original map must be 8-bit grayscale')
        original = np.array(image)
    with Image.open(edited_image) as image:
        if image.mode != 'L':
            raise ValueError('Edited map must be 8-bit grayscale')
        edited = np.array(image)
    mask = erasure_mask(original, edited, config)
    header, points = read_binary_pcd(source_dir / 'map.pcd')
    removed = select_points(points, mask, config, z_min, z_max)
    if removed.all():
        raise ValueError('Selection would remove the entire cloud')
    output_dir.mkdir(parents=True, exist_ok=True)
    write_binary_pcd(output_dir / 'map.pcd', header, points[~removed])
    shutil.copy2(edited_image, output_dir / 'map.pgm')
    Image.fromarray(original).save(output_dir / 'map_before_edit.pgm')
    output_config = dict(config, image='map.pgm')
    (output_dir / 'map.yaml').write_text(yaml.safe_dump(output_config, sort_keys=False))
    if (source_dir / 'start_pose.env').is_file():
        shutil.copy2(source_dir / 'start_pose.env', output_dir / 'start_pose.env')
    Image.fromarray(mask.astype(np.uint8) * 255).save(output_dir / 'erase_mask.png')
    preview = np.repeat(original[:, :, None], 3, axis=2)
    preview[mask] = [255, 64, 64]
    Image.fromarray(preview).save(output_dir / 'edit_comparison.png')
    _, saved = read_binary_pcd(output_dir / 'map.pcd')
    if saved.tobytes() != points[~removed].tobytes():
        raise RuntimeError('Saved PCD changed retained point fields')
    if select_points(saved, mask, config, z_min, z_max).any():
        raise RuntimeError('Saved PCD still contains selected points')
    metadata = {
        'source_dir': str(source_dir), 'edited_image': str(edited_image),
        'original_image': str(original_image), 'baseline_copy': 'map_before_edit.pgm',
        'source_pcd_sha256': digest(source_dir / 'map.pcd'),
        'source_pgm_sha256': digest(original_image),
        'edited_pgm_sha256': digest(edited_image),
        'output_pcd_sha256': digest(output_dir / 'map.pcd'),
        'image_width': int(original.shape[1]), 'image_height': int(original.shape[0]),
        'changed_pixels': int((original != edited).sum()),
        'erase_mask_pixels': int(mask.sum()),
        'input_points': len(points), 'removed_points': int(removed.sum()),
        'retained_points': len(saved), 'z_min': z_min, 'z_max': z_max,
        'height_selection': 'all heights' if z_min is None and z_max is None else 'bounded',
        'mask_policy': 'decreased occupancy probability, edited pixel no longer occupied; includes repainted free cells',
        'retained_point_bytes_verified': True, 'remaining_selected_points': 0,
        'raw_patches_modified': False,
    }
    (output_dir / 'edit_metadata.json').write_text(json.dumps(metadata, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(metadata, indent=2, ensure_ascii=False))
    return metadata


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir', type=Path, required=True)
    parser.add_argument('--edited-image', type=Path, required=True)
    parser.add_argument('--original-image', type=Path,
                        help='Unedited baseline when the source PGM was overwritten')
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--z-min', type=float)
    parser.add_argument('--z-max', type=float)
    args = parser.parse_args()
    sync(args.source_dir, args.edited_image, args.output_dir, args.z_min, args.z_max, args.original_image)
