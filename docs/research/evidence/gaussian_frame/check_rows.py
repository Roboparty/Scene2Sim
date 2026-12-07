"""Audit final PLYs independently of Scene2Sim. Requires NumPy, SciPy and plyfile."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from plyfile import PlyData
from scipy.spatial.transform import Rotation


def fields(vertices, names):
    return np.column_stack([vertices[name] for name in names]).astype(np.float64)


def covariances(vertices):
    q = fields(vertices, [f"rot_{k}" for k in (1, 2, 3, 0)])
    principal_variances = np.exp(2 * fields(vertices, [f"scale_{k}" for k in range(3)]))
    Q = Rotation.from_quat(q).as_matrix()
    return (Q * principal_variances[:, None, :]) @ Q.transpose(0, 2, 1)


def match_ordered(source_keys, dest_keys, reverse=False):
    # A background is an order-preserving subset. Bidirectional matches prove
    # identity even for coincident centers as long as both source indices agree.
    if reverse:
        source_keys, dest_keys = source_keys[::-1], dest_keys[::-1]
    haystack = source_keys.tobytes()
    width = source_keys.dtype.itemsize
    cursor = 0
    indices = np.empty(len(dest_keys), dtype=int)
    for index, key in enumerate(dest_keys):
        needle = key.tobytes()
        offset = haystack.find(needle, cursor)
        while offset >= 0 and offset % width:
            offset = haystack.find(needle, offset + 1)
        if offset < 0:
            raise ValueError(f"Output row {index} has no ordered source match (reverse={reverse})")
        indices[index] = offset // width
        cursor = offset + width
    return len(source_keys) - 1 - indices[::-1] if reverse else indices


def audit(package):
    scene = json.loads((package / 'scene.json').read_text())
    manifest = json.loads((package / 'manifest.json').read_text())
    path = Path(scene['source']['path'])
    rel = scene['background']['gaussian_ply']
    ply = package / rel
    input_sha = hashlib.file_digest(path.open('rb'), 'sha256').hexdigest()
    ply_sha = hashlib.file_digest(ply.open('rb'), 'sha256').hexdigest()
    assert input_sha == scene['source']['sha256'] == manifest['source']['inputs'][0]['sha256']
    assert ply_sha == next(row['sha256'] for row in manifest['files'] if row['path'] == rel)
    alignment = scene['source']['support_alignment']
    R = np.array(alignment['rotation_to_zup'])
    t = np.array(alignment['translation_m'])
    s = alignment['scale_factor']
    raw = PlyData.read(path)['vertex'].data
    out = PlyData.read(ply)['vertex'].data
    expected_xyz = ((fields(raw, 'xyz') * s) @ R.T + t).astype('<f4')
    actual_xyz = fields(out, 'xyz').astype('<f4')
    src_keys = np.ascontiguousarray(expected_xyz).view('V12').ravel()
    dst_keys = np.ascontiguousarray(actual_xyz).view('V12').ravel()
    earliest = match_ordered(src_keys, dst_keys)
    latest = match_ordered(src_keys, dst_keys, reverse=True)
    known = earliest == latest
    ids = np.flatnonzero(known)
    errors = []
    for start in range(0, len(ids), 32768):
        dest = ids[start:start + 32768]
        expected = s**2 * R @ covariances(raw[earliest[dest]]) @ R.T
        actual = covariances(out[dest])
        errors.extend(np.linalg.norm(expected-actual, axis=(1, 2)) / np.linalg.norm(expected, axis=(1, 2)))
    errors = np.array(errors)
    sample = np.linspace(0, len(raw)-1, 20001, dtype=int)
    selected = np.isin(earliest[ids], sample)
    def stats(x):
        return dict(paired=len(x), within_1pct=int((x < .01).sum()), median=float(np.median(x)),
                    max=float(np.max(x)))
    return dict(package=str(package), source_sha256=input_sha, ply_sha256=ply_sha,
                manifest_sha256=hashlib.sha256((package/'manifest.json').read_bytes()).hexdigest(),
                gaussian_frame=manifest['background']['gaussian_frame'], source_rows=len(raw),
                background_rows=len(out), ambiguous_rows=int((~known).sum()), all_pairs=stats(errors),
                sampled=20001, sampled_pairs=stats(errors[selected]))


if __name__ == '__main__':
    print(json.dumps(audit(Path(sys.argv[1]).resolve()), indent=2))
