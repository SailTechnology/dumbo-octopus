"""Decode registered numeric NPZ traces, with no estimator or device imports."""
import json
import sys
import numpy as np


def extract(request):
    runs = []
    for item in request['runs']:
        with np.load(item['path'], allow_pickle=False) as archive:
            trace = archive['trace']
            errors = archive['error_200Hz']
            if trace.ndim != 2 or trace.shape[1] != 15 or len(trace) < 2 or not np.isfinite(trace).all():
                raise ValueError('存档状态格式无效')
            if errors.ndim != 1 or not len(errors) or not np.isfinite(errors).all():
                raise ValueError('存档评分误差无效')
            if not np.all(np.diff(trace[:, 0]) > 0):
                raise ValueError('存档状态时间未递增')
            if not np.allclose(np.linalg.norm(trace[:,4:7]-trace[:,1:4],axis=1),trace[:,7],rtol=1e-7,atol=1e-8):
                raise ValueError('存档位置与误差不一致')
            # Preserve each bucket's extrema for display, including divergent peaks.
            buckets = np.array_split(np.arange(len(errors)), min(1600, len(errors)))
            indices = sorted({int(i) for b in buckets for i in (b[0], b[np.argmin(errors[b])], b[np.argmax(errors[b])], b[-1])})
            runs.append({'id': item['id'], 'frames': [{'t': float(r[0]), 'truth': r[1:4].tolist(),
                'estimate': r[4:7].tolist(), 'error_m': float(r[7]), 'prediction_only': bool(r[14])} for r in trace],
                'error_curve': [[(i+1)/200, float(errors[i])] for i in indices],
                'score': {'samples': len(errors), 'rmse_m': float(np.sqrt(np.mean(errors**2))),
                          'max_error_m': float(np.max(errors))}})
    return {'runs': runs}


if __name__ == '__main__':
    with open(sys.argv[1], encoding='utf-8') as stream:
        request = json.load(stream)
    print(json.dumps(extract(request), ensure_ascii=False, allow_nan=False))
