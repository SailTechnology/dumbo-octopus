"""Age an immutable estimate at publication/display time without predicting it."""
import math


def age_output(row, elapsed):
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError('invalid publication elapsed time')
    for key in ('position_age_upper_s', 'position_age_lower_s', 'optical_observation_age_s'):
        if row.get(key) is not None:
            row[key] += elapsed
    health = row['health']
    if health.get('time_s') is not None:
        health['time_s'] += elapsed
    for name in ('optical', 'imu', 'pressure', 'state'):
        key = name+'_age_s'
        if health.get(key) is not None:
            health[key] += elapsed
    reasons = [x for x in health.get('reasons', '').split('|') if x]
    if health['status'] in ('TRACKING', 'DEGRADED'):
        for name in ('optical', 'imu', 'pressure'):
            age = health.get(name+'_age_s')
            if age is None or age > .5+1e-9:
                reasons.append(name+'_stale_or_missing')
                health['status'] = 'DEGRADED'
                if name == 'optical':
                    health['observability_supported'] = False
        if health.get('state_age_s') is None or health['state_age_s'] > .5+1e-9:
            health['status'] = 'INVALID'
            reasons.append('state_stale_or_missing')
    if row.get('position_age_upper_s') is not None and row['position_age_upper_s'] > .5:
        health['status'] = 'INVALID'
        reasons.append('published_position_age_over_500ms')
    health['reasons'] = '|'.join(dict.fromkeys(reasons))
    if health['status'] == 'INVALID':
        row.update(position_cm=None, height_cm=None, position_valid=False, position_time_s=None)
    row['usable_for_display'] = bool(row.get('position_valid') and health['status'] == 'TRACKING')
    row['display_mode'] = ('qualified_support' if row['usable_for_display'] else
                           'experimental_candidate' if row.get('position_valid') else 'no_position')
    return row
