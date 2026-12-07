"""Frequency-separated optical IDs, fitted using each ADC channel's timestamp.

This is a bench frequency-division test, not a general packet/bit decoder.
Only Python's standard library is required.
"""
import math

FREQUENCIES = (3.0, 7.0)
FAST_FREQUENCIES = (8.0, 13.0)
QUADRANT_CHANNELS = (1, 0, 3, 2)


def config_from_led(led):
    """Use acknowledged board metadata, never guess a running lamp's profile."""
    led = led or {}
    fast = led.get('profile') == 'fast'
    frequencies = FAST_FREQUENCIES if fast else FREQUENCIES
    actual = tuple(x.get('frequency_hz') for x in led.get('leds', []))
    if actual and actual != frequencies:
        return {'valid': False, 'reason': 'unsupported_profile', 'frequencies_hz': list(actual),
                'window_s': .75 if fast else 4.0, 'update_interval_ms': 100 if fast else 500}
    return {'valid': True, 'profile': 'fast' if fast else 'slow',
            'frequencies_hz': list(frequencies), 'window_s': .75 if fast else 4.0,
            'update_interval_ms': 100 if fast else 500,
            'command_id': led.get('command_id'), 'active': led.get('active', False),
            'phase_start_us': led.get('phase_start_us', 0),
            'waveform': led.get('waveform', 'square_50_percent')}


def _inverse(matrix):
    n = len(matrix)
    a = [list(row)+[float(i == j) for j in range(n)] for i,row in enumerate(matrix)]
    for k in range(n):
        pivot = max(range(k,n), key=lambda i:abs(a[i][k]))
        if abs(a[pivot][k]) < 1e-9:
            raise ValueError('insufficient independent samples')
        a[k],a[pivot] = a[pivot],a[k]
        scale = a[k][k]
        a[k] = [v/scale for v in a[k]]
        for i in range(n):
            if i != k:
                scale = a[i][k]
                a[i] = [x-scale*y for x,y in zip(a[i],a[k])]
    return [row[n:] for row in a]


def _fit(times, values, frequencies=FREQUENCIES):
    center = (times[0]+times[-1])/2
    design = []
    for t in times:
        x = t-center
        row = [1.0,x]
        for hz in frequencies:
            row.extend((math.sin(2*math.pi*hz*x),math.cos(2*math.pi*hz*x)))
        design.append(row)
    size = len(design[0])
    gram = [[sum(row[i]*row[j] for row in design) for j in range(size)] for i in range(size)]
    inverse = _inverse(gram)
    rhs = [sum(row[i]*y for row,y in zip(design,values)) for i in range(size)]
    coeff = [sum(v*y for v,y in zip(row,rhs)) for row in inverse]
    residual = [y-sum(a*b for a,b in zip(row,coeff)) for row,y in zip(design,values)]
    sigma2 = sum(v*v for v in residual)/max(1,len(values)-size)
    amplitudes, uncertainties = [],[]
    for i in range(2, size, 2):
        amplitude = math.hypot(coeff[i],coeff[i+1])
        # A conservative quadrature uncertainty; square-wave harmonics remain
        # in the residual and therefore raise this gate rather than look clean.
        uncertainty = math.sqrt(max(0,sigma2*(inverse[i][i]+inverse[i+1][i+1])))
        amplitudes.append(amplitude)
        uncertainties.append(uncertainty)
    return amplitudes,uncertainties,math.sqrt(sigma2)


def decode(frames, eye=0, window_s=4.0, nominal_avdd=2.8, frequencies=FREQUENCIES):
    frequencies = tuple(float(hz) for hz in frequencies)
    if (not 1 <= len(frequencies) <= 16 or
            any(not math.isfinite(hz) or hz <= 0 for hz in frequencies) or
            len(set(frequencies)) != len(frequencies)):
        raise ValueError('one to sixteen distinct finite positive frequencies required')
    fast = window_s < 2.5 or frequencies == FAST_FREQUENCIES
    all_frames = list(frames)
    frames = [f for f in frames if f['eye'] == eye]
    if not frames:
        return {'valid':False,'reason':'waiting','samples':0}
    end = frames[-1]['read_us_ch'][-1]
    frames = [f for f in frames if f['read_us_ch'][-1] >= end-window_s*1e6]
    duration = (frames[-1]['read_us_ch'][-1]-frames[0]['read_us_ch'][0])/1e6
    if len(frames) < max(2 * (2 + 2 * len(frequencies)), 24 if fast else 80) or duration < (.65 if fast else 2.5):
        return {'valid':False,'reason':'warming_up','samples':len(frames),'seconds':duration}
    if len({f.get('boot_id') for f in frames}) > 1:
        return {'valid':False,'reason':'restarted','samples':len(frames)}
    gap = max((b['read_us_ch'][-1]-a['read_us_ch'][-1])/1e6 for a,b in zip(frames,frames[1:]))
    if gap > .15:
        return {'valid':False,'reason':'sample_gap','gap_ms':gap*1000,'samples':len(frames)}
    timeline = [f for f in all_frames if frames[0]['seq'] <= f['seq'] <= frames[-1]['seq']]
    if any(b['seq'] != a['seq']+1 for a,b in zip(timeline,timeline[1:])):
        # Sequence numbers cover BOTH eyes. Validate the global stream before
        # fitting one eye; alternating eyes are not missing data.
        return {'valid':False,'reason':'sequence_gap','samples':len(frames)}
    values = [[f['raw'][ch]*nominal_avdd/8388608 for f in frames] for ch in QUADRANT_CHANNELS]
    rails = [sum(v < .05 or v > 2.75 for v in vs)/len(vs) for vs in values]
    start = frames[0]['read_us_ch'][0]
    rate = (len(frames)-1)*1e6/(frames[-1]['read_us_ch'][-1]-frames[0]['read_us_ch'][-1])
    quality = {'samples':len(frames),'seconds':duration,'gap_ms':gap*1000,'near_rail_fraction_abcd':rails,
               'sample_rate_hz':rate,'frequencies_hz':list(frequencies),
               'window_start_us':start,'window_end_us':end,'measurement_time_us':(start+end)/2,
               'nominal_window_s':window_s,'estimate_delay_ms':(end-start)/2000}
    if rate < 3*max(frequencies):
        return dict(quality,valid=False,reason='sample_rate_low')
    if any(rails):
        return dict(quality,valid=False,reason='saturated')
    amps, errors, residuals = [],[],[]
    try:
        for q,ch in enumerate(QUADRANT_CHANNELS):
            times = [(f['read_us_ch'][ch]-end)/1e6 for f in frames]
            a,e,r = _fit(times,[-v for v in values[q]],frequencies)
            amps.append(a);errors.append(e);residuals.append(r)
    except ValueError:
        return dict(quality,valid=False,reason='fit_failed')
    ids = []
    for code,hz in enumerate(frequencies):
        abcd = [a[code] for a in amps]
        uncertainty = math.sqrt(sum(e[code]**2 for e in errors))
        total = sum(abcd)
        threshold = max(.0004 if fast else .008,6*uncertainty)
        present = total > threshold
        a,b,c,d = abcd
        u = (a+b-c-d)/total if present else None
        v = (b+c-a-d)/total if present else None
        std_u = math.sqrt(sum(((sign-u)*errors[q][code]/total)**2 for q,sign in enumerate((1,1,-1,-1)))) if present else None
        std_v = math.sqrt(sum(((sign-v)*errors[q][code]/total)**2 for q,sign in enumerate((-1,1,1,-1)))) if present else None
        ids.append({'id':code+1,'frequency_hz':hz,'present':present,'amplitude_abcd_v':abcd,
                    'sum_amplitude_v':total,'threshold_v':threshold,
                    'amplitude_to_uncertainty':total/max(uncertainty,1e-12),
                    'u':u,'v':v,'u_std':std_u,'v_std':std_v})
    return dict(quality,valid=True,reason='ok',ids=ids,residual_rms_abcd_v=residuals,
                method='joint DC + drift + ' + ' + '.join(f'{hz:g} Hz' for hz in frequencies) + ' least squares; per-channel timestamps')
