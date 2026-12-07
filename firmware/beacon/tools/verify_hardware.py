"""Check the R8 archived nets and unchanged active EDA project, read-only."""
import hashlib
import json
from pathlib import Path


def main():
    source = Path(__file__).resolve().parents[1]
    project = source.parents[1]
    evidence = project / '硬件设计/检查记录/2026-10-22_原理图同步与焊接标注R8'
    master = evidence / 'R8_master-sch_netlist.json'
    components = json.loads(master.read_text(encoding='utf-8'))['components'].values()
    parts = {c['props']['Designator']: c for c in components}

    def net(ref, pin):
        return parts[ref]['pinInfoMap'][str(pin)]['net']

    def nets(ref):
        return {p['net'] for p in parts[ref]['pinInfoMap'].values()}

    channels = []
    for ch in range(1, 11):
        gate = net(f'Q{ch}', 1)
        assert net('U2', ch + 6) == f'PWM{ch:02d}'
        assert parts['U2']['pinInfoMap'][str(ch + 6)]['name'] == f'GP{ch + 3}'
        assert nets(f'R{2 * ch - 1}') == {f'PWM{ch:02d}', gate}
        assert nets(f'R{2 * ch}') == {'3V3', gate}
        assert net(f'Q{ch}', 2) == 'GND'
        assert net(f'Q{ch}', 3) == net(f'H{ch}', 3)
        assert net(f'H{ch}', 2) == 'GND'
        assert parts[f'Q{ch}']['props']['Manufacturer Part'] == 'AO3400A'
        channels.append({'channel': ch, 'gpio': ch + 3, 'module_pad': ch + 6,
            'connector': f'H{ch}', 'off_gpio_level': 1, 'on_gpio_level': 0,
            'gate_pullup': f'R{2 * ch}', 'mosfet': f'Q{ch}'})
    active = Path('E:/lceda-pro/Project/水下光学信标.eprj2')
    digest = hashlib.sha256(active.read_bytes()).hexdigest()
    previous = json.loads((project / 'outputs/optical_ground_station_20261024/beacon_project_inspection.json').read_text(encoding='utf-8'))
    expected = next(item['sha256'] for item in previous['sources'] if Path(item['path']) == active)
    if digest != expected:
        raise RuntimeError('Active EDA file has changed since R8 inspection; inspect its current nets again')
    result = {'active_project': str(active), 'active_sha256': digest, 'same_as_station_inspection': True,
        'netlist': str(master), 'netlist_sha256': hashlib.sha256(master.read_bytes()).hexdigest(),
        'channels': channels, 'electrical_chain': 'GPIO high -> AO3400A on -> CTRL low -> LED off',
        'physical_power_thermal_waveform_tested': False}
    target = project / 'outputs/beacon_control_20261024/hardware_mapping.json'
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print('PASS R8 ten-channel GPIO/gate/pullup/connector mapping and unchanged active EDA SHA256')


if __name__ == '__main__':
    main()
