"""Summarize real ground-test records; excludes stationary and mock runs."""
from pathlib import Path
import json
import math

root = Path(__file__).resolve().parent
results = []
for path in sorted(root.glob('*-ros-*.json')):
    run = json.loads(path.read_text())
    if not run.get('run') or not run.get('wheels'):
        continue
    log_path = root / Path(run['log']).name
    rows = [json.loads(s) for s in log_path.read_text().splitlines()]
    pulse = [r for r in rows if r.get('phase') == 'pulse' and r['type'] == 'R3OFF']
    if not pulse:
        continue
    run['wheel_peak_overshoot_percent'] = {}
    for c, stats in run['wheels'].items():
        target = stats['target_mean_mm_s']
        if abs(target) >= 1:
            peak = max(math.copysign(1, target)*int(r['V'+c]) for r in pulse)
            run['wheel_peak_overshoot_percent'][c] = round(100*(peak/abs(target)-1), 2)
    run['sampled_control_intervals_ms'] = sorted({int(r['DT']) for r in rows if r['type'] == 'R3HW'})
    run['voltage_mv_range'] = [min(int(r['V']) for r in rows if r['type'] == 'R3HW'),
                               max(int(r['V']) for r in rows if r['type'] == 'R3HW')]
    run['pulse_samples'] = len(pulse)
    run['summary_file'] = path.name
    results.append(run)
summary = {
    'ground_runs': results,
    'test_count': len(results),
    'pi_changed': False,
    'linear_accel_limit_m_s2': .3,
    'yaw_accel_limit_rad_s2': .8,
    'user_observation_first_forward_test': '起步平顺，无明显异常',
    'user_observation_full_test': '整体平顺，无明显异常',
    'limits': ['Short pulses and 10 Hz wheel feedback only.',
               'No independent chassis position, slip or heading measurement.',
               'No full-speed, combined-motion, payload-change or long-duration validation.'],
}
(root/'ground-summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
for r in results:
    print(r['axis'],r['speed'], 'mean_error_mm_s',
          {c:round(s['error_mean_mm_s'],2) for c,s in r['wheels'].items()},
          'rms_max',round(max(s['error_rms_mm_s'] for s in r['wheels'].values()),2),
          'peak_overshoot_%',max(r['wheel_peak_overshoot_percent'].values()),
          'pwm_max',max(s['max_abs_pwm'] for s in r['wheels'].values()))
