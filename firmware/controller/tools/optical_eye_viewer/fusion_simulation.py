"""Runnable analytic-truth optical/IMU fusion comparison; NOT measured hardware.

Run: python fusion_simulation.py --output <directory> [--duration 18 --rate 200]
Produces JSON metrics, per-sample CSV, inputs for independent replay and a
self-contained HTML trajectory viewer. No network, board, LEDs or motors used.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path

import numpy as np

from inertial_fusion import FusionConfig, InertialFusion


def synthetic_configuration(mode):
    """All dimensions are synthetic test geometry, not the current PCB/CAD."""
    cfg = {"mode": mode, "calibration_id": "SYNTHETIC_ANALYTIC_TRUTH_V1",
           "gravity_world_mps2": [0., 0., -9.80665],
           "noise": {"accel_noise_density": .015, "gyro_noise_density": .001,
                     "accel_bias_rw": .0005, "gyro_bias_rw": .00005},
           "history_s": 2., "max_imu_gap_s": .03, "optical_timeout_s": 1.,
           "eyes": {}, "beacons": {}}
    for eye_id, x in (("left", -.15), ("right", .15)):
        if mode == "moving_eyes":
            cfg["eyes"][eye_id] = {"calibrated": True, "p_body_m": [x, 0., 0.],
                                    "q_body_eye_wxyz": [1., 0., 0., 0.]}
        else:
            cfg["eyes"][eye_id] = {"calibrated": True, "p_world_m": [x, 0., 0.],
                                    "q_world_eye_wxyz": [1., 0., 0., 0.]}
    points = ((-.8, .4, 3.), (.8, -.4, 3.5), (.4, .8, 4.)) if mode == "moving_eyes" else (
        (-.15, 0., 0.), (.15, 0., 0.), (0., .15, .08))
    key = "position_world_m" if mode == "moving_eyes" else "position_body_m"
    cfg["beacons"] = {str(i+1): {key: list(point)} for i, point in enumerate(points)}
    return cfg


def analytic_truth(time_s, mode):
    """Smooth metric trajectory, derivatives and orientation independent of EKF."""
    t = time_s
    p = np.array([.16*math.cos(.65*t), .13*math.sin(.83*t), .07*math.sin(.51*t)])
    v = np.array([-.104*math.sin(.65*t), .1079*math.cos(.83*t), .0357*math.cos(.51*t)])
    a = np.array([-.0676*math.cos(.65*t), -.089557*math.sin(.83*t), -.018207*math.sin(.51*t)])
    if mode == "moving_beacons":
        p[2] += 2.
    yaw, yaw_rate = .22*math.sin(.47*t), .1034*math.cos(.47*t)
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    q = np.array([math.cos(yaw/2.), 0., 0., math.sin(yaw/2.)])
    return p, v, a, R, q, yaw_rate


def visible_pairs(time_s):
    # Intentionally exercise each sensor combination, complete loss and recovery.
    if time_s < 2.:
        return [(e, b) for e in ("left", "right") for b in ("1", "2", "3")]
    if time_s < 4.:
        return [("left", "1")]
    if time_s < 6.:
        return [("left", "1"), ("left", "2")]
    if time_s < 8.:
        return [("left", "1"), ("right", "1")]
    if time_s < 10.:
        return []
    if time_s < 12.:
        return [("left", "1"), ("right", "2")]
    return [(e, b) for e in ("left", "right") for b in ("1", "2", "3")]


def generate_bearings(cfg, time_s, rng):
    p, _, _, R, _, _ = analytic_truth(time_s, cfg["mode"])
    items = []
    sigma = math.radians(.15)
    for eye_id, beacon_id in visible_pairs(time_s):
        eye = cfg["eyes"][eye_id]
        if cfg["mode"] == "moving_eyes":
            ray = R.T@(np.array(cfg["beacons"][beacon_id]["position_world_m"])-p)-eye["p_body_m"]
        else:
            ray = p+R@np.array(cfg["beacons"][beacon_id]["position_body_m"])-eye["p_world_m"]
        ray /= np.linalg.norm(ray)
        # Isotropic 3D noise projected by normalization has sigma in each tangent axis.
        noisy = ray+rng.normal(0., sigma, 3)
        noisy /= np.linalg.norm(noisy)
        item = {"eye_id": eye_id, "beacon_id": beacon_id, "direction_eye": noisy.tolist(),
                "sigma_rad": sigma, "calibrated": True, "valid": True,
                "saturated": False, "gain_generation": 0}
        if abs(time_s-11.) < .01 and eye_id == "left":
            item["direction_eye"] = [0., -1., 0.]  # injected multipath / wrong association candidate
        if abs(time_s-12.5) < .01 and eye_id == "left":
            item["saturated"] = True
        items.append(item)
    return {"epoch": "synthetic", "time_s": time_s,
            "window_start_s": time_s-.1, "window_end_s": time_s+.1,
            "timing_uncertainty_s": .0025, "observations": items}


def run_scenario(mode="moving_eyes", duration=18., rate=200, seed=22):
    cfg = synthetic_configuration(mode)
    config = FusionConfig.from_dict(cfg)
    fused, pure_imu = InertialFusion(config), InertialFusion(config)
    p0, v0, _, _, _, _ = analytic_truth(0., mode)
    initial = {"time_s": 0., "p_m": (p0+[.025, -.02, .035]).tolist(),
               "v_mps": (v0+[.008, -.005, .006]).tolist(),
               "q_wxyz": [math.cos(.005), 0., 0., math.sin(.005)],
               "bg_rps": [0., 0., 0.], "ba_mps2": [0., 0., 0.],
               "covariance_std": [.1]*3+[.08]*3+[.04]*3+[.008]*3+[.06]*3,
               "epoch": "synthetic"}
    fused.initialize(**initial)
    pure_imu.initialize(**initial)
    accel_bias, gyro_bias = np.array([.025, -.018, .012]), np.array([.0007, -.0005, .001])
    rng = np.random.default_rng(seed)
    dt = 1./rate
    optical_interval = .5
    next_optical = .5
    pending, inputs, rows, optical_events = [], [], [], []
    counts = Counter()
    for i in range(1, int(round(duration*rate))+1):
        t = i*dt
        p, v, _, _, _, _ = analytic_truth(t, mode)
        _, _, a_mid, R_mid, _, yaw_rate = analytic_truth(t-dt/2., mode)
        accel = (R_mid.T@(a_mid-np.array(cfg["gravity_world_mps2"]))+accel_bias
                 +rng.normal(0., .015/math.sqrt(dt), 3))
        gyro = np.array([0., 0., yaw_rate])+gyro_bias+rng.normal(0., .001/math.sqrt(dt), 3)
        sample = {"time_s": t, "accel_mps2": accel.tolist(), "gyro_rps": gyro.tolist(),
                  "sequence": i, "epoch": "synthetic"}
        inputs.append({"kind": "imu", "arrival_time_s": t, "sample": sample})
        if not fused.push_imu(sample)["accepted"] or not pure_imu.push_imu(sample)["accepted"]:
            raise RuntimeError("synthetic IMU stream unexpectedly rejected")
        if t >= next_optical-1e-9:
            observation = generate_bearings(cfg, next_optical, rng)
            pending.append((next_optical+.4, observation))
            next_optical += optical_interval
        while pending and pending[0][0] <= t+1e-9:
            arrival, observation = pending.pop(0)
            result = fused.push_bearings(observation)
            inputs.append({"kind": "bearings", "arrival_time_s": arrival, "batch": observation})
            optical_events.append({"time_s": observation["time_s"], "arrival_time_s": arrival,
                                   "result": result})
            counts[result.get("mode", result.get("reason", "unknown"))] += 1
        if i % max(1, rate//20) == 0:
            snap = fused.snapshot()
            row = {"time_s": t, "truth_p_m": p.tolist(), "fused_p_m": fused.state.p.tolist(),
                   "imu_only_p_m": pure_imu.state.p.tolist(),
                   "fused_error_m": float(np.linalg.norm(fused.state.p-p)),
                   "imu_only_error_m": float(np.linalg.norm(pure_imu.state.p-p)),
                   "fused_velocity_error_mps": float(np.linalg.norm(fused.state.v-v)),
                   "fused_position_std_m": snap["position_std_m"],
                   "prediction_only": snap["prediction_only"], "mode": snap["mode"]}
            delta = fused.state.p-p
            row["position_nees"] = float(delta@np.linalg.solve(fused.state.P[:3, :3], delta))
            rows.append(row)
    errors = np.array([r["fused_error_m"] for r in rows])
    pure_errors = np.array([r["imu_only_error_m"] for r in rows])
    metrics = {"evidence": "synthetic_analytic_truth_not_hardware", "mode": mode,
               "seed": seed, "duration_s": duration, "imu_rate_hz": rate,
               "optical_interval_s": optical_interval, "optical_window_s": .2,
               "optical_delivery_delay_s": .4, "injected_dropout_interval_s": [8., 10.],
               "injected_accel_bias_mps2": accel_bias.tolist(),
               "injected_gyro_bias_rps": gyro_bias.tolist(),
               "same_initial_state_and_same_imu": True,
               "fused_position_rmse_m": float(np.sqrt(np.mean(errors**2))),
               "imu_only_position_rmse_m": float(np.sqrt(np.mean(pure_errors**2))),
               "fused_max_error_m": float(errors.max()),
               "imu_only_max_error_m": float(pure_errors.max()),
               "fused_final_error_m": float(errors[-1]),
               "imu_only_final_error_m": float(pure_errors[-1]),
               "position_95_percent_ellipsoid_coverage": float(np.mean([r["position_nees"] <= 7.8147 for r in rows])),
               "observation_result_counts": dict(counts), "final_snapshot": fused.snapshot(),
               "limitations": ["Analytic synthetic dimensions, light model and sensor noise; not PCB measurements.",
                               "Single seeded realization is a regression demonstration, not statistical qualification.",
                               "Truth only generates sensor inputs and scores outputs; both filters share the same perturbed initialization.",
                               "Window noise inflation is included; real demodulation, scattering and time-map error require recorded validation."]}
    return {"configuration": cfg, "initial_state": initial, "metrics": metrics,
            "trajectory": rows, "inputs": inputs, "optical_events": optical_events}


HTML = r'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>光学—IMU 融合：合成真值对照</title>
<style>body{margin:0;background:#09101e;color:#e0e9ff;font:16px system-ui}main{max-width:1200px;margin:auto;padding:24px}h1{font-size:26px}p{line-height:1.7;color:#bcc9e3}select,button{padding:9px;background:#1f304c;color:white;border:1px solid #546787;border-radius:6px}canvas{background:#0d182b;border:1px solid #30405b;width:100%;height:500px}#metrics{display:flex;gap:16px;flex-wrap:wrap;margin:20px 0}.card{background:#14223a;padding:16px;border-radius:8px;flex:1}.value{font-size:25px;color:white}input{width:100%}.truth{color:#68e7d4}.fused{color:#83b7ff}.imu{color:#f5a878}</style>
<main><h1>光学方向 + 六轴 IMU：合成真值对照</h1><p><b>这是可重复的算法模拟，不是实物定位精度。</b>两条估计使用同一初值和同一 IMU 数据。场景覆盖单眼单灯、多灯、双眼同灯、异灯、完全丢光与恢复，并注入偏置、离群点和 400 ms 光学延迟。</p>
<select id="mode"><option value="moving_eyes">眼与 IMU 移动，世界信标固定</option><option value="moving_beacons">眼固定，LED 与 IMU 移动</option></select>
<select id="plane"><option value="xy">俯视 X–Y</option><option value="xz">侧视 X–Z</option><option value="yz">侧视 Y–Z</option></select>
<select id="extent"><option value="local">放大真实运动附近</option><option value="all">包含全部惯性漂移</option></select><button id="play">播放</button>
<div id="metrics"></div><canvas id="plot"></canvas><input type="range" id="time" min="0" step="1"><p id="state"></p>
<p><span class="truth">● 真值</span>　<span class="fused">● 光学＋IMU</span>　<span class="imu">● 纯 IMU</span>。放大显示时，超出图框的纯惯性轨迹会被裁剪；可切换“包含全部惯性漂移”。8–10 秒没有光学观测，恢复由延迟与门控决定。</p></main>
<script>const data=__DATA__;const $=id=>document.getElementById(id);let playing=false,last=0;
function draw(){const run=data[$('mode').value],rows=run.trajectory,n=+$('time').value,r=rows[n],m=run.metrics,plane=$('plane').value,a='xyz'.indexOf(plane[0]),b='xyz'.indexOf(plane[1]);
$('metrics').innerHTML=`<div class="card">融合位置 RMSE（合成）<div class="value">${(m.fused_position_rmse_m*1000).toFixed(1)} mm</div></div><div class="card">纯惯性 RMSE（合成）<div class="value">${m.imu_only_position_rmse_m.toFixed(3)} m</div></div><div class="card">已接受方向数<div class="value">${m.final_snapshot.accepted_bearing_count}</div></div>`;
const canvas=$('plot'),dpr=devicePixelRatio||1,w=canvas.clientWidth,h=500;canvas.width=w*dpr;canvas.height=h*dpr;let ctx=canvas.getContext('2d');ctx.scale(dpr,dpr);const keys=$('extent').value==='all'?['truth_p_m','fused_p_m','imu_only_p_m']:['truth_p_m','fused_p_m'];let points=rows.flatMap(q=>keys.map(k=>q[k])),xs=points.map(p=>p[a]),ys=points.map(p=>p[b]),xmin=Math.min(...xs),xmax=Math.max(...xs),ymin=Math.min(...ys),ymax=Math.max(...ys);const span=Math.max(xmax-xmin,ymax-ymin,.1)*1.2,xc=(xmin+xmax)/2,yc=(ymin+ymax)/2,scale=Math.min(w-100,h-90)/span,X=p=>w/2+(p[a]-xc)*scale,Y=p=>h/2-(p[b]-yc)*scale;ctx.fillStyle='#bcc9e3';ctx.font='13px system-ui';for(let i=-2;i<=2;i++){let x=xc+i*span/5,y=yc+i*span/5;ctx.strokeStyle='#24334e';ctx.beginPath();ctx.moveTo(w/2+i*span/5*scale,20);ctx.lineTo(w/2+i*span/5*scale,h-40);ctx.moveTo(45,h/2-i*span/5*scale);ctx.lineTo(w-15,h/2-i*span/5*scale);ctx.stroke();ctx.fillText(x.toFixed(2),w/2+i*span/5*scale-12,h-15);ctx.fillText(y.toFixed(2),3,h/2-i*span/5*scale+4);}ctx.fillText(plane[0].toUpperCase()+' / m',w-65,h-15);ctx.fillText(plane[1].toUpperCase()+' / m',5,17);
for(const [key,color] of [['imu_only_p_m','#f5a878'],['truth_p_m','#68e7d4'],['fused_p_m','#83b7ff']]){ctx.save();ctx.beginPath();ctx.rect(45,20,w-60,h-60);ctx.clip();ctx.strokeStyle=color;ctx.lineWidth=key==='truth_p_m'?3:2;ctx.beginPath();for(let i=0;i<=n;i++){let p=rows[i][key];if(i===0)ctx.moveTo(X(p),Y(p));else ctx.lineTo(X(p),Y(p));}ctx.stroke();ctx.fillStyle=color;ctx.beginPath();ctx.arc(X(r[key]),Y(r[key]),5,0,Math.PI*2);ctx.fill();ctx.restore();}
$('state').textContent=`t=${r.time_s.toFixed(2)} s · ${r.mode} · ${r.prediction_only?'惯性预测（无有效光学更新）':'近期有光学约束'} · 当前融合误差 ${(r.fused_error_m*1000).toFixed(1)} mm · 纯惯性误差 ${r.imu_only_error_m.toFixed(3)} m`;}
function reset(){const rows=data[$('mode').value].trajectory;$('time').max=rows.length-1;$('time').value=rows.length-1;draw();}for(const id of ['plane','extent','time'])$(id).oninput=draw;$('mode').onchange=reset;$('play').onclick=()=>{playing=!playing;$('play').textContent=playing?'暂停':'播放';if(playing&&+$('time').value>=+$('time').max)$('time').value=0;};function tick(t){if(playing&&t-last>50){last=t;$('time').value=Math.min(+$('time').max,+$('time').value+1);draw();if(+$('time').value>=+$('time').max){playing=false;$('play').textContent='播放';}}requestAnimationFrame(tick);}addEventListener('resize',draw);reset();requestAnimationFrame(tick);</script></html>'''


def write_outputs(output, runs):
    output.mkdir(parents=True, exist_ok=True)
    summary = {}
    browser_data = {}
    for mode, result in runs.items():
        (output/f"{mode}_metrics.json").write_text(json.dumps(result["metrics"], ensure_ascii=False, indent=2), encoding="utf-8")
        (output/f"{mode}_config.json").write_text(json.dumps({"provenance": "synthetic_only", "fusion": result["configuration"],
                                                            "initial_state": result["initial_state"]}, indent=2), encoding="utf-8")
        with (output/f"{mode}_inputs.jsonl").open("w", encoding="utf-8") as stream:
            for item in result["inputs"]:
                stream.write(json.dumps(item, separators=(",", ":"))+"\n")
        with (output/f"{mode}_trajectory.csv").open("w", newline="", encoding="utf-8-sig") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_s", "truth_x_m", "truth_y_m", "truth_z_m", "fused_x_m", "fused_y_m", "fused_z_m",
                             "imu_x_m", "imu_y_m", "imu_z_m", "fused_error_m", "imu_error_m", "mode", "prediction_only"])
            for row in result["trajectory"]:
                writer.writerow([row["time_s"], *row["truth_p_m"], *row["fused_p_m"], *row["imu_only_p_m"],
                                 row["fused_error_m"], row["imu_only_error_m"], row["mode"], row["prediction_only"]])
        browser_data[mode] = {"metrics": result["metrics"], "trajectory": result["trajectory"]}
        summary[mode] = result["metrics"]
    (output/"simulation.html").write_text(HTML.replace("__DATA__", json.dumps(browser_data, ensure_ascii=False)), encoding="utf-8")
    (output/"summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=18.)
    parser.add_argument("--rate", type=int, default=200)
    parser.add_argument("--seed", type=int, default=22)
    args = parser.parse_args()
    if args.duration < 13. or args.rate < 50 or args.rate > 1000:
        parser.error("duration must be >=13 s to cover modes, rate must be 50..1000 Hz")
    runs = {mode: run_scenario(mode, args.duration, args.rate, args.seed)
            for mode in ("moving_eyes", "moving_beacons")}
    write_outputs(args.output, runs)
    print(json.dumps({mode: {"fused_rmse_m": result["metrics"]["fused_position_rmse_m"],
                            "imu_rmse_m": result["metrics"]["imu_only_position_rmse_m"],
                            "accepted_bearings": result["metrics"]["final_snapshot"]["accepted_bearing_count"]}
                      for mode, result in runs.items()}, indent=2))


if __name__ == "__main__":
    main()
