#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""coastlog — 좌·우 인휠 비교 계측 (★구독 전용★ — 차를 움직이는 명령을 하나도 내지 않는다)

[2026-12-08] 바퀴를 띄운 무부하 시험에서 "쓰로틀을 끝까지 밟았다 떼면 오른쪽이 왼쪽보다
5초쯤 더 돌다 선다" 를 수치로 가르려고 만들었다. 원인 후보는 셋이다 —
  ① 모터·기구(베어링·브레이크 디스크 끌림) ② KLS7275H 컨트롤러(설정·하드웨어) ③ 아두이노·ROS.
③ 은 코드로 이미 배제했다 : 수동조종에서 arduino.py 는 좌우에 ★같은 값★ "<pwm>,<pwm>" 을 보내고,
떼면 단일값 "0" 하나로 kasa_1024 가 ★같은 20 ms 창에서 양쪽 PWM 0★ 을 낸다. 이 도구는 그것을
로그로도 확인하고(지령이 한 줄이라 좌우가 갈릴 수 없다), ①·② 를 가르는 수치를 낸다.

재는 것 (사건마다 왼쪽/오른쪽 나란히)
  A. 떼기(코스트) — 지령 >0 → 0 인 순간부터 : 떼는 순간 속도 · 절반이 되는 시간 · 0 이 되는 시간 ·
     ★감속 곡선 모양★ (처음 0.5 s 감속 ÷ 나머지 평균 감속)
        ≫1  처음에 세게 준다 → 전기 제동(회생/EABS·'놓으면 제동') = ★컨트롤러 설정★
        ≈1  거의 직선 → 쿨롱 마찰(브레이크 끌림·베어링) = ★기구★
        <1  한동안 유지하다 떨어진다 → 컨트롤러의 감속 램프(Throttle down/Decel time) = ★컨트롤러 설정★
  B. 출발 문턱 — 지령을 올릴 때 그 바퀴가 처음 도는 PWM (= KLS 의 쓰로틀 하한 전압 근처)
  C. 정속 — 같은 PWM 을 1 s 넘게 유지한 구간의 좌우 평균 속도 (최고속이 다르면 코스트 길이도 다르다)

사용
  ros2 launch white1 one_launch.py    (평소대로 — 수동조종, 바퀴를 띄운 채)
  ros2 run nxde coastlog              (★별 터미널★ — Ctrl+C 로 끝내면 결과표 + CSV)
  ros2 run nxde coastlog --csv <파일>  (저장한 CSV 나 record CSV 를 다시 분석)

⚠️ 펄스 칸은 보드가 보내는 '허수 거름 + 중앙값' 값이다(kasa_1024 useSpeed) — 20 ms 창당 40 펄스
   (≈1250 rpm) 를 넘는 값은 버려지므로 그보다 빠르면 40 근처에 묶여 보인다. 결과표가 표시한다.
"""
import argparse
import csv
import math
import os
import sys
import time

# 1 펄스/20 ms 창 = 50 펄스/s ÷ 96 펄스/회전 = 0.5208 회전/s = 31.25 rpm = 3.182 km/h
RPM_PER_PULSE = 50.0 * 60.0 / 96.0
KMH_PER_PULSE = 3.182
SANITY_CAP = 40               # kasa_1024 PULSE_SANITY_MAX
STOP_EPS = 0.5                # 이 이하면 '섰다'
STOP_HOLD_S = 0.3             # 섰다가 이만큼 이어져야 정지로 본다
EARLY_S = 0.5                 # 감속 곡선 앞부분
STEADY_MIN_S = 1.0            # 정속 구간 최소 길이
STEADY_SKIP_S = 0.7           # 정속 구간 앞에서 버리는 가속 몫
STEADY_TOL = 2                # 같은 지령으로 보는 PWM 차
COAST_MAX_S = 60.0

COLS = ('t', 'cmd', 'enc_l', 'enc_r', 'throttle_raw', 'auto')


# ─────────────────────────── 분석 (ROS 없이 돈다) ───────────────────────────
def _stop_time(ts, vs, t0):
    """t0 뒤에 vs 가 STOP_EPS 이하로 STOP_HOLD_S 이어지기 시작한 시각. 없으면 None."""
    start = None
    for t, v in zip(ts, vs):
        if t < t0:
            continue
        if v <= STOP_EPS:
            if start is None:
                start = t
            if t - start >= STOP_HOLD_S:
                return start
        else:
            start = None
    return None


def _value_at(ts, vs, t):
    best = None
    for tt, v in zip(ts, vs):
        if tt <= t:
            best = v
        else:
            break
    return best


def coast_events(rows):
    """지령 >0 → 0 사건마다 좌우 코스트 결과."""
    out = []
    for i in range(1, len(rows)):
        if not (rows[i - 1]['cmd'] > 0 and rows[i]['cmd'] <= 0):
            continue
        t0 = rows[i]['t']
        # 다음 지령 상승 전까지만 본다
        seg = []
        for r in rows[i:]:
            if r['t'] - t0 > COAST_MAX_S or (r['cmd'] > 0 and r['t'] > t0):
                break
            seg.append(r)
        pre = [r for r in rows[max(0, i - 40):i] if t0 - r['t'] <= 0.3]
        ev = {'t0': t0, 'cmd_before': rows[i - 1]['cmd'], 'sides': {}}
        for side in ('enc_l', 'enc_r'):
            v0 = max([r[side] for r in pre] or [rows[i - 1][side]])
            ts = [r['t'] for r in seg]
            vs = [r[side] for r in seg]
            ts_stop = _stop_time(ts, vs, t0)
            t_half = next((t for t, v in zip(ts, vs) if v <= v0 / 2.0), None)
            res = {'v0': v0, 'capped': v0 >= SANITY_CAP - 2,
                   't_stop': None if ts_stop is None else ts_stop - t0,
                   't_half': None if t_half is None else t_half - t0,
                   'early': None, 'late': None, 'shape': None}
            if ts_stop is not None and v0 > 2 and ts_stop - t0 > EARLY_S * 1.5:
                v_e = _value_at(ts, vs, t0 + EARLY_S)
                if v_e is not None:
                    early = (v0 - v_e) / EARLY_S
                    late = v_e / max(1e-3, (ts_stop - t0 - EARLY_S))
                    res['early'], res['late'] = early, late
                    res['shape'] = early / late if late > 1e-6 else math.inf
            ev['sides'][side] = res
        out.append(ev)
    return out


def start_thresholds(rows):
    """지령을 0 에서 올린 사건마다 각 바퀴가 처음 돈 때의 지령(0.15 s 앞 값 — 반응 지연 몫)."""
    out = []
    i = 1
    while i < len(rows):
        if rows[i - 1]['cmd'] <= 0 < rows[i]['cmd']:
            t0 = rows[i]['t']
            ev = {'t0': t0}
            for side in ('enc_l', 'enc_r'):
                hit = None
                for r in rows[i:]:
                    if r['cmd'] <= 0 or r['t'] - t0 > 20:
                        break
                    if r[side] > 1:
                        hit = r
                        break
                if hit is None:
                    ev[side] = None
                else:
                    ts = [r['t'] for r in rows]
                    cs = [r['cmd'] for r in rows]
                    ev[side] = (_value_at(ts, cs, hit['t'] - 0.15) or hit['cmd'], hit['t'] - t0)
            out.append(ev)
        i += 1
    return out


def steady_segments(rows):
    """같은 지령(±STEADY_TOL)을 STEADY_MIN_S 넘게 유지한 구간의 좌우 평균."""
    out = []
    i = 0
    n = len(rows)
    while i < n:
        c = rows[i]['cmd']
        if c <= 0:
            i += 1
            continue
        j = i
        while j + 1 < n and abs(rows[j + 1]['cmd'] - c) <= STEADY_TOL and rows[j + 1]['cmd'] > 0:
            j += 1
        dur = rows[j]['t'] - rows[i]['t']
        if dur >= STEADY_MIN_S + STEADY_SKIP_S:
            body = [r for r in rows[i:j + 1] if r['t'] - rows[i]['t'] >= STEADY_SKIP_S]
            if body:
                ml = sum(r['enc_l'] for r in body) / len(body)
                mr = sum(r['enc_r'] for r in body) / len(body)
                out.append({'cmd': c, 'dur': dur, 'l': ml, 'r': mr})
        i = j + 1
    return out


def _f(x, fmt='{:5.2f}', none='   - '):
    return none if x is None else fmt.format(x)


def report(rows, out=print):
    if not rows:
        out('기록이 없다 — /encoder_l·/encoder_r·/drive_pwm_cmd 가 오는지 확인 (arduino 노드)')
        return
    out(f'표본 {len(rows)} 개 · {rows[-1]["t"] - rows[0]["t"]:.1f} s')
    ev = coast_events(rows)
    out('\n■ A. 떼기 (지령 >0 → 0) — 펄스/20ms (×31.25 = rpm)')
    out('  시각     지령 | 쪽 떼는속도  절반[s]  정지[s]  처음0.5s감속  이후감속  모양 | 정지차(R−L)')
    for e in ev:
        L, R = e['sides']['enc_l'], e['sides']['enc_r']
        dt = (None if L['t_stop'] is None or R['t_stop'] is None else R['t_stop'] - L['t_stop'])
        for tag, s in (('L', L), ('R', R)):
            cap = '⚠️상한' if s['capped'] else ''
            out(f'  {e["t0"]:7.1f} {e["cmd_before"]:4d} | {tag} {s["v0"]:5.1f}{cap:4s} '
                f'{_f(s["t_half"]):>7s}  {_f(s["t_stop"]):>7s}  {_f(s["early"], "{:7.1f}", "      -"):>11s}'
                f'  {_f(s["late"], "{:6.1f}", "     -"):>8s}  {_f(s["shape"], "{:4.1f}", "  - "):>4s}'
                + (f' | {_f(dt, "{:+5.2f}")} s' if tag == 'R' else ''))
    if not ev:
        out('  (사건 없음 — 쓰로틀을 밟았다 떼야 한다)')
    out('  모양 ≫1 전기 제동(회생·놓으면 제동) · ≈1 마찰(기구) · <1 감속 램프(컨트롤러 설정)')

    out('\n■ B. 출발 문턱 — 그 바퀴가 처음 돈 때의 지령 PWM (반응까지 s)')
    for e in start_thresholds(rows):
        parts = []
        for tag, k in (('L', 'enc_l'), ('R', 'enc_r')):
            parts.append(f'{tag} ' + ('  -' if e[k] is None else f'{e[k][0]:3d} ({e[k][1]:.2f})'))
        out(f'  {e["t0"]:7.1f} | ' + '   '.join(parts))

    out('\n■ C. 정속 — 같은 PWM 유지 구간 평균 (펄스/20ms)')
    for s in steady_segments(rows):
        diff = s['r'] - s['l']
        pct = 100.0 * diff / max(0.1, s['l'])
        out(f'  PWM {s["cmd"]:3d} ({s["dur"]:4.1f}s) | L {s["l"]:5.1f}  R {s["r"]:5.1f}  '
            f'R−L {diff:+5.1f} ({pct:+.0f}%)  ≈ L {s["l"] * RPM_PER_PULSE:4.0f} / R {s["r"] * RPM_PER_PULSE:4.0f} rpm')


def read_csv(path):
    """이 도구의 CSV 또는 white1/white2 record CSV."""
    rows = []
    with open(path, newline='') as f:
        rd = csv.DictReader(f)
        hdr = rd.fieldnames or []
        if 'enc_l' in hdr:
            kt, kc, kl, kr = 't', 'cmd', 'enc_l', 'enc_r'
        elif 'encoder_l' in hdr:
            kt = 't_rel'
            kc = 'drive_pwm_cmd' if 'drive_pwm_cmd' in hdr else 'drive_pulse_cmd'
            kl, kr = 'encoder_l', 'encoder_r'
        else:
            raise SystemExit(f'좌우 펄스 열이 없다 : {path}')

        def num(v, d=0.0):
            try:
                return float(v)
            except (TypeError, ValueError):
                return d
        last = {'cmd': 0.0, 'l': 0.0, 'r': 0.0}
        for r in rd:
            c, lv, rv = num(r.get(kc), last['cmd']), num(r.get(kl), last['l']), num(r.get(kr), last['r'])
            last.update(cmd=c, l=lv, r=rv)
            rows.append({'t': num(r.get(kt)), 'cmd': int(c), 'enc_l': lv, 'enc_r': rv})
    return rows


# ─────────────────────────── ROS 노드 (구독 전용) ───────────────────────────
def run_live(out_dir):
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Int32, Bool

    class CoastLog(Node):
        def __init__(self):
            super().__init__('coastlog')
            self.v = {'cmd': 0, 'enc_l': 0, 'enc_r': 0, 'throttle_raw': 0, 'auto': 0}
            self.rows = []
            self.t0 = time.monotonic()
            for topic, key in (('/drive_pwm_cmd', 'cmd'), ('/encoder_l', 'enc_l'),
                               ('/encoder_r', 'enc_r'), ('/throttle_pedal', 'throttle_raw')):
                self.create_subscription(Int32, topic, self._mk(key), 20)
            self.create_subscription(Bool, '/vehicle_mode', self._mk('auto', int), 20)
            self.create_timer(0.05, self._tick)   # arduino 발행 주기와 같다
            self.get_logger().info('📈 coastlog 기록 중 — 쓰로틀을 밟았다 떼기를 몇 번. Ctrl+C 로 결과표')

        def _mk(self, key, conv=int):
            def cb(msg):
                self.v[key] = conv(msg.data)
            return cb

        def _tick(self):
            r = dict(self.v)
            r['t'] = time.monotonic() - self.t0
            self.rows.append(r)

    rclpy.init()
    node = CoastLog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    rows = node.rows
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, time.strftime('coast-%Y%m%d_%H%M%S.csv'))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        for r in rows:
            w.writerow({k: (f'{r[k]:.3f}' if k == 't' else r[k]) for k in COLS})
    report(rows)
    print(f'\nCSV : {path}')
    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


def main(argv=None):
    ap = argparse.ArgumentParser(description='좌·우 인휠 코스트·출발 문턱·정속 비교 (구독 전용)')
    ap.add_argument('--csv', help='저장한 CSV 를 다시 분석 (ROS 없이)')
    ap.add_argument('--out', default=os.path.expanduser('~/nxde_coast'), help='CSV 저장 폴더')
    a, _ = ap.parse_known_args(argv if argv is not None else sys.argv[1:])
    if a.csv:
        report(read_csv(a.csv))
    else:
        run_live(a.out)


if __name__ == '__main__':
    main()
