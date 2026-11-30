"""Shared manual tolerance controls and PC-only positioning summaries. No serial."""
import math
from pathlib import Path
import statistics
import subprocess
import sys


SMOOTH_LABELS = ('沿用板上', '开（1046/1047/1048）', '关（1046/1047/1048）')
SMOOTH_PHASES = {0:'关闭', 1:'待命', 2:'加速', 3:'跟随', 4:'减速',
                 5:'换向', 6:'收尾', 7:'到位'}
SMOOTH_PARAMETER_KEYS = ('accel_rpm_s','decel_rpm_s','jerk_rpm_s2','response_per_s','lookahead_ms','finish_ms')
SMOOTH_PARAMETER_LABELS = ('加速 RPM/s','减速 RPM/s','加速度变化 RPM/s²','跟随响应 /s','前视 ms','收尾 ms')
SMOOTH_LEGACY_RANGES = ((50,800),(50,1000),(500,12000),(2,12),(0,300),(50,500))
SMOOTH_REV2_RANGES = ((50,1600),(50,2000),(500,24000),(2,24),(0,600),(50,1000))
SMOOTH_REV3_RANGES = ((50,2400),(50,2000),(500,60000),(2,36),(0,600),(50,1000))
SMOOTH_PARAMETER_RANGES = ((50,2400),(50,2000),(500,90000),(2,36),(0,600),(50,1000))
SMOOTH_CAPABILITIES = (104601,104602,104603,104604,104605,104606,104701,104801)
EXTENDED_LIMITS_CAPABILITY = 104602
LEGACY_SPEED_LIMIT = 700
EXTENDED_SPEED_LIMIT = 1000
SMOOTH_PARAMETER_DEFAULTS = (200,300,3000,8,150,150)


def smooth_parameters(values=None):
    """Six optional manual overrides; blanks preserve the corresponding board value."""
    if values is None:
        return None
    if not isinstance(values, (list,tuple)) or len(values) != 6:
        raise ValueError('平滑参数必须为六项；留空沿用板上')
    result=[]
    for value,label,(low,high) in zip(values,SMOOTH_PARAMETER_LABELS,SMOOTH_PARAMETER_RANGES):
        if value is None or isinstance(value,str) and not value.strip():
            result.append(None);continue
        if isinstance(value,bool):
            raise ValueError(label+'必须为数字')
        try:
            v=float(value)
        except (ValueError,TypeError) as exc:
            raise ValueError(label+'必须为数字') from exc
        if not math.isfinite(v) or not low <= v <= high or abs(v-round(v,3))>1e-7:
            raise ValueError(f'{label}范围{low}～{high}，最多3位小数')
        result.append(round(v,3))
    if not any(v is not None for v in result):
        return None
    if all(v is not None for v in result):
        if result[2]+.01 < result[3]*max(result[0],result[1]):
            raise ValueError('加速度变化需≥跟随响应×较大的加速/减速值')
    return tuple(result)


def merge_smooth_parameters(current, overrides=None):
    merged=[current[k] if v is None else v for k,v in
            zip(SMOOTH_PARAMETER_KEYS,overrides or (None,)*6)]
    checked=smooth_parameters(merged)
    return dict(zip(SMOOTH_PARAMETER_KEYS,checked))


def smooth_parameter_command(values):
    checked=smooth_parameters([values[k] for k in SMOOTH_PARAMETER_KEYS])
    return 'SMCFG='+','.join(f'{v:.3f}'.rstrip('0').rstrip('.') for v in checked)


def smooth_parameter_fields(frame):
    if (len(frame)!=25 or frame[16] not in (1046,1047,1048) or frame[24]!=19 or frame[13]!=1
            or frame[15] not in SMOOTH_CAPABILITIES or frame[11]!=1 or frame[6] not in (1,2,3,4)
            or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in frame)):
        raise ValueError('需要可调参数版1046页19；旧1046需重新烧录新文件')
    if frame[15] not in {1046:(104601,104602,104603,104604,104605,104606),
                          1047:(104701,),1048:(104801,)}[int(frame[16])]:
        raise ValueError('固件版本与平滑参数能力不匹配；未启动')
    # Three decimals tolerate only the board float32 transport representation.
    values=smooth_parameters([round(v,3) for v in frame[:6]])
    result=dict(zip(SMOOTH_PARAMETER_KEYS,values))
    require_smooth_capability(frame[15],result)
    return result


def require_smooth_capability(capability, parameters=None, speed=0):
    """Keep legacy1046 within its actual range; never infer capability from version."""
    if capability not in SMOOTH_CAPABILITIES:
        raise ValueError('需回读1046参数能力；未启动')
    if speed > EXTENDED_SPEED_LIMIT:
        raise ValueError('RPM上限为1000')
    if speed > LEGACY_SPEED_LIMIT and capability < EXTENDED_LIMITS_CAPABILITY:
        raise ValueError('扩大参数或超过700RPM需烧录1046扩展范围版（能力104602）；未启动')
    ranges = {104601:SMOOTH_LEGACY_RANGES,104602:SMOOTH_REV2_RANGES,
              104603:SMOOTH_REV3_RANGES,104604:SMOOTH_PARAMETER_RANGES,
              104605:SMOOTH_PARAMETER_RANGES,104606:SMOOTH_PARAMETER_RANGES,104701:SMOOTH_PARAMETER_RANGES,104801:SMOOTH_PARAMETER_RANGES}[capability]
    if parameters is not None and any(parameters[key] > high + .002
            for key,(_,high) in zip(SMOOTH_PARAMETER_KEYS,ranges)):
        raise ValueError('参数超出当前板上范围；请烧录本次1046新固件（能力104604），未启动')


def smooth_parameter_match(actual,wanted):
    return all(abs(actual[k]-wanted[k])<.002 for k in SMOOTH_PARAMETER_KEYS)


def smooth_parameter_text(values):
    return '板上平滑参数：'+ ' / '.join(f'{label} {values[k]:g}' for k,label in
        zip(SMOOTH_PARAMETER_KEYS,('加速','减速','变化率','响应','前视ms','收尾ms')))


def smooth_parameter_controls(parent, variables, read_command):
    """UI construction only; presets fill text and never send commands."""
    from tkinter import ttk
    for i,(label,var) in enumerate(zip(SMOOTH_PARAMETER_LABELS,variables)):
        item=ttk.Frame(parent);item.grid(row=i//3,column=i%3,sticky='w',padx=3,pady=2)
        ttk.Label(item,text=label,width=20).pack(side='left')
        ttk.Entry(item,textvariable=var,width=8).pack(side='left')
    buttons=ttk.Frame(parent);buttons.grid(row=0,column=3,rowspan=2,sticky='w')
    ttk.Button(buttons,text='读取平滑参数',command=read_command).pack(side='left',padx=2)
    def fill(values):
        for var,v in zip(variables,values):var.set('' if v is None else f'{v:g}')
    ttk.Button(buttons,text='1046初值',command=lambda:fill(SMOOTH_PARAMETER_DEFAULTS)).pack(side='left',padx=2)
    ttk.Button(buttons,text='留空沿用',command=lambda:fill((None,)*6)).pack(side='left',padx=2)


def smooth_choice(value=None):
    """An explicit operator choice; missing legacy preferences mean no write."""
    if value is None or value in ('', '沿用', SMOOTH_LABELS[0]):
        return None
    if isinstance(value, bool):
        return value
    if type(value) is int and value in (0, 1):
        return bool(value)
    if value in ('开', '1', SMOOTH_LABELS[1], '开（1046）', '开（1046/1047）'):
        return True
    if value in ('关', '0', SMOOTH_LABELS[2], '关（1046）', '关（1046/1047）'):
        return False
    raise ValueError('平滑定位请选择沿用板上、开或关')


def smooth_fields(frame):
    """1046 page18; currents/scales are controller observations, not measurements."""
    if (len(frame) != 25 or frame[16] not in (1046,1047,1048) or frame[24] != 18
            or not all(isinstance(v, (int,float)) and math.isfinite(v) for v in frame)
            or frame[0] not in (0,1) or frame[1] not in SMOOTH_PHASES
            or not 0 <= frame[5] <= 1 or frame[6] not in (1,2,3,4)):
        raise ValueError('需要1046/1047/1048完整平滑状态页18')
    return {'enabled':bool(frame[0]), 'phase':int(frame[1]),
            'phase_name':SMOOTH_PHASES[int(frame[1])],
            'raw_rpm':frame[2], 'shaped_rpm':frame[3],
            'acceleration_rpm_s':frame[4], 'normal_output_scale':frame[5],
            'error_deg':frame[11], 'heading_rate_dps':frame[12],
            'accel_limit_rpm_s':frame[13], 'decel_limit_rpm_s':frame[14],
            'jerk_limit_rpm_s2':frame[15]}


def smooth_text(frame):
    s = smooth_fields(frame)
    return (f"平滑定位 {'开' if s['enabled'] else '关'} / {s['phase_name']} | "
            f"原始RPM {s['raw_rpm']:+.2f} → 规划RPM {s['shaped_rpm']:+.2f}，"
            f"加速度 {s['acceleration_rpm_s']:+.1f}RPM/s，正常输出比例 {s['normal_output_scale']:.2f}")


def smooth_summary(record):
    local = isinstance(record.get('request'), dict)
    points = []
    for item in record.get('frames', []):
        if item.get('page') != 18:
            continue
        try:
            values = smooth_fields(item.get('values', []))
        except ValueError:
            continue
        t = item.get('elapsed_s' if local else 's')
        if isinstance(t, (int,float)) and math.isfinite(t):
            points.append({'s':t, **values})
    return {'scope':'页18分时软件观测，非连续同步控制记录',
            'observations':points, 'count':len(points)}


def track_fields(frame):
    """1048 page20: one software observation; wheel samples have their own ages.

    The target rate is estimated from accepted target positions on the chassis,
    not a separately transmitted handheld gyro sample. No source-onset timing.
    """
    if (len(frame) != 25 or frame[16] != 1048 or frame[24] != 20
            or not all(isinstance(v, (int,float)) and math.isfinite(v) for v in frame)
            or frame[5] not in (0,1) or frame[6] not in (1,2,3,4)
            or frame[7] != 1 or frame[10] not in (0,1,2,3,4,5)
            or frame[17] != 3 or frame[18] not in (0,1,2)
            or not 0 <= frame[19] <= EXTENDED_SPEED_LIMIT
            or frame[20] not in (0,1,2) or not 0 <= frame[21] <= 65535):
        raise ValueError('需要1048完整跟随控制观测页20')
    feedback = [frame[i] for i in (13,14,15,23)]
    return {'target_rate_estimate_dps':frame[0], 'feedforward_rpm':frame[1],
            'raw_rpm':frame[2], 'shaped_rpm':frame[3],
            'feedback_mean_raw_rpm':frame[4], 'active_braking':bool(frame[5]),
            'target_deg':frame[11], 'error_deg':frame[12],
            'actual_deg':frame[11]-frame[12], 'feedback_raw_rpm':feedback,
            'af_state':int(frame[10]), 'af_fault':int(frame[9]),
            'motor_fault':int(frame[8]), 'heading_state':int(frame[20]),
            'heading_error':int(frame[22]), 'peer_age_ms':frame[21],
            'stage':int(frame[18]), 'speed_limit_rpm':frame[19]}


def track_text(frame):
    s = track_fields(frame)
    return (f"跟随控制 | 目标角速度估计 {s['target_rate_estimate_dps']:+.1f}°/s，"
            f"前馈{s['feedforward_rpm']:+.1f}RPM，规划{s['shaped_rpm']:+.1f}RPM，"
            f"四轮反馈均值{s['feedback_mean_raw_rpm']:+.1f}RPM，"
            f"主动制动{'开' if s['active_braking'] else '关'}，"
            f"误差{s['error_deg']:+.2f}°")


def track_summary(record):
    local = isinstance(record.get('request'), dict)
    points = []
    for item in record.get('frames', []):
        if item.get('page') != 20:
            continue
        try:
            values = track_fields(item.get('values', []))
        except ValueError:
            continue
        t = item.get('elapsed_s' if local else 's')
        if isinstance(t, (int,float)) and math.isfinite(t):
            points.append({'s':t, **values})
    return {'scope':'1048同一软件观测点；各轮反馈有采样年龄，页面分时回传，不能直接计算端到端T10',
            'target_rate_source':'车板对已接受目标角的位置差分估计',
            'observations':points, 'count':len(points),
            'active_braking_observations':sum(p['active_braking'] for p in points)}


def tolerance_pair(tolerance=None, exit_tolerance=None, *, from_board=False):
    blank = lambda v: v is None or (isinstance(v, str) and not v.strip())
    if blank(tolerance) and blank(exit_tolerance):
        return None, None
    if blank(tolerance) or blank(exit_tolerance):
        raise ValueError('到位/退出容差需同时填写，或同时留空沿用板上值')
    if isinstance(tolerance, bool) or isinstance(exit_tolerance, bool):
        raise ValueError('容差必须是数字')
    try:
        a, b = float(tolerance), float(exit_tolerance)
    except (ValueError, TypeError) as exc:
        raise ValueError('容差必须是数字') from exc
    if not math.isfinite(a+b) or not .1 <= a <= 10 or not a < b <= 20:
        raise ValueError('容差要求0.1≤到位≤10，且到位<退出≤20°')
    if not from_board and (abs(a-round(a, 3)) > 1e-9 or abs(b-round(b, 3)) > 1e-9):
        raise ValueError('容差最多3位小数')
    return (round(a, 6), round(b, 6)) if from_board else (a, b)


def pair_from_frame(frame):
    if len(frame) != 25 or frame[24] not in (3, 9, 11):
        raise ValueError('需要SETUP/LOCALSETUP/FOLLOWSETUP容差回读')
    return tolerance_pair(frame[2], frame[7], from_board=True)


def tolerance_commands(current, requested):
    current = tolerance_pair(*current, from_board=True)
    requested = tolerance_pair(*requested)
    if requested == (None, None) or requested == current:
        return []
    a, b = requested
    commands = [(f'ATOL={a:g}', 0, a), (f'AEXIT={b:g}', 1, b)]
    # Keep the intermediate state valid under the firmware's strict ordering.
    if a >= current[1]:
        commands.reverse()
    return [command for command, index, value in commands if abs(current[index]-value) > 1e-6]


def position_summary(record):
    local = isinstance(record.get('request'), dict)
    points, bad = [], 0
    for item in record.get('frames', []):
        f = item.get('values', [])
        t = item.get('elapsed_s') if local else item.get('s')
        if len(f) != 25 or not isinstance(t, (int, float)) or not math.isfinite(t):
            continue
        if item.get('page') != (8 if local else 2):
            continue
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in f):
            continue
        if f[9] or f[8] or f[22] or f[20] == 2:
            bad += 1
        if f[10] == 3 and f[7] == 1 and f[20] == 1 and not f[8] and not f[9] and not f[22]:
            if not local and not 0 <= f[21] < 150:
                continue
            rpm = (f[11+int(f[6])] if f[18] == 1 and f[6] in (1,2,3,4)
                   else max(f[12:16], key=abs))
            points.append({'s':float(t), 'target':f[0], 'actual':f[1], 'error':f[2],
                           'rpm':rpm, 'rate':f[11]})
    result = {'scope':'PC分时遥测，未自动确认物理精度', 'mode':'LOCAL' if local else 'FOLLOW',
              'angle_observations':len(points), 'fault_observations':bad,
              'settings_readback':record.get('settings_readback', {}), 'available':False}
    smoothing = smooth_summary(record)
    if smoothing['count']:
        result['smoothing'] = smoothing
    tracking = track_summary(record)
    if tracking['count']:
        result['tracking'] = tracking
    if not local and any(item.get('page')==2 and len(item.get('values',[]))==25
                         and item['values'][16]==1048 for item in record.get('frames',[])):
        result['zero_rpm_note'] = '1048零RPM也可能是主动制动；结合TRACK与实测轮速，不能单凭零需求判断到位或死区。'
    if not points:
        result['meaning'] = '没有足够健康ACTIVE角度观测'
        return result
    points.sort(key=lambda x:x['s'])
    stable = []
    for point in reversed(points):
        if abs(point['target']-points[-1]['target']) > .2:
            break
        if stable and stable[-1]['s']-point['s'] > 3.5:
            break
        stable.append(point)
    stable.reverse()
    tail = [x for x in stable if x['s'] >= points[-1]['s']-3]
    cfg = record.get('settings_readback') or {}
    atol = cfg.get('tolerance')
    valid_atol = isinstance(atol, (int,float)) and math.isfinite(atol) and atol >= .1
    hold = []
    if valid_atol:
        for point in reversed(stable):
            if abs(point['error']) > atol or abs(point['rate']) >= 3 or abs(point['rpm']) > .001:
                break
            hold.append(point)
    hold_seconds = hold[0]['s']-hold[-1]['s'] if len(hold) > 1 else 0.
    direction = 1 if stable[0]['target']-stable[0]['actual'] >= 0 else -1
    result.update(available=True, last_target_deg=points[-1]['target'],
                  last_error_deg=points[-1]['error'], tail_median_error_deg=statistics.median(x['error'] for x in tail),
                  tail_peak_to_peak_error_deg=max(x['error'] for x in tail)-min(x['error'] for x in tail),
                  tail_span_s=tail[-1]['s']-tail[0]['s'], stable_target_span_s=stable[-1]['s']-stable[0]['s'],
                  tail_median_rpm=statistics.median(x['rpm'] for x in tail),
                  observed_overshoot_deg=max(0.,max(direction*(x['actual']-x['target']) for x in stable)),
                  zero_rpm_residual_observations=sum(abs(x['rpm'])<.001 and abs(x['error'])>.5 for x in tail),
                  observed_arrival_hold_s=hold_seconds,
                  sufficient_tail=len(tail)>=3 and tail[-1]['s']-tail[0]['s']>=2,
                  meaning='观测到位保持仅描述PC页面，不等于外部尺具或整车验收通过')
    result['observed_first_within_s'] = (next((x['s'] for x in stable if abs(x['error']) <= atol), None)
                                         if valid_atol else None)
    request = record.get('request' if local else 'settings') or {}
    stage = request.get('stage')
    motors = []
    for item in record.get('frames', []):
        f = item.get('values', []);t = item.get('elapsed_s') if local else item.get('s')
        if (len(f) != 25 or item.get('page') not in (0, 1) or not isinstance(t, (int,float))
                or not math.isfinite(t)
                or not all(isinstance(v, (int,float)) and math.isfinite(v) for v in f)):
            continue
        if not tail[0]['s'] <= t <= points[-1]['s']+1 or f[11] not in (-1,1) or f[8]:
            continue
        motors.append({'s':t, 'target_raw_rpm':f[0]*f[11], 'feedback_raw_rpm':[v*f[11] for v in f[12:16]],
                       'selected_current_command_raw':f[2], 'fresh_mask':int(f[9]), 'wheel':int(f[6])})
    candidates = []
    if stage in (1,2):
        for m in motors:
            members = [m['wheel']-1] if stage == 1 and 1 <= m['wheel'] <= 4 else list(range(4))
            mask = sum(1 << x for x in members)
            if (0 < abs(m['target_raw_rpm']) <= 20 and m['fresh_mask'] & mask == mask
                    and all(abs(m['feedback_raw_rpm'][i]) < 1 for i in members)):
                candidates.append(m)
    result['motor_tail_observations'] = motors
    result['low_speed_zero_feedback_candidates'] = candidates
    result['motor_note'] = 'MOTOR与角度页分时；电流为指令，候选不等于已证明静摩擦'
    return result


def summary_text(summary):
    if not summary.get('available'):
        return '定位汇总：健康ACTIVE观测不足'
    cfg = summary.get('settings_readback', {})
    pair = f"{cfg.get('tolerance','?')}/{cfg.get('exit_tolerance','?')}"
    return (f"{summary['mode']}末段（容差{pair}°）：目标{summary['last_target_deg']:+.2f}°，"
            f"误差中位{summary['tail_median_error_deg']:+.3f}°，"
            f"计算RPM{summary['tail_median_rpm']:+.2f}，"
            f"目标稳定{summary['stable_target_span_s']:.1f}s，"
            f"观测到位保持{summary['observed_arrival_hold_s']:.1f}s" +
            ('' if summary.get('sufficient_tail') else '；末段观测不足2秒'))


def launch_other_panel(current, target):
    if target not in ('dual_follow_panel.py', 'local_angle_panel.py'):
        raise ValueError('未知测试面板')
    path = Path(current).resolve().parent / target
    return subprocess.Popen([sys.executable, '-B', str(path)], cwd=str(path.parent.parent),
                            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
