"""Flash, readback-verify, and live SWD monitor for mc02_merged (520 MHz unified firmware)."""
import argparse
import hashlib
import json
import math
import struct
import time
from datetime import datetime
from pathlib import Path

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.core.session import Session
from pyocd.core.target import Target
from pyocd.flash.file_programmer import FileProgrammer

ROOT = Path(__file__).resolve().parent
BIN_PATH = ROOT / 'artifacts' / 'mc02_merged.bin'
ELF_PATH = ROOT / 'artifacts' / 'mc02_merged.elf'
RECORDS_DIR = ROOT / 'records'

DEFAULT_PROBE = 'b7224cd6'
OPT_ADDRS = (0x5200201C, 0x5200202C, 0x52002030, 0x52002034, 0x52002040, 0x52002070)

RC_MODE_NAMES = {
    0: 'SAFE_HOLD (安全原位保持)',
    1: 'ARM_HOLD (左上+右上: 机械臂原位保持)',
    2: 'ARM_DOF1 (左上+右中: 末端 X/Y + Pitch/Yaw)',
    3: 'ARM_DOF2 (左上+右下: 末端 Z/Y + Pitch/Roll)',
    4: 'GIMBAL_SAFE (左中+右上: 云台安全档 原位保持)',
    5: 'GIMBAL_CTRL (左中+右中: 控制云台)',
}
SW_NAMES = {0: '离线', 1: '上', 2: '下', 3: '中'}
ARM_PHASES = [
    'STILL', 'CHECK', 'TIMEOUT_WRITE', 'CAPTURE', 'PRIME', 'ENABLE',
    'SUPPORT', 'HOLD', 'TELEOP', 'DISABLING', 'WAITING', 'LOCKED', 'RECOVER_STOP', 'RECOVER_CLEAR',
]
ARM_FAULTS = [
    'OK', 'BUS', 'BAD_REGISTER', 'BAD_STATUS', 'TOO_HOT',
    'WRONG_TURN', 'TRACKING', 'MODE_TIMEOUT', 'NO_RESPONSE', 'RELEASE_FAILED',
]
GIMBAL_PHASES = [
    'PRECHECK', 'REG_CHECK', 'SET_TO', 'ENABLE', 'HOLD', 'TELEOP',
    'DISABLING', 'RESTORE_TO', 'STOPPED', 'OFFLINE', 'FAULT',
]
GIMBAL_FAULTS = [
    'NONE', 'POWER_OFF', 'CAN_BUS', 'PRECHECK_NO_DM', 'PRECHECK_STATE',
    'REG_READ', 'REG_MISMATCH', 'REG_WRITE_TO', 'ENABLE_FAIL', 'NO_REPLY',
    'MOTOR_ERR', 'OVERTEMP', 'POS_JUMP', 'OVERSPEED', 'OVER_TORQUE', 'TRACKING', 'TX_FAIL', 'YAW_RANGE',
]
G_PMAX = (12.5, 12.566, 12.566)
G_LABELS = ('Yaw', 'Pitch1', 'Pitch2')


def load_symbols() -> dict:
    with ELF_PATH.open('rb') as f:
        elf = ELFFile(f)
        return {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}


def open_session(probe_uid: str):
    options = {'cmsis_dap.prefer_v1': True, 'cmsis_dap.limit_packets': True}
    d = Session(None, no_config=True, options=options)
    s = ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid, blocking=False, target_override='stm32h723xx',
        frequency=3000000, options=options, connect_mode='attach',
        resume_on_disconnect=False, auto_unlock=False, no_config=True,
    )
    del d
    if s is None:
        raise SystemExit(f'未发现 Horco 调试器 {probe_uid}')
    return s


def read_snapshot(t, sym: dict) -> dict:
    sys_raw = bytes(t.read_memory_block8(sym['sys_status'], 64))
    sv = struct.unpack('<16I', sys_raw)
    rc_raw = bytes(t.read_memory_block8(sym['rc'], 64))
    rv = struct.unpack('<3I5h6B16H4B', rc_raw)

    g_raw = bytes(t.read_memory_block8(sym['gimbal'], 14 * 4 + 3 * 21 * 4))
    gh = struct.unpack_from('<8Ii5I', g_raw, 0)
    g_axes = []
    for i in range(3):
        af = struct.unpack_from('<5I5i11I', g_raw, 56 + i * 84)
        pos_deg = math.degrees((2.0 * af[13] / 65535.0 - 1.0) * G_PMAX[i])
        ref_deg = math.degrees((2.0 * af[3] / 65535.0 - 1.0) * G_PMAX[i])
        g_axes.append({
            'label': G_LABELS[i],
            'pos': af[13], 'deg': round(pos_deg, 2),
            'ref_deg': round(ref_deg, 2),
            'fb_nm': round(af[7] / 1e6, 3),
            'est_nm': round(af[6] / 1e6, 3),
            'err': af[16], 'tmos': af[17], 'rx': af[12],
        })

    arm_raw = bytes(t.read_memory_block8(sym['arm'], 10 * 4 + 7 * 40))
    ah = struct.unpack_from('<10I', arm_raw, 0)
    recovery = struct.unpack('<3I', bytes(t.read_memory_block8(sym['arm'] + 320, 12)))
    arm_axes = []
    for i in range(7):
        af = struct.unpack_from('<7fIBBHI', arm_raw, 40 + i * 40)
        arm_axes.append({
            'axis': f'J{i+1}',
            'deg': round(math.degrees(af[0]), 2),
            'ref_deg': round(math.degrees(af[3]), 2),
            'torque': round(af[2], 2),
            'mode': af[8],
            'missed': af[9],
        })

    ik_raw = bytes(t.read_memory_block8(sym['arm_ik_status'], 4 * 37))
    ikv = struct.unpack('<2If3f3f7f7f7f7f', ik_raw)

    return {
        'core': str(t.get_state()),
        'magic': hex(sv[0]),
        'version': hex(sv[1]),
        'sysclk_hz': sv[2],
        'tick': sv[3],
        'rc_mode': RC_MODE_NAMES.get(sv[4], str(sv[4])),
        'rc_mode_id': sv[4],
        'max_loop_us': round(sv[6] / 520.0, 1),
        'last_loop_us': round(sv[7] / 520.0, 1),
        'last_ik_us': round(sv[8] / 520.0, 1),
        'max_ik_us': round(sv[9] / 520.0, 1),
        'can1_ready': bool(sv[10]),
        'can2_ready': bool(sv[11]),
        'hw': {
            'pwr_d3cr': hex(t.read32(0x58024818)),
            'flash_acr': hex(t.read32(0x52002000)),
            'rcc_d1cfgr': hex(t.read32(0x58024418)),
            'gpioc_odr': hex(t.read32(0x58020814)),
            'uart5_brr': t.read32(0x4000500C),
        },
        'rc': {
            'online': bool(rv[10]), 'proto': {0: 'NONE', 1: 'DBUS', 2: 'SBUS'}.get(rv[13], str(rv[13])),
            'frames': rv[0], 'errors': rv[1],
            's1': f"{rv[8]}({SW_NAMES.get(rv[8], '?')})",
            's2': f"{rv[9]}({SW_NAMES.get(rv[9], '?')})",
            'ch': list(rv[3:7]),
        },
        'gimbal': {
            'phase': GIMBAL_PHASES[gh[0]] if gh[0] < len(GIMBAL_PHASES) else str(gh[0]),
            'fault': GIMBAL_FAULTS[gh[1]] if gh[1] < len(GIMBAL_FAULTS) else str(gh[1]),
            'fault_axis': gh[2], 'online_mask': hex(gh[5]),
            'ecr': gh[9], 'psr': hex(gh[10]), 'tx_retries': gh[11], 'tx_fail': gh[12],
            'axes': g_axes,
        },
        'arm': {
            'phase': ARM_PHASES[ah[0]] if ah[0] < len(ARM_PHASES) else str(ah[0]),
            'fault': ARM_FAULTS[ah[1]] if ah[1] < len(ARM_FAULTS) else str(ah[1]),
            'fault_axis': ah[2], 'stop_confirmed': hex(ah[8]), 'ik_active': bool(ah[9]),
            'axes': arm_axes,
            'timeout_seen_mask': hex(recovery[0]),
            'timeout_clear_sent_mask': hex(recovery[1]),
            'timeout_cleared_mask': hex(recovery[2]),
        },
        'ik': {
            'initialized': bool(ikv[0]), 'clamped': bool(ikv[1]),
            'sigma_min': round(ikv[2], 4),
            'tip_xyz_mm': [round(x, 2) for x in ikv[3:6]],
        },
    }


def verify_elf_bin() -> bytes:
    firmware = BIN_PATH.read_bytes()
    with ELF_PATH.open('rb') as f:
        elf = ELFFile(f)
        for seg in elf.iter_segments():
            if seg['p_type'] == 'PT_LOAD' and seg['p_filesz']:
                off = seg['p_paddr'] - 0x08000000
                if off < 0 or firmware[off:off + seg['p_filesz']] != seg.data():
                    raise SystemExit('ELF 与 BIN 不一致，终止烧录！')
    return firmware


def main():
    global BIN_PATH, ELF_PATH
    p = argparse.ArgumentParser(description='MC02 520 MHz 合并固件烧录校验与实时监视工具')
    act = p.add_mutually_exclusive_group(required=True)
    act.add_argument('--flash', action='store_true', help='烧录 mc02_merged.bin，全量回读校验并启动运行')
    act.add_argument('--monitor', action='store_true', help='只读实时监视系统状态（不暂停不复位）')
    p.add_argument('--probe', default=DEFAULT_PROBE)
    p.add_argument('--gimbal-trial', action='store_true', help='使用机械臂失能的云台试车版镜像和符号')
    p.add_argument('--halt-only', action='store_true', help='烧录后保持暂停，不自动运行')
    p.add_argument('--samples', type=int, default=10, help='监视采样次数')
    args = p.parse_args()

    if args.gimbal_trial:
        BIN_PATH = ROOT / 'artifacts' / 'gimbal_trial' / 'mc02_merged.bin'
        ELF_PATH = BIN_PATH.with_suffix('.elf')
    sym = load_symbols()

    if args.flash:
        firmware = verify_elf_bin()
        with open_session(args.probe) as session:
            t = session.target
            if (t.read32(0x5C001000) & 4095) != 0x483:
                raise SystemExit('目标芯片不是 STM32H723')
            t.reset_and_halt(Target.ResetType.SYSRESETREQ)
            t.write32(0x5C001054, t.read32(0x5C001054) | (1 << 18))  # Freeze IWDG1 on halt
            opt_before = [hex(t.read32(a)) for a in OPT_ADDRS]

            FileProgrammer(session).program(str(BIN_PATH), base_address=0x08000000)
            t.reset_and_halt(Target.ResetType.SYSRESETREQ)
            readback = b''.join(
                bytes(t.read_memory_block8(0x08000000 + i, min(len(firmware) - i, 4096)))
                for i in range(0, len(firmware), 4096)
            )
            opt_after = [hex(t.read32(a)) for a in OPT_ADDRS]
            equal = (readback == firmware)
            opt_ok = (opt_before == opt_after)
            pc = hex(t.read_core_register('pc'))
            msp = hex(t.read_core_register('msp'))

            if not (equal and opt_ok):
                raise SystemExit(f'校验失败: readback={equal} opt={opt_ok}')

            startup = []
            if not args.halt_only:
                t.resume()
                for delay in (0.15, 0.5, 1.0, 1.8):
                    time.sleep(delay)
                    startup.append(read_snapshot(t, sym))

        now = datetime.now().astimezone()
        record = {
            'verified': now.isoformat(),
            'device': 'MC02 STM32H723 (520 MHz)',
            'probe': args.probe,
            'firmware': 'gimbal_trial' if args.gimbal_trial else 'mc02_merged',
            'size': len(firmware),
            'sha256': hashlib.sha256(firmware).hexdigest(),
            'readback_equal': equal,
            'option_bytes_unchanged': opt_ok,
            'pc': pc, 'msp': msp,
            'application_resumed': not args.halt_only,
            'startup': startup,
        }
        RECORDS_DIR.mkdir(parents=True, exist_ok=True)
        out = RECORDS_DIR / now.strftime('flash_verify_%Y%m%d_%H%M%S.json')
        out.write_text(json.dumps(record, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
        print(json.dumps(record, indent=2, ensure_ascii=False))
        print('Saved:', out)
        return

    with open_session(args.probe) as session:
        t = session.target
        for k in range(args.samples):
            snap = read_snapshot(t, sym)
            g = snap['gimbal']
            a = snap['arm']
            r = snap['rc']
            g_str = ' '.join(f"{x['label']}={x['deg']:+.1f}°({x['fb_nm']:+.2f}Nm)" for x in g['axes'])
            print(f"[{k+1:2d}] {snap['version']} {snap['sysclk_hz']/1e6:.0f}MHz tick={snap['tick']} "
                  f"loop={snap['last_loop_us']}/{snap['max_loop_us']}us ik={snap['last_ik_us']}/{snap['max_ik_us']}us "
                  f"| RC:{'ON' if r['online'] else 'OFF'} s1={r['s1']} s2={r['s2']} ch={r['ch']} -> {snap['rc_mode']}")
            print(f"     CAN1 Gimbal [{g['phase']}/{g['fault']}]: {g_str}")
            print(f"     CAN2 Arm    [{a['phase']}/{a['fault']}]: xyz={snap['ik']['tip_xyz_mm']} "
                  f"J={[x['deg'] for x in a['axes']]}")
            if k + 1 < args.samples:
                time.sleep(0.5)


if __name__ == '__main__':
    main()
