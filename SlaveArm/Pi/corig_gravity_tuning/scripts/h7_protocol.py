"""Single-arm H7 USB wire codec. No ROS, serial IO, or implicit angle conversion."""
import math
import struct

CONTROL = 0x20
DIAGNOSTICS = 0x21
FAULT = 0x22
TORQUE = 0x23
DYNAMICS = 0x24
SELECTED_TORQUE = 0x25
REMOTE = 0x30
STREAM_POINT, STREAM_DELTA, STREAM_PROGRESS = 0x26, 0x27, 0x28
STREAM_BLOCK = 16
STREAM_WINDOW = 8


def stream_point(session, segment, index, stamp, raw, base):
    """Return a reusable (type, payload) pair. All deltas refer to the block's full float32 bytes."""
    prefix = struct.pack('<4I', session, segment, index, stamp)
    if len(raw) != 56 or (index % STREAM_BLOCK and len(base) != 56):
        raise ValueError('Invalid trajectory point or block base')
    if index % STREAM_BLOCK == 0:
        return STREAM_POINT, prefix + raw
    fields = 0
    masks = []
    differences = bytearray()
    for field in range(14):
        mask = 0
        for byte in range(4):
            k = 4 * field + byte
            diff = raw[k] ^ base[k]
            if diff:
                mask |= 1 << byte
                differences.append(diff)
        if mask:
            fields |= 1 << field
            masks.append(mask)
    packed = bytearray((len(masks) + 1) // 2)
    for i, mask in enumerate(masks):
        packed[i // 2] |= mask << (4 * (i % 2))
    delta = struct.pack('<H', fields) + packed + differences
    if len(delta) >= len(raw):
        return STREAM_POINT, prefix + raw
    return STREAM_DELTA, prefix + delta


def stream_frame(packet, sequence):
    """Retransmissions carry a fresh transport sequence but the same logical point."""
    kind, body = packet
    wire = struct.pack('<2sBBHH', bytes((0xa5, 0x5a)), 1, kind, len(body), sequence) + body
    return wire + struct.pack('<H', crc16(wire))


ACTIONS = {'target': 0, 'stop': 1, 'jog': 2, 'capture_closed': 3, 'home': 5, 'set_zero': 6, 'target_drive': 7, 'motor_target': 8, 'timed_reference': 9}
ACTIONS['torque_mode'] = 10


def crc16(data):
    """BoardLink reflected 0x8408, initial FFFF, no final xor."""
    value = 0xffff
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8408 if value & 1 else 0)
    return value


def encode_control(command, sequence):
    """Validate action/target only; H7 owns per-motor motion settings (52-byte frame)."""
    action = ACTIONS[command['action']]
    session, request_id = command['session'], command['request_id']
    if any(type(value) is not int or not 1 <= value <= 0xffffffff for value in (session, request_id)):
        raise ValueError('Nonzero uint32 session/request_id required')
    mask = command.get('mask', 0)
    if type(mask) is not int or not 0 <= mask <= 255 or (action not in (0, 6, 7, 8, 9) and mask):
        raise ValueError('Invalid target mask')
    if action == 7 and not mask & 128:
        raise ValueError('Drive target requires grip bit')
    if action in (6, 8) and (mask == 0 or mask & (mask - 1)):
        raise ValueError('Motor action requires exactly one motor bit')
    joints = command.get('joint_rad', [0.0] * 7)
    if len(joints) != 7:
        raise ValueError('Exactly seven control-layer joint angles required')
    values = list(joints) + [command.get('value', 0.0)]
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
        raise ValueError('Finite numeric fields required')
    if action == 0 and (mask == 0 or mask & 128 and not 0 <= values[7] <= 1):
        raise ValueError('Invalid target/opening')
    if action == ACTIONS['torque_mode'] and values[7] not in (0, 1, 2, *range(16,32)):
        raise ValueError('Invalid torque mode')
    payload = struct.pack('<IIBB8f', session, request_id, action, mask, *values)
    if action == ACTIONS['timed_reference']:
        stamp = command.get('trajectory_time_ms')
        speed = command.get('joint_velocity_rad_s')
        if (mask != 127 or type(stamp) is not int or not 0 <= stamp <= 0xffffffff or
                not isinstance(speed, list) or len(speed) != 7 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in speed)):
            raise ValueError('Timed reference requires seven velocities and a uint32 trajectory time')
        payload += struct.pack('<I7f', stamp, *speed)
    header = struct.pack('<2sBBHH', b'\xa5\x5a', 1, CONTROL, len(payload), sequence & 0xffff)
    frame = header + payload
    return frame + struct.pack('<H', crc16(frame))


class Parser:
    """Bounded resynchronizing stream parser; fragmentation is independent of frames."""
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 8:
            marker = self.buffer.find(b'\xa5\x5a')
            if marker < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == b'\xa5' else b''
                break
            if marker:
                del self.buffer[:marker]
            if len(self.buffer) < 8:
                break
            _, version, kind, length, sequence = struct.unpack_from('<2sBBHH', self.buffer)
            if version != 1 or length > 256:
                del self.buffer[0]
                continue
            total = length + 10
            if len(self.buffer) < total:
                break
            frame = self.buffer[:total]
            if crc16(frame[:-2]) != struct.unpack_from('<H', frame, total - 2)[0]:
                del self.buffer[0]
                continue
            frames.append((kind, sequence, bytes(frame[8:-2])))
            del self.buffer[:total]
        return frames


def decode_fault(payload):
    """Decode the H7 event envelope. The code is stable and opaque to the bridge."""
    if len(payload) != 16:
        raise ValueError('Unexpected H7 fault payload length')
    session, request, event, code = struct.unpack('<IIII', payload)
    if not session or not event or not code:
        raise ValueError('Invalid H7 fault event')
    return dict(session=session, h7_request_id=request, event_id=event, code=code)


def decode_torque(payload, selected=False):
    """Decode commanded torque from the snapshot paired with diagnostic angles."""
    if len(payload) != 106:
        raise ValueError('Unexpected H7 torque observation length')
    stamp, session, mode, mask = struct.unpack_from('<IIBB', payload)
    if not session or mode not in (range(16, 32) if selected else (0, 1, 2)):
        raise ValueError('Invalid H7 torque observation')
    result = {'time_ms': stamp, 'session': session, 'mode': mode, 'valid_mask': mask}
    for offset, field in enumerate(('gravity_nm', 'closed_loop_nm', 'output_nm')):
        values = struct.unpack_from('<8f', payload, 10 + 32 * offset)
        if any(mask & (1 << joint) and not math.isfinite(value) for joint, value in enumerate(values)):
            raise ValueError('Invalid H7 commanded torque')
        result[field] = [value if mask & (1 << joint) else None for joint, value in enumerate(values)]
    return result


def decode_dynamics(payload):
    """Decode optional per-drive requests without substituting zeros for invalid channels."""
    if len(payload) != 73:
        raise ValueError('Unexpected H7 dynamics observation length')
    stamp, session, mask = struct.unpack_from('<IIB', payload)
    if not session:
        raise ValueError('Invalid H7 dynamics session')
    terms = {}
    for i, field in enumerate(('friction_nm', 'inertia_nm')):
        values = struct.unpack_from('<8f', payload, 9 + 32*i)
        if any(mask & (1 << j) and not math.isfinite(v) for j, v in enumerate(values)):
            raise ValueError('Invalid H7 dynamics torque')
        terms[field] = [v if mask & (1 << j) else None for j, v in enumerate(values)]
    return (session, stamp, mask), terms


def decode_diagnostics(payload):
    """Decode v3 control observations. Fault reasons travel in separate events."""
    if len(payload) != 193 or struct.unpack_from('<I', payload, 124)[0] != 3:
        raise ValueError('Unexpected H7 diagnostic version or length')
    stamp, session, request, phase, flags, valid = struct.unpack_from('<IIIBBB', payload)
    answer = dict(time_ms=stamp, session=session, h7_request_id=request, phase=phase,
                  flags=flags, valid_mask=valid, motor_link=list(payload[91:99]),
                  motor_fault_mask=payload[99], diagnostics_version=3)
    answer['position'] = list(struct.unpack_from('<8f', payload, 15))
    answer['applied_target'] = list(struct.unpack_from('<8f', payload, 47))
    answer.update(zip(('grip_drive_rad', 'grip_drive_target_rad', 'closed_coordinate_rad'),
                      struct.unpack_from('<3f', payload, 79)))
    generation, source, physical, web, rearm = struct.unpack_from('<IBBBB', payload, 100)
    if source > 2 or any(value > 1 for value in (physical, web, rearm)):
        raise ValueError('Invalid remote source status')
    answer['remote'] = dict(time_ms=stamp, session=session, generation=generation, source=source,
                            physical_live=bool(physical), web_live=bool(web), rearm_required=bool(rearm))
    # 临时归零诊断：定位接触判定故障后移除。
    torque, speed, elapsed, contact_flags = struct.unpack_from('<ffII', payload, 108)
    answer.update(home_closing_torque_nm=torque if contact_flags & 8 else None,
                  home_relative_speed_rad_s=speed if contact_flags & 8 else None,
                  home_contact_elapsed_ms=elapsed if contact_flags & 8 else None,
                  home_contact_flags=contact_flags & 0x3fffffff,
                  compact_stream=bool(contact_flags & 0x40000000),
                  timed_reference=bool(contact_flags & 0x80000000))
    mask = payload[192]
    velocity = struct.unpack_from('<8f', payload, 128)
    torque = struct.unpack_from('<8f', payload, 160)
    for joint in range(8):
        if mask & (1 << joint) and not (math.isfinite(velocity[joint]) and math.isfinite(torque[joint])):
            raise ValueError('Invalid H7 motion feedback for a valid joint')
    answer.update(motion_feedback_mask=mask,
                  velocity_rad_s=[value if mask & (1 << joint) else None for joint, value in enumerate(velocity)],
                  feedback_torque_nm=[value if mask & (1 << joint) else None for joint, value in enumerate(torque)])
    return answer


def json_values(value):
    """Strict JSON cannot carry NaN; retain unavailability as null, never zero."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: json_values(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_values(item) for item in value]
    return value


def encode_remote(remote, session, sequence):
    """One web input state, never a delayed motion target; H7 owns DBUS validation/arbitration."""
    controller, revision = remote['controller'], remote['sequence']
    active, dbus = remote['active'], remote['dbus']
    if any(type(value) is not int or not 1 <= value <= 0xffffffff for value in (session, controller, revision)):
        raise ValueError('Nonzero uint32 USB/controller/input identifiers required')
    if type(active) is not bool or not isinstance(dbus, bytes) or len(dbus) != 18:
        raise ValueError('Boolean activity and exactly 18 DBUS bytes required')
    payload = struct.pack('<IIIB', session, controller, revision, active) + dbus
    frame = struct.pack('<2sBBHH', b'\xa5\x5a', 1, REMOTE, len(payload), sequence & 0xffff) + payload
    return frame + struct.pack('<H', crc16(frame))


def encode_dbus(channels, switches, wheel=0, mouse=(0, 0, 0), buttons=(False, False), keys=0):
    """Encode the existing H7 decoder's DBUS bit layout; no actuator mapping is added."""
    if len(channels) != 4 or len(switches) != 2 or len(mouse) != 3 or len(buttons) != 2:
        raise ValueError('Four axes, two switches, three mouse axes and two buttons required')
    if any(type(value) is not int or not -660 <= value <= 660 for value in [*channels, wheel]):
        raise ValueError('DBUS axes/wheel must be integer -660..660')
    if any(type(value) is not int or value not in (1, 2, 3) for value in switches):
        raise ValueError('DBUS switches must be up=1/down=2/middle=3')
    if any(type(value) is not int or not -32768 <= value <= 32767 for value in mouse):
        raise ValueError('Mouse axes must fit int16')
    if any(type(value) is not bool for value in buttons) or type(keys) is not int or not 0 <= keys <= 65535:
        raise ValueError('Boolean mouse buttons and uint16 key bitmap required')
    packed = sum((value + 1024) << (11*index) for index, value in enumerate(channels))
    raw = bytearray(packed.to_bytes(6, 'little'))
    raw[5] |= (switches[0] << 6) | (switches[1] << 4)
    raw.extend(struct.pack('<3h2BHH', *mouse, *buttons, keys, wheel + 1024))
    return bytes(raw)
