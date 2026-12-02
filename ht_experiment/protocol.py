"""HT V1.0.7 wire format, decoded from the supplied vendor source."""
import math
import struct

WHEELS = ('front_left', 'front_right', 'rear_left', 'rear_right')


def motion_packet(vx, vy, wz):
    """FTFD mode: velocities in m/s, m/s and rad/s; standard CAN ID 0x001."""
    values = (vx, vy, wz)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        raise ValueError('Motion values must be finite numbers')
    words = [int(v * 1000) for v in values]
    if any(abs(v) > 32767 for v in words):
        raise ValueError('Motion exceeds signed 16-bit wire range')
    # Unlike the vendor pkgSetVelocity helper, both vy bytes are correct.
    return struct.pack('<BBhhh', 1, 1, *words)


def decode(can_id, data):
    """Return partial topic updates; fields without a received source stay absent."""
    if len(data) != 8:
        return {}
    d = data
    if can_id == 0x10:
        a, b, c = struct.unpack_from('<hhh', d, 2)
        if d[1] not in (0, 1, 2):
            return {}
        m = dict(motion_mode=d[1], linear=0., steering=0., angular=0.,
                 linear_x=0., linear_y=0., angular_z=0.)
        if d[1] == 1:
            m.update(linear_x=a/1000, linear_y=b/1000, angular_z=c/1000)
        else:
            m.update(linear=a/1000, steering=math.radians(b/100), angular=c/1000)
        return {'motion': m}
    if can_id == 0x11:
        return {'state': dict(control_mode=d[2], remote_control_online=bool(d[3]&1),
                    stop_button=bool(d[3]&2), remote_control_stop=bool(d[3]&4),
                    software_stop=bool(d[3]&8), motor_drive_error=bool(d[4]),
                    motor_encoder_error=bool(d[5] or d[6]&15)),
                'battery': dict(voltage=int.from_bytes(d[:2], 'little')/10, percent=d[7])}
    if can_id == 0x30:
        return {'state': dict(front_collision=bool(d[0]&1), rear_collision=bool(d[0]&2),
                    lamp_enable=bool(d[0]&4), motor_drive_online=not bool(d[2]&15))}
    if can_id in (0x12, 0x13) and 1 <= d[1] <= 4:
        wheel = WHEELS[d[1]-1]
        value = struct.unpack_from('<h', d, 2)[0]
        if can_id == 0x12:
            return {'speed': {wheel: value}, 'encoder': {wheel: int.from_bytes(d[4:], 'little')}}
        return {'angle': {wheel: math.radians(value/100)}}
    if can_id in (0x40, 0x41):
        names = WHEELS if can_id == 0x41 else tuple(n.replace('_', '_steering_', 1) for n in WHEELS)
        return {'current': dict(zip(names, (v/10 for v in struct.unpack('<hhhh', d))))}
    if can_id in (0x42, 0x43):
        return {'errors': {('steer_' if can_id == 0x42 else 'drive_') + n: v
                           for n, v in zip(WHEELS, struct.unpack('<HHHH', d))}}
    if can_id == 0x14:
        return {'auto_charge': dict(online=not bool(d[0]), state=d[1],
                    limit_switch=bool(d[2]&1), relays=bool(d[2]&2),
                    voltage=bool(d[2]&4), infrared=d[3])}
    if can_id == 0x15:
        return {'remote': dict(zip(('rocker_right_x', 'rocker_right_y',
                        'rocker_left_y', 'rocker_left_x'), struct.unpack('<hhhh', d)))}
    if can_id == 0x16:
        return {'remote': dict(round_left_vra=struct.unpack_from('<h',d)[0],
                    round_right_vrb=struct.unpack_from('<h',d,2)[0],
                    key_swa=d[4]&3, key_swb=(d[4]>>2)&3, key_swc=(d[4]>>4)&3,
                    key_swd=(d[4]>>6)&3, online=not bool(d[5]&1))}
    if can_id == 0x50:
        return {'bms': dict(is_offline=bool(d[0]&1), is_warning=bool(d[0]&2),
                    charge_mos_is_open=bool(d[0]&4), discharge_mos_is_open=bool(d[0]&8),
                    state=d[1], voltage=int.from_bytes(d[2:4],'little')/10,
                    current=int.from_bytes(d[4:6],'little',signed=True)/10,
                    soc=int.from_bytes(d[6:8],'little')/10)}
    if can_id == 0x51:
        return {'bms': dict(remain_capacity=int.from_bytes(d[:2],'little')/100,
                    maximum_temperature_value=struct.unpack_from('<b',d,2)[0],
                    minimum_temperature_value=struct.unpack_from('<b',d,3)[0])}
    if can_id == 0x52:
        return {'bms': {'warning': list(d)}}
    return {}
