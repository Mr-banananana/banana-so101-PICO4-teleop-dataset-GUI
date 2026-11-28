"""Read-only SO-101 motor bus identification (no motion, no writes).

Two jobs, both safe to run while the arm is powered:

* ``candidate_port`` / ``discover_motor_bus`` — find the USB-serial adapter that
  actually carries the six-servo bus, by reading registers only.
* ``inspect_motors`` — dump the raw STS register snapshot used as evidence.

The pinned Feetech SDK lives in ``vendor/ftservo`` and is loaded from there, so
the GUI never depends on the training environment having it installed.
"""
import hashlib
import json
import sys
from pathlib import Path
from time import perf_counter as _now

ROOT = Path(__file__).resolve().parents[1]


# name, address, byte width. Values stay raw until the motor variant and its
# register units are confirmed. Reading a register never changes its value.
REGISTERS=(('min_position',9,2),('max_position',11,2),
           ('p_coefficient',21,1),('d_coefficient',22,1),('i_coefficient',23,1),
           ('minimum_startup_force',24,2),('cw_dead_zone',26,1),('ccw_dead_zone',27,1),
           ('homing_offset',31,2),('operating_mode',33,1),
           ('torque_enabled',40,1),('acceleration',41,1),
           ('goal_position',42,2),('goal_speed',46,2),
           ('present_position',56,2),('present_speed',58,2),
           ('present_load',60,2),('present_voltage',62,1),
           ('present_temperature',63,1),('present_current',69,2),
           ('maximum_velocity_limit',84,1),('maximum_acceleration',85,1))


def transact(packet,request):
    """Release the pinned SDK's busy flag if this transaction raises.

    Serial ownership remains with one worker. An already-busy transaction is
    never unlocked here; the SDK must report its normal COMM_PORT_BUSY.
    """
    port=getattr(packet,'portHandler',None)
    if port is None or port.is_using:return packet.txRxPacket(request)
    try:return packet.txRxPacket(request)
    finally:port.is_using=False


class STSRegisterReader:
    """Restricted SDK facade validating status size before slicing parameters.

    The pinned SDK readTxRx slices a short packet through its checksum. Use its
    packet transport instead and validate the complete frame, without changing
    the pinned source or exposing any write operations to the inspector.
    """
    def __init__(self, packet):self._packet=packet

    def readTxRx(self,motor_id,address,length):
        allowed={(3,2),(56,15),(40,8),(40,31)}|{(a,n) for _,a,n in REGISTERS}
        if motor_id not in range(1,7) or (address,length) not in allowed:
            raise ValueError('仅允许 ID1～6 的已列明只读寄存器')
        request=[0,0,motor_id,4,2,address,length,0]  # INST_READ only
        response,communication,error=transact(self._packet,request)
        if communication!=0:return [],communication,error
        if (response is None or len(response)<6 or response[:2]!=[255,255]
                or response[2]!=motor_id or (sum(response[2:])&255)!=255):
            return [],-7,error
        if error:return [],0,error
        if len(response)!=length+6 or response[3]!=length+2:
            return [],-7,0
        return response[5:-1],0,0


def _read(packet, motor_id, address, length):
    start=_now()
    data,communication,error=packet.readTxRx(motor_id,address,length)
    valid=(communication==0 and error==0 and len(data)==length)
    return dict(address=address,length=length,value_raw=int.from_bytes(bytes(data),'little') if valid else None,
                communication_result=int(communication),device_error=int(error),valid=valid,
                elapsed_ms=round((_now()-start)*1000,3))


def inspect_motors(packet):
    start=_now();rows=[];responding=[]
    for motor_id in range(1,7):
        model=_read(packet,motor_id,3,2)
        row=dict(id=motor_id,registers=dict(model=model))
        if model['communication_result']==0:responding.append(motor_id)
        if model['valid']:
            for name,address,length in REGISTERS:
                row['registers'][name]=_read(packet,motor_id,address,length)
        row['feedback_ok']=all(row['registers'].get(name,{}).get('valid',False)
                               for name in ('model','present_position','present_voltage','present_temperature'))
        rows.append(row)
    return dict(read_only=True,protocol='FTServo STS register layout (motor variant unverified)',
                responding_ids=responding,motors=rows,feedback_complete=all(r['feedback_ok'] for r in rows),
                motion_ready=False,calibrated=False,elapsed_ms=round((_now()-start)*1000,3),
                note='仅原始寄存器；未确认电机型号/供电版本/关节映射，未发位置、使能、ID 或 EEPROM 写入。')


def load_sdk():
    source=json.loads((ROOT/'vendor/ftservo/source.json').read_text(encoding='utf-8-sig'))
    for row in source['files']:
        if hashlib.sha256((ROOT/'vendor/ftservo'/row['path']).read_bytes()).hexdigest()!=row['sha256']:
            raise ValueError('pinned servo SDK modified')
    sys.path.insert(0,str(ROOT/'vendor/ftservo'))
    from scservo_sdk import PortHandler,sms_sts
    return PortHandler,lambda port:STSRegisterReader(sms_sts(port))


def candidate_port(port):
    description=(getattr(port,'description','') or '').lower()
    manufacturer=(getattr(port,'manufacturer','') or '').lower()
    return (getattr(port,'vid',None) in (0x1A86,0x10C4,0x0403,0x067B)
            or any(mark in description+' '+manufacturer for mark in ('ch340','ch343','wch','ftdi','silicon labs','usb serial','usb-to-uart')))


def _identity_key(port):
    vid=int(getattr(port,'vid',None) or 0);pid=int(getattr(port,'pid',None) or 0)
    serial=getattr(port,'serial_number',None)
    location=getattr(port,'location',None)
    if serial:return f'{vid:04X}:{pid:04X}:serial:{serial}'
    if location:return f'{vid:04X}:{pid:04X}:location:{location}'
    return f'{vid:04X}:{pid:04X}:port:{port.device}'


def _supply_from_feedback(report):
    values=[]
    for motor in report['motors']:
        value=motor['registers'].get('present_voltage',{}).get('value_raw')
        if type(value) is not int:raise ValueError('六轴电压读数不完整，无法识别供电版本')
        values.append(value)
    matches=[]
    for version,(low,high) in (('12V',(90,126)),('7.4V',(40,74))):
        if all(low<=value<=high for value in values):matches.append(version)
    if len(matches)!=1:
        raise ValueError('六轴电压读数不一致或超出已支持范围；保持只读，请核对电机和电源')
    return matches[0]


def discover_motor_bus(ports=None):
    """Find exactly one complete six-servo bus using bounded read-only probes."""
    if ports is None:
        from serial.tools.list_ports import comports
        ports=list(comports())
    candidates=[p for p in ports if candidate_port(p)]
    if not candidates:raise ValueError('未发现支持的 USB 串口控制板')
    PortHandler,Packet=load_sdk();found=[];failures=[]
    for board in candidates:
        port=PortHandler(board.device)
        try:
            if not port.openPort():
                failures.append(f'{board.device} 无法打开');continue
            report=inspect_motors(Packet(port))
            ids=report.get('responding_ids',[])
            if not report.get('feedback_complete') or ids!=[1,2,3,4,5,6]:
                failures.append(f'{board.device} 未读到完整 ID1～6（回应：{ids or "无"}）');continue
            registers=[motor['registers'] for motor in report['motors']]
            required=('model','operating_mode','homing_offset','min_position','max_position')
            if any(any(not regs.get(name,{}).get('valid') for name in required) for regs in registers):
                failures.append(f'{board.device} 电机配置寄存器不完整');continue
            if any(regs['model']['value_raw']!=777 or regs['operating_mode']['value_raw']!=0 for regs in registers):
                failures.append(f'{board.device} 电机型号或位置模式不匹配');continue
            supply=_supply_from_feedback(report)
            signature=dict(board=_identity_key(board),models=[r['model']['value_raw'] for r in registers],
                           offsets=[r['homing_offset']['value_raw'] for r in registers])
            raw_limits=[[r['min_position']['value_raw'],r['max_position']['value_raw']] for r in registers]
            found.append(dict(port=board,signature=signature,raw_limits=raw_limits,
                              supply_version=supply,report=report))
        except Exception as exc:
            failures.append(f'{board.device}: {exc}')
        finally:
            if port.is_open:port.closePort()
    if len(found)>1:
        names=', '.join(item['port'].device for item in found)
        raise ValueError('发现多个完整的 SO101 电机总线（'+names+'）；请只连接目标机械臂后重试')
    if not found:
        detail='；'.join(failures[:4])
        raise ValueError('未找到唯一且完整的 SO101 六轴总线'+('：'+detail if detail else ''))
    return found[0]
