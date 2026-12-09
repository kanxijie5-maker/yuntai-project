"""R2.4 三轴镜像：核验 Keil HEX、制作 J-Link 首装镜像和串口升级包。"""

from pathlib import Path
import os
import struct
import tempfile
import zlib


AXES = ("Yaw", "Roll", "Pitch")
NAMES = AXES + ("Master",)
MASTER = 3
BOOT_BASE = 0x08000000
METADATA = 0x08007800
APP_BASE = 0x08008000
APP_LIMIT = 0x0803F000
MASTER_META = 0x0800C000
MASTER_APP = 0x08010000
MASTER_END = 0x08080000
TAG_OFFSET = 0x200
PACKAGE_HEADER = b"GUP1\x01\x03\x00\x00"
MASTER_HEADER = b"GUM1\x01\x01\x00\x00"
ENTRY = struct.Struct("<4I")  # 节点、链接地址、补齐后长度、CRC32。


def crc(data):
    return zlib.crc32(data) & 0xFFFFFFFF


def read_hex(path):
    """解析 Intel HEX；拒绝校验错、重复写地址和缺失 EOF。"""
    memory = {}
    base = 0
    eof = False
    for number, line in enumerate(path.read_text("ascii").splitlines(), 1):
        if not line:
            continue
        raw = bytes.fromhex(line[1:]) if line.startswith(":") else b""
        if eof or len(raw) < 5 or len(raw) != raw[0] + 5 or sum(raw) & 255:
            raise ValueError(f"{path.name} 第 {number} 行 HEX 记录无效")
        address = int.from_bytes(raw[1:3], "big")
        kind, data = raw[3], raw[4:-1]
        if kind == 0:
            if address + len(data) > 0x10000:
                raise ValueError(f"{path.name} 第 {number} 行跨越 HEX 段")
            for offset, value in enumerate(data, base + address):
                if offset in memory:
                    raise ValueError(f"{path.name} 地址 0x{offset:08X} 重叠")
                memory[offset] = value
        elif kind == 1 and not data and not address:
            eof = True
        elif kind in (2, 4) and len(data) == 2 and not address:
            base = int.from_bytes(data, "big") << (4 if kind == 2 else 16)
        elif kind in (3, 5) and len(data) == 4 and not address:
            continue  # Cortex-M 从向量表启动；不使用 HEX 的执行起址记录。
        else:
            raise ValueError(f"{path.name} 第 {number} 行记录类型或长度无效")
    if not eof or not memory:
        raise ValueError(f"{path.name} 缺少数据或 EOF")
    return memory


def region(node, boot):
    if node == MASTER:
        return (BOOT_BASE, MASTER_META, b"GMB1") if boot else (MASTER_APP, MASTER_END, b"GMA1")
    return (BOOT_BASE, METADATA, b"GBL1") if boot else (APP_BASE, APP_LIMIT, b"GAX1")


def image_identity(data, node, boot=False):
    """检查固定身份、栈顶及 Thumb 复位入口，避免同芯片错轴或错链接地址。"""
    base, limit, tag = region(node, boot)
    if not TAG_OFFSET + 8 < len(data) <= limit - base or len(data) % 4:
        raise ValueError(f"{NAMES[node]} 镜像长度无效")
    if data[TAG_OFFSET:TAG_OFFSET + 8] != tag + bytes((node, 1, 0, 0)):
        raise ValueError(f"{NAMES[node]} 镜像类型、轴号或版本不匹配")
    stack, reset = struct.unpack_from("<II", data)
    if stack % 8 or not 0x20000000 < stack <= 0x2000C000:
        raise ValueError(f"{NAMES[node]} 栈顶超出工程 SRAM 分配范围")
    if not (reset & 1 and base + TAG_OFFSET + 8 <= (reset & ~1) < base + len(data)):
        raise ValueError(f"{NAMES[node]} 复位向量未指向此镜像")


def load_hex(path, node, boot=False):
    memory = read_hex(path)
    base, limit, _ = region(node, boot)
    if min(memory) != base or max(memory) >= limit:
        raise ValueError(f"{path.name} 链接地址或 Flash 范围不符")
    length = (max(memory) - base + 4) & ~3
    data = bytearray(b"\xff") * length
    for address, byte in memory.items():
        data[address - base] = byte
    image_identity(data, node, boot)
    return bytes(data)


def parse_package(blob):
    """三个轴全部通过后才交给串口发送，包括用户只选择一个轴时。"""
    if not blob.startswith(PACKAGE_HEADER):
        raise ValueError("升级包头或协议版本不匹配")
    pos = len(PACKAGE_HEADER)
    images = []
    for node in range(len(AXES)):
        if len(blob) - pos < ENTRY.size:
            raise ValueError("升级包条目丢失")
        actual_node, base, length, checksum = ENTRY.unpack_from(blob, pos)
        pos += ENTRY.size
        if node != actual_node or base != APP_BASE or length > len(blob) - pos:
            raise ValueError(f"{AXES[node]} 升级包条目无效")
        data = blob[pos:pos + length]
        image_identity(data, node)
        if crc(data) != checksum:
            raise ValueError(f"{AXES[node]} CRC32 不匹配")
        images.append(data)
        pos += length
    if pos != len(blob):
        raise ValueError("升级包末尾有额外数据")
    return images


def hex_record(address, kind, data=b""):
    raw = bytes((len(data),)) + address.to_bytes(2, "big") + bytes((kind,)) + data
    return ":" + (raw + bytes((-sum(raw) & 255,))).hex().upper()


def factory_hex(node, boot, app):
    # 首装镜像含已提交的元数据，CAN 升级时由引导程序在整包校验通过后写入同一格式。
    _, meta_base, _ = region(node, True)
    app_base, _, _ = region(node, False)
    magic = b"GMC1" if node == MASTER else b"GBM1"
    metadata = struct.pack("<4sIII", magic, len(app), crc(app), node)
    records = []
    previous_segment = None
    for start, data in ((BOOT_BASE, boot), (meta_base, metadata), (app_base, app)):
        for i in range(0, len(data), 16):
            address = start + i
            segment = address >> 16
            if segment != previous_segment:
                records.append(hex_record(0, 4, segment.to_bytes(2, "big")))
                previous_segment = segment
            records.append(hex_record(address & 0xFFFF, 0, data[i:i + 16]))
    records.append(hex_record(0, 1))
    return ("\n".join(records) + "\n").encode("ascii")


def write_atomic(path, data):
    # Windows 允许在文件关闭后替换；生成中断时原文件仍完整。
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as output:
        temporary = Path(output.name)
    try:
        temporary.write_bytes(data)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def pack(directory):
    """验证六个输入后产出三个首装文件和一个包含三轴的 GUP 包。"""
    package = bytearray(PACKAGE_HEADER)
    outputs = {}
    for node, name in enumerate(AXES):
        boot = load_hex(directory / f"Boot_{name}.hex", node, boot=True)
        app = load_hex(directory / f"Driver_{name}.hex", node)
        package.extend(ENTRY.pack(node, APP_BASE, len(app), crc(app)))
        package.extend(app)
        outputs[f"Factory_{name}.hex"] = factory_hex(node, boot, app)
    package = bytes(package)
    parse_package(package)
    outputs["Gimbal_Drivers.gup"] = package
    for name, data in outputs.items():
        write_atomic(directory / name, data)


def parse_master_package(blob):
    start = len(MASTER_HEADER)
    if not blob.startswith(MASTER_HEADER) or len(blob) < start + ENTRY.size:
        raise ValueError("主控包头或版本不匹配")
    node, base, size, checksum = ENTRY.unpack_from(blob, start)
    data = blob[start + ENTRY.size:]
    if node != MASTER or base != MASTER_APP or len(data) != size or crc(data) != checksum:
        raise ValueError("主控升级包目标、地址、长度或 CRC32 不匹配")
    image_identity(data, MASTER)
    return data


def pack_master(directory):
    boot = load_hex(directory / "Boot_Master.hex", MASTER, boot=True)
    app = load_hex(directory / "Master_Gimbal.hex", MASTER)
    package = MASTER_HEADER + ENTRY.pack(MASTER, MASTER_APP, len(app), crc(app)) + app
    parse_master_package(package)
    write_atomic(directory / "Factory_Master.hex", factory_hex(MASTER, boot, app))
    write_atomic(directory / "Gimbal_Master.gup", package)
