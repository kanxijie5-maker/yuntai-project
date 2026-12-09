"""通过 R2.4 主控 J4 升级主控自身或三轴驱动。"""

import argparse
from pathlib import Path
import re
import sys
import time

from gimbal_images import AXES, MASTER, NAMES, crc, pack, pack_master, parse_package, parse_master_package


FIRMWARE = Path(__file__).resolve().parents[1] / "Firmware"
HELLO, BEGIN, DATA, END, BOOT = range(1, 6)
OP_NAMES = ("", "HELLO", "BEGIN", "DATA", "END", "BOOT")
ERRORS = ("OK", "BAD_REQUEST", "BAD_STATE", "RANGE", "FLASH", "CHECKSUM", "IMAGE")
ROW = re.compile(r"^FW ([0123]) ([0-9a-fA-F]{16})$")
RUNTIME_ROW = re.compile(r"^(YAW|ROLL|PITCH) FLAGS=\S+ .*?AGE_MS=(\d+) ACK=(\d+)\b")


class LinkTimeout(Exception):
    """超时或 CAN 邮箱忙，重复发送相同请求仍是安全的。"""


class UpdateError(Exception):
    """设备明确拒绝操作或固件响应无效。"""


def send(port, line):
    wire = (line + "\n").encode("ascii")
    if port.write(wire) != len(wire):
        raise UpdateError("串口写入不完整")


def wait_line(port, match, seconds, *, resync=False):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        line = port.readline().decode("ascii", errors="replace").strip()
        if line.startswith("FW ERROR "):
            reason = line[9:]
            if resync and reason == "SYNTAX":
                # 拔线时设备可能还保留半行，第一次握手补齐换行，随后重试。
                continue
            if reason in ("TIMEOUT", "CAN", "BUSY"):
                raise LinkTimeout(reason)
            if reason == "REQUIRE_IDLE":
                raise UpdateError("主控仍在运动或辨识，请先在主控发送 stop，再开始升级")
            raise UpdateError(line)
        value = match(line)
        if value is not None:
            return value
    raise LinkTimeout("主控未在规定时间内响应")


def control(port, command, expected):
    for _ in range(3):
        send(port, command)
        try:
            return wait_line(port, lambda row: True if row == expected else None, 1.5,
                             resync=command == "fw master")
        except LinkTimeout as exc:
            reason = exc
    raise UpdateError(f"{command} 失败：{reason}")


def transfer(port, node, op, argument, value):
    """一次只发一个 CAN 请求，重发时 opcode、偏移与数据完全一致。"""
    request = bytes((op,)) + argument.to_bytes(3, "little") + value.to_bytes(4, "little")
    wire = f"fw {node} {request.hex()}"
    # F405 在首次收到有效的完整头或跨扇区时执行 16/64/128 KiB 擦除。
    timeout = 13.5 if op in (BEGIN, END) or (node == MASTER and op == DATA) else 1.5

    def response(line):
        row = ROW.fullmatch(line)
        if not row or int(row[1]) != node:
            return None
        reply = bytes.fromhex(row[2])
        if reply[0] != op or reply[5] != node or reply[6] != 1:
            return None
        offset, state = int.from_bytes(reply[2:5], "little"), reply[7]
        if reply[1]:
            status = ERRORS[reply[1]] if reply[1] < len(ERRORS) else str(reply[1])
            raise UpdateError(f"{NAMES[node]} {OP_NAMES[op]} 地址 {argument:#x}：{status} (next={offset:#x})")
        if offset % 4 or state > 2:
            raise UpdateError(f"{NAMES[node]} 回复含无效状态/偏移 {state}/{offset}")
        if op == DATA and offset < argument + 4:
            return None  # 可能收到上一字因重试而延迟的应答。
        return offset, state

    attempts = 10 if op == HELLO else 3
    if node == MASTER and op == BOOT:
        attempts = 1  # 应答可能随复位丢失，下一步向 APP 核对运行镜像。
    for _ in range(attempts):
        send(port, wire)
        try:
            return wait_line(port, response, timeout)
        except LinkTimeout as exc:
            reason = exc
    raise LinkTimeout(f"{NAMES[node]} {OP_NAMES[op]} 地址 {argument:#x}：{reason}")


def program_image(port, node, image, report):
    size, checksum = len(image), crc(image)
    transfer(port, node, HELLO, 0, 0x31505547)
    offset, state = transfer(port, node, BEGIN, size, checksum)
    if state not in (1, 2) or offset > size or (state == 2 and offset != size):
        raise UpdateError(f"{NAMES[node]} BEGIN 返回意外进度 {offset}/{size}，状态 {state}")
    if state == 2:
        report(f"{NAMES[node]} 当前镜像已匹配 CRC32={checksum:08X}，跳过擦写。")
    else:
        report(f"{NAMES[node]} 发送 {size} 字节，起始偏移 {offset}，CRC32={checksum:08X}")
    while offset < size:
        word = int.from_bytes(image[offset:offset + 4], "little")
        next_offset, state = transfer(port, node, DATA, offset, word)
        if state != 1 or next_offset != offset + 4:
            raise UpdateError(f"{NAMES[node]} DATA 期望 {offset + 4}，实际 {next_offset}，状态 {state}")
        offset = next_offset
        if offset % 4096 == 0:
            report(f"  {offset}/{size}")
    if transfer(port, node, END, size, checksum) != (size, 2):
        raise UpdateError(f"{NAMES[node]} 未确认完整镜像")
    try:
        if transfer(port, node, BOOT, size, checksum) != (size, 2):
            raise UpdateError(f"{NAMES[node]} 未确认启动请求")
    except LinkTimeout:
        # 目标可能已复位，调用者随后检查相应的运行态回复。
        report(f"{NAMES[node]} 镜像已校验，启动回执丢失，稍后检查运行状态。")
    else:
        report(f"{NAMES[node]} Flash 校验和启动请求均已确认。")


def verify_runtime(port, nodes, report):
    """复位后验证每个选中节点用运行协议回报两个不同的、新鲜主控序号。"""
    remaining, last = set(nodes), {}
    deadline = time.monotonic() + 7
    while remaining and time.monotonic() < deadline:
        send(port, "status")
        until = time.monotonic() + 0.15
        while remaining and time.monotonic() < until:
            row = RUNTIME_ROW.match(port.readline().decode("ascii", errors="replace").strip())
            if not row:
                continue
            node = AXES.index(row[1].title())
            age, seq = int(row[2]), int(row[3])
            if node in remaining and age < 10 and seq < 256:
                if node in last and 0 < ((seq - last[node]) & 255) < 128:
                    remaining.remove(node)
                    report(f"{AXES[node]} 运行态 CAN 已恢复，ACK {last[node]} → {seq}，帧龄 {age} ms。")
                last[node] = seq
    if remaining:
        names = ", ".join(AXES[i] for i in sorted(remaining))
        raise UpdateError(f"镜像已提交；{names} 运行态反馈未确认。检查主控 status、供电和 CAN 后再判断。")


def update(port, images, nodes, report=print):
    # 通过 CLI 使用时，打开串口之前已校验整个包；任一轴出错即停止后续写入。
    control(port, "fw start", "FW READY")
    try:
        for node in nodes:
            report(f"进入 {AXES[node]} 引导程序（节点 {node}）")
            program_image(port, node, images[node], report)
    except (Exception, KeyboardInterrupt):
        try:
            control(port, "fw end", "FW END")
        except (OSError, UpdateError, LinkTimeout) as exc:
            report(f"主控退出维护未确认：{exc}。重连接后可重新执行升级。")
        raise
    control(port, "fw end", "FW END")
    verify_runtime(port, nodes, report)


def update_master(port, image, report=print):
    control(port, "fw master", "FW MASTER READY")
    program_image(port, MASTER, image, report)
    control(port, "fw id", f"FW MASTER APP {len(image)} {crc(image):08X}")
    report("主控 APP 已从 J4 确认运行镜像长度和 CRC32。")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    create = commands.add_parser("pack", help="用六个 Keil HEX 生成三份首装文件和一个串口升级包")
    create.add_argument("--firmware", type=Path, default=FIRMWARE)
    master_pack = commands.add_parser("pack-master", help="生成主控首装镜像和串口升级包")
    master_pack.add_argument("--firmware", type=Path, default=FIRMWARE)
    inspect = commands.add_parser("inspect", help="离线检查升级包及三轴 CRC32")
    flash = commands.add_parser("update", help="通过主控 J4 升级所选驱动")
    for command in (inspect, flash):
        command.add_argument("--package", type=Path, default=FIRMWARE / "Gimbal_Drivers.gup")
    flash.add_argument("--port", required=True, help="接主控 J4 的串口，例如 COM9")
    flash.add_argument("--axis", choices=("all", "yaw", "roll", "pitch"), default="all")
    master_inspect = commands.add_parser("inspect-master", help="离线校验主控升级包")
    master_flash = commands.add_parser("update-master", help="通过 J4 升级或恢复主控")
    for command in (master_inspect, master_flash):
        command.add_argument("--package", type=Path, default=FIRMWARE / "Gimbal_Master.gup")
    master_flash.add_argument("--port", required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == "pack":
            pack(args.firmware)
            print(f"已生成：{args.firmware / 'Gimbal_Drivers.gup'} 及 Factory_Yaw/Roll/Pitch.hex")
            return 0
        if args.command == "pack-master":
            pack_master(args.firmware)
            return 0
        is_master = args.command in ("inspect-master", "update-master")
        blob = args.package.read_bytes()
        images = [parse_master_package(blob)] if is_master else parse_package(blob)
        for name, data in zip(("Master",) if is_master else AXES, images):
            print(f"{name:<6} {len(data):>6} 字节  CRC32 {crc(data):08X}")
        if args.command in ("inspect", "inspect-master"):
            return 0
        try:
            import serial
        except ImportError:
            raise UpdateError("本机缺少 pyserial。请先运行 python -m pip install pyserial") from None
        with serial.Serial(args.port, 921600, timeout=0.05, write_timeout=1.5) as port:
            if is_master:
                update_master(port, images[0])
            else:
                nodes = range(3) if args.axis == "all" else [AXES.index(args.axis.title())]
                update(port, images, nodes)
    except (OSError, ValueError, LinkTimeout, UpdateError, KeyboardInterrupt) as exc:
        print(f"未完成：{exc}" if not isinstance(exc, KeyboardInterrupt) else "用户已中断升级", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
