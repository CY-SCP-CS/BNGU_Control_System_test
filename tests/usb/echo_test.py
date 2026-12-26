"""检查 J7 回显固件。只向用户指定的测试串口发送数据，不自动选择端口。"""
import argparse
import sys
from time import monotonic

try:
    import serial
    from serial.tools.list_ports import comports
except ImportError:
    sys.exit("需要 pyserial。请用当前 Python 执行 python -m pip install pyserial")


# 包边界、TX 批次边界、队列边界和连续多次回绕。包括 0x00 与 0xff。
SIZES = (1, 7, 63, 64, 65, 127, 128, 129, 255, 256, 257, 511, 512, 513, 1023, 1024, 1025, 4096)


def check_echo(port, expected):
    written = port.write(expected)
    if written != len(expected):
        raise RuntimeError(f"写入不完整，期望 {len(expected)} B，实际 {written} B")
    received = port.read(len(expected))
    if received != expected:
        first = next((i for i, b in enumerate(received) if b != expected[i]), len(received))
        raise RuntimeError(
            f"发送 {len(expected)} B，收到 {len(received)} B，第 {first} 字节起不符（从 0 计）。"
            f" 期望 {expected[first:first+8].hex(' ')}，收到 {received[first:first+8].hex(' ') or '超时'}"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--list", action="store_true", help="列出串口，不发送数据")
    mode.add_argument("--self-test", action="store_true", help="只测 Python 脚本，用内存回环代替串口")
    mode.add_argument("--port", help="已烧录回显固件的端口，如 COM7 或 /dev/ttyACM0")
    parser.add_argument("--rounds", type=int, default=3, help="重复轮数，默认 3")
    parser.add_argument("--baud", type=int, default=115200, help="CDC 线编码，默认 115200")
    parser.add_argument("--no-dtr", action="store_true", help="将 DTR 置低，验证无 DTR 也能收发")
    args = parser.parse_args()
    if args.list:
        ports = sorted(comports())
        for p in ports:
            print(p.device, p.description, p.hwid)
        if not ports:
            print("没有检测到串口。")
        return
    if args.rounds < 1 or args.baud < 1:
        parser.error("轮数和波特率必须为正整数")

    settings = dict(baudrate=args.baud, timeout=3, write_timeout=3)
    if args.self_test:
        print("仅测试 PC 脚本的内存回环，不连接开发板。")
        # pyserial 的 loop:// 按串口位速率预估写超时，真实 CDC 不受此模拟限制。
        settings["write_timeout"] = max(3, 10 * max(SIZES) / args.baud + 1)
        device = serial.serial_for_url("loop://", **settings)
    else:
        device = serial.Serial(args.port, **settings)
    with device as port:
        port.dtr = not args.no_dtr
        port.reset_input_buffer()
        check_echo(port, b"PING\n")
        for r in range(args.rounds):
            start = monotonic()
            for n in SIZES:
                packet = bytes((i * 73 + i // 251 + n + r) & 255 for i in range(n))
                check_echo(port, packet)
            print(f"第 {r+1} 轮通过，{len(SIZES)} 种长度，共 {sum(SIZES)} B，往返 {monotonic() - start:.3f} s")
        port.timeout = 0.1
        if port.read(1):
            raise RuntimeError("最后一轮结束后还有额外字节，请检查重复发送或调试日志")
    print("PC 脚本自测通过。" if args.self_test else f"{args.port} 回显校验通过。")


if __name__ == "__main__":
    try:
        main()
    except (serial.SerialException, RuntimeError, ValueError, OSError) as exc:
        sys.exit(f"测试失败。{exc}。请核对串口号、端口占用和 BNGU_USB_CDC_Echo 固件。")
