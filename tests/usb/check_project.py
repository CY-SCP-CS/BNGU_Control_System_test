"""检查 .ioc、生成结果和 Keil 目标。可选在一次性副本中连续运行 CubeMX。"""
import argparse
from contextlib import ExitStack
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parents[2]
IOC = "BNGU_Control_System.ioc"
MDK = "MDK-ARM/BNGU_Control_System.uvprojx"
MX_CMAKE = "cmake/stm32cubemx/CMakeLists.txt"
LIB = "Middlewares/ST/STM32_USB_Device_Library"
DIAGNOSTIC = "Self_core/App/common/diagnostic"
USB_SOURCES = (
    "USB_DEVICE/App/usb_device.c", "USB_DEVICE/App/usbd_cdc_if.c", "USB_DEVICE/App/usbd_desc.c",
    "USB_DEVICE/Target/usbd_conf.c", f"{LIB}/Class/CDC/Src/usbd_cdc.c",
    *(f"{LIB}/Core/Src/usbd_{name}.c" for name in ("core", "ctlreq", "ioreq")),
    *(f"Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_{name}.c" for name in ("hal_pcd", "hal_pcd_ex", "ll_usb")),
    "Self_core/Bsp/bsp_usb_cdc.c", f"{DIAGNOSTIC}/app_usb_echo.c",
)
USB_INCLUDES = ("USB_DEVICE/App", "USB_DEVICE/Target", f"{LIB}/Class/CDC/Inc", f"{LIB}/Core/Inc", "Self_core/Bsp",
                DIAGNOSTIC)
TOP_FILES = (IOC, ".mxproject", MDK, "MDK-ARM/startup_stm32f407xx.s", "CMakeLists.txt",
             "CMakePresets.json", "STM32F407XX_FLASH.ld", "startup_stm32f407xx.s")


def require(ok, message):
    if not ok:
        raise SystemExit(f"检查失败。{message}")


def read(root, name):
    return (root / name).read_text(encoding="utf-8")


def user_section(source, block):
    match = re.search(rf"/\* USER CODE BEGIN {block} \*/(.*?)/\* USER CODE END {block} \*/", source, re.S)
    require(match, f"缺少 USER CODE 区域 {block}")
    return match.group(1)


def check_layers(root):
    """只约束 CDC 的依赖方向，不要求其他外设采用相同实现。"""
    bsp = "Self_core/Bsp/bsp_usb_cdc.c"
    adapter = "USB_DEVICE/App/usbd_cdc_if.c"
    private_users = set()
    for directory in ("Core", "Self_core", "USB_DEVICE"):
        for path in (root / directory).rglob("*"):
            if path.suffix.lower() not in (".h", ".c", ".cpp", ".hpp"):
                continue
            name = path.relative_to(root).as_posix()
            code = re.sub(rb"/\*.*?\*/|//[^\n]*", b"", path.read_bytes(), flags=re.S)
            includes = re.findall(rb'^\s*#\s*include\s*[<"]([^>"]+)[>"]', code, re.M)
            headers = {h.replace(b"\\", b"/").split(b"/")[-1] for h in includes}
            if b"bsp_usb_cdc_if.h" in headers:
                private_users.add(name)
            if name not in (adapter, "USB_DEVICE/App/usb_device.c"):
                require(b"usbd_cdc_if.h" not in headers,
                        f"{name} 应使用 bsp_usb_cdc.h，不应依赖 Cube 的 CDC 接口")
    require(private_users == {bsp, adapter}, f"检查 CDC 私有头的引用者 {private_users}")
    for path in (root / "Self_core/Bsp").glob("bsp_usb_cdc*.[ch]"):
        source = re.sub(r"/\*.*?\*/|//[^\n]*", "", path.read_text(encoding="utf-8"), flags=re.S)
        require(not re.search(r"\b(?:USBD_\w*|hUsbDeviceFS|User[RT]xBufferFS|BNGU_USB_CDC_ECHO|app_\w+|drv_\w+)\b",
                              source), f"{path.name} 不能依赖 Cube 设备全局变量、测试开关或上层模块")
    print("PASS  USB 私有接口、BSP 和回显应用的依赖方向")


def check(root):
    check_layers(root)
    ioc = dict(s.split("=", 1) for s in read(root, IOC).splitlines() if "=" in s)
    expected = {
        "PA11.Signal": "USB_OTG_FS_DM", "PA12.Signal": "USB_OTG_FS_DP", "PA9.Signal": "USART1_TX",
        "PA8.Signal": "I2C3_SCL", "PD0.Signal": "CAN1_RX", "PD1.Signal": "CAN1_TX",
        "USB_OTG_FS.VirtualMode": "Device_Only",
        "USB_OTG_FS.vbus_sensing_enable": "DISABLE", "USB_DEVICE.CLASS_NAME_FS": "CDC",
        "USB_DEVICE.APP_RX_DATA_SIZE": "64", "USB_DEVICE.APP_TX_DATA_SIZE": "256",
        "USB_DEVICE.USBD_MAX_NUM_INTERFACES": "2", "USB_DEVICE.USBD_SELF_POWERED": "0",
        "RCC.HSE_VALUE": "12000000", "RCC.SYSCLKFreq_VALUE": "168000000",
        "RCC.PLLQCLKFreq_Value": "48000000", "RCC.48MHZClocksFreq_Value": "48000000",
        "RCC.APB1TimFreq_Value": "84000000", "RCC.APB2TimFreq_Value": "168000000",
        "ProjectManager.KeepUserCode": "true", "ProjectManager.TargetToolchain": "CMake",
        "ProjectManager.StackSize": "0x1000", "ProjectManager.LastFirmware": "false",
        "ProjectManager.UAScriptBeforePath": "", "ProjectManager.UAScriptAfterPath": "",
        "ProjectManager.ProjectName": Path(IOC).stem,
    }
    for k, v in expected.items():
        require(ioc.get(k) == v, f"{IOC} 的 {k} 应为 {v!r}")
    require(ioc.get("NVIC.OTG_FS_IRQn", "").startswith(r"true\:2\:0\:"), "检查 OTG_FS 中断优先级")
    main = read(root, "Core/Src/main.c")
    for key in ("PLLM", "PLLN", "PLLQ"):
        require(f"PLL.{key} = {ioc['RCC.' + key]};" in main, f"main.c 与 .ioc 的 {key} 不一致")
    m, n, q = (int(ioc["RCC.PLL" + key]) for key in "MNQ")
    require(12 * n == 48 * m * q == 168 * m * 2, "PLL 输出不符合 168 MHz 和 48 MHz 要求")
    require("PLL.PLLSource = RCC_PLLSOURCE_HSE;" in main and "PLL.PLLP = RCC_PLLP_DIV2;" in main,
            "检查 HSE 和 PLLP")
    calls = ("MX_USB_DEVICE_Init();", "app_init();", "bsp_tim_it_start(&htim14);",
             "app_usb_echo_process();", "app_control_process();", "bsp_usb_cdc_process();")
    require(all(main.count(c) == 1 for c in calls) and [main.index(c) for c in calls] ==
            sorted(main.index(c) for c in calls), "检查 USB 初始化、控制启动和主循环服务的顺序")
    require(read(root, "Core/Src/stm32f4xx_it.c").count("HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS);") == 1,
            "OTG_FS 中断必须且只能交给 HAL 一次")
    conf = read(root, "USB_DEVICE/Target/usbd_conf.c")
    for block in (2, 3):
        require("__HAL_PCD_UNGATE_PHYCLOCK(hpcd);" in user_section(conf, block),
                f"检查 usbd_conf.c 用户区 {block} 的 PHY 时钟恢复")
    require("#define HAL_PCD_MODULE_ENABLED" in read(root, "Core/Inc/stm32f4xx_hal_conf.h").splitlines(),
            "HAL PCD 未启用")
    callbacks = read(root, "USB_DEVICE/App/usbd_cdc_if.c")
    for block, hook in ((3, "attach"), (4, "detach"), (5, "set_line_coding"),
                        (5, "get_line_coding"), (5, "set_control_lines"), (6, "rx_complete"),
                        (7, "write"), (13, "tx_complete")):
        require(f"bsp_usb_cdc_{hook}(" in user_section(callbacks, block), f"CDC 用户区 {block} 缺少 {hook}")
    helpers = user_section(callbacks, "PRIVATE_FUNCTIONS_IMPLEMENTATION")
    for operation in ("USBD_CDC_SetTxBuffer", "USBD_CDC_TransmitPacket", "USBD_CDC_ReceivePacket"):
        require(operation in helpers, f"检查 CDC 适配层的 {operation}")
    cmake = read(root, MX_CMAKE) + read(root, "CMakeLists.txt")
    for src in USB_SOURCES:
        require((root / src).is_file() and cmake.count(src) == 1, f"检查 CMake 源文件 {src}")
    targets = ElementTree.parse(root / MDK).findall("./Targets/Target")
    names = {t.findtext("TargetName") for t in targets}
    require(names == {"SENTRY_Chassis", "SENTRY_Gimbal", "ARMORED_Chassis", "NAVIGATION_Chassis"},
            f"检查 Keil 目标 {names}")
    for target in targets:
        name = target.findtext("TargetName")
        files = [f.findtext("FilePath").replace("\\", "/") for f in target.findall("./Groups/Group/Files/File")
                 if f.findtext("FileOption/CommonProperty/IncludeInBuild") != "0"]
        chassis = "../Self_core/App/sentry/chassis/app_sentry_chassis.c"
        require(files.count(chassis) == int(name != "SENTRY_Gimbal"), f"{name} 的哨兵底盘源文件选择有误")
        includes = target.findtext("TargetOption/TargetArmAds/Cads/VariousControls/IncludePath").replace("\\", "/")
        for src in USB_SOURCES:
            require(files.count("../" + src) == 1, f"{name} 缺少或重复编译 {src}")
        for path in USB_INCLUDES:
            require("../" + path in includes.split(";"), f"{name} 缺少头文件路径 {path}")
    print("PASS  PLL、引脚、中断、CDC 用户区、CMake 和 4 个 Keil 目标")


def snapshot(root):
    # 忽略行尾格式，以及 CubeMX 6.18.1 在中间件库名后输出的 CR + TAB。
    paths = [root / name for name in TOP_FILES]
    for directory in ("Core", "USB_DEVICE", "Self_core/Bsp", DIAGNOSTIC, "cmake", LIB, "Drivers/STM32F4xx_HAL_Driver"):
        paths.extend(p for p in (root / directory).rglob("*") if p.is_file())
    result = {}
    for p in paths:
        key = p.relative_to(root).as_posix()
        raw = p.read_bytes().replace(b"\r\n", b"\n")
        result[key] = raw.replace(b"USB_Device_Library\r\t\n", b"USB_Device_Library\n") if key == MX_CMAKE else raw
    return result


def regenerate(exe, rounds, keep=False):
    # 不在工作树原件上调用生成器。只复制固件源和项目定义，不带入 Git、IDE 缓存、构建产物。
    exe = exe.resolve(strict=True)
    java = exe.parent / "jre/bin/java.exe"
    require(java.is_file(), "请指定 Windows 版 CubeMX 安装目录中的 STM32CubeMX.exe")
    (ROOT / "build").mkdir(exist_ok=True)
    with ExitStack() as stack:
        if keep:
            root = Path(tempfile.mkdtemp(prefix="usb-mx-", dir=ROOT / "build"))
            print(f"保留生成副本供独立编译。目录为 {root}", flush=True)
        else:
            tmp = tempfile.TemporaryDirectory(prefix="usb-mx-", dir=ROOT / "build")
            root = Path(stack.enter_context(tmp))
        for directory in ("Core", "Drivers", "Middlewares", "Self_core", "USB_DEVICE", "cmake"):
            shutil.copytree(ROOT / directory, root / directory)
        (root / "MDK-ARM").mkdir()
        for name in TOP_FILES:
            shutil.copyfile(ROOT / name, root / name)
        reference = snapshot(root)
        script = root / "generate.txt"
        ioc = root / IOC
        script.write_text(f'config load "{ioc}"\nconfig save "{ioc}"\nproject generate\nexit\n', encoding="utf-8")
        for i in range(1, rounds + 1):
            print(f"在临时副本中运行 CubeMX，第 {i} 轮", flush=True)
            result = subprocess.run([java, "-Dfile.encoding=UTF8", "--add-exports", "java.desktop/sun.awt=ALL-UNNAMED",
                                     "--add-opens", "java.desktop/java.awt=ALL-UNNAMED", "-jar", exe, "-q", script],
                                    cwd=exe.parent, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    encoding="utf-8", errors="replace", timeout=240)
            log = result.stdout
            require(result.returncode == 0 and "Generated code:" in log and "usbd_cdc_if.c" in log
                    and log.splitlines().count("OK") >= 3, "CubeMX 没有完成生成。\n" + log[-1800:])
            check(root)
            actual = snapshot(root)
            changed = sorted(k for k in reference.keys() | actual.keys() if reference.get(k) != actual.get(k))
            require(not changed, f"重新生成后存在差异，请检查 {changed}")
            print(f"PASS  {len(reference)} 个文件内容一致")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cubemx", type=Path, help="可选，Windows 的 STM32CubeMX.exe 路径")
    parser.add_argument("--rounds", type=int, default=2)
    parser.add_argument("--keep-generated", action="store_true", help="在 build 下保留生成副本，便于独立重建")
    args = parser.parse_args()
    require(not args.keep_generated or args.cubemx, "--keep-generated 需要指定 --cubemx")
    check(ROOT)
    if args.cubemx:
        require(args.rounds > 0, "轮数应为正整数")
        regenerate(args.cubemx, args.rounds, args.keep_generated)
