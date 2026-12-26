"""从仓库内任意位置运行主机测试，CC 可指定本机 GCC 或 Clang。"""
import os
from pathlib import Path
import shutil
import subprocess


def main():
    here = Path(__file__).resolve().parent
    root = here.parents[2]
    build = root / "build" / "usb-host"
    build.mkdir(parents=True, exist_ok=True)
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    if not compiler:
        raise SystemExit("找不到主机编译器。请将本机 GCC 加入 PATH 或设置 CC。")
    # MinGW 通过 PATH 查找同一工具链下的 as、ld 和运行库。
    compiler = Path(compiler).absolute()
    os.environ["PATH"] = str(compiler.parent) + os.pathsep + os.environ["PATH"]
    exe = build / ("test_usb_cdc.exe" if os.name == "nt" else "test_usb_cdc")
    lib = root / "Middlewares/ST/STM32_USB_Device_Library"
    app = root / "USB_DEVICE/App"
    target = root / "USB_DEVICE/Target"
    bsp = root / "Self_core/Bsp"
    includes = [here / "stubs", bsp, app, target, lib / "Core/Inc", lib / "Class/CDC/Inc"]
    sources = [
        here / "test_usb_cdc.c", bsp / "bsp_usb_cdc.c",
        app / "usb_device.c", app / "usbd_desc.c", app / "usbd_cdc_if.c",
        target / "usbd_conf.c", lib / "Class/CDC/Src/usbd_cdc.c",
        lib / "Core/Src/usbd_core.c", lib / "Core/Src/usbd_ctlreq.c",
        lib / "Core/Src/usbd_ioreq.c",
    ]
    subprocess.run([
        compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-DBNGU_USB_CDC_ECHO=1",
        "-Werror", "-Wno-unused-parameter", "-fno-strict-aliasing",
        *[f"-I{path}" for path in includes], *sources, "-o", exe,
    ], cwd=build, check=True)
    subprocess.run([exe], cwd=build, check=True)


if __name__ == "__main__":
    main()
