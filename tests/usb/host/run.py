"""从仓库内任意位置运行主机测试，CC 可指定本机 GCC 或 Clang。"""
import os
from pathlib import Path
import re
import shutil
import subprocess


def guide_examples(root, build):
    """直接编译教程中的示例，避免另存一份测试版本后内容逐渐分叉。"""
    examples = []
    for name in ("03-driver.md", "05-integration.md"):
        markdown = (root / "docs/usb" / name).read_text(encoding="utf-8")
        blocks = re.findall(r"<!-- usb-host-example -->\n```c\n(.*?)\n```", markdown, re.S)
        if not blocks or len(blocks) != markdown.count("<!-- usb-host-example -->"):
            raise SystemExit(f"检查 {name} 中标记的 C 代码块。")
        examples.extend(blocks)
    (build / "usb_guide_examples.h").write_text("\n\n".join(examples) + "\n", encoding="utf-8")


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
    lib = root / "Middlewares/ST/STM32_USB_Device_Library"
    app = root / "USB_DEVICE/App"
    target = root / "USB_DEVICE/Target"
    bsp = root / "Self_core/Bsp"
    diag = root / "Self_core/App/common/diagnostic"
    includes = [here / "stubs", bsp, diag]
    sources = [bsp / "bsp_usb_cdc.c", diag / "app_usb_echo.c"]

    def run(name, options):
        exe = build / (name + ".exe" if os.name == "nt" else name)
        subprocess.run([
            compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", *options,
            *[f"-I{path}" for path in includes], here / f"{name}.c", *sources, "-o", exe,
        ], cwd=build, check=True)
        subprocess.run([exe], cwd=build, check=True)

    # 第一次编译不提供 Cube 或中间件目录，BSP 不应依赖它们。
    run("test_usb_port", ["-DUSB_TEST_IRQ_HOOK", "-Wconversion", "-Wshadow", "-Wstrict-prototypes",
                          "-Wmissing-prototypes", "-pedantic"])

    guide_examples(root, build)
    vofa = root / "Self_core/Drv/Drv_vofa"
    includes.extend([app, target, lib / "Core/Inc", lib / "Class/CDC/Inc",
                     build, vofa, root / "Self_core/Lib/Lib_Typedef"])
    sources.extend([
        app / "usb_device.c", app / "usbd_desc.c", app / "usbd_cdc_if.c",
        target / "usbd_conf.c", lib / "Class/CDC/Src/usbd_cdc.c",
        lib / "Core/Src/usbd_core.c", lib / "Core/Src/usbd_ctlreq.c",
        lib / "Core/Src/usbd_ioreq.c", vofa / "drv_vofa.c",
    ])
    run("test_usb_cdc", ["-DBNGU_USB_CDC_ECHO=1", "-Wno-unused-parameter", "-fno-strict-aliasing"])


if __name__ == "__main__":
    main()
