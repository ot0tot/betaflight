#!/usr/bin/env python3
"""Build and run the hosted AT7456E raster replay suite."""
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
SRC = ROOT / "src/platform/common/stm32/max7456_raster.c"
STOCK = ROOT / "src/main/drivers/max7456.c"

with tempfile.TemporaryDirectory() as tmp:
    t = Path(tmp)
    source = SRC.read_text(encoding="utf-8")
    body = source[source.index("// Constants & Framebuffer"):source.rindex("#endif")]
    # Substitute only the two polled-byte / cycle-delay primitives.
    a = body.index("static inline uint8_t rasterSpiXfer8")
    b = body.index("static inline void rasterSpiWaitDone", a)
    body = body[:a] + "#define rasterSpiXfer8(spi, value) transfer(value)\n" + body[b:]
    a = body.index("static inline void rasterDelayNs")
    b = body.index("static uint8_t rasterRegRead", a)
    body = body[:a] + "#define rasterDelayNs(ns)\n" + body[b:]
    (t / "raster.inc").write_text(body, encoding="utf-8")

    # Extract max7456RepaintAfterRaster + max7456DrawScreen from stock driver.
    st = STOCK.read_text(encoding="utf-8")
    functions = []
    for sig in ["void max7456RepaintAfterRaster(void)", "bool max7456DrawScreen(void)"]:
        s = st.index(sig)
        functions.append(st[s:st.index("\n}", s) + 2])
    (t / "stock.inc").write_text("\n".join(functions) + "\n", encoding="utf-8")

    flags = ["-std=gnu11", "-O1", "-g", "-fno-strict-aliasing",
             "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
             "-fno-omit-frame-pointer", "-no-pie",
             "-Wall", "-Wextra", "-Wno-unused-function", "-Wno-pointer-to-int-cast",
             "-Wno-unused-parameter", "-Wno-unused-variable", "-Wno-sign-compare",
             "-I", str(HERE), "-I", str(t)]
    subprocess.run(["gcc", *flags, str(HERE / "replay.c"), "-o", str(t / "replay")], check=True)
    subprocess.run([str(t / "replay")], check=True)
    subprocess.run(["gcc", *flags, str(HERE / "repaint.c"), "-o", str(t / "repaint")], check=True)
    subprocess.run([str(t / "repaint")], check=True)
