#!/usr/bin/env python3
# builds what loaded programs link against: src/libc.c and sdcc's math and stack helpers, as the programs are built.
# out: build/libc.ihx, linked at LIBC, and build/exports.h, its symbols for the host ("symbol=address ...", code is where programs start)
import subprocess, pathlib, shutil, re, sys

LIBC, SDCC = int(sys.argv[1], 16), ["sdcc", "-mmcs51", "--model-large", "--stack-auto", "--xstack", "--opt-code-size"]
ABS = {"_spx": 0x3D, "_bpx": 0x3E, "_bp": 0x3F} # the external stack's pointers, in the direct ram the firmware leaves (crt0)
FW = {"_pci_setup": 0x22} # what the firmware has for programs as it is (crt0), the rest of its calls are behind libc.c

here = pathlib.Path(__file__).parent
src, out = pathlib.Path(shutil.which("sdcc")).resolve().parents[1] / "share/sdcc/lib/src", here / "build/libc"
shutil.rmtree(out, ignore_errors=True)
out.mkdir(parents=True)

subprocess.check_call([*SDCC, "--std-c11", "-c", str(here / "src/libc.c"), "-o", str(out / "libc.rel")])
for f in [f for f in src.glob("_*.c") if f.stem[1:4] in ("mul", "div", "mod", "gpt") and not f.stem.endswith("char")]:
  subprocess.check_call([*SDCC, "-c", str(f), "-o", str(out / f"{f.stem}.rel")])
for asm in ("crtxpush", "crtxpushr0", "crtxpop", "crtxpopr0"):
  subprocess.check_call(["sdas8051", "-plosgff", str(out / f"{asm}.rel"), str(src / f"mcs51/{asm}.asm")])
# sdcc's bits byte is the firmware's, at 0x21: the byte before it holds the firmware's own bits
pad = "\t.area BSEG_BYTES (REL,CON,DATA)\n\t.ds 1\n"
(out / "abs.asm").write_text("\t.module abs\n" + "".join(f"\t.globl {n}\n{n} = {a:#x}\n" for n, a in ABS.items()) + pad)
subprocess.check_call(["sdas8051", "-plosgff", str(out / "abs.rel"), str(out / "abs.asm")])

rels = sorted(p.name for p in out.glob("*.rel"))
ret = subprocess.run([*SDCC, "--nostdlib", "--code-loc", hex(LIBC), "--xram-loc", "0x5D00", "--iram-size", "0x100", *rels, "-o", "libc.ihx"],
                     cwd=out, capture_output=True, text=True)
assert ret.returncode == 0 and "?ASlink" not in ret.stdout + ret.stderr, ret.stdout + ret.stderr

syms = {n: int(a, 16) for a, n in re.findall(r"^C:\s+([0-9A-F]{8})\s+(_\w+)\s", (out / "libc.map").read_text(), re.M)}
data = {n: int(l, 16) for l, n in re.findall(r"^C:\s+([0-9A-F]{8})\s+l_(XSEG|PSEG|XISEG|ISEG|OSEG)\s", (out / "libc.map").read_text(), re.M)}
assert not any(data.values()), f"libc keeps no data of its own: {data}"
assert re.search(r"^C:\s+00000021\s+s_BIT_BANK\s", (out / "libc.map").read_text(), re.M), "sdcc's bits are the firmware's, at 0x21"
end = max(int(line[3:7], 16) + int(line[1:3], 16) for line in (out / "libc.ihx").read_text().splitlines() if line[7:9] == "00")
exports = " ".join([f"code={(end + 0xFF) & ~0xFF:x}"] + [f"{n}={a:x}" for n, a in sorted({**syms, **ABS, **FW}.items())])
assert len(exports) < 1020, "the host reads 1020 bytes of exports"
(here / "build/exports.h").write_text(f'static __code const char exports[] = "{exports}";\n')
shutil.copy(out / "libc.ihx", here / "build/libc.ihx")
print(f"libc: {end - LIBC} bytes at {LIBC:#x}, {len(syms)} symbols, exports {len(exports)} bytes")
