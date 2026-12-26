"""Flasher that also works on flash chips without block erase (seen on a DevKit with
JEDEC 5E 40 16): 16 KB at a time, so only
4 KB sector erases are ever used, with an MD5 check of every chunk.

Measured 2026-10-11 on that board (ESP32-D0WD-V3):
- sector erase (0x20): busy bit set, done in under 46 ms, sector reads all FF;
- 64 KB block erase (0xD8): busy bit never seen, and 0.3 s later the block still
  held 61,170 of its 64,639 programmed bytes. The chip does not do block erase.
esptool's stub uses block erase for every 64 KB-aligned stretch, so a normal
write_flash leaves most of each block unerased and the MD5 check fails. With
16 KB writes the stub only ever has 4 sectors to erase and uses sector erase.
(ESP-IDF's NVS erases single sectors, so the firmware itself is not affected.)

Also uses the serial fixes of esptool_mac.py (macOS CP210x driver).
Usage: python -I tools/flash_safe.py <image.bin> [port]
"""
import hashlib
import sys
import time

_shim = open(__file__.replace("flash_safe.py", "esptool_mac.py")).read()
exec(_shim.split('sys.argv[0] = "esptool"')[0])

import esptool  # noqa: E402

CHUNK = 0x4000  # 4 sectors: below the stub's block-erase threshold of 16 sectors
TRIES = 3


def main():
    image = open(sys.argv[1], "rb").read()
    port = sys.argv[2] if len(sys.argv) > 2 else "/dev/cu.usbserial-0001"
    image += b"\xff" * (-len(image) % 4)

    esp = esptool.detect_chip(port, 115200)
    print(f"chip {esp.get_chip_description()}, MAC {':'.join(f'{b:02x}' for b in esp.read_mac())}")
    esp = esp.run_stub()
    esp.change_baud(230400)
    esp.flash_set_parameters(4 * 1024 * 1024)

    start = time.time()
    for off in range(0, len(image), CHUNK):
        data = image[off:off + CHUNK]
        want = hashlib.md5(data).hexdigest()
        for attempt in range(1, TRIES + 1):
            esp.flash_begin(len(data), off)
            esp.flash_block(data, 0)
            got = esp.flash_md5sum(off, len(data))
            if got == want:
                break
            print(f"{off:#08x} md5 mismatch (try {attempt}): {got} != {want}", flush=True)
        else:
            sys.exit(f"chunk at {off:#x} failed {TRIES} times: stop, the image is NOT complete")
        if off % 0x40000 == 0:
            print(f"{off:#08x} ok", flush=True)

    whole = esp.flash_md5sum(0, len(image))
    if whole != hashlib.md5(image).hexdigest():
        sys.exit("final md5 of the whole image does not match")
    print(f"whole image verified ({len(image)} B, md5 {whole}) in {time.time() - start:.0f} s")
    esp.hard_reset()
    print("board reset: firmware running")


main()
