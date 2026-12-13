#!/usr/bin/env python3
"""Live RFOne noise power, measured as sunscan.py measures it: the median of the
central 80 % of a 10 MHz band around the frequency. Bias-tee on. Ctrl-C stops.

Runs on the decoder Pi. The RFOne serves one program at a time, so stop it
before a sun scan or a recording. Each line shows the power, its change since
the first reading and a bar over +/- 2 dB: hold the dish still and flex a cable
gently to find one whose loss moves (never unplug the coax).

usage: python3 livepower.py [MHz] [gain]     (default 1701 14)"""
import subprocess, sys, time
import numpy as np

FREQ = sys.argv[1] if len(sys.argv) > 1 else "1701"
GAIN = sys.argv[2] if len(sys.argv) > 2 else "14"
SR, NFFT, BLOCK = 10_000_000, 4096, 1 << 21            # ~0.2 s per line
win = np.hanning(NFFT).astype(np.float32)
proc = subprocess.Popen(["hydrasdr_rx", "-r", "-", "-f", FREQ, "-a", str(SR), "-b", "1", "-i", GAIN],
                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
ref = None
try:
    while True:
        buf = bytearray()
        while len(buf) < 4 * BLOCK:
            chunk = proc.stdout.read(4 * BLOCK - len(buf))
            if not chunk:
                sys.exit("hydrasdr_rx stopped: is the RFOne free (no SatDump, no sun scan)?")
            buf += chunk
        x = np.frombuffer(buf, dtype=np.int16).astype(np.float32) / 32768
        z = (x[0::2] + 1j * x[1::2]).reshape(-1, NFFT) * win
        psd = np.fft.fftshift(np.mean(np.abs(np.fft.fft(z, axis=1)) ** 2, axis=0))
        p = 10 * np.log10(np.median(psd[NFFT // 10:-NFFT // 10]))
        ref = p if ref is None else ref
        d = p - ref
        bar = [" "] * 41                                  # +/- 2 dB, 0.1 dB per character
        bar[20] = "|"
        bar[min(40, max(0, round(20 + 10 * d)))] = "*"
        clip = "  CLIPPING" if np.mean(np.abs(x) > 0.99) > 1e-4 else ""
        print(f"{time.strftime('%H:%M:%S')}  {p:7.2f} dB  {d:+5.2f}  [{''.join(bar)}]{clip}", flush=True)
except KeyboardInterrupt:
    pass
finally:
    proc.terminate()
