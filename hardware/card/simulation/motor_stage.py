#!/usr/bin/env python3
"""Simulates one half bridge of the motor stage in ngspice: how far does the motor pin of the driver chip (TMC5160A)
swing below 0 V and above the supply when the transistors switch? Allowed: -5 V, and 6 V above the supply.

Needs ngspice (apt install ngspice). Run: python3 motor_stage.py
"""

import re
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

# From the transistors' data sheets. tau and TM describe how the built-in diode stops conducting (Lauritzen and Ma's model).
TRANSISTORS = {
    "IRFH5210": dict(Vto=3.3, Kp=66, Rg=1.7, Cgs=2450e-12, Cgdmax=1.1e-9, Cgdmin=60e-12, a=0.35, Cjo=1200e-12, tau=20e-9, TM=10e-9),
    "AON6298": dict(Vto=2.85, Kp=60, Rg=1.0, Cgs=1270e-12, Cgdmax=0.45e-9, Cgdmin=6e-12, a=0.35, Cjo=1010e-12, tau=20e-9, TM=10e-9),
}
PEAK = 4.33  # A, the most the sense resistors allow: 3.06 A rms


def models(name, **scale):
    q = {k: v * scale.get(k, 1) for k, v in TRANSISTORS[name].items()}
    fet = " ".join(f"{k}={v:g}" for k, v in q.items() if k not in ("Rg", "tau", "TM"))
    return f""".model M VDMOS({fet} Rs=2m Rd=10m Rds=1e8 M=.5 VJ=.8 IS=1e-22 tt=0 Rb=3m BV=110)
.subckt BD a k
* v(qe) is the charge at the junction and v(m) the stored charge, in nC
Rj a x 4m
Bq qe 0 V={1e-11 * q['tau'] * 1e9:g}*(exp(min(v(x,k)/.0259,45))-1)
Cm m 0 1n
Bm 0 m I=((v(qe)-v(m))/{q['TM']:g}-v(m)/{q['tau']:g})*1e-9
Rm m 0 1e9
Bd x k I=(v(qe)-v(m))*1e-9/{q['TM']:g}
.ends"""


def run(netlist):
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder, "bridge.cir")
        file.write_text(netlist)
        out = subprocess.run(["ngspice", "-b", file], capture_output=True, text=True, timeout=600)
    text = out.stdout + out.stderr
    return {m[1]: float(m[2]) for m in re.finditer(r"^(\w+) +=\s+([-+\deE.]+)", text, re.M)}, text


def half_bridge(name, loop, amps, volts=48, resistor=4.7, cap=1e-9, branch=4.5e-9, drive=1, gate=10, **scale):
    """loop: inductance of transistors, sense resistor and ceramic capacitor. branch: of the damping parts, seen from the transistors."""
    rg = gate + TRANSISTORS[name]["Rg"]
    n = f"""* half bridge
{models(name, **scale)}
Vm vm 0 {volts}
Lc vm d1 {0.4 * loop:g}
Rc vm d1 100
M1 d1 g1 s1 M
X1 s1 d1 BD
La s1 sw {0.1 * loop:g}
Lb sw d2 {0.1 * loop:g}
M2 d2 g2 s2 M
X2 s2 d2 BD
Le s2 e {0.4 * loop:g}
Re s2 e 100
Rs e 0 75m
Lsn sw a {branch:g}
Rsn a b {resistor}
Csn b 0 {cap:g}
Rb b 0 1e8
Cw sw 0 50p
Im sw 0 pwl(0 0 .1u 0 .2u {amps})
* the driver: constant current up to 11 V, resistance down (data sheet p. 121), 100 ns break before make
Vc1 c1 0 pwl(0 0 1u 0 1.005u 1 3u 1 3.005u 0)
Vc2 c2 0 pwl(0 1 .9u 1 .905u 0 3.1u 0 3.105u 1)
B1 sw o1 I=v(c1)*{0.15 * drive}*max(0,min(1,(11-v(o1,sw))*2))-(1-v(c1))*v(o1,sw)/2.2
B2 0 o2 I=v(c2)*{0.2 * drive}*max(0,min(1,(11-v(o2))*2))-(1-v(c2))*v(o2)/1.8
R1 o1 g1 {rg}
R2 o2 g2 {rg}
C1 o1 sw 20p
C2 o2 0 20p
R3 g1 s1 1e7
R4 g2 s2 1e7
Bw1 w1 0 V=v(g1,s1)
Bw2 w2 0 V=v(g2,s2)
.options method=gear reltol=1e-3 abstol=1e-6 vntol=1e-4
.tran .05n 4.5u 0 .1n
.meas tran low min v(sw) from=.5u to=4.4u
.meas tran high max v(sw) from=.5u to=4.4u
.meas tran gate1 max v(w1) from=3.12u to=4.4u
.meas tran gate2 max v(w2) from=1.01u to=3.05u
.meas tran heat integ par('v(a,b)*v(a,b)/{resistor}') from=.5u to=4.4u
.end
"""
    result, text = run(n)
    if "heat" not in result:
        raise SystemExit(text[-2000:])
    return result


def worst(name, loop, volts=48, **k):
    """Over both directions of full and of small motor current."""
    r = [half_bridge(name, loop, a, volts, **k) for a in (PEAK, -PEAK, PEAK / 10, -PEAK / 10)]
    return dict(
        below=-min(x["low"] for x in r),
        above=max(x["high"] for x in r) - volts,
        gate=max(max(x["gate1"], x["gate2"]) for x in r),
        heat=max(x["heat"] for x in r) * 45e3,
    )


# Everything unfavourable at once: 57 V while braking, 50 % stronger driver, slower diode, smaller Miller charge, longer wiring
PESSIMISTIC = dict(volts=57, drive=1.5, tau=1.3, Cgdmin=0.6, Cgdmax=0.8, branch=8e-9)

if __name__ == "__main__":
    jobs = [
        (case, name, damping, loop)
        for case in ("typical", "pessimistic")
        for name in TRANSISTORS
        for damping in ("1 nF", "4.7 ohm + 1 nF")
        for loop in (3, 4.4, 5.5, 8, 10)
    ]

    def job(j):
        case, name, damping, loop = j
        return worst(name, loop * 1e-9, resistor=4.7 if "ohm" in damping else 0.02, **(PESSIMISTIC if case != "typical" else {}))

    print(f"{'case':12}{'transistor':11}{'damping':16}{'loop':>7}{'below 0':>10}{'above':>8}{'gate':>7}{'resistor':>10}")
    with ThreadPoolExecutor() as pool:
        for (case, name, damping, loop), r in zip(jobs, pool.map(job, jobs)):
            print(f"{case:12}{name:11}{damping:16}{loop:4} nH{r['below']:8.1f} V{r['above']:6.1f} V{r['gate']:5.1f} V{r['heat'] * 1e3:7.0f} mW", flush=True)
