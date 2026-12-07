#!/usr/bin/env python3
"""Check hw/pinmap.csv against ST's pin database and generate hw/fc_rev_a.ioc.

hw/pinmap.csv is the single source for the FC rev A pin map. This script:
  * checks every pin exists on the STM32H743VITx (LQFP100) and can carry its signal,
  * finds the alternate-function number for each signal,
  * rejects double use of a pin or a signal, and EXTI lines used twice,
  * checks that each peripheral has the pins it needs (SPI = SCK/MISO/MOSI, ...),
  * notes where the NUCLEO-H753ZI board already uses the pin or its EXTI line,
  * writes hw/fc_rev_a.ioc (STM32CubeMX project, pins + 480 MHz clock tree),
  * with --md, prints the pin table used in docs/FC_HARDWARE.md.

ST's XML files are copyrighted by ST, so they are not committed. Fetch them once with curl
(Bitdefender blocks python.exe from the network):

  mkdir hw/st
  curl -sL -o hw/st/STM32H743VITx.xml  https://raw.githubusercontent.com/STMicroelectronics/STM32_open_pin_data/master/mcu/STM32H743VITx.xml
  curl -sL -o hw/st/STM32H753ZITx.xml  https://raw.githubusercontent.com/STMicroelectronics/STM32_open_pin_data/master/mcu/STM32H753ZITx.xml
  curl -sL -o hw/st/GPIO-STM32H747_gpio_v1_0_Modes.xml https://raw.githubusercontent.com/STMicroelectronics/STM32_open_pin_data/master/mcu/IP/GPIO-STM32H747_gpio_v1_0_Modes.xml

Usage:  python tools/pinmap.py [--md] [--no-ioc]
Exit code 0 = no errors (notes may still print).
"""
import csv
import os
import re
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HW = os.path.join(ROOT, "hw")
ST = os.path.join(HW, "st")
MCU_XML = os.path.join(ST, "STM32H743VITx.xml")
NUCLEO_MCU_XML = os.path.join(ST, "STM32H753ZITx.xml")
GPIO_XML = os.path.join(ST, "GPIO-STM32H747_gpio_v1_0_Modes.xml")
CSV_PATH = os.path.join(HW, "pinmap.csv")
IOC_PATH = os.path.join(HW, "fc_rev_a.ioc")

# Pins the NUCLEO-H753ZI (MB1364) wires to on-board parts, from ST's board file
# NUCLEO-H753ZI AllConfig .ioc. Using one of these on the Nucleo needs a solder bridge
# change or means sharing with the on-board part.
NUCLEO_USED = {
    "PA1": "Ethernet RMII REF_CLK", "PA2": "Ethernet MDIO", "PA7": "Ethernet CRS_DV",
    "PC1": "Ethernet MDC", "PC4": "Ethernet RXD0", "PC5": "Ethernet RXD1",
    "PB13": "Ethernet TXD1", "PG11": "Ethernet TX_EN", "PG13": "Ethernet TXD0",
    "PA8": "USB SOF", "PA9": "USB VBUS sense", "PA11": "USB DM", "PA12": "USB DP",
    "PD10": "USB power enable", "PG7": "USB over-current (EXTI7)",
    "PB0": "LD1 green LED", "PE1": "LD2 yellow LED", "PB14": "LD3 red LED",
    "PC13": "B1 user button", "PD8": "ST-LINK VCP (USART3 TX)", "PD9": "ST-LINK VCP (USART3 RX)",
    "PH0": "HSE in (ST-LINK MCO 8 MHz)", "PH1": "HSE out", "PC14": "LSE", "PC15": "LSE",
    "PA13": "SWDIO", "PA14": "SWCLK", "PB3": "SWO",
}
NUCLEO_EXTI = {7: "PG7 USB over-current"}

# CubeMX pin modes per peripheral type.
IP_MODE = {
    "SPI": "Full_Duplex_Master",
    "USART": "Asynchronous",
    "UART": "Asynchronous",
    "I2C": "I2C",
    "SDMMC": "SD_4_bits_Wide_bus",
    "USB_OTG_FS": "Device_Only",
    "SYS": "Trace_Asynchronous_SW",
    "RCC": "HSE-External-Oscillator",
}
REQUIRED = {
    "SPI": {"SCK", "MISO", "MOSI"},
    "USART": {"TX", "RX"},
    "UART": {"TX", "RX"},
    "I2C": {"SCL", "SDA"},
    "SDMMC": {"D0", "D1", "D2", "D3", "CK", "CMD"},
    "USB_OTG_FS": {"DM", "DP"},
}
TIM_MODES = {  # signal -> CubeMX channel mode
    "TIM1_CH1": "PWM Generation1 CH1", "TIM1_CH2": "PWM Generation2 CH2",
    "TIM1_CH3": "PWM Generation3 CH3", "TIM1_CH4": "PWM Generation4 CH4",
    "TIM4_CH3": "PWM Generation3 CH3",
    "TIM5_CH1": "Input_Capture1_from_TI1", "TIM5_CH4": "Input_Capture4_from_TI4",
}


def short(name):
    """'PH0-OSC_IN (PH0)' -> 'PH0', 'PA13 (JTMS/SWDIO)' -> 'PA13', 'PC3_C' -> 'PC3_C'."""
    return re.split(r"[- ]", name, maxsplit=1)[0]


def load_mcu(path):
    tree = ET.parse(path)
    ns = {"st": "http://dummy.com"}
    pins = {}
    for p in tree.getroot().findall("st:Pin", ns):
        sigs = [s.get("Name") for s in p.findall("st:Signal", ns)]
        pins[short(p.get("Name"))] = {"full": p.get("Name"), "pos": p.get("Position"),
                                      "type": p.get("Type"), "sig": sigs}
    return pins


def load_af(path):
    tree = ET.parse(path)
    ns = {"st": "http://mcd.rou.st.com/modules.php?name=mcu"}
    af = defaultdict(dict)
    root = tree.getroot()
    # The namespace differs between file versions; match on local tag names.
    for gp in root.iter():
        if not gp.tag.endswith("GPIO_Pin"):
            continue
        pin = short(gp.get("Name"))
        for ps in gp:
            if not ps.tag.endswith("PinSignal"):
                continue
            for pv in ps.iter():
                if pv.tag.endswith("PossibleValue") and pv.text and pv.text.startswith("GPIO_AF"):
                    af[pin][ps.get("Name")] = pv.text
    return af


def ip_of(signal):
    """'SPI1_SCK' -> ('SPI', 'SPI1', 'SCK'); 'USB_OTG_FS_DM' -> ('USB_OTG_FS', 'USB_OTG_FS', 'DM')."""
    if signal.startswith("USB_OTG_FS_"):
        return "USB_OTG_FS", "USB_OTG_FS", signal[len("USB_OTG_FS_"):]
    m = re.match(r"(I2C|[A-Z]+?)(\d*)_(.+)$", signal)
    if not m:
        return None, None, None
    kind, num, func = m.groups()
    return kind, kind + num, func


def xml_signal(signal):
    """Name of a signal in ST's MCU XML (CubeMX uses SYS_ where the XML says DEBUG_)."""
    return "DEBUG_" + signal[4:] if signal.startswith("SYS_J") else signal


def main():
    want_md = "--md" in sys.argv
    write_ioc = "--no-ioc" not in sys.argv
    for f in (MCU_XML, NUCLEO_MCU_XML, GPIO_XML):
        if not os.path.exists(f):
            print("missing %s; fetch it with curl (see the top of tools/pinmap.py)" % f)
            return 2
    mcu = load_mcu(MCU_XML)
    nucleo = load_mcu(NUCLEO_MCU_XML)
    af = load_af(GPIO_XML)

    rows = list(csv.DictReader(open(CSV_PATH, newline="", encoding="utf-8")))
    errors, notes = [], []
    seen_pin, seen_sig, exti = {}, {}, {}
    per_ip = defaultdict(set)

    for r in rows:
        pin, sig = r["pin"], r["signal"]
        if pin in seen_pin:
            errors.append("%s used twice (%s, %s)" % (pin, seen_pin[pin], sig))
        seen_pin[pin] = sig
        if pin not in mcu or mcu[pin]["type"] != "I/O":
            errors.append("%s is not an I/O pin on STM32H743VITx LQFP100" % pin)
            continue
        if pin not in nucleo:
            notes.append("%s does not exist on the NUCLEO-H753ZI package" % pin)
        r["pos"] = mcu[pin]["pos"]
        r["af"] = ""
        if sig in ("GPIO_Output", "GPIO_Input") or sig.startswith("GPXTI"):
            if "GPIO" not in mcu[pin]["sig"]:
                errors.append("%s cannot be a GPIO" % pin)
            if sig.startswith("GPXTI"):
                line = int(re.sub(r"\D", "", pin.split("_")[0][2:]))
                if int(sig[5:]) != line:
                    errors.append("%s: %s does not match EXTI line %d" % (pin, sig, line))
                if line in exti:
                    errors.append("EXTI%d used by %s and %s" % (line, exti[line], pin))
                exti[line] = pin
                if line in NUCLEO_EXTI:
                    notes.append("EXTI%d (%s) is also the Nucleo's %s: leave that interrupt "
                                 "disabled in Nucleo builds" % (line, pin, NUCLEO_EXTI[line]))
            continue
        if xml_signal(sig) not in mcu[pin]["sig"]:
            errors.append("%s cannot carry %s (has: %s)" % (pin, sig, ", ".join(mcu[pin]["sig"])))
            continue
        if sig in seen_sig:
            errors.append("signal %s on %s and %s" % (sig, seen_sig[sig], pin))
        seen_sig[sig] = pin
        r["af"] = af.get(pin, {}).get(xml_signal(sig), "")
        kind, inst, func = ip_of(sig)
        if kind in REQUIRED:
            per_ip[(kind, inst)].add(func)
        if sig.startswith(("ADC", "RCC", "SYS")):
            pass
        elif not r["af"]:
            errors.append("%s: no alternate function found for %s" % (pin, sig))

    for (kind, inst), funcs in sorted(per_ip.items()):
        missing = REQUIRED[kind] - funcs
        if missing:
            notes.append("%s has no pin for %s (allowed only if unused)" % (inst, ", ".join(sorted(missing))))

    for r in rows:
        if r["pin"] in NUCLEO_USED and not r["pin"].startswith(("PA13", "PA14", "PB3", "PH0", "PH1")):
            notes.append("%s (%s) is the Nucleo's %s" % (r["pin"], r["label"], NUCLEO_USED[r["pin"]]))

    for e in errors:
        print("ERROR:", e)
    for n in notes:
        print("note:", n)
    print("%d pins checked, %d errors, %d notes" % (len(rows), len(errors), len(notes)))

    if want_md:
        print()
        print("| Pin | LQFP100 # | Signal | AF | Net | Group | Connector | Notes |")
        print("|---|---|---|---|---|---|---|---|")
        for r in sorted(rows, key=lambda r: (r["group"] != "flight", r["connector"], r["pin"])):
            afn = re.sub(r"GPIO_AF(\d+)_.*", r"AF\1", r.get("af", "")) if r.get("af") else ""
            print("| %s | %s | %s | %s | %s | %s | %s | %s |" % (
                r["pin"], r.get("pos", ""), r["signal"], afn, r["label"], r["group"],
                r["connector"], r["notes"]))

    if errors:
        return 1
    if write_ioc:
        write_ioc_file(rows, mcu)
        print("wrote", os.path.relpath(IOC_PATH, ROOT))
    return 0


def esc(name):
    return name.replace(" ", "\\ ")


def write_ioc_file(rows, mcu):
    lines, pins, ips = [], [], {"CORTEX_M7", "NVIC", "RCC", "SYS", "PWR"}
    sh = {}
    vps = ["VP_SYS_VS_Systick"]
    for r in rows:
        pin, sig, label = r["pin"], r["signal"], r["label"]
        full = mcu[pin]["full"]
        key = esc(full)
        pins.append(full)
        out = {}
        kind, inst, func = ip_of(sig)
        if sig in ("GPIO_Output", "GPIO_Input"):
            out["Signal"] = sig
        elif sig.startswith("GPXTI"):
            out["Signal"] = sig
            sh[sig] = "GPIO_EXTI" + sig[5:]
        elif sig.startswith("TIM"):
            out["Signal"] = "S_" + sig
            sh["S_" + sig] = sig + ("," + TIM_MODES[sig] if sig in TIM_MODES else "")
            ips.add(inst)
            vp = "VP_%s_VS_ClockSourceINT" % inst
            if vp not in vps:
                vps.append(vp)
        elif sig.startswith("ADC"):
            m = re.match(r"ADC(\d)_INP(\d+)", sig)
            n = m.group(2)
            others = [s for s in mcu[pin]["sig"] if re.match(r"ADC\d_INP%s$" % n, s)]
            ips.add("ADC" + m.group(1))
            if len(others) > 1:
                shared = "ADCx_INP" + n
                out["Signal"] = shared
                sh[shared] = "%s,IN%s-Single-Ended" % (sig, n)
            else:
                out["Signal"] = sig
                out["Mode"] = "IN%s-Single-Ended" % n
        else:
            out["Signal"] = sig
            if kind in ("USART",) and func in ("CTS", "RTS"):
                out["Mode"] = "CTS_RTS"
            elif kind in IP_MODE:
                out["Mode"] = IP_MODE[kind]
            ips.add("DEBUG" if kind == "SYS" else inst)
        out["GPIOParameters"] = "GPIO_Label"
        out["GPIO_Label"] = label
        out["Locked"] = "true"
        for k in sorted(out):
            lines.append("%s.%s=%s" % (key, k, out[k]))

    for name in sorted(sh):
        lines.append("SH.%s.0=%s" % (name, sh[name]))
        lines.append("SH.%s.ConfNb=1" % name)
    for vp in vps:
        if vp == "VP_SYS_VS_Systick":
            lines += ["VP_SYS_VS_Systick.Mode=SysTick", "VP_SYS_VS_Systick.Signal=SYS_VS_Systick"]
        else:
            inst = vp[3:].split("_VS")[0]
            lines += ["%s.Mode=Enable_Timer" % vp, "%s.Signal=%s_VS_ClockSourceINT" % (vp, inst)]
    for u in sorted({ip_of(r["signal"])[1] for r in rows
                     if ip_of(r["signal"])[0] in ("USART", "UART")}):
        lines += ["%s.IPParameters=VirtualMode-Asynchronous" % u,
                  "%s.VirtualMode-Asynchronous=VM_ASYNC" % u]

    rcc = [
        ("HSE_VALUE", "8000000"), ("PLLSourceVirtual", "RCC_PLLSOURCE_HSE"),
        ("DIVM1", "1"), ("DIVN1", "120"), ("DIVP1", "2"), ("DIVQ1", "8"), ("DIVR1", "2"),
        ("SYSCLKSource", "RCC_SYSCLKSOURCE_PLLCLK"),
        ("HPRE", "RCC_HCLK_DIV2"), ("D1PPRE", "RCC_APB3_DIV2"),
        ("D2PPRE1", "RCC_APB1_DIV2"), ("D2PPRE2", "RCC_APB2_DIV2"), ("D3PPRE", "RCC_APB4_DIV2"),
        ("USBCLockSelection", "RCC_USBCLKSOURCE_HSI48"),
        ("PWR_Regulator_Voltage_Scale", "PWR_REGULATOR_VOLTAGE_SCALE0"),
        ("SupplySource", "PWR_LDO_SUPPLY"),
    ]
    lines.append("RCC.IPParameters=" + ",".join(k for k, _ in rcc))
    lines += ["RCC.%s=%s" % kv for kv in rcc]

    allpins = pins + vps
    ip_list = sorted(ips)
    head = [
        "#MicroXplorer Configuration settings - do not modify",
        "# Generated by tools/pinmap.py from hw/pinmap.csv. Edit the CSV, not this file.",
        "File.Version=6",
        "KeepUserPlacement=false",
        "Mcu.CPN=STM32H743VIT6",
        "Mcu.Family=STM32H7",
        "Mcu.Name=STM32H743VITx",
        "Mcu.Package=LQFP100",
        "Mcu.UserName=STM32H743VITx",
        "Mcu.IPNb=%d" % len(ip_list),
    ]
    head += ["Mcu.IP%d=%s" % (i, ip) for i, ip in enumerate(ip_list)]
    head += ["Mcu.PinsNb=%d" % len(allpins)]
    head += ["Mcu.Pin%d=%s" % (i, p) for i, p in enumerate(allpins)]
    head += ["Mcu.ThirdPartyNb=0",
             "ProjectManager.ProjectName=fc_rev_a",
             "ProjectManager.DeviceId=STM32H743VITx",
             "board=custom"]
    with open(IOC_PATH, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(head + sorted(lines)) + "\n")


if __name__ == "__main__":
    sys.exit(main())
