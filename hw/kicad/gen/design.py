"""FC rev A: every part and connection, as data. build.py turns this into the KiCad schematic.

Source of truth: docs/FC_HARDWARE.md (decisions of 2026-12-15) and hw/pinmap.csv (MCU pins).
Each part: (ref prefix, lib_id, value, footprint, {pin number: net}, extra fields).
Pins not listed get a no-connect flag. Nets used on one sheet become local labels, others global.
"""
import csv
from pathlib import Path

HW = Path(__file__).resolve().parents[2]

R0402, R0805 = 'Resistor_SMD:R_0402_1005Metric', 'Resistor_SMD:R_0805_2012Metric'
C0402, C0603, C0805, C1206 = ('Capacitor_SMD:C_0402_1005Metric', 'Capacitor_SMD:C_0603_1608Metric',
                              'Capacitor_SMD:C_0805_2012Metric', 'Capacitor_SMD:C_1206_3216Metric')
EFUSE_FP = 'fc_rev_a:Texas_RPW0010A_VQFN-HR-10_2x2mm'
USB_FP = 'fc_rev_a:USB_C_Receptacle_HRO_TYPE-C-31-M-12_1.4mm_slots'
TP1, TP2 = 'TestPoint:TestPoint_Pad_D1.0mm', 'TestPoint:TestPoint_Pad_D2.0mm'
ESD_FP = 'Diode_SMD:D_SOD-923'

# JLC/LCSC numbers of the small parts, by (value, footprint): chosen and stock-checked 2026-12-18
LCSC = {('100n', C0402): 'C307331', ('1u', C0402): 'C52923', ('10p', C0402): 'C32949', ('10n', C0402): 'C15195',
        ('2.2u', C0603): 'C23630', ('4.7u', C0603): 'C19666', ('10u', C0603): 'C19702', ('22u', C0805): 'C45783',
        ('47u', C1206): 'C96123', ('10k', R0402): 'C25744', ('1k', R0402): 'C11702', ('5.1k', R0402): 'C25905',
        ('22k', R0402): 'C25768', ('33k', R0402): 'C25779', ('100k', R0402): 'C25741', ('22.1k', R0402): 'C43473',
        ('100', R0402): 'C25076', ('0R', R0402): 'C17168', ('22', R0402): 'C25092', ('47', R0402): 'C25118',
        ('1.65k', R0402): 'C25869', ('150k', R0402): 'C25755', ('470k', R0402): 'C25790',
        ('2.2k', R0402): 'C25879', ('12k', R0402): 'C25752', ('100k', R0805): 'C149504'}

SHEETS = {}      # name -> list of parts
_cur = None


def sheet(name):
    global _cur
    _cur = SHEETS.setdefault(name, [])


def part(prefix, lib_id, value, footprint, pins, **fields):
    if (value, footprint) in LCSC:
        fields.setdefault('LCSC', LCSC[value, footprint])
    _cur.append(dict(prefix=prefix, lib_id=lib_id, value=value, footprint=footprint,
                     pins={str(k): v for k, v in pins.items()}, fields=fields))


def R(value, a, b, fp=R0402, **f):
    part('R', 'Device:R', value, fp, {1: a, 2: b}, **f)


def C(value, a, b='GND', fp=C0402, **f):
    part('C', 'Device:C', value, fp, {1: a, 2: b}, **f)


def TP(net, fp=TP1, **f):
    part('TP', 'Connector:TestPoint', net, fp, {1: net}, **f)


def SWITCH(ref, vin, vout, rilim, r_ref, cin_ref, cout_ref):
    """TPS2553DBVR: current-limited switch for a supply that leaves the board. Survives a lasting
    short, blocks reverse current, recovers by itself (datasheet SLVS841G). Enabled with its input;
    the fault output is not used."""
    ilim = f'{ref}_ILIM'
    part('U', 'fc_rev_a:TPS2553DBV', 'TPS2553DBV', 'Package_TO_SOT_SMD:SOT-23-6',
         {1: vin, 2: 'GND', 3: vin, 5: ilim, 6: vout}, LCSC='C55266', REF=ref)
    R(rilim, ilim, 'GND', REF=r_ref)
    C('100n', vin, REF=cin_ref)
    C('1u', vout, REF=cout_ref)


def ESD(net):
    """TPESD9B5.0ST5G bidirectional 5 V TVS for a single line (the GPS PPS wire pad)."""
    part('D', 'Device:D_TVS', 'TPESD9B5.0ST5G', ESD_FP, {1: net, 2: 'GND'}, LCSC='C2682268')


def ESD2(a, b, rail):
    """USBLC6-2SC6, two lines, rail pin on that connector's supply. ESD only at connectors that are
    plugged in the field (GPS, receiver, Remote ID); the stack harnesses (J_ESC, J_JET, J_SYNC) are
    wired once and share ground, so they have none (FC_HARDWARE.md 5.2 rule 8)."""
    part('U', 'Power_Protection:USBLC6-2SC6', 'USBLC6-2SC6', 'Package_TO_SOT_SMD:SOT-23-6',
         {1: a, 6: a, 3: b, 4: b, 5: rail, 2: 'GND'}, LCSC='C7519')


def FLAG(net):
    part('#FLG', 'power:PWR_FLAG', 'PWR_FLAG', '', {1: net})


# ------------------------------------------------------------------ MCU
sheet('MCU')
mcu = {}
with open(HW / 'pinmap.csv', newline='') as f:
    for row in csv.DictReader(f):
        mcu[row['pin']] = row['label']
power_pins = {'VDD': '3V3', 'VSS': 'GND', 'VSSA': 'GND', 'VDDA': '3V3A', 'VREF+': '3V3A', 'VBAT': '3V3',
              'NRST': 'NRST', 'BOOT0': 'BOOT0'}
MCU_PINS = dict(mcu=mcu, power=power_pins, by_number={'48': 'VCAP1', '73': 'VCAP2'})   # build.py resolves these by pin name
part('U', 'MCU_ST_STM32H7:STM32H743VGTx', 'STM32H743VGT6', 'Package_QFP:LQFP-100_14x14mm_P0.5mm',
     {'__by_name__': 'MCU'}, LCSC='C730183')
for _ in range(5):
    C('100n', '3V3')                     # one per VDD pin
C('4.7u', '3V3', fp=C0603)
C('2.2u', 'VCAP1', fp=C0603)            # one 2.2 uF per VCAP pin (LDO mode)
C('2.2u', 'VCAP2', fp=C0603)
part('FB', 'Device:FerriteBead_Small', 'BLM15AG121', 'Inductor_SMD:L_0402_1005Metric', {1: '3V3', 2: '3V3A'}, LCSC='C85812')
C('1u', '3V3A')
C('100n', '3V3A')
C('100n', '3V3A')                        # VREF+
# Reset: button, cap, SWD reset
C('100n', 'NRST')
part('SW', 'Switch:SW_Push', 'RESET', 'Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A', {1: 'NRST', 2: 'GND'},
     LCSC='C318884')
# BOOT0: 10k down, button to 3V3 (DFU)
R('10k', 'BOOT0', 'GND')
part('SW', 'Switch:SW_Push', 'BOOT0', 'Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A', {1: '3V3', 2: 'BOOT0'},
     LCSC='C318884')
# 8 MHz crystal, CL 8 pF -> 2 x (8 - ~3 pF stray) = 10 pF
part('Y', 'Device:Crystal_GND24', '8MHz 8pF', 'Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm',
     {1: 'HSE_IN', 2: 'GND', 3: 'HSE_OUT', 4: 'GND'}, LCSC='C648984')
C('10p', 'HSE_IN')
C('10p', 'HSE_OUT')
# SWD (Tag-Connect TC2030-NL pads)
part('J', 'Connector:Conn_ARM_SWD_TagConnect_TC2030-NL', 'SWD', 'Connector:Tag-Connect_TC2030-IDC-NL_2x03_P1.27mm_Vertical',
     {1: '3V3', 2: 'SWDIO', 3: 'NRST', 4: 'SWCLK', 5: 'GND', 6: 'SWO'})
# LEDs (active high)
R('1k', 'LED_STATUS', 'LED_G_A')
part('D', 'Device:LED', 'green', 'LED_SMD:LED_0603_1608Metric', {1: 'GND', 2: 'LED_G_A'}, LCSC='C12624')
R('1k', 'LED_WARN', 'LED_R_A')
part('D', 'Device:LED', 'red', 'LED_SMD:LED_0603_1608Metric', {1: 'GND', 2: 'LED_R_A'}, LCSC='C2286')
TP('ESC_TLM_TX')                          # UART8 TX, test pad only
FLAG('3V3A')                              # VDDA/VREF+ fed through the ferrite

# ------------------------------------------------------------------ Power
sheet('Power')
# J_PWR: solder pads for the UBEC lead
part('TP', 'Connector:TestPoint', '5V_IN pad', 'TestPoint:TestPoint_Pad_3.0x3.0mm', {1: '5V_IN'})
part('TP', 'Connector:TestPoint', 'GND pad', 'TestPoint:TestPoint_Pad_3.0x3.0mm', {1: 'GND'})
FLAG('5V_IN')
FLAG('GND')
# 13 V bidirectional TVS: idle on a 5 V supply and on a UBEC set to 12 V by mistake (14.4 V minimum
# breakdown), conducts either way, clamps at 21.5 V, inside the eFuse's +28 / -15 V input rating
part('D', 'Device:D_TVS', 'SMAJ13CA', 'Diode_SMD:D_SMA', {1: '5V_IN', 2: 'GND'}, LCSC='C34418')
C('22u', '5V_IN', fp=C0805)
C('100n', '5V_IN')
# eFuse TPS259472A (SLVSFC9C): OVCSEL open clamps the output at 5.25 / 5.74 / 6.2 V (min/typ/max), so a
# UBEC set to 12 V or a failed one cannot reach the 6 V parts (it shuts down hot and retries);
# true reverse-current blocking (USB present, UBEC lower) and -15 V reversed-input protection.
# R_ILM 1.65k -> 2.0 A limit. EN from 5V_IN by 470k / 470k: on above 2.4 V, and 470k also limits the
# pin current when the input is reversed (datasheet: 350k or more). dVdt 10 nF -> 0.2 V/ms, about
# 25 ms rise. ITIMER open: limits at once. PG and PGTH unused, left open.
part('U', 'fc_rev_a:TPS259472A', 'TPS259472A', EFUSE_FP,
     {1: 'EFUSE_EN', 5: '5V_IN', 6: '5V_MAIN', 7: 'EFUSE_DVDT', 8: 'GND', 9: 'EFUSE_ILM'}, LCSC='C3662789')
R('1.65k', 'EFUSE_ILM', 'GND')
R('470k', '5V_IN', 'EFUSE_EN', REF='R45')
R('470k', 'EFUSE_EN', 'GND', REF='R46')
C('10n', 'EFUSE_DVDT', REF='C35')
# USB-C, device only, 5.1k on CC1/CC2
part('J', 'Connector:USB_C_Receptacle_USB2.0_16P', 'USB-C', USB_FP,
     {'A1': 'GND', 'B1': 'GND', 'A12': 'GND', 'B12': 'GND', 'SH': 'GND',
      'A4': 'VBUS', 'A9': 'VBUS', 'B4': 'VBUS', 'B9': 'VBUS',
      'A5': 'CC1', 'B5': 'CC2', 'A6': 'USB_DP', 'B6': 'USB_DP', 'A7': 'USB_DM', 'B7': 'USB_DM'}, LCSC='C165948')
FLAG('VBUS')
R('5.1k', 'CC1', 'GND')
R('5.1k', 'CC2', 'GND')
part('U', 'Power_Protection:USBLC6-2SC6', 'USBLC6-2SC6', 'Package_TO_SOT_SMD:SOT-23-6',
     {1: 'USB_DM', 6: 'USB_DM', 3: 'USB_DP', 4: 'USB_DP', 5: 'VBUS', 2: 'GND'}, LCSC='C7519')
part('D', 'Device:D_Schottky', 'B5819W', 'Diode_SMD:D_SOD-123', {1: '5V_MAIN', 2: 'VBUS'}, LCSC='C8598')
R('22k', 'VBUS', 'USB_VBUS')              # PA9 VBUS sense: 5.25 V -> 3.15 V
R('33k', 'USB_VBUS', 'GND')
# 5V_MAIN
C('47u', '5V_MAIN', fp=C1206)
C('100n', '5V_MAIN')
# 3V3 buck: Vout = 0.6 V x (1 + 100k / 22.1k) = 3.31 V
part('U', 'Regulator_Switching:TLV62569DBV', 'TLV62569DBV', 'Package_TO_SOT_SMD:SOT-23-5',
     {1: '5V_MAIN', 2: 'GND', 3: 'BUCK_SW', 4: '5V_MAIN', 5: 'BUCK_FB'}, LCSC='C141836')
C('22u', '5V_MAIN', fp=C0805)            # 10 uF or more left after the 5 V bias derating
C('100n', '5V_MAIN', REF='C34')
part('L', 'Device:L', '2.2u', 'Inductor_SMD:L_1008_2520Metric', {1: 'BUCK_SW', 2: '3V3'}, LCSC='C92925')
R('100k', '3V3', 'BUCK_FB')
R('22.1k', 'BUCK_FB', 'GND')
C('22u', '3V3', fp=C0805)
FLAG('3V3')
# Supplies that leave the board, each behind its own current-limited switch (limit min..max):
# EXT1 GPS + receiver 234..303 mA, EXT2 Remote ID + sync board 5 V 723..859 mA, sync 3V3 155..207 mA
SWITCH('U12', '5V_MAIN', '5V_EXT1', '100k', 'R47', 'C36', 'C37')
SWITCH('U13', '5V_MAIN', '5V_EXT2', '33k', 'R48', 'C38', 'C39')
SWITCH('U14', '3V3', '3V3_SYNC', '150k', 'R49', 'C40', 'C41')
# 5 V brown-out sense into PC3_C
R('10k', '5V_MAIN', 'V5_SENSE')
R('10k', 'V5_SENSE', 'GND')
C('10n', 'V5_SENSE')
# Buzzer: low-side AO3400A, flyback diode, pads 5V / BUZ-
part('Q', 'Transistor_FET:AO3400A', 'AO3400A', 'Package_TO_SOT_SMD:SOT-23', {1: 'BUZ_G', 2: 'GND', 3: 'BUZ_N'},
     LCSC='C20917')
R('100', 'BUZZER', 'BUZ_G')
R('100k', 'BUZ_G', 'GND')
part('D', 'Device:D', '1N4148WS', 'Diode_SMD:D_SOD-323', {1: '5V_MAIN', 2: 'BUZ_N'}, LCSC='C2128')
part('TP', 'Connector:TestPoint', 'BUZ+ pad', TP2, {1: '5V_MAIN'})
part('TP', 'Connector:TestPoint', 'BUZ- pad', TP2, {1: 'BUZ_N'})
# Mounting holes (4.0 mm, grommets), to GND only through a not-fitted 0R
for _ in range(4):
    part('H', 'Mechanical:MountingHole_Pad', 'M3 grommet', 'fc_rev_a:MountingHole_4.0mm_Grommet', {1: 'CHASSIS'})
R('0R', 'CHASSIS', 'GND', DNP=True)

# ------------------------------------------------------------------ Sensors
sheet('Sensors')
# IMU LDO (from 5V_MAIN, never from the buck) and the two supply links
part('U', 'Regulator_Linear:TPS7A20xxxDBV', 'TPS7A2033', 'Package_TO_SOT_SMD:SOT-23-5',
     {1: '5V_MAIN', 2: 'GND', 3: '5V_MAIN', 5: 'IMU_LDO_OUT'}, LCSC='C2862740')
C('2.2u', '5V_MAIN', fp=C0603)           # 1 uF or more left after the 5 V bias derating
C('1u', 'IMU_LDO_OUT')
R('0R', 'IMU_LDO_OUT', '3V3_IMU')                     # fitted
R('0R', '3V3', '3V3_IMU', DNP=True)                   # fallback: IMU from main 3V3
FLAG('3V3_IMU')
# BMI088 on SPI1 (PS = GND selects SPI)
part('U', 'fc_rev_a:BMI088', 'BMI088', 'Package_LGA:Bosch_LGA-16_4.5x3mm_P0.5mm_LayoutBorder7x1y_ClockwisePinNumbering',
     {3: '3V3_IMU', 11: '3V3_IMU', 2: 'GND', 4: 'GND', 6: 'GND', 7: 'GND',
      8: 'IMU_SCK', 9: 'IMU_MOSI', 15: 'IMU_MISO', 10: 'IMU_MISO',
      14: 'IMU_CS_ACC', 5: 'IMU_CS_GYRO', 12: 'IMU_INT_GYRO', 16: 'IMU_INT_ACC'}, LCSC='C194919')
C('100n', '3V3_IMU')
C('100n', '3V3_IMU')
C('1u', '3V3_IMU')
R('10k', '3V3_IMU', 'IMU_CS_ACC')
R('10k', '3V3_IMU', 'IMU_CS_GYRO')
for n in ('IMU_SCK', 'IMU_MISO', 'IMU_MOSI', 'IMU_CS_ACC', 'IMU_CS_GYRO', 'IMU_INT_GYRO', 'IMU_INT_ACC', '3V3_IMU', 'GND'):
    TP(n)
# Fallback header (not fitted): 3V3, GND, SCK, MISO, MOSI, CS_ACC, CS_GYRO, INT3, INT1
part('J', 'Connector_Generic:Conn_01x09', 'IMU fallback (DNP)', 'Connector_PinHeader_2.54mm:PinHeader_1x09_P2.54mm_Vertical',
     {1: '3V3', 2: 'GND', 3: 'IMU_SCK', 4: 'IMU_MISO', 5: 'IMU_MOSI', 6: 'IMU_CS_ACC', 7: 'IMU_CS_GYRO',
      8: 'IMU_INT_GYRO', 9: 'IMU_INT_ACC'}, DNP=True)
# BMP581 on SPI4 (pins from Bosch BST-BMP581-DS004-13, table 28)
part('U', 'fc_rev_a:BMP581', 'BMP581', 'fc_rev_a:Bosch_LGA-10_2x2mm_P0.5mm',
     {1: '3V3', 2: 'BARO_SCK', 3: 'GND', 4: 'BARO_MOSI', 5: 'BARO_MISO', 6: 'BARO_CS', 7: 'BARO_INT',
      8: 'GND', 9: 'GND', 10: '3V3'}, LCSC='C5362283')
C('100n', '3V3')
C('100n', '3V3')
R('10k', '3V3', 'BARO_CS')
# microSD (HRO TF-01A), 4-bit SDMMC1, pull-ups on CMD/DAT, 22R on CK, card detect to GND
part('J', 'Connector:Micro_SD_Card_Det2', 'microSD', 'fc_rev_a:microSD_HRO_TF-01A',
     {1: 'SD_D2', 2: 'SD_D3', 3: 'SD_CMD', 4: '3V3', 5: 'SD_CK_C', 6: 'GND', 7: 'SD_D0', 8: 'SD_D1',
      9: 'GND', 10: 'SD_DETECT', 'SH': 'GND'}, LCSC='C91145')
R('22', 'SD_CK', 'SD_CK_C')
for n in ('SD_CMD', 'SD_D0', 'SD_D1', 'SD_D2', 'SD_D3', 'SD_DETECT'):
    R('10k', '3V3', n)
C('10u', '3V3', fp=C0603)
C('100n', '3V3')

# ------------------------------------------------------------------ Connectors
sheet('Connectors')
# J_ESC (JST-SH 8, V50A order). Firmware motor M0..M3 = TIM1 CH1..CH4; wired to ESC channels
# M0->1 (front-right), M1->3 (rear-right), M2->4 (rear-left), M3->2 (front-left): FC_HARDWARE 5.3.
part('J', 'Connector_Generic:Conn_01x08', 'J_ESC', 'Connector_JST:JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal',
     {1: 'GND', 2: 'VBAT_ESC', 3: 'ESC_S1', 4: 'ESC_S2', 5: 'ESC_S3', 6: 'ESC_S4', 7: 'ESC_CURR', 8: 'ESC_TLM'},
     LCSC='C160407')
for mcu_net, esc in (('DSHOT_M0', 'ESC_S1'), ('DSHOT_M1', 'ESC_S3'), ('DSHOT_M2', 'ESC_S4'), ('DSHOT_M3', 'ESC_S2')):
    R('47', mcu_net, esc)
    R('10k', '3V3', esc)                 # idle-high bus for bidirectional DShot
R('100k', 'VBAT_ESC', 'VBAT_SENSE', fp=R0805)   # 36.3 V full scale; 6S never crosses the board
R('10k', 'VBAT_SENSE', 'GND')
C('100n', 'VBAT_SENSE')
# ESC current signal: 10k limits the current into the clamp if the ESC drives it above 3V3 or below GND
R('10k', 'ESC_CURR', 'CURR_SENSE')
C('10n', 'CURR_SENSE')
part('D', 'Diode:BAT54S', 'BAT54S', 'Package_TO_SOT_SMD:SOT-23', {1: 'GND', 2: '3V3', 3: 'CURR_SENSE'}, LCSC='C47546', REF='D7')
# J_GPS (GH-6, Holybro Micro M10 order) + PPS pad
part('J', 'Connector_Generic:Conn_01x06', 'J_GPS', 'Connector_JST:JST_GH_SM06B-GHS-TB_1x06-1MP_P1.25mm_Horizontal',
     {1: '5V_EXT1', 2: 'GPS_TX', 3: 'GPS_RX', 4: 'MAG_SCL', 5: 'MAG_SDA', 6: 'GND'}, LCSC='C133065')
R('2.2k', '3V3', 'MAG_SCL')
R('2.2k', '3V3', 'MAG_SDA')
TP('GPS_PPS', fp=TP2)
ESD2('GPS_TX', 'GPS_RX', '5V_EXT1')
ESD2('MAG_SCL', 'MAG_SDA', '5V_EXT1')
ESD('GPS_PPS')
# J_RC (GH-4)
part('J', 'Connector_Generic:Conn_01x04', 'J_RC', 'Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal',
     {1: '5V_EXT1', 2: 'GND', 3: 'RC_IBUS', 4: 'RC_SENS'}, LCSC='C189895')
ESD2('RC_IBUS', 'RC_SENS', '5V_EXT1')
# J_RID (GH-4)
part('J', 'Connector_Generic:Conn_01x04', 'J_RID', 'Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal',
     {1: '5V_EXT2', 2: 'GND', 3: 'RID_TX', 4: 'RID_RX'}, LCSC='C189895')
ESD2('RID_TX', 'RID_RX', '5V_EXT2')
# J_JET (GH-6)
part('J', 'Connector_Generic:Conn_01x06', 'J_JET', 'Connector_JST:JST_GH_SM06B-GHS-TB_1x06-1MP_P1.25mm_Horizontal',
     {1: 'GND', 2: 'JET_TX', 3: 'JET_RX', 4: 'JET_CTS', 5: 'JET_RTS', 6: 'GND'}, LCSC='C133065')
# J_SYNC (GH-10)
part('J', 'Connector_Generic:Conn_01x10', 'J_SYNC', 'Connector_JST:JST_GH_SM10B-GHS-TB_1x10-1MP_P1.25mm_Horizontal',
     {1: '5V_EXT2', 2: '3V3_SYNC', 3: 'GND', 4: 'SYNC_TX', 5: 'SYNC_RX', 6: 'SYNC_SCL', 7: 'SYNC_SDA', 8: 'CAM_FSYNC',
      9: 'SYNC_GPIO1', 10: 'SYNC_GPIO2'}, LCSC='C2683602')
R('2.2k', '3V3', 'SYNC_SCL')
R('2.2k', '3V3', 'SYNC_SDA')
# J_VJET (GH-2): Jetson 12 V sense, 30.8 V full scale
part('J', 'Connector_Generic:Conn_01x02', 'J_VJET', 'Connector_JST:JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal',
     {1: 'VJET12', 2: 'GND'}, LCSC='C54582897')
R('100k', 'VJET12', 'VJET12_SENSE')
R('12k', 'VJET12_SENSE', 'GND')
C('100n', 'VJET12_SENSE')
