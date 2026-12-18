"""Post-route checks on fc_rev_a.kicad_pcb (KiCad Python).

- routed track length per net for the SDMMC bus (5.2 rule 6: under 40 mm, lengths within 30 mm),
  the IMU SPI lines, DShot lines and USB pair
- vias per net, and any via or bottom-side track inside the IMU keep-out
"""
from collections import defaultdict
from pathlib import Path

import pcbnew

PCB = Path(__file__).resolve().parents[1] / 'fc_rev_a' / 'fc_rev_a.kicad_pcb'
MM = pcbnew.ToMM


def main():
    b = pcbnew.LoadBoard(str(PCB))
    length, vias = defaultdict(float), defaultdict(int)
    ko_hits = []
    for t in b.GetTracks():
        n = t.GetNetname().split('/')[-1]
        if t.GetClass() == 'PCB_VIA':
            vias[n] += 1
            x, y = MM(t.GetPosition().x) - 100, 100 - MM(t.GetPosition().y)
            if abs(x) < 2.2 and abs(y) < 2.5:
                ko_hits.append(f'via {n} at ({x:.2f}, {y:.2f})')
        else:
            length[n] += MM(t.GetLength())
            if t.GetLayer() == pcbnew.B_Cu:
                for p in (t.GetStart(), t.GetEnd()):
                    x, y = MM(p.x) - 100, 100 - MM(p.y)
                    if abs(x) < 2.2 and abs(y) < 2.5:
                        ko_hits.append(f'bottom track {n} at ({x:.2f}, {y:.2f})')
    groups = {
        'SDMMC (MCU side of the 22R for CK)': ['SD_CK', 'SD_CK_C', 'SD_CMD', 'SD_D0', 'SD_D1', 'SD_D2', 'SD_D3'],
        'IMU SPI': ['IMU_SCK', 'IMU_MOSI', 'IMU_MISO', 'IMU_CS_ACC', 'IMU_CS_GYRO', 'IMU_INT_ACC', 'IMU_INT_GYRO'],
        'DShot': ['DSHOT_M0', 'DSHOT_M1', 'DSHOT_M2', 'DSHOT_M3', 'ESC_S1', 'ESC_S2', 'ESC_S3', 'ESC_S4'],
        'USB': ['USB_DP', 'USB_DM'],
        'Clock': ['HSE_IN', 'HSE_OUT'],
    }
    for g, nets in groups.items():
        print(g)
        for n in nets:
            print(f'  {n:14s} {length[n]:6.1f} mm  {vias[n]} vias')
    sd = length['SD_CK'] + length['SD_CK_C']
    data = [length[n] for n in ('SD_CMD', 'SD_D0', 'SD_D1', 'SD_D2', 'SD_D3')]
    print(f'SD clock total {sd:.1f} mm; CMD/data {min(data):.1f}..{max(data):.1f} mm; spread incl. clock '
          f'{max(data + [sd]) - min(data + [sd]):.1f} mm (limit 30)')
    print('IMU keep-out:', ', '.join(ko_hits) if ko_hits else 'clear')
    print(f'total vias {sum(vias.values())}, track {sum(length.values()):.0f} mm')


if __name__ == '__main__':
    main()
