#!/usr/bin/env python3
"""
Robotaksi Kontrol Merkezi (yeni, kontrol_paneli paketi).

  ros2 run kontrol_paneli kontrol_paneli            # normal
  ros2 run kontrol_paneli kontrol_paneli --kuru     # geliştirici: Teensy'ye yazma (kuru:=true)
  ros2 run kontrol_paneli kontrol_paneli --kayittan # geliştirici: LiDAR/ZED sürücüsü açılmaz,
                                                    # veri 'ros2 bag play' ile verilir (surucu:=false)

Kod panel/ paketinde; mimari docs/kontrol_paneli_mimari.md'de.
"""

import os
import sys

# panel paketi bu dosyanın yanında (kurulumda lib/kontrol_paneli/, kaynakta scripts/)
for _yol in (os.path.dirname(os.path.abspath(__file__)), os.path.dirname(os.path.realpath(__file__))):
    if _yol not in sys.path:
        sys.path.insert(0, _yol)

from panel.cekirdek.uygulama import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
