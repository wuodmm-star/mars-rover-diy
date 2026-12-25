# DIY six-wheel Mars rover

[中文](README.md) | **English**

![Hub-motor rover](图片/小米轮车.jpg)

A rocker-bogie rover inspired by the [NASA JPL Open Source Rover](https://github.com/nasa-jpl/open-source-rover), redesigned around parts that are easy to buy in China: slotted aluminium extrusion, hub motors and 3D-printed parts. No welding and no lathe work; everything is held together with screws.

> **Not built yet.** Dimensions, clearances and strength have only been checked on a computer. Most prices are estimates, and some parts can't be finalised until samples have been measured. Please check everything yourself before building. The rover has no mechanical brake and will roll on a slope when the power is off, so read the open problems in each `说明.md` (notes) first.

The notes, shopping lists, 3D pages and code comments are in Chinese. This page explains where to find things.

## The three rovers

| | Hub-motor rover (current) | Large rover | Small rover |
|---|---|---|---|
| Size | 110 cm long, 64 cm wide, 66 cm high | 160 cm long, 117 cm wide, 77 cm to the top of the body | 73 cm long, 56 cm wide |
| Weight (estimated) | 55 kg | 185 kg | 16 kg |
| Drive | 10-inch scooter hub motors, sold in China as "Xiaomi type" | Large hub motors | Geared motors |
| Folder | [`小米轮车/`](小米轮车) | [`大车/`](大车) | [`整车/`](整车) (whole rover), [`车轮角/`](车轮角) (wheel corner), [`驱动板/`](驱动板) (motor driver board), [`模拟/`](模拟) (simulation) |

## Hub-motor rover: where to start

- **3D viewer**: download the repo and open `小米轮车/3D查看/小米轮车拆开看.html` in a browser. You can look around the rover, watch it drive over bumps and turn, take it apart step by step, and click a part to read about it. Needs an internet connection.
- **Dimensions, assembly and open problems**: [`小米轮车/说明.md`](小米轮车/说明.md)
- **Shopping and cutting list**: [`小米轮车/小米轮车采购清单.xlsx`](小米轮车/小米轮车采购清单.xlsx). About 4,040 yuan with everything bought new, not counting the cameras and the mapping computer.
- **Steering and strength simulation**: [`小米轮车/转向力模拟/`](小米轮车/转向力模拟), using [Project Chrono](https://projectchrono.org/)
- **Not available yet**: print files, cutting drawings for the aluminium plates, and the wiring diagram. They have to wait until a real motor and servo have been measured.

All suspension beams are 4040 slotted extrusion with no cross-drilled holes. Only six beam ends need an M8 thread.

## Large rover: where to start

- **3D viewer**: `大车/3D查看/大车拆开看.html` takes it apart; `大车运行.html` in the same folder shows it driving over different ground
- **Assembly**: [`大车/说明.md`](大车/说明.md)
- **Shopping list**: [`大车/大车采购清单.xlsx`](大车/大车采购清单.xlsx)
- **Drawings to send to a shop**: [`大车/钢板切割/`](大车/钢板切割) (laser-cutting DXF files, extrusion drilling drawings, panel cutting drawings)
- **Strength simulation**: [`大车/真实模拟/`](大车/真实模拟)

Print files for the small rover are in `整车/打印_直接切片/`. Its motor driver board (KiCad files and firmware, never manufactured) is in `驱动板/`.

## Changing the dimensions

The models are made with [sculta](https://github.com/wrong-nebula/sculta). Install Node, then run `npm install sculta-3d` in the root of this repo.

- **Hub-motor rover**: dimensions are in `小米轮车/整车.py`. Multiply the numbers there by 1.5 to get real millimetres. Python needs numpy, scipy and shapely. After a change, run `出拆解.py` to rebuild the model and the 3D page, then the checks: `整车碰撞检查.py` (collisions), `穿模检查.py` (parts passing through each other during disassembly) and `重量.py` (weight).
- **Large rover**: dimensions are in `大车/大车.py` and `大车/零件.py`. After a change, run `出拆解.py`, `钢板图.py`, `型材图.py` and `出网页.py` in that order, then the scripts whose names end in `检查.py` (checks).

## Earlier versions

Every version of the small and large rovers is in the commit history.

## Licence

[Apache 2.0](LICENSE). You may use, change and sell this work as long as you keep the licence text and state what you changed. There is no warranty, and the author is not liable for any damage.
