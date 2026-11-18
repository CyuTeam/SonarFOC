# -*- coding: utf-8 -*-
"""环扫声呐干端测试帧生成器: python sonar_frame_gen.py [帧号 模式 角度 rpm 方向]
不带参数则输出全部预设帧(带空格版+无空格版)并生成.bin文件(串口助手[发送文件]用)
字段字节序: 小端(与固件实现一致, 待干端最终确认)"""
import struct, sys, io

def frame(fno, ftype, mode=0, angle=0, rpm=0, direction=0):
    b = bytearray(32)
    b[0] = 0xA5; b[1] = 0x01; b[2] = 0x02; b[3] = ftype
    b[4:8] = struct.pack('<I', fno)          # 帧号 uint32
    if ftype == 0x00:                         # 控制帧
        b[8:10]  = struct.pack('<H', mode)    # 0停转 1位置 2速度
        b[10:12] = struct.pack('<H', angle)   # 0~4095 = 0~360deg
        b[12:14] = struct.pack('<H', rpm)     # 0~120 rpm
        b[14:16] = struct.pack('<H', direction)  # 0顺时针 1逆时针
    else:                                     # 回读帧
        b[8:10] = struct.pack('<H', 1)
    b[31] = 0x5A
    return bytes(b)

if __name__ == "__main__":
    if len(sys.argv) == 6:
        fno, mode, angle, rpm, d = map(int, sys.argv[1:])
        b = frame(fno, 0x00, mode=mode, angle=angle, rpm=rpm, direction=d)
        print(" ".join("%02X" % c for c in b))
        print(b.hex().upper())
        sys.exit(0)
    presets = [
        ("read",  frame(1, 0x01)),
        ("stop",  frame(1, 0x00, mode=0)),
        ("spd20cw",  frame(1, 0x00, mode=2, rpm=20,  dir=0)),
        ("spd15ccw", frame(2, 0x00, mode=2, rpm=15,  dir=1)),
        ("pos90",  frame(3, 0x00, mode=1, angle=1024)),
        ("pos180", frame(4, 0x00, mode=1, angle=2048)),
    ]
    for name, b in presets:
        print("%-10s %s" % (name, b.hex().upper()))
        io.open("frame_%s.bin" % name, "wb").write(b)
    print("例: python sonar_frame_gen.py 5 2 0 30 1  -> 生成帧号5/速度模式/30rpm/逆时针")
