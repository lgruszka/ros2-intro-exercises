"""CRC wiadomości unitree_hg/LowCmd (arm_sdk H2). Bez importów ROS.

Kopia sprawdzonego portu z r1_basics/arm_sdk.py (zgodny bit w bit z crc.h z unitree_sdk2 i z
motor_crc_hg.cpp z unitree_ros2 - patrz docs/qa/r1/r1_verify.md). H2 używa tej samej wiadomości
unitree_hg/LowCmd (35 silników), więc ten sam układ bajtów i to samo CRC. Robot odrzuca ramki
bez poprawnego CRC bez żadnego komunikatu - robot po prostu stoi [POM, G1].
"""
import struct

NUM_MOTORS = 35

# ---------------------------------------------------------------------------------------------
# CRC unitree_hg LowCmd - port `crc32_core` z unitree_sdk2 (dds_wrapper/common/crc.h) i
# unitree_ros2 (example/src/src/common/motor_crc_hg.cpp). Wiadomość pakowana bajt w bajt jak
# struktura C (wyrównanie 4 B, little-endian), dokładnie jak `__PackHGLowCmd` w
# unitree_sdk2py/utils/crc.py: mode_pr, mode_machine, 2 B wypełnienia, 35 x MotorCmd
# (mode + 3 B wypełnienia, q, dq, tau, kp, kd, reserve), reserve[4], crc -> 1004 B.
# CRC liczy się z 250 słów 32-bit (bez ostatniego, czyli samego pola crc).
# ---------------------------------------------------------------------------------------------
HG_LOWCMD_FMT = '<2B2x' + 'B3x5fI' * NUM_MOTORS + '4I' + 'I'
HG_LOWCMD_SIZE = struct.calcsize(HG_LOWCMD_FMT)   # 1004
_POLY = 0x04C11DB7


def hg_lowcmd_bytes(msg):
    """Bajty LowCmd w układzie struktury C (msg: unitree_hg/msg/LowCmd albo obiekt o tych polach)."""
    data = [int(msg.mode_pr), int(msg.mode_machine)]
    for i in range(NUM_MOTORS):
        m = msg.motor_cmd[i]
        data += [int(m.mode), float(m.q), float(m.dq), float(m.tau), float(m.kp), float(m.kd),
                 int(m.reserve)]
    data += [int(r) for r in msg.reserve]
    data.append(int(msg.crc))
    return struct.pack(HG_LOWCMD_FMT, *data)


def crc32_core_bitwise(words):
    """Dosłowny port crc32_core (bit po bicie) - wolny, służy jako wzorzec w testach."""
    crc = 0xFFFFFFFF
    for data in words:
        xbit = 1 << 31
        for _ in range(32):
            if crc & 0x80000000:
                crc = ((crc << 1) & 0xFFFFFFFF) ^ _POLY
            else:
                crc = (crc << 1) & 0xFFFFFFFF
            if data & xbit:
                crc ^= _POLY
            xbit >>= 1
    return crc


def _make_table():
    table = []
    for byte in range(256):
        crc = byte << 24
        for _ in range(8):
            crc = ((crc << 1) ^ _POLY) if crc & 0x80000000 else (crc << 1)
            crc &= 0xFFFFFFFF
        table.append(crc)
    return table


_TABLE = _make_table()


def crc32_core(words):
    """To samo co crc32_core_bitwise, ale tablicowo (bajt na krok) - wystarczająco szybkie na 100 Hz.

    crc32_core z Unitree to zwykłe CRC-32 MSB-first (wielomian 0x04C11DB7, start 0xFFFFFFFF, bez
    odbicia i bez końcowego XOR), podawane słowami 32-bit od najstarszego bitu - czyli bajty każdego
    słowa od najstarszego.
    """
    crc = 0xFFFFFFFF
    table = _TABLE
    for byte in struct.pack('>%dI' % len(words), *words):
        crc = ((crc << 8) & 0xFFFFFFFF) ^ table[((crc >> 24) ^ byte) & 0xFF]
    return crc


def hg_lowcmd_crc(msg):
    """CRC dla unitree_hg/LowCmd - wpisz wynik do msg.crc przed publikacją."""
    raw = hg_lowcmd_bytes(msg)
    n_words = len(raw) // 4 - 1
    return crc32_core(struct.unpack('<%dI' % n_words, raw[:4 * n_words]))
