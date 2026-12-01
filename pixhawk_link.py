"""
pixhawk_link.py
Koneksi Python -> pymavlink -> Pixhawk (ArduPilot).

Contoh pemakaian dari terminal:
    python pixhawk_link.py --port COM3 --baud 115200
    python pixhawk_link.py --port /dev/ttyACM0
    python pixhawk_link.py --port udpin:0.0.0.0:14550      (SITL / simulasi)

MAVLink tidak punya "login". Pixhawk dikenali dari pesan HEARTBEAT
yang dikirimnya kira-kira 1x per detik. Kalau HEARTBEAT diterima,
berarti lapisan 1-3 (skrip, pymavlink, link fisik) sudah benar.
"""

import argparse  # untuk membaca argumen dari terminal (--port, --baud)
import re  # untuk mengenali nama port serial seperti COM8
import sys  # untuk keluar program dengan kode error (sys.exit)
import time  # untuk menghitung batas waktu (timeout)

from pymavlink import mavutil  # library resmi untuk berbicara MAVLink


class PixhawkError(Exception):
    """Error khusus agar mudah dibedakan dari error Python biasa."""


def adalah_port_serial(port):
    """True bila `port` adalah port serial (COMx di Windows, /dev/... di Linux)."""
    return re.fullmatch(r"COM\d+", port, re.IGNORECASE) is not None or port.startswith("/dev/")


def hubungkan(port, baud=115200, timeout=10.0):
    """Buka koneksi ke Pixhawk dan tunggu HEARTBEAT dari autopilot.

    Mengembalikan objek koneksi yang target_system dan target_component-nya
    sudah diisi dari HEARTBEAT Pixhawk.
    """
    try:
        if adalah_port_serial(port):  # COM3, /dev/ttyACM0, dll.
            # Sengaja langsung pakai mavserial: di Python 3.13 Windows, os.path.isfile("COM8")
            # bernilai True sehingga mavlink_connection() salah mengira COM8 adalah FILE LOG
            # (hanya bisa dibaca, tidak bisa mengirim perintah, baud diabaikan).
            master = mavutil.mavserial(port, baud=baud)  # buka port serial
        else:
            master = mavutil.mavlink_connection(port, baud=baud)  # UDP/TCP, mis. udpin:0.0.0.0:14550
    except OSError as e:  # port tidak ada, atau sedang dipakai program lain
        raise PixhawkError(
            f"Gagal membuka port {port}: {e}. "
            "Cek nama port di Device Manager dan tutup Mission Planner bila sedang terhubung."
        ) from e
    batas_waktu = time.time() + timeout  # kapan kita menyerah menunggu

    while time.time() < batas_waktu:  # ulangi sampai waktu habis
        sisa = batas_waktu - time.time()  # sisa waktu tunggu
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=sisa)  # tunggu 1 HEARTBEAT
        if msg is None:  # tidak ada pesan sama sekali dalam sisa waktu
            break  # keluar loop -> dianggap gagal
        if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:  # HEARTBEAT dari GCS (mis. Mission Planner)
            continue  # abaikan, kita hanya mau HEARTBEAT dari autopilot
        master.target_system = msg.get_srcSystem()  # simpan ID sistem Pixhawk (biasanya 1)
        master.target_component = msg.get_srcComponent()  # simpan ID komponen autopilot (biasanya 1)
        return master  # koneksi siap dipakai

    master.close()  # tutup port agar tidak "terkunci"
    raise PixhawkError(  # beri petunjuk lapisan mana yang perlu dicek
        f"Tidak ada HEARTBEAT dari {port} dalam {timeout} detik. "
        "Cek: nama port, baud rate, kabel, dan apakah port sedang dipakai program lain "
        "(misalnya Mission Planner)."
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description="Tes koneksi ke Pixhawk via pymavlink")  # pembaca argumen
    parser.add_argument("--port", required=True, help="COM3, /dev/ttyACM0, atau udpin:0.0.0.0:14550")
    parser.add_argument("--baud", type=int, default=115200, help="USB: bebas; TELEM: harus = SERIALx_BAUD")
    parser.add_argument("--timeout", type=float, default=10.0, help="lama menunggu HEARTBEAT (detik)")
    args = parser.parse_args(argv)  # baca argumen

    print(f"Menghubungkan ke {args.port} @ {args.baud} ...")
    try:
        master = hubungkan(args.port, args.baud, args.timeout)  # coba sambung
    except PixhawkError as e:  # gagal: tidak ada HEARTBEAT
        print(f"GAGAL: {e}")
        return 1  # kode gagal

    print(f"TERHUBUNG: system={master.target_system} component={master.target_component}")
    master.close()  # tutup koneksi
    return 0  # kode sukses


if __name__ == "__main__":  # hanya jalan bila file ini dieksekusi langsung
    sys.exit(main())
