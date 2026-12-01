"""
demo_servo.py
Demo menggerakkan servo dari Python lewat MAV_CMD_DO_SET_SERVO.

Contoh:
    python demo_servo.py --port COM8 --channel 5 --pwm 1500          (set satu nilai)
    python demo_servo.py --port COM8 --channel 5 --sweep             (1000 -> 1500 -> 2000 -> 1500)

Syarat (sesuai 5 lapisan):
  - Lapisan 3 : Mission Planner TIDAK sedang connect di port yang sama.
  - Lapisan 4 : SERVOx_FUNCTION channel tersebut = 0 (Disabled). Skrip ini mengecek dulu.
  - Lapisan 5 : safety switch sudah ditekan (LED menyala tetap), rail servo diberi 5V dari BEC.
"""

import argparse  # membaca argumen terminal
import sys  # sys.exit untuk kode keluar
import time  # jeda dan batas waktu

from pymavlink import mavutil  # MAVLink

from pixhawk_link import PixhawkError, hubungkan  # kode koneksi yang sudah dites

M = mavutil.mavlink  # singkatan

FUNCTION_BOLEH = {0, 1, 22, 23} | set(range(51, 67))  # function yang menerima DO_SET_SERVO
NAMA_FUNCTION = {0: "Disabled", 1: "RCPassThru", 26: "GroundSteering (servo azimuth)", 70: "Throttle (ESC thruster)"}
NAMA_ACK = {v: e.name for v, e in M.enums["MAV_RESULT"].items()}  # 0 -> "MAV_RESULT_ACCEPTED", dst.


def baca_param(master, nama, timeout=3.0):
    """Baca satu parameter dari Pixhawk, mis. 'SERVO5_FUNCTION'."""
    master.mav.param_request_read_send(  # minta parameter berdasarkan nama
        master.target_system, master.target_component, nama.encode(), -1
    )
    batas = time.time() + timeout  # batas tunggu
    while time.time() < batas:
        p = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=batas - time.time())  # tunggu jawaban
        if p is not None and p.param_id == nama:  # pastikan jawaban untuk parameter yang kita minta
            return p.param_value  # nilai (float)
    raise PixhawkError(f"Parameter {nama} tidak terbaca.")


def cek_function(master, channel):
    """Lapisan 4: pastikan pin ini memang boleh digerakkan dari program."""
    f = int(baca_param(master, f"SERVO{channel}_FUNCTION"))  # baca SERVOx_FUNCTION
    nama = NAMA_FUNCTION.get(f, "lihat dokumentasi output functions")  # nama yang mudah dibaca
    print(f"SERVO{channel}_FUNCTION = {f} ({nama})")
    if f not in FUNCTION_BOLEH:  # dipegang autopilot (mis. 26 azimuth / 70 thruster)
        raise PixhawkError(
            f"Channel {channel} dipegang autopilot (function {f}). Pakai pin dengan function 0, "
            f"atau ubah SERVO{channel}_FUNCTION = 0 lebih dulu."
        )


def set_servo(master, channel, pwm, timeout=3.0):
    """Lapisan 4: kirim DO_SET_SERVO dan tunggu COMMAND_ACK."""
    master.mav.command_long_send(
        master.target_system,  # ke Pixhawk
        master.target_component,  # ke autopilot
        M.MAV_CMD_DO_SET_SERVO,  # perintah 183
        0,  # confirmation
        channel,  # param1: nomor channel (MAIN OUT 1-8 = 1-8, AUX OUT 1-6 = 9-14)
        pwm,  # param2: lebar pulsa (mikrodetik)
        0, 0, 0, 0, 0,  # param3-7 tidak dipakai
    )
    batas = time.time() + timeout
    while time.time() < batas:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=batas - time.time())
        if ack is not None and ack.command == M.MAV_CMD_DO_SET_SERVO:  # ACK untuk perintah kita
            if ack.result != M.MAV_RESULT_ACCEPTED:  # ditolak
                raise PixhawkError(f"DO_SET_SERVO ditolak: {NAMA_ACK.get(ack.result, ack.result)}")
            return  # diterima
    raise PixhawkError("Tidak ada COMMAND_ACK untuk DO_SET_SERVO.")


def baca_output(master, channel, pwm_diharapkan, timeout=3.0):
    """Lapisan 5: baca PWM yang benar-benar dikeluarkan Pixhawk di channel ini.

    Pesan SERVO_OUTPUT_RAW lama (yang tertahan di buffer, atau dikirim sebelum
    perintah kita diproses) bisa masih berisi nilai sebelumnya. Jadi kita terus
    membaca sampai nilainya sama dengan yang diminta, atau waktu habis.
    """
    terakhir = None  # nilai terakhir yang terbaca
    batas = time.time() + timeout
    while time.time() < batas:
        master.mav.command_long_send(  # minta 1x pesan SERVO_OUTPUT_RAW
            master.target_system, master.target_component,
            M.MAV_CMD_REQUEST_MESSAGE, 0, M.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 0, 0, 0, 0, 0, 0,
        )
        msg = master.recv_match(type="SERVO_OUTPUT_RAW", blocking=True, timeout=min(0.5, batas - time.time()))
        if msg is not None and msg.port == 0:  # port 0 = channel 1-16
            terakhir = getattr(msg, f"servo{channel}_raw")  # mis. servo5_raw
            if terakhir == pwm_diharapkan:  # output sudah berubah
                return terakhir
    if terakhir is None:
        raise PixhawkError("SERVO_OUTPUT_RAW tidak diterima.")
    return terakhir  # tidak pernah sama -> dilaporkan BEDA oleh pemanggil


def gerak(master, channel, pwm):
    """Set satu nilai lalu tampilkan hasilnya."""
    set_servo(master, channel, pwm)  # lapisan 4
    time.sleep(0.2)  # beri waktu output berubah
    aktual = baca_output(master, channel, pwm)  # lapisan 5
    tanda = "OK" if aktual == pwm else "BEDA"
    print(f"  channel {channel}: minta {pwm} us -> COMMAND_ACK ACCEPTED -> output {aktual} us [{tanda}]")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Demo menggerakkan servo Pixhawk via DO_SET_SERVO")
    parser.add_argument("--port", required=True, help="mis. COM8 atau /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--channel", type=int, required=True, help="MAIN OUT 1-8 = 1-8, AUX OUT 1-6 = 9-14")
    grup = parser.add_mutually_exclusive_group(required=True)
    grup.add_argument("--pwm", type=int, help="satu nilai PWM, 1000-2000 us")
    grup.add_argument("--sweep", action="store_true", help="gerak 1000 -> 1500 -> 2000 -> 1500")
    args = parser.parse_args(argv)

    if not 1 <= args.channel <= 14:  # Pixhawk 2.4.8: 8 MAIN + 6 AUX
        print("GAGAL: channel harus 1-14")
        return 1
    if args.pwm is not None and not 1000 <= args.pwm <= 2000:  # batas aman untuk servo umum
        print("GAGAL: pwm harus 1000-2000 us")
        return 1

    try:
        master = hubungkan(args.port, args.baud)  # lapisan 1-3
        print(f"Terhubung: system={master.target_system}")
        cek_function(master, args.channel)  # lapisan 4 (cek sebelum kirim)
        langkah = [1000, 1500, 2000, 1500] if args.sweep else [args.pwm]
        for pwm in langkah:
            gerak(master, args.channel, pwm)
            if args.sweep:
                time.sleep(1.0)  # jeda agar gerakan terlihat
        print("Selesai. Jika output OK tapi servo diam: cek safety switch, daya BEC 5V, dan pin yang dicolok.")
        master.close()
        return 0
    except PixhawkError as e:
        print(f"GAGAL: {e}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
