"""
Test koneksi ke Pixhawk ASLI (bukan simulasi).

Syarat sebelum menjalankan:
  1. Pixhawk tercolok lewat USB (atau TELEM + adaptor USB-serial).
  2. Mission Planner / QGroundControl TIDAK sedang terhubung ke port yang sama.

Jalankan:
    python -m pytest -v               (port dicari otomatis)
    python -m pytest -v --port COM8   (port ditentukan manual)
"""

import time

import pytest
from pymavlink import mavutil

import pixhawk_link

M = mavutil.mavlink  # singkatan


@pytest.fixture
def master(port, baud):
    """Koneksi baru ke Pixhawk untuk tiap test, ditutup otomatis setelahnya."""
    m = pixhawk_link.hubungkan(port, baud, timeout=10)
    yield m
    m.close()


def test_heartbeat_diterima_dan_target_terisi(master):
    assert master.target_system > 0  # ID sistem Pixhawk (default SYSID_THISMAV = 1)
    assert master.target_component > 0  # ID komponen autopilot (biasanya 1)


def test_dibuka_sebagai_port_serial(master, port):
    """Pastikan COMx tidak salah dibuka sebagai file log (bug Python 3.13 Windows)."""
    if pixhawk_link.adalah_port_serial(port):
        assert isinstance(master, mavutil.mavserial), f"terbuka sebagai {type(master).__name__}"


def test_bisa_mengirim_dan_dapat_balasan(master):
    """Kirim permintaan AUTOPILOT_VERSION; balasan membuktikan jalur KIRIM juga bekerja."""
    master.mav.command_long_send(
        master.target_system, master.target_component,
        M.MAV_CMD_REQUEST_MESSAGE, 0, M.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0,
    )
    v = master.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=5)
    assert v is not None, "Pixhawk tidak membalas -> perintah dari program tidak sampai"
    fw = v.flight_sw_version
    print(f"\nVersi firmware: {fw >> 24 & 0xFF}.{fw >> 16 & 0xFF}.{fw >> 8 & 0xFF}")


def test_firmware_ardupilot(master):
    hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=3)  # ambil satu HEARTBEAT lagi
    assert hb is not None, "HEARTBEAT berhenti setelah terhubung"
    assert hb.autopilot == M.MAV_AUTOPILOT_ARDUPILOTMEGA, f"firmware bukan ArduPilot (autopilot={hb.autopilot})"
    print(f"\nTipe kendaraan: {mavutil.mavlink.enums['MAV_TYPE'][hb.type].name}")


def test_heartbeat_stabil(master):
    """Dalam 5 detik harus datang minimal 3 HEARTBEAT dari Pixhawk (normalnya ~5)."""
    jumlah = 0
    batas = time.time() + 5
    while time.time() < batas:
        hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=batas - time.time())
        if hb is not None and hb.get_srcSystem() == master.target_system:
            jumlah += 1
    assert jumlah >= 3, f"hanya {jumlah} HEARTBEAT dalam 5 detik -> link tidak stabil"


def test_koneksi_ulang(port, baud):
    """Buka-tutup dua kali: memastikan port benar-benar dilepas setelah close()."""
    for _ in range(2):
        m = pixhawk_link.hubungkan(port, baud, timeout=10)
        assert m.target_system > 0
        m.close()


def test_port_salah_memberi_error_jelas():
    with pytest.raises(pixhawk_link.PixhawkError, match="Gagal membuka port"):
        pixhawk_link.hubungkan("COM99", timeout=2)


def test_main_terhubung(port, baud, capsys):
    assert pixhawk_link.main(["--port", port, "--baud", str(baud)]) == 0
    assert "TERHUBUNG" in capsys.readouterr().out
