"""
Pengaturan bersama untuk test hardware.

Port Pixhawk dicari otomatis (USB bertuliskan "ArduPilot"/"PX4"/"Pixhawk").
Bisa juga ditentukan manual:
    python -m pytest -v --port COM8
    python -m pytest -v --port COM8 --baud 57600
"""

import pytest
from serial.tools import list_ports  # daftar port serial di komputer

KATA_KUNCI = ("ardupilot", "px4", "pixhawk")  # teks yang biasa muncul di nama port Pixhawk
# Sengaja TIDAK memakai "fmu": bootloader Pixhawk 2.4.8 muncul sebagai "Legacy FMU" (26AC:0011)
# dan tidak mengirim HEARTBEAT. Kalau port itu terpilih, test menggantung DAN port terkunci
# sehingga Mission Planner tidak bisa mem-flash firmware.
BOOTLOADER = ("bootloader", "legacy fmu", " bl ")  # nama port mode bootloader, jangan dipilih


def pytest_addoption(parser):
    parser.addoption("--port", default=None, help="port Pixhawk, mis. COM8 atau /dev/ttyACM0")
    parser.addoption("--baud", type=int, default=115200, help="baud rate (USB: bebas)")


def cari_port_pixhawk():
    """Kembalikan nama port pertama yang terlihat seperti Pixhawk, atau None."""
    for p in list_ports.comports():
        teks = f"{p.description} {p.manufacturer or ''} {p.product or ''}".lower()
        if any(b in teks for b in BOOTLOADER):  # Pixhawk sedang di bootloader -> lewati
            continue
        if any(k in teks for k in KATA_KUNCI):
            return p.device
    return None


@pytest.fixture(scope="session")
def port(request):
    nama = request.config.getoption("--port") or cari_port_pixhawk()
    if nama is None:
        pytest.fail(
            "Pixhawk (firmware ArduPilot) tidak ditemukan. Colokkan USB atau beri --port COMx. "
            "Jika yang muncul hanya 'Legacy FMU'/bootloader, firmware belum ter-flash."
        )
    return nama


@pytest.fixture(scope="session")
def baud(request):
    return request.config.getoption("--baud")
