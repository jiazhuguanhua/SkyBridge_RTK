# 先运行下面命令启动虚拟串口
# socat -d -d pty,raw,echo=0 pty,raw,echo=0
# python3 fake_comport_socat.py --port /dev/pts/14 --baud 115200 --hz 1
from __future__ import annotations

import argparse
import math
import time
from datetime import datetime, timezone

import serial


def nmea_checksum(payload: str) -> str:
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    return f"{cs:02X}"


def pack_nmea(payload: str) -> str:
    return f"${payload}*{nmea_checksum(payload)}\r\n"


def to_nmea_lat(lat_deg: float) -> tuple[str, str]:
    hemi = "N" if lat_deg >= 0 else "S"
    value = abs(lat_deg)
    deg = int(value)
    minutes = (value - deg) * 60.0
    return f"{deg:02d}{minutes:011.8f}", hemi


def to_nmea_lon(lon_deg: float) -> tuple[str, str]:
    hemi = "E" if lon_deg >= 0 else "W"
    value = abs(lon_deg)
    deg = int(value)
    minutes = (value - deg) * 60.0
    return f"{deg:03d}{minutes:011.8f}", hemi


def build_gga(now_utc: datetime, lat: float, lon: float, alt_m: float, sat_count: int, hdop: float) -> str:
    t = now_utc.strftime("%H%M%S") + f".{int(now_utc.microsecond / 10000):02d}"
    lat_s, lat_h = to_nmea_lat(lat)
    lon_s, lon_h = to_nmea_lon(lon)
    payload = (
        f"GNGGA,{t},{lat_s},{lat_h},{lon_s},{lon_h},1,"
        f"{sat_count:02d},{hdop:.1f},{alt_m:.3f},M,4.7525,M,,"
    )
    return pack_nmea(payload)


def build_rmc(now_utc: datetime, lat: float, lon: float, speed_knots: float, course_deg: float) -> str:
    t = now_utc.strftime("%H%M%S") + f".{int(now_utc.microsecond / 10000):02d}"
    d = now_utc.strftime("%d%m%y")
    lat_s, lat_h = to_nmea_lat(lat)
    lon_s, lon_h = to_nmea_lon(lon)
    payload = (
        f"GNRMC,{t},A,{lat_s},{lat_h},{lon_s},{lon_h},"
        f"{speed_knots:.2f},{course_deg:.2f},{d},,,A"
    )
    return pack_nmea(payload)


def build_gsa(sat_prns: list[int], hdop: float) -> str:
    used = sat_prns[:12]
    fields = [f"{prn:02d}" for prn in used] + [""] * (12 - len(used))
    vdop = max(0.7, hdop * 1.25)
    pdop = math.sqrt(hdop * hdop + vdop * vdop)
    payload = f"GNGSA,A,3,{','.join(fields)},{pdop:.1f},{hdop:.1f},{vdop:.1f}"
    return pack_nmea(payload)


def build_gsv(sats: list[dict]) -> list[str]:
    total = len(sats)
    total_msgs = math.ceil(total / 4)
    messages = []

    for msg_idx in range(total_msgs):
        chunk = sats[msg_idx * 4:(msg_idx + 1) * 4]
        parts = [f"GNGSV,{total_msgs},{msg_idx + 1},{total:02d}"]
        for sat in chunk:
            parts.append(f"{sat['prn']:02d}")
            parts.append(f"{sat['elev']:02d}")
            parts.append(f"{sat['az']:03d}")
            parts.append(f"{sat['snr']:02d}")
        messages.append(pack_nmea(",".join(parts)))

    return messages


def simulate_sats(tick: int, total_sats: int = 12) -> list[dict]:
    sats = []
    for i in range(total_sats):
        prn = 1 + i
        elev = int(15 + 65 * abs(math.sin((tick + i * 0.9) * 0.11)))
        az = int((tick * 9 + i * 31) % 360)
        snr = int(28 + 20 * abs(math.cos((tick + i * 0.7) * 0.13)))
        sats.append({"prn": prn, "elev": elev, "az": az, "snr": snr})
    return sats


def move_position(lat: float, lon: float, speed_mps: float, course_deg: float, dt_s: float) -> tuple[float, float]:
    dist = speed_mps * dt_s
    theta = math.radians(course_deg)
    d_north = dist * math.cos(theta)
    d_east = dist * math.sin(theta)
    d_lat = d_north / 111320.0
    lon_scale = max(math.cos(math.radians(lat)), 1e-6)
    d_lon = d_east / (111320.0 * lon_scale)
    return lat + d_lat, lon + d_lon


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate realistic GNSS NMEA stream to virtual serial port")
    parser.add_argument("--port", default="/dev/pts/14", help="Serial port (socat first endpoint)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate")
    parser.add_argument("--hz", type=float, default=1.0, help="Output frequency")
    args = parser.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0)

    lat = 31.37539295
    lon = 119.47743156
    alt_m = 13.383
    speed_mps = 4.0
    course_deg = 82.0
    tick = 0

    dt_s = 1.0 / max(args.hz, 0.1)
    print(f"Sending NMEA to {args.port} @ {args.baud}, {args.hz:.2f} Hz")

    try:
        while True:
            now_utc = datetime.now(timezone.utc)

            # 让轨迹和速度有轻微变化，更像真实车载/船载 GNSS。
            course_deg = (course_deg + 0.7 * math.sin(tick * 0.08)) % 360.0
            speed_mps = max(0.5, 4.0 + 0.8 * math.sin(tick * 0.05))
            lat, lon = move_position(lat, lon, speed_mps, course_deg, dt_s)
            alt_m += 0.02 * math.sin(tick * 0.03)

            sats = simulate_sats(tick, total_sats=12)
            sat_count = len(sats)
            hdop = max(0.7, 1.2 - 0.3 * math.cos(tick * 0.07))
            speed_knots = speed_mps * 1.94384449

            frames = [
                build_gga(now_utc, lat, lon, alt_m, sat_count, hdop),
                build_rmc(now_utc, lat, lon, speed_knots, course_deg),
                build_gsa([s["prn"] for s in sats], hdop),
                *build_gsv(sats),
            ]

            for frame in frames:
                ser.write(frame.encode("ascii"))
                print(frame.strip())

            tick += 1
            time.sleep(dt_s)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()