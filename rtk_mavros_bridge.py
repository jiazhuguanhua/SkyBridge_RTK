#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import base64
import datetime
import math
import socket
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import rospy
import serial
from mavros_msgs.msg import Mavlink
from pymavlink.dialects.v20 import common as mavlink2


GPS_INPUT_IGNORE_FLAG_ALT = 1
GPS_INPUT_IGNORE_FLAG_HDOP = 2
GPS_INPUT_IGNORE_FLAG_VDOP = 4
GPS_INPUT_IGNORE_FLAG_VEL_HORIZ = 8
GPS_INPUT_IGNORE_FLAG_VEL_VERT = 16
GPS_INPUT_IGNORE_FLAG_SPEED_ACCURACY = 32
GPS_INPUT_IGNORE_FLAG_HORIZONTAL_ACCURACY = 64
GPS_INPUT_IGNORE_FLAG_VERTICAL_ACCURACY = 128
GPS_DOP_UNKNOWN = float(65535.0)

GPS_EPOCH = datetime.datetime(1980, 1, 6, tzinfo=datetime.timezone.utc)


@dataclass
class GpsState:
    last_update_monotonic: float = 0.0
    last_gga_sentence: str = ""

    datetime_utc: Optional[datetime.datetime] = None

    fix_type: int = 1
    lat_deg: Optional[float] = None
    lon_deg: Optional[float] = None
    alt_msl_m: Optional[float] = None

    hdop: Optional[float] = None
    vdop: Optional[float] = None

    vn_mps: Optional[float] = None
    ve_mps: Optional[float] = None
    vd_mps: Optional[float] = None

    speed_accuracy_mps: Optional[float] = None
    horiz_accuracy_m: Optional[float] = None
    vert_accuracy_m: Optional[float] = None

    satellites_visible: int = 0


class RtkMavrosBridge:
    def __init__(self) -> None:
        rospy.init_node("rtk_mavros_bridge", anonymous=False)

        self.serial_port = rospy.get_param("~serial_port", "/dev/ttyACM0")
        self.serial_baud = int(rospy.get_param("~serial_baud", 115200))
        self.serial_timeout = float(rospy.get_param("~serial_timeout", 0.2))
        self.serial_reconnect_sec = float(rospy.get_param("~serial_reconnect_sec", 1.0))

        # 0.0 = event driven (publish once for each valid NMEA update)
        self.publish_rate_hz = float(rospy.get_param("~publish_rate_hz", 0.0))
        self.stale_timeout_sec = float(rospy.get_param("~stale_timeout_sec", 2.0))

        self.gps_id = int(rospy.get_param("~gps_id", 0))
        self.yaw_cdeg = int(rospy.get_param("~yaw_cdeg", 0))

        self.gps_utc_leap_seconds = int(rospy.get_param("~gps_utc_leap_seconds", 18))

        self.mavlink_sysid = int(rospy.get_param("~mavlink_sysid", 245))
        self.mavlink_compid = int(rospy.get_param("~mavlink_compid", 190))

        self.enable_ntrip = self._param_bool("~enable_ntrip", False)
        self.ntrip_host = rospy.get_param("~ntrip_host", "")
        self.ntrip_port = int(rospy.get_param("~ntrip_port", 2101))
        self.ntrip_mountpoint = rospy.get_param("~ntrip_mountpoint", "")
        self.ntrip_user = rospy.get_param("~ntrip_user", "")
        self.ntrip_password = rospy.get_param("~ntrip_password", "")
        self.ntrip_reconnect_sec = float(rospy.get_param("~ntrip_reconnect_sec", 3.0))
        self.ntrip_socket_timeout_sec = float(rospy.get_param("~ntrip_socket_timeout_sec", 15.0))
        self.ntrip_send_gga = self._param_bool("~ntrip_send_gga", True)
        self.ntrip_gga_period_sec = float(rospy.get_param("~ntrip_gga_period_sec", 5.0))

        self.pub = rospy.Publisher("/mavros/mavlink/to", Mavlink, queue_size=50)

        self._mav = mavlink2.MAVLink(None)
        self._mav.srcSystem = self.mavlink_sysid
        self._mav.srcComponent = self.mavlink_compid

        self._state = GpsState()
        self._state_lock = threading.Lock()

        self._serial = None
        self._serial_lock = threading.Lock()

        self._rx_nmea_count = 0
        self._tx_gps_input_count = 0
        self._tx_rtcm_bytes = 0

        self._threads = []

        if self.publish_rate_hz > 0.0:
            self._timer = rospy.Timer(
                rospy.Duration(1.0 / self.publish_rate_hz),
                self._on_publish_timer,
                reset=True,
            )
        else:
            self._timer = None

    def run(self) -> None:
        rospy.loginfo("rtk_mavros_bridge started: serial=%s baud=%d publish_rate_hz=%.3f ntrip=%s",
                      self.serial_port, self.serial_baud, self.publish_rate_hz, self.enable_ntrip)

        t_serial = threading.Thread(target=self._serial_read_loop, name="serial_read_loop", daemon=True)
        t_serial.start()
        self._threads.append(t_serial)

        if self.enable_ntrip:
            t_ntrip = threading.Thread(target=self._ntrip_loop, name="ntrip_loop", daemon=True)
            t_ntrip.start()
            self._threads.append(t_ntrip)

        monitor_timer = rospy.Timer(rospy.Duration(2.0), self._monitor_cb, reset=True)

        rospy.spin()

        monitor_timer.shutdown()
        if self._timer is not None:
            self._timer.shutdown()

        self._close_serial()
        rospy.loginfo("rtk_mavros_bridge stopped")

    # --------------------- Serial / NMEA ---------------------

    def _open_serial(self) -> bool:
        try:
            ser = serial.Serial(
                port=self.serial_port,
                baudrate=self.serial_baud,
                timeout=self.serial_timeout,
            )
            with self._serial_lock:
                self._serial = ser
            rospy.loginfo("RTK serial connected: %s @ %d", self.serial_port, self.serial_baud)
            return True
        except Exception as e:
            rospy.logwarn_throttle(2.0, "Serial connect failed %s: %s", self.serial_port, str(e))
            return False

    def _close_serial(self) -> None:
        with self._serial_lock:
            ser = self._serial
            self._serial = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _serial_read_loop(self) -> None:
        while not rospy.is_shutdown():
            if self._serial is None and not self._open_serial():
                time.sleep(self.serial_reconnect_sec)
                continue

            try:
                with self._serial_lock:
                    ser = self._serial
                if ser is None:
                    time.sleep(0.05)
                    continue

                raw = ser.readline()
                if not raw:
                    continue

                try:
                    line = raw.decode("ascii", errors="ignore").strip()
                except Exception:
                    continue

                if not line.startswith("$"):
                    continue

                self._rx_nmea_count += 1
                updated = self._parse_nmea_sentence(line)

                if updated and self.publish_rate_hz <= 0.0:
                    self._publish_once(from_timer=False)

            except (serial.SerialException, OSError) as e:
                rospy.logwarn("Serial exception, reconnecting: %s", str(e))
                self._close_serial()
                time.sleep(self.serial_reconnect_sec)
            except Exception as e:
                rospy.logwarn_throttle(1.0, "Serial thread exception: %s", str(e))

    def _parse_nmea_sentence(self, line: str) -> bool:
        if not self._verify_nmea_checksum(line):
            return False

        core = line[1:line.find("*")] if "*" in line else line[1:]
        fields = core.split(",")
        if not fields:
            return False

        sentence = fields[0]
        if len(sentence) < 5:
            return False

        sentence_type = sentence[-3:]

        changed = False
        nav_update = False

        with self._state_lock:
            now_mono = time.monotonic()

            if sentence_type == "GGA":
                changed = self._parse_gga(fields) or changed
                nav_update = True
                self._state.last_gga_sentence = line
            elif sentence_type == "RMC":
                changed = self._parse_rmc(fields) or changed
                nav_update = True
            elif sentence_type == "GSA":
                changed = self._parse_gsa(fields) or changed
                nav_update = True
            elif sentence_type == "GSV":
                changed = self._parse_gsv(fields) or changed

            if changed:
                self._state.last_update_monotonic = now_mono

        # Event-driven publish should only be triggered by navigation updates.
        return changed and nav_update

    def _parse_gga(self, f: list) -> bool:
        # $GNGGA,hhmmss.ss,lat,N,lon,E,quality,sats,hdop,alt,M,...
        if len(f) < 10:
            return False

        utc_time = f[1]
        lat = self._parse_latlon(f[2], f[3], is_lat=True)
        lon = self._parse_latlon(f[4], f[5], is_lat=False)

        quality = self._safe_int(f[6], 0)
        sats = self._safe_int(f[7], 0)
        hdop = self._safe_float(f[8])
        alt = self._safe_float(f[9])

        # Directly map current GGA quality to MAVLink GPS_INPUT fix_type.
        self._state.fix_type = self._map_fix_type_from_gga_quality(quality)
        self._state.satellites_visible = max(0, sats)

        if hdop is not None:
            self._state.hdop = hdop
        if alt is not None:
            self._state.alt_msl_m = alt

        if lat is not None:
            self._state.lat_deg = lat
        if lon is not None:
            self._state.lon_deg = lon

        dt_utc = self._merge_utc_time_with_date(utc_time, self._state.datetime_utc)
        if dt_utc is not None:
            self._state.datetime_utc = dt_utc

        return True

    def _parse_rmc(self, f: list) -> bool:
        # $GNRMC,hhmmss.ss,status,lat,N,lon,E,speed_knots,course,date,...
        if len(f) < 10:
            return False

        utc_time = f[1]
        status = f[2] if len(f) > 2 else "V"
        lat = self._parse_latlon(f[3], f[4], is_lat=True)
        lon = self._parse_latlon(f[5], f[6], is_lat=False)
        speed_knots = self._safe_float(f[7])
        course_deg = self._safe_float(f[8])
        date_str = f[9]

        dt_utc = self._parse_rmc_datetime(utc_time, date_str)
        if dt_utc is not None:
            self._state.datetime_utc = dt_utc

        if status == "A":
            if lat is not None:
                self._state.lat_deg = lat
            if lon is not None:
                self._state.lon_deg = lon

            if speed_knots is not None:
                speed_mps = speed_knots * 0.514444
                if course_deg is not None:
                    course_rad = math.radians(course_deg)
                    self._state.vn_mps = speed_mps * math.cos(course_rad)
                    self._state.ve_mps = speed_mps * math.sin(course_rad)
                else:
                    self._state.vn_mps = 0.0
                    self._state.ve_mps = speed_mps
        else:
            # Explicitly report invalid status as no-fix.
            self._state.fix_type = 1

        return True

    def _parse_gsa(self, f: list) -> bool:
        # $GPGSA,<mode>,<fix>,...,PDOP,HDOP,VDOP
        if len(f) < 3:
            return False

        fix_dim = self._safe_int(f[2], 1)
        if fix_dim <= 1:
            self._state.fix_type = 1
        elif fix_dim == 2:
            self._state.fix_type = max(2, self._state.fix_type)
        elif fix_dim >= 3:
            if self._state.fix_type < 3:
                self._state.fix_type = 3

        if len(f) >= 17:
            hdop = self._safe_float(f[16])
            vdop = self._safe_float(f[17]) if len(f) >= 18 else None
            if hdop is not None:
                self._state.hdop = hdop
            if vdop is not None:
                self._state.vdop = vdop

        return True

    def _parse_gsv(self, f: list) -> bool:
        # $GPGSV,total_msgs,msg_num,total_sats,...
        if len(f) < 4:
            return False
        sats = self._safe_int(f[3], self._state.satellites_visible)
        self._state.satellites_visible = max(0, sats)
        return True

    # --------------------- Publish MAVLink ---------------------

    def _on_publish_timer(self, _event: rospy.timer.TimerEvent) -> None:
        self._publish_once(from_timer=True)

    def _publish_once(self, from_timer: bool) -> None:
        with self._state_lock:
            st = GpsState(**self._state.__dict__)

        now_mono = time.monotonic()
        stale = (st.last_update_monotonic <= 0.0) or ((now_mono - st.last_update_monotonic) > self.stale_timeout_sec)

        if stale:
            # Serial disconnected or stale input: report no-fix truthfully.
            st.fix_type = 1

        time_usec, week, week_ms = self._build_time_fields(st.datetime_utc)

        ignore_flags = 0

        lat_e7 = int(round(st.lat_deg * 1e7)) if st.lat_deg is not None else 0
        lon_e7 = int(round(st.lon_deg * 1e7)) if st.lon_deg is not None else 0

        if st.alt_msl_m is None:
            ignore_flags |= GPS_INPUT_IGNORE_FLAG_ALT
            alt_m = 0.0
        else:
            alt_m = float(st.alt_msl_m)

        if st.hdop is None:
            ignore_flags |= GPS_INPUT_IGNORE_FLAG_HDOP
            hdop = GPS_DOP_UNKNOWN
        else:
            hdop = float(st.hdop)

        if st.vdop is None:
            ignore_flags |= GPS_INPUT_IGNORE_FLAG_VDOP
            vdop = GPS_DOP_UNKNOWN
        else:
            vdop = float(st.vdop)

        if st.vn_mps is None or st.ve_mps is None:
            ignore_flags |= GPS_INPUT_IGNORE_FLAG_VEL_HORIZ
            vn = 0.0
            ve = 0.0
        else:
            vn = float(st.vn_mps)
            ve = float(st.ve_mps)

        if st.vd_mps is None:
            ignore_flags |= GPS_INPUT_IGNORE_FLAG_VEL_VERT
            vd = 0.0
        else:
            vd = float(st.vd_mps)

        if st.speed_accuracy_mps is None:
            ignore_flags |= GPS_INPUT_IGNORE_FLAG_SPEED_ACCURACY
            speed_acc = 0.0
        else:
            speed_acc = float(st.speed_accuracy_mps)

        if st.horiz_accuracy_m is None:
            ignore_flags |= GPS_INPUT_IGNORE_FLAG_HORIZONTAL_ACCURACY
            horiz_acc = 0.0
        else:
            horiz_acc = float(st.horiz_accuracy_m)

        if st.vert_accuracy_m is None:
            ignore_flags |= GPS_INPUT_IGNORE_FLAG_VERTICAL_ACCURACY
            vert_acc = 0.0
        else:
            vert_acc = float(st.vert_accuracy_m)

        fix_type = max(1, min(5, int(st.fix_type)))

        gps_msg = mavlink2.MAVLink_gps_input_message(
            time_usec=int(time_usec),
            gps_id=int(self.gps_id),
            ignore_flags=int(ignore_flags),
            time_week_ms=int(week_ms),
            time_week=int(week),
            fix_type=int(fix_type),
            lat=int(lat_e7),
            lon=int(lon_e7),
            alt=float(alt_m),
            hdop=float(hdop),
            vdop=float(vdop),
            vn=float(vn),
            ve=float(ve),
            vd=float(vd),
            speed_accuracy=float(speed_acc),
            horiz_accuracy=float(horiz_acc),
            vert_accuracy=float(vert_acc),
            satellites_visible=int(max(0, st.satellites_visible)),
            yaw=int(0 if self.yaw_cdeg < 0 else min(36000, self.yaw_cdeg)),
        )

        # Safety check: this bridge must send GPS_INPUT (msg id 232).
        if gps_msg.get_msgId() != 232:
            rospy.logerr_throttle(2.0, "MAVLink message id mismatch: expected 232, got %s", str(gps_msg.get_msgId()))
            return

        packet = gps_msg.pack(self._mav, force_mavlink1=False)
        ros_msg = self._packet_to_ros_mavlink(packet)
        self.pub.publish(ros_msg)
        self._tx_gps_input_count += 1

        if from_timer:
            rospy.logdebug_throttle(1.0, "Timer publish GPS_INPUT: fix=%d sats=%d", fix_type, st.satellites_visible)

    @staticmethod
    def _packet_to_ros_mavlink(packet: bytes) -> Mavlink:
        msg = Mavlink()
        msg.header.stamp = rospy.Time.now()

        if not packet:
            return msg

        magic = packet[0]

        msg.framing_status = Mavlink.FRAMING_OK
        msg.magic = magic

        if magic == Mavlink.MAVLINK_V20:
            if len(packet) < 12:
                return msg
            payload_len = packet[1]
            msg.len = payload_len
            msg.incompat_flags = packet[2]
            msg.compat_flags = packet[3]
            msg.seq = packet[4]
            msg.sysid = packet[5]
            msg.compid = packet[6]
            msg.msgid = packet[7] | (packet[8] << 8) | (packet[9] << 16)

            payload_start = 10
            payload_end = payload_start + payload_len
            payload = packet[payload_start:payload_end]

            crc_start = payload_end
            if len(packet) >= crc_start + 2:
                msg.checksum = packet[crc_start] | (packet[crc_start + 1] << 8)

            sig_start = crc_start + 2
            if len(packet) > sig_start:
                msg.signature = list(packet[sig_start:])

        elif magic == Mavlink.MAVLINK_V10:
            if len(packet) < 8:
                return msg
            payload_len = packet[1]
            msg.len = payload_len
            msg.incompat_flags = 0
            msg.compat_flags = 0
            msg.seq = packet[2]
            msg.sysid = packet[3]
            msg.compid = packet[4]
            msg.msgid = packet[5]

            payload_start = 6
            payload_end = payload_start + payload_len
            payload = packet[payload_start:payload_end]

            crc_start = payload_end
            if len(packet) >= crc_start + 2:
                msg.checksum = packet[crc_start] | (packet[crc_start + 1] << 8)

            msg.signature = []
        else:
            return msg

        msg.payload64 = RtkMavrosBridge._payload_to_u64_array(payload)
        return msg

    @staticmethod
    def _payload_to_u64_array(payload: bytes) -> list:
        data = bytearray(payload)
        while len(data) % 8 != 0:
            data.append(0)

        out = []
        for i in range(0, len(data), 8):
            chunk = data[i:i + 8]
            out.append(int.from_bytes(chunk, byteorder="little", signed=False))
        return out

    # --------------------- NTRIP / RTCM ---------------------

    def _ntrip_loop(self) -> None:
        if not self.ntrip_host or not self.ntrip_mountpoint:
            rospy.logerr("enable_ntrip=True but ntrip_host or ntrip_mountpoint is empty, NTRIP thread exits")
            return

        while not rospy.is_shutdown():
            sock = None
            try:
                sock = socket.create_connection(
                    (self.ntrip_host, self.ntrip_port),
                    timeout=self.ntrip_socket_timeout_sec,
                )
                sock.settimeout(self.ntrip_socket_timeout_sec)

                self._ntrip_send_request(sock)
                self._ntrip_expect_ok(sock)
                rospy.loginfo("NTRIP connected: %s:%d/%s", self.ntrip_host, self.ntrip_port, self.ntrip_mountpoint)

                last_gga_push = 0.0

                while not rospy.is_shutdown():
                    # Push periodic GGA to caster for location-aware corrections.
                    now = time.monotonic()
                    if self.ntrip_send_gga and (now - last_gga_push) >= self.ntrip_gga_period_sec:
                        gga = self._latest_gga_sentence()
                        if gga:
                            try:
                                sock.sendall((gga + "\r\n").encode("ascii", errors="ignore"))
                                last_gga_push = now
                            except Exception:
                                raise

                    data = sock.recv(4096)
                    if not data:
                        raise ConnectionError("NTRIP connection closed")

                    n = self._write_rtcm_to_serial(data)
                    self._tx_rtcm_bytes += n

            except Exception as e:
                rospy.logwarn_throttle(2.0, "NTRIP exception, reconnecting: %s", str(e))
                time.sleep(self.ntrip_reconnect_sec)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass

    def _ntrip_send_request(self, sock: socket.socket) -> None:
        mount = self.ntrip_mountpoint.lstrip("/")
        auth = ""
        if self.ntrip_user or self.ntrip_password:
            token = f"{self.ntrip_user}:{self.ntrip_password}".encode("utf-8")
            auth = "Authorization: Basic " + base64.b64encode(token).decode("ascii") + "\r\n"

        req = (
            f"GET /{mount} HTTP/1.1\r\n"
            f"Host: {self.ntrip_host}:{self.ntrip_port}\r\n"
            "User-Agent: NTRIP SkyBridge_RTK/1.0\r\n"
            "Accept: */*\r\n"
            "Connection: close\r\n"
            "Ntrip-Version: Ntrip/2.0\r\n"
            f"{auth}"
            "\r\n"
        )
        sock.sendall(req.encode("ascii"))

    def _ntrip_expect_ok(self, sock: socket.socket) -> None:
        header = b""
        deadline = time.monotonic() + 5.0
        while b"\r\n\r\n" not in header and time.monotonic() < deadline:
            chunk = sock.recv(1)
            if not chunk:
                break
            header += chunk
            if len(header) > 8192:
                break

        text = header.decode("latin1", errors="ignore")
        first_line = text.splitlines()[0] if text else ""

        # Common success replies: HTTP/1.1 200 OK or ICY 200 OK.
        if ("200" not in first_line) and ("ICY 200" not in first_line):
            raise RuntimeError(f"NTRIP handshake failed: {first_line}")

    def _write_rtcm_to_serial(self, data: bytes) -> int:
        with self._serial_lock:
            ser = self._serial
            if ser is None:
                return 0
            try:
                n = ser.write(data)
                return int(n)
            except Exception as e:
                rospy.logwarn_throttle(1.0, "RTCM write to serial failed: %s", str(e))
                return 0

    def _latest_gga_sentence(self) -> str:
        with self._state_lock:
            return self._state.last_gga_sentence

    # --------------------- Utils ---------------------

    def _monitor_cb(self, _event: rospy.timer.TimerEvent) -> None:
        with self._state_lock:
            st = GpsState(**self._state.__dict__)

        age = (time.monotonic() - st.last_update_monotonic) if st.last_update_monotonic > 0 else -1.0
        rospy.loginfo_throttle(
            2.0,
            "State: fix=%d sats=%d age=%.2fs nmea_rx=%d gps_input_tx=%d rtcm_tx_bytes=%d",
            st.fix_type,
            st.satellites_visible,
            age,
            self._rx_nmea_count,
            self._tx_gps_input_count,
            self._tx_rtcm_bytes,
        )

    @staticmethod
    def _param_bool(name: str, default: bool) -> bool:
        v = rospy.get_param(name, default)
        if isinstance(v, bool):
            return v
        if isinstance(v, str):
            return v.strip().lower() in ("1", "true", "yes", "on")
        return bool(v)

    @staticmethod
    def _verify_nmea_checksum(line: str) -> bool:
        if not line.startswith("$") or "*" not in line:
            return False
        body = line[1:line.find("*")]
        chk_str = line[line.find("*") + 1:].strip()
        if len(chk_str) < 2:
            return False
        try:
            expected = int(chk_str[:2], 16)
        except ValueError:
            return False

        calc = 0
        for ch in body:
            calc ^= ord(ch)
        return calc == expected

    @staticmethod
    def _safe_float(s: str) -> Optional[float]:
        try:
            if s is None or s == "":
                return None
            return float(s)
        except Exception:
            return None

    @staticmethod
    def _safe_int(s: str, default: int = 0) -> int:
        try:
            if s is None or s == "":
                return default
            return int(s)
        except Exception:
            return default

    @staticmethod
    def _parse_latlon(value: str, hemi: str, is_lat: bool) -> Optional[float]:
        if not value:
            return None
        try:
            raw = float(value)
        except Exception:
            return None

        deg = int(raw // 100)

        minutes = raw - deg * 100
        out = deg + minutes / 60.0

        if hemi in ("S", "W"):
            out = -out

        return out

    @staticmethod
    def _map_fix_type_from_gga_quality(quality: int) -> int:
        # NMEA GGA quality: 0=invalid,1=GPS,2=DGPS,4=RTK fixed,5=RTK float,6=estimated
        if quality <= 0:
            return 1
        if quality == 1:
            return 3
        if quality == 2:
            return 4
        if quality in (4, 5):
            return 5
        if quality == 6:
            return 3
        return 3

    @staticmethod
    def _parse_rmc_datetime(time_str: str, date_str: str) -> Optional[datetime.datetime]:
        # time: hhmmss.sss, date: ddmmyy
        if not time_str or not date_str or len(date_str) < 6:
            return None
        try:
            dd = int(date_str[0:2])
            mm = int(date_str[2:4])
            yy = int(date_str[4:6])
            year = 2000 + yy if yy < 80 else 1900 + yy

            hh = int(time_str[0:2])
            mi = int(time_str[2:4])
            ss = float(time_str[4:])
            sec = int(ss)
            usec = int(round((ss - sec) * 1e6))

            return datetime.datetime(year, mm, dd, hh, mi, sec, usec, tzinfo=datetime.timezone.utc)
        except Exception:
            return None

    @staticmethod
    def _merge_utc_time_with_date(time_str: str, dt_hint: Optional[datetime.datetime]) -> Optional[datetime.datetime]:
        if not time_str or len(time_str) < 6:
            return None

        if dt_hint is None:
            # If date is unavailable, use current UTC date.
            base = datetime.datetime.now(tz=datetime.timezone.utc)
        else:
            base = dt_hint

        try:
            hh = int(time_str[0:2])
            mi = int(time_str[2:4])
            ss = float(time_str[4:])
            sec = int(ss)
            usec = int(round((ss - sec) * 1e6))
            return datetime.datetime(
                base.year,
                base.month,
                base.day,
                hh,
                mi,
                sec,
                usec,
                tzinfo=datetime.timezone.utc,
            )
        except Exception:
            return None

    def _build_time_fields(self, dt_utc: Optional[datetime.datetime]) -> Tuple[int, int, int]:
        if dt_utc is None:
            dt_utc = datetime.datetime.now(tz=datetime.timezone.utc)

        # time_usec: Unix epoch us
        time_usec = int(dt_utc.timestamp() * 1e6)

        gps_time = dt_utc + datetime.timedelta(seconds=self.gps_utc_leap_seconds)
        delta = gps_time - GPS_EPOCH

        if delta.total_seconds() < 0:
            return time_usec, 0, 0

        week = delta.days // 7
        week_start = GPS_EPOCH + datetime.timedelta(weeks=week)
        week_ms = int((gps_time - week_start).total_seconds() * 1000.0)

        return time_usec, int(week), int(week_ms)


def main() -> None:
    node = RtkMavrosBridge()
    node.run()


if __name__ == "__main__":
    main()
