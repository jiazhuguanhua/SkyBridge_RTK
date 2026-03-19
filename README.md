# SkyBridge_RTK

ROS1 (Noetic) Python bridge node for RTK + MAVROS + PX4.

Features:
- Read NMEA from RTK over USB CDC serial.
- Parse selected NMEA sentences (GGA/RMC/GSA/GSV).
- Pack and publish MAVLink GPS_INPUT (msg id 232) to /mavros/mavlink/to.
- Optionally connect to NTRIP (CORS), pull RTCM, and forward raw RTCM bytes to the RTK serial port.

## 1. Dependencies

Required packages on Ubuntu 20.04 / ROS Noetic:
- rospy
- mavros_msgs
- python3-serial
- python3-pymavlink

Install example:

```bash
sudo apt update
sudo apt install -y python3-serial python3-pymavlink ros-noetic-mavros ros-noetic-mavros-msgs
```

## 2. Node File

- rtk_mavros_bridge.py

## 3. Run

Start MAVROS first (PX4 serial link already configured on your side), then run:

```bash
python3 /home/leaf/UAVGP25/SkyBridge_RTK/rtk_mavros_bridge.py _serial_port:=/dev/ttyACM0 _serial_baud:=115200
```

## 4. Common Parameters

Serial:
- _serial_port (default: /dev/ttyACM0)
- _serial_baud (default: 115200)
- _serial_timeout (default: 0.2)
- _serial_reconnect_sec (default: 1.0)

GPS_INPUT publish behavior:
- _publish_rate_hz (default: 0.0)
- 0.0 means event-driven: publish on each valid NMEA update.
- >0 means fixed periodic publish at given Hz.
- _stale_timeout_sec (default: 2.0), if stale then publish no-fix.

MAVLink IDs:
- _mavlink_sysid (default: 245)
- _mavlink_compid (default: 190)
- _gps_id (default: 0)
- _yaw_cdeg (default: 0)

NTRIP:
- _enable_ntrip (default: false)
- _ntrip_host
- _ntrip_port (default: 2101)
- _ntrip_mountpoint
- _ntrip_user
- _ntrip_password
- _ntrip_send_gga (default: true)
- _ntrip_gga_period_sec (default: 5.0)

## 5. NTRIP Example

```bash
python3 /home/leaf/UAVGP25/SkyBridge_RTK/rtk_mavros_bridge.py \
  _serial_port:=/dev/ttyACM0 \
  _serial_baud:=115200 \
  _enable_ntrip:=true \
  _ntrip_host:=YOUR_CORS_HOST \
  _ntrip_port:=2101 \
  _ntrip_mountpoint:=YOUR_MOUNTPOINT \
  _ntrip_user:=YOUR_USER \
  _ntrip_password:=YOUR_PASSWORD
```

## 6. Debug Checklist

1. Watch bridge status logs (fix/sats/age/nmea_rx/gps_input_tx/rtcm_tx_bytes).
2. Check outbound MAVLink topic:

```bash
rostopic hz /mavros/mavlink/to
rostopic echo -n 1 /mavros/mavlink/to
```

3. On PX4/QGC, verify:
- GPS health and fix state are stable.
- EKF is fusing GPS source as expected.

## 7. Notes

- The node maps NMEA fix quality to GPS_INPUT fix_type.
- ignore_flags are set automatically when fields are unavailable.
- During short RTK outages or serial dropouts, the node reports no-fix truthfully.
