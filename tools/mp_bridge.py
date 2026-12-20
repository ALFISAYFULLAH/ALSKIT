#!/usr/bin/env python3
"""Two-way-selectable MAVLink <-> WebSocket bridge for Mission Planner <-> SAFMC 2027 Web Sim.

Default mode (--tx):
  Web Sim (https://alskit.vercel.app)  --->  mp_bridge.py  --->  Mission Planner (UDP 127.0.0.1:14550)
  In Mission Planner: pilih dropdown kanan atas 'UDP' (bukan UDPCI) -> klik CONNECT -> port 14550 -> OK.

Mirror mode (--rx):
  Mission Planner (Ctrl+F -> MAVLink UDP 127.0.0.1:14550)  --->  mp_bridge.py  --->  Web Sim

Demo mode (--demo):
  Dummy hover telemetry  --->  Web Sim

Usage:
  pip install pymavlink websockets
  py tools/mp_bridge.py                  # Web Sim -> Mission Planner (default)
  py tools/mp_bridge.py --rx             # Mission Planner -> Web Sim mirror
  py tools/mp_bridge.py --demo           # Test dummy data -> Web Sim
"""
import argparse
import asyncio
import json
import math
import sys
import threading
import time

try:
    import websockets
except ImportError:
    sys.exit("Install websockets dulu: py -m pip install websockets")

EARTH_R = 6378137.0

# Shared state for RX/Demo mode (MAVLink -> Web)
rx_state = {
    "n": 0.0, "e": 0.0, "d": 0.0,
    "vn": 0.0, "ve": 0.0, "vd": 0.0,
    "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
    "altRng": None, "armed": False, "mode": "",
    "batV": 16.8, "currentA": 0.0,
}
rx_lock = threading.Lock()
has_mav = False
last_local_pos_ts = 0.0
home_lat_rad = None
home_lon_rad = None

# Shared state for TX mode (Web -> Mission Planner)
tx_state = None
tx_lock = threading.Lock()
tx_last_ts = 0.0


def _clamp_u16(val: float, lo: int = 1000, hi: int = 2000) -> int:
    return max(lo, min(hi, int(round(val))))


class _UdpOutSink:
    """Tiny bidirectional MAVLink UDP socket on an ephemeral local port."""
    def __init__(self, host: str, port: int):
        import socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.addr = (host, port)

    def write(self, data: bytes) -> int:
        return self.sock.sendto(data, self.addr)

    def recv(self):
        try:
            data, src = self.sock.recvfrom(4096)
            # Update return address to Mission Planner's actual UDP socket if it differs
            if src:
                self.addr = src
            return data
        except BlockingIOError:
            return None
        except OSError:
            return None

    def close(self):
        self.sock.close()


def _create_mav_sender(conn_str: str, mavutil):
    # Work around pymavlink udpout binding local port 14550 (conflicts with Mission Planner UDP listener!)
    if conn_str.startswith("udpout:"):
        hp = conn_str[len("udpout:"):].split(":")
        host = hp[0] or "127.0.0.1"
        port = int(hp[1]) if len(hp) > 1 else 14550
        from pymavlink.dialects.v20 import ardupilotmega as mavlink2
        sink = _UdpOutSink(host, port)
        return mavlink2.MAVLink(sink, srcSystem=1, srcComponent=1), sink
    mav = mavutil.mavlink_connection(conn_str, source_system=1, source_component=1)
    return mav.mav, None


# Minimal ArduCopter parameter table so Mission Planner finishes "Getting Params" immediately
def _get_sim_params(mavutil):
    t_u8 = mavutil.mavlink.MAV_PARAM_TYPE_UINT8
    t_i16 = mavutil.mavlink.MAV_PARAM_TYPE_INT16
    t_i32 = mavutil.mavlink.MAV_PARAM_TYPE_INT32
    t_f32 = mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    return [
        (b"FORMAT_VERSION", 120.0, t_i16),
        (b"SYSID_THISMAV", 1.0, t_i16),
        (b"FRAME_CLASS", 1.0, t_i16),    # Quad
        (b"FRAME_TYPE", 1.0, t_i16),     # X
        (b"FLTMODE1", 0.0, t_u8),        # STABILIZE
        (b"FLTMODE2", 2.0, t_u8),        # ALT_HOLD
        (b"FLTMODE3", 1.0, t_u8),        # ACRO
        (b"RNGFND1_TYPE", 10.0, t_i16),  # MAVLink/Laser
        (b"ANGLE_MAX", 2800.0, t_i16),   # 28 deg matching web sim
        (b"BATT_CAPACITY", 1500.0, t_i32),
        (b"WPNAV_SPEED", 300.0, t_f32),
        (b"ARMING_CHECK", 0.0, t_i32),
    ]


def _handle_incoming_mav(mav_out, sink, mavutil, params, parser):
    if sink is None:
        return
    for _ in range(16):
        data = sink.recv()
        if not data:
            break
        try:
            msgs = parser.parse_buffer(data) or []
        except Exception:
            continue
        for msg in msgs:
            mtype = msg.get_type()
            if mtype == "PARAM_REQUEST_LIST":
                total = len(params)
                for idx, (pid, val, ptype) in enumerate(params):
                    mav_out.param_value_send(pid, val, ptype, total, idx)
            elif mtype == "PARAM_REQUEST_READ":
                total = len(params)
                req_idx = getattr(msg, "param_index", -1)
                req_id = getattr(msg, "param_id", b"")
                if isinstance(req_id, str):
                    req_id = req_id.encode("ascii", "ignore")
                req_id = req_id.rstrip(b"\x00")
                if 0 <= req_idx < total:
                    pid, val, ptype = params[req_idx]
                    mav_out.param_value_send(pid, val, ptype, total, req_idx)
                else:
                    for idx, (pid, val, ptype) in enumerate(params):
                        if pid == req_id:
                            mav_out.param_value_send(pid, val, ptype, total, idx)
                            break
            elif mtype == "MISSION_REQUEST_LIST":
                mav_out.mission_count_send(msg.get_srcSystem(), msg.get_srcComponent(), 0)
            elif mtype == "COMMAND_LONG":
                cmd = msg.command
                if cmd == mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
                    mav_out.autopilot_version_send(
                        0, 0x04050000, 0, 0, 0,
                        b"\x00" * 8, b"\x00" * 8, b"\x00" * 8, 0, 0, 0, b"\x00" * 18,
                    )
                mav_out.command_ack_send(cmd, mavutil.mavlink.MAV_RESULT_ACCEPTED)


def mav_sender(conn_str: str, base_lat: float, base_lon: float, base_alt: float, stop_event: threading.Event):
    """Send live Web Sim state as ArduCopter MAVLink packets into Mission Planner."""
    try:
        from pymavlink import mavutil
        from pymavlink.dialects.v20 import ardupilotmega as mavlink2
    except ImportError:
        print("ERROR: Install pymavlink dulu: py -m pip install pymavlink", file=sys.stderr)
        stop_event.set()
        return

    print(f"[MAV-TX] Mengirim MAVLink ke Mission Planner: {conn_str}")
    print(f"[MAV-TX] Titik Launchpad peta: lat={base_lat:.6f}, lon={base_lon:.6f}")
    print("[MAV-TX] Di Mission Planner: pilih 'UDP' (bukan UDPCI) -> klik CONNECT -> port 14550 -> OK")

    mav_out, sink = _create_mav_sender(conn_str, mavutil)
    parser = mavlink2.MAVLink(None)
    parser.robust_parsing = True
    params = _get_sim_params(mavutil)
    t0 = time.monotonic()
    last_hb = 0.0
    last_slow = 0.0
    last_fast = 0.0
    printed_first = False

    while not stop_event.is_set():
        _handle_incoming_mav(mav_out, sink, mavutil, params, parser)
        now = time.monotonic()
        with tx_lock:
            snap = dict(tx_state) if tx_state is not None else None
            fresh = (now - tx_last_ts) < 2.0

        if snap is None or not fresh:
            # Send idle DISARMED heartbeat so Mission Planner can still connect cleanly
            if now - last_hb >= 1.0:
                last_hb = now
                mav_out.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_QUADROTOR,
                    mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    0,  # STABILIZE
                    mavutil.mavlink.MAV_STATE_STANDBY,
                )
            time.sleep(0.05)
            continue

        if not printed_first:
            printed_first = True
            print("[MAV-TX] Telemetry web masuk! Mission Planner sekarang menerima data drone live.")

        boot_ms = int((now - t0) * 1000) & 0xFFFFFFFF
        time_us = int((now - t0) * 1_000_000)

        armed = bool(snap.get("armed", False))
        alt_hold = bool(snap.get("altHold", False))
        alt_preset = str(snap.get("altPreset", "manual"))
        mode_str = str(snap.get("mode", "ANGLE"))
        # ArduCopter custom_mode: 0=STABILIZE, 1=ACRO, 2=ALT_HOLD, 5=LOITER
        if alt_preset != "manual":
            custom_mode = 2  # ALT_HOLD (rangefinder target hold)
        elif mode_str == "ACRO":
            custom_mode = 1
        elif alt_hold:
            custom_mode = 2
        else:
            custom_mode = 0

        # 1 Hz heartbeat
        if now - last_hb >= 1.0:
            last_hb = now
            base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if armed:
                base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            mav_out.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode,
                custom_mode,
                mavutil.mavlink.MAV_STATE_ACTIVE if armed else mavutil.mavlink.MAV_STATE_STANDBY,
            )

        n = float(snap.get("n", 0.0))
        e = float(snap.get("e", 0.0))
        d = float(snap.get("d", 0.0))
        vn = float(snap.get("vn", 0.0))
        ve = float(snap.get("ve", 0.0))
        vd = float(snap.get("vd", 0.0))
        alt = max(0.0, float(snap.get("alt", -d)))
        roll = float(snap.get("roll", 0.0))
        pitch = float(snap.get("pitch", 0.0))
        yaw = float(snap.get("yaw", 0.0))
        p_rate = float(snap.get("p", 0.0))
        q_rate = float(snap.get("q", 0.0))
        r_rate = float(snap.get("r", 0.0))

        lat_deg = base_lat + (n / EARTH_R) * (180.0 / math.pi)
        lon_deg = base_lon + (e / (EARTH_R * math.cos(math.radians(base_lat)))) * (180.0 / math.pi)
        lat_i = int(round(lat_deg * 1e7))
        lon_i = int(round(lon_deg * 1e7))
        rel_alt_mm = int(round(alt * 1000.0))
        abs_alt_mm = int(round((base_alt + alt) * 1000.0))
        hdg_cdeg = int(round(((math.degrees(yaw) % 360.0) + 360.0) % 360.0 * 100.0)) % 36000
        hdg_deg = int(round(((math.degrees(yaw) % 360.0) + 360.0) % 360.0)) % 360

        # 20 Hz fast attitude / position / HUD / rangefinder
        if now - last_fast >= 0.05:
            last_fast = now
            mav_out.attitude_send(boot_ms, roll, pitch, yaw, p_rate, q_rate, r_rate)
            mav_out.local_position_ned_send(boot_ms, n, e, d, vn, ve, vd)
            mav_out.global_position_int_send(
                boot_ms, lat_i, lon_i, abs_alt_mm, rel_alt_mm,
                int(round(vn * 100)), int(round(ve * 100)), int(round(vd * 100)), hdg_cdeg,
            )
            gspd = math.hypot(vn, ve)
            thr_pct = max(0, min(100, int(round(float(snap.get("thrPct", 0))))))
            mav_out.vfr_hud_send(gspd, gspd, hdg_deg, thr_pct, base_alt + alt, -vd)
            rng_cm = max(1, min(1200, int(round(alt * 100.0))))
            mav_out.distance_sensor_send(
                boot_ms, 2, 1200, rng_cm,
                mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER, 0,
                mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270, 0,
            )
            sticks = snap.get("sticks", [0, 0, 0, 0])
            ch1 = _clamp_u16(1500 + float(sticks[0]) * 500)
            ch2 = _clamp_u16(1500 + float(sticks[1]) * 500)
            ch3 = _clamp_u16(1000 + max(0.0, min(1.0, float(sticks[2]))) * 1000)
            ch4 = _clamp_u16(1500 + float(sticks[3]) * 500)
            ch7 = 1100 if alt_preset == "manual" else (1500 if alt_preset == "1.00" else 1900)
            mav_out.rc_channels_send(
                boot_ms, 8, ch1, ch2, ch3, ch4, 1500, 1500, ch7, 1500,
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255,
            )

        # 2 Hz battery & GPS status
        if now - last_slow >= 0.5:
            last_slow = now
            bat_mv = max(0, int(round(float(snap.get("batV", 16.8)) * 1000.0)))
            cur_ca = max(0, int(round(float(snap.get("currentA", 0.0)) * 100.0)))
            mah = float(snap.get("mah", 0.0))
            rem_pct = max(0, min(100, int(round(100.0 - (mah / 1500.0) * 100.0))))
            mav_out.sys_status_send(
                0x3F, 0x3F, 0x3F, 200, bat_mv, cur_ca, rem_pct, 0, 0, 0, 0, 0, 0,
            )
            mav_out.gps_raw_int_send(
                time_us, 3, lat_i, lon_i, abs_alt_mm, 100, 100,
                int(round(math.hypot(vn, ve) * 100)), hdg_cdeg, 12,
            )

        time.sleep(0.01)
    if sink is not None:
        sink.close()


def mav_reader(conn_str: str, stop_event: threading.Event):
    global has_mav, last_local_pos_ts, home_lat_rad, home_lon_rad
    try:
        from pymavlink import mavutil
    except ImportError:
        print("ERROR: Install pymavlink dulu: py -m pip install pymavlink", file=sys.stderr)
        stop_event.set()
        return

    print(f"[MAV-RX] Membuka koneksi: {conn_str}")
    mav = mavutil.mavlink_connection(conn_str, autoreconnect=True)
    print("[MAV-RX] Menunggu HEARTBEAT dari Mission Planner / SITL...")

    while not stop_event.is_set():
        msg = mav.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        mtype = msg.get_type()
        now = time.monotonic()

        with rx_lock:
            if mtype == "HEARTBEAT":
                if msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                    has_mav = True
                    rx_state["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    try:
                        rx_state["mode"] = mavutil.mode_string_v10(msg)
                    except Exception:
                        pass
            elif mtype == "ATTITUDE":
                has_mav = True
                rx_state["roll"] = float(msg.roll)
                rx_state["pitch"] = float(msg.pitch)
                rx_state["yaw"] = float(msg.yaw)
            elif mtype == "LOCAL_POSITION_NED":
                has_mav = True
                last_local_pos_ts = now
                rx_state["n"] = float(msg.x)
                rx_state["e"] = float(msg.y)
                rx_state["d"] = float(msg.z)
                rx_state["vn"] = float(msg.vx)
                rx_state["ve"] = float(msg.vy)
                rx_state["vd"] = float(msg.vz)
            elif mtype == "GLOBAL_POSITION_INT" and (now - last_local_pos_ts) > 1.0:
                lat = math.radians(msg.lat / 1e7)
                lon = math.radians(msg.lon / 1e7)
                if home_lat_rad is None:
                    home_lat_rad = lat
                    home_lon_rad = lon
                rx_state["n"] = (lat - home_lat_rad) * EARTH_R
                rx_state["e"] = (lon - home_lon_rad) * EARTH_R * math.cos(home_lat_rad)
                rx_state["d"] = -(msg.relative_alt / 1000.0)
                rx_state["vn"] = msg.vx / 100.0
                rx_state["ve"] = msg.vy / 100.0
                rx_state["vd"] = msg.vz / 100.0
                has_mav = True
            elif mtype == "DISTANCE_SENSOR":
                if 0 < msg.current_distance < 2000:
                    rx_state["altRng"] = msg.current_distance / 100.0
            elif mtype == "RANGEFINDER":
                if 0.0 <= msg.distance <= 20.0:
                    rx_state["altRng"] = float(msg.distance)
            elif mtype == "SYS_STATUS":
                if msg.voltage_battery != 65535 and msg.voltage_battery > 0:
                    rx_state["batV"] = msg.voltage_battery / 1000.0
                if msg.current_battery >= 0:
                    rx_state["currentA"] = msg.current_battery / 100.0


def demo_loop(stop_event: threading.Event):
    global has_mav
    print("[DEMO] Mode simulasi dummy aktif -> Web Sim!")
    t0 = time.monotonic()
    has_mav = True
    while not stop_event.is_set():
        t = time.monotonic() - t0
        ang = t * 0.45
        n = 1.5 + math.sin(ang) * 1.4
        e = -2.0 + math.sin(ang * 0.5) * 2.0
        alt = 0.8 + math.sin(t * 0.8) * 0.35
        with rx_lock:
            rx_state["n"] = n
            rx_state["e"] = e
            rx_state["d"] = -alt
            rx_state["vn"] = math.cos(ang) * 0.63
            rx_state["ve"] = math.cos(ang * 0.5) * 0.45
            rx_state["vd"] = -math.cos(t * 0.8) * 0.28
            rx_state["roll"] = math.sin(ang * 0.5) * 0.14
            rx_state["pitch"] = -math.cos(ang) * 0.12
            rx_state["yaw"] = math.atan2(rx_state["ve"], rx_state["vn"])
            rx_state["altRng"] = alt
            rx_state["armed"] = True
            rx_state["mode"] = "LOITER (DEMO)"
            rx_state["batV"] = 16.2
            rx_state["currentA"] = 11.4
        time.sleep(0.03)


def make_ws_handler(mode: str):
    async def ws_handler(websocket):
        global tx_state, tx_last_ts
        print(f"[WS] Client konek ({mode}): {websocket.remote_address}")
        try:
            if mode == "tx":
                await websocket.send(json.dumps({"type": "ack", "mode": "tx", "msg": "TX READY"}))
                async for raw in websocket:
                    try:
                        d = json.loads(raw)
                        if d.get("type") == "sim_telem":
                            with tx_lock:
                                tx_state = d
                                tx_last_ts = time.monotonic()
                    except Exception:
                        pass
            else:
                while True:
                    if has_mav:
                        with rx_lock:
                            payload = json.dumps(rx_state)
                    else:
                        payload = json.dumps({"type": "status", "msg": "WAIT HEARTBEAT"})
                    await websocket.send(payload)
                    await asyncio.sleep(1.0 / 30.0)
        except Exception:
            pass
        finally:
            print(f"[WS] Client putus: {websocket.remote_address}")
    return ws_handler


async def main():
    parser = argparse.ArgumentParser(description="Mission Planner <-> SAFMC 2027 Web Sim MAVLink bridge")
    g = parser.add_mutually_exclusive_group()
    g.add_argument("--tx", action="store_true", help="Web Sim -> Mission Planner (default)")
    g.add_argument("--rx", action="store_true", help="Mission Planner -> Web Sim mirror")
    g.add_argument("--demo", action="store_true", help="Dummy telemetry -> Web Sim")
    parser.add_argument("--mav", default=None, help="MAVLink endpoint (default TX: udpout:127.0.0.1:14550, RX: udpin:127.0.0.1:14550)")
    parser.add_argument("--lat", type=float, default=-7.9522, help="Base latitude peta (default: UB Malang -7.9522)")
    parser.add_argument("--lon", type=float, default=112.6138, help="Base longitude peta (default: UB Malang 112.6138)")
    parser.add_argument("--alt", type=float, default=450.0, help="Base altitude AMSL meter (default: 450)")
    parser.add_argument("--ws-host", default="127.0.0.1", help="WebSocket host (default: 127.0.0.1)")
    parser.add_argument("--ws-port", type=int, default=8765, help="WebSocket port (default: 8765)")
    args = parser.parse_args()

    mode = "demo" if args.demo else ("rx" if args.rx else "tx")
    conn = args.mav or ("udpout:127.0.0.1:14550" if mode == "tx" else "udpin:127.0.0.1:14550")

    stop_event = threading.Event()
    if mode == "tx":
        t = threading.Thread(target=mav_sender, args=(conn, args.lat, args.lon, args.alt, stop_event), daemon=True)
    elif mode == "demo":
        t = threading.Thread(target=demo_loop, args=(stop_event,), daemon=True)
    else:
        t = threading.Thread(target=mav_reader, args=(conn, stop_event), daemon=True)
    t.start()

    print(f"[WS] Server jalan di ws://{args.ws_host}:{args.ws_port}  [MODE: {mode.upper()}]")
    print("[WS] Buka https://alskit.vercel.app -> Panel -> Mission Planner Link -> Connect")
    try:
        async with websockets.serve(make_ws_handler(mode), args.ws_host, args.ws_port):
            await asyncio.Future()
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    finally:
        stop_event.set()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nBridge berhenti.")
