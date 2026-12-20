#!/usr/bin/env python3
"""Read-only MAVLink -> WebSocket bridge for Mission Planner <-> SAFMC 2027 Web Sim.

Usage:
  pip install pymavlink websockets

  # Default: listen for Mission Planner UDP MAVLink mirror (Ctrl+F -> MAVLink -> UDP 127.0.0.1:14550)
  python tools/mp_bridge.py

  # Or connect directly to Mission Planner / SITL TCP port
  python tools/mp_bridge.py --mav tcp:127.0.0.1:5762

  # Or test the web sim link immediately without opening Mission Planner
  python tools/mp_bridge.py --demo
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
    sys.exit("Install websockets dulu: pip install websockets")

EARTH_R = 6378137.0

state = {
    "n": 0.0,
    "e": 0.0,
    "d": 0.0,
    "vn": 0.0,
    "ve": 0.0,
    "vd": 0.0,
    "roll": 0.0,
    "pitch": 0.0,
    "yaw": 0.0,
    "altRng": None,
    "armed": False,
    "mode": "",
    "batV": 16.8,
    "currentA": 0.0,
}
state_lock = threading.Lock()
has_mav = False
last_local_pos_ts = 0.0
home_lat_rad = None
home_lon_rad = None


def mav_reader(conn_str: str, stop_event: threading.Event):
    global has_mav, last_local_pos_ts, home_lat_rad, home_lon_rad
    try:
        from pymavlink import mavutil
    except ImportError:
        print("ERROR: Install pymavlink dulu: pip install pymavlink", file=sys.stderr)
        stop_event.set()
        return

    print(f"[MAV] Membuka koneksi: {conn_str}")
    mav = mavutil.mavlink_connection(conn_str, autoreconnect=True)
    print("[MAV] Menunggu HEARTBEAT dari Mission Planner / SITL...")

    while not stop_event.is_set():
        msg = mav.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        mtype = msg.get_type()
        now = time.monotonic()

        with state_lock:
            if mtype == "HEARTBEAT":
                # Ignore GCS heartbeats
                if msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                    has_mav = True
                    state["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    try:
                        state["mode"] = mavutil.mode_string_v10(msg)
                    except Exception:
                        pass
            elif mtype == "ATTITUDE":
                has_mav = True
                state["roll"] = float(msg.roll)
                state["pitch"] = float(msg.pitch)
                state["yaw"] = float(msg.yaw)
            elif mtype == "LOCAL_POSITION_NED":
                has_mav = True
                last_local_pos_ts = now
                state["n"] = float(msg.x)
                state["e"] = float(msg.y)
                state["d"] = float(msg.z)
                state["vn"] = float(msg.vx)
                state["ve"] = float(msg.vy)
                state["vd"] = float(msg.vz)
            elif mtype == "GLOBAL_POSITION_INT" and (now - last_local_pos_ts) > 1.0:
                lat = math.radians(msg.lat / 1e7)
                lon = math.radians(msg.lon / 1e7)
                if home_lat_rad is None:
                    home_lat_rad = lat
                    home_lon_rad = lon
                state["n"] = (lat - home_lat_rad) * EARTH_R
                state["e"] = (lon - home_lon_rad) * EARTH_R * math.cos(home_lat_rad)
                state["d"] = -(msg.relative_alt / 1000.0)
                state["vn"] = msg.vx / 100.0
                state["ve"] = msg.vy / 100.0
                state["vd"] = msg.vz / 100.0
                has_mav = True
            elif mtype == "DISTANCE_SENSOR":
                if 0 < msg.current_distance < 2000:
                    state["altRng"] = msg.current_distance / 100.0
            elif mtype == "RANGEFINDER":
                if 0.0 <= msg.distance <= 20.0:
                    state["altRng"] = float(msg.distance)
            elif mtype == "SYS_STATUS":
                if msg.voltage_battery != 65535 and msg.voltage_battery > 0:
                    state["batV"] = msg.voltage_battery / 1000.0
                if msg.current_battery >= 0:
                    state["currentA"] = msg.current_battery / 100.0


def demo_loop(stop_event: threading.Event):
    global has_mav
    print("[DEMO] Mode simulasi aktif — drone akan hover & terbang kotak di arena!")
    t0 = time.monotonic()
    has_mav = True
    while not stop_event.is_set():
        t = time.monotonic() - t0
        # Gentle square/figure patrol over Launchpad & Pantry zone
        ang = t * 0.45
        n = 1.5 + math.sin(ang) * 1.4
        e = -2.0 + math.sin(ang * 0.5) * 2.0
        alt = 0.8 + math.sin(t * 0.8) * 0.35
        with state_lock:
            state["n"] = n
            state["e"] = e
            state["d"] = -alt
            state["vn"] = math.cos(ang) * 0.63
            state["ve"] = math.cos(ang * 0.5) * 0.45
            state["vd"] = -math.cos(t * 0.8) * 0.28
            state["roll"] = math.sin(ang * 0.5) * 0.14
            state["pitch"] = -math.cos(ang) * 0.12
            state["yaw"] = math.atan2(state["ve"], state["vn"])
            state["altRng"] = alt
            state["armed"] = True
            state["mode"] = "LOITER (DEMO)"
            state["batV"] = 16.2
            state["currentA"] = 11.4
        time.sleep(0.03)


async def ws_handler(websocket):
    print(f"[WS] Client konek: {websocket.remote_address}")
    try:
        while True:
            if has_mav:
                with state_lock:
                    payload = json.dumps(state)
            else:
                payload = json.dumps({"type": "status", "msg": "WAIT HEARTBEAT"})
            await websocket.send(payload)
            await asyncio.sleep(1.0 / 30.0)  # 30 Hz
    except Exception:
        pass
    finally:
        print(f"[WS] Client putus: {websocket.remote_address}")


async def main():
    parser = argparse.ArgumentParser(description="Mission Planner MAVLink -> WebSocket bridge (read-only)")
    parser.add_argument("--mav", default="udpin:127.0.0.1:14550", help="MAVLink endpoint (default: udpin:127.0.0.1:14550)")
    parser.add_argument("--ws-host", default="127.0.0.1", help="WebSocket host (default: 127.0.0.1)")
    parser.add_argument("--ws-port", type=int, default=8765, help="WebSocket port (default: 8765)")
    parser.add_argument("--demo", action="store_true", help="Kirim telemetry dummy tanpa Mission Planner")
    args = parser.parse_args()

    stop_event = threading.Event()
    t = threading.Thread(
        target=demo_loop if args.demo else mav_reader,
        args=(stop_event,) if args.demo else (args.mav, stop_event),
        daemon=True,
    )
    t.start()

    print(f"[WS] Server jalan di ws://{args.ws_host}:{args.ws_port}")
    print("[WS] Buka https://alskit.vercel.app → Panel → Mission Planner Link → Connect")
    try:
        async with websockets.serve(ws_handler, args.ws_host, args.ws_port):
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
