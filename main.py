#!/usr/bin/env python3
"""Minimal Local NED map viewer for a drone.

Quick start:
1. Install dependencies: ``pip install PyQt5 pymavlink`` (or use PySide2 instead of PyQt5).
2. Put ``stadium.png`` in the same folder as this script. The image is treated as a 40 m (wide) by 20 m (tall) local map whose center is the origin.
3. (Optional) Set ``MAVLINK_ENDPOINT`` env var to a pymavlink connection string (default ``tcp:127.0.0.1:5762``).
4. Run ``python local_map_viewer.py`` and left-click anywhere on the map to send a
    ``SET_POSITION_TARGET_LOCAL_NED`` command; the grid overlay matches 1 m spacing with bold lines every 5 m.
5. Right-click a spot to bring up a context menu with "Set Origin Here" and "Go Here" actions; the status bar (lower-right) continuously shows mouse, drone, and WGS84 coordinates.
6. Use the built-in WGS84 tie points (from your provided CRS table) to align the 40 m x 20 m field with the real-world site near Lat 37.4174 deg, Lon -6.0047 deg. Setting the origin sends a MAVLink EKF origin command using that mapping, and the drone dot reflects the actual ``LOCAL_POSITION_NED`` reported by ArduPilot over the same MAVLink link.
7. On startup the viewer automatically requests ``LOCAL_POSITION_NED`` at ``MAV_LOCAL_POS_HZ`` (default 10 Hz) so the drone dot follows ArduPilot as soon as the EKF publishes local estimates; adjust the rate with the environment variable if needed.
8. If ArduPilot already has an EKF origin set, the viewer requests ``GPS_GLOBAL_ORIGIN`` once, projects it onto the map, and syncs the grid without sending a new command—so an existing SITL run will immediately line up.
9. Use the toolbar toggle to show the docked Mission Plan panel while the map stays visible—add/edit TAKEOFF/WAYPOINT/RTL/LAND items, save/open/upload missions, right-click the map to drop waypoints directly into the plan, drag existing markers to tweak their positions, and see the numbered path drawn on the map as the list changes.

The script primarily works with local coordinates (meters) and only touches GPS/lat/lon when converting a click into an EKF origin command (WGS84).
A small PSN data simulator is included so you can see the drone dot move without
real hardware; disable it with ``ENABLE_SIMULATION = False`` once you hook up
real JSON data.
"""

from __future__ import annotations

import json
import math
import os
import queue
import random
import sys
import threading
import time
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Optional, Union, List, Tuple

from PyQt5 import QtCore, QtGui, QtWidgets

try:
    from pymavlink import mavutil
except ImportError:  # pragma: no cover - pymavlink may be missing during setup
    mavutil = None


# --- Configuration knobs ----------------------------------------------------
PROJECT_ROOT = Path(__file__).resolve().parent
BACKGROUND_IMAGE = PROJECT_ROOT / "stadium.png"
CALIBRATION_FILE = PROJECT_ROOT / "calibration.json"
MAP_WIDTH_METERS = 40.0
MAP_HEIGHT_METERS = 20.0
GRID_SPACING_METERS = 1.0
GRID_MAJOR_EVERY = 5  # meters
DRONE_DOT_RADIUS_PX = 9
DRONE_HEADING_LENGTH_PX = 24
TAG_MARKER_SIZE_PX = 10
TARGET_MARKER_RADIUS_PX = 6
DATA_POLL_INTERVAL_MS = 30
SIMULATION_INTERVAL_S = 0.2
ENABLE_SIMULATION = os.environ.get("ENABLE_VIEWER_SIM", "0") == "1"
MAVLINK_CONNECTION_STRING = os.environ.get("MAVLINK_ENDPOINT", "tcp:127.0.0.1:5762")
MAVLINK_TARGET_SYSTEM = int(os.environ.get("MAV_TARGET_SYS", 1))
MAVLINK_TARGET_COMPONENT = int(os.environ.get("MAV_TARGET_COMP", 1))
DEFAULT_COMMAND_ALTITUDE = float(os.environ.get("MAV_TARGET_ALT", -5.0))  # NED is down-positive
DEFAULT_EKF_ORIGIN_ALTITUDE = float(os.environ.get("MAV_EKF_ORIGIN_ALT", 0.0))
MAVLINK_LOCAL_POSITION_RATE_HZ = float(os.environ.get("MAV_LOCAL_POS_HZ", 10.0))
PSN_QUALITY_STALE_SEC = float(os.environ.get("PSN_STALE_SEC", 0.5))
PSN_RATE_ROLLING_WINDOW = max(1, int(os.environ.get("PSN_RATE_WINDOW", 120)))
DEFAULT_TAKEOFF_ALTITUDE = float(os.environ.get("MAV_TAKEOFF_ALT", 5.0))
DEFAULT_DISCOVERY_ENDPOINTS = [
    "tcp:127.0.0.1:5762",
    "udp:127.0.0.1:14550",
    "udp:0.0.0.0:14550",
]
CALIBRATION_POSITION_MAX_AGE = 2.5  # seconds
MAVLINK_AUTOCONNECT = os.environ.get("MAVLINK_AUTO_CONNECT", "0") == "1"


@dataclass(frozen=True)
class CornerGCP:
    lon: float
    lat: float


@dataclass
class MissionRow:
    kind: str
    lat: float
    lon: float
    alt: float


FIELD_CORNERS = {
    "NW": CornerGCP(lon=-6.00488819597398393, lat=37.41740780420202128),
    "NE": CornerGCP(lon=-6.00443598247538723, lat=37.41739853621550793),
    "SE": CornerGCP(lon=-6.00444108628764006, lat=37.41721791481653270),
    "SW": CornerGCP(lon=-6.00489266583661419, lat=37.41722381617252324),
}

FIELD_LAT_MIN = min(corner.lat for corner in FIELD_CORNERS.values())
FIELD_LAT_MAX = max(corner.lat for corner in FIELD_CORNERS.values())
FIELD_LON_MIN = min(corner.lon for corner in FIELD_CORNERS.values())
FIELD_LON_MAX = max(corner.lon for corner in FIELD_CORNERS.values())


class FieldGeoreference:
    """Bilinear mapping between map meters and WGS84 lat/lon."""

    def __init__(self, corners: dict[str, CornerGCP], alt_m: float) -> None:
        self.corners = corners
        self.alt_m = alt_m
        self._half_width = MAP_WIDTH_METERS / 2.0
        self._half_height = MAP_HEIGHT_METERS / 2.0

    @staticmethod
    def _clamp(value: float) -> float:
        return max(0.0, min(1.0, value))

    def _latlon_from_uv(self, u: float, v: float) -> tuple[float, float]:
        lon = (
            (1 - u) * (1 - v) * self.corners["SW"].lon
            + u * (1 - v) * self.corners["SE"].lon
            + u * v * self.corners["NE"].lon
            + (1 - u) * v * self.corners["NW"].lon
        )
        lat = (
            (1 - u) * (1 - v) * self.corners["SW"].lat
            + u * (1 - v) * self.corners["SE"].lat
            + u * v * self.corners["NE"].lat
            + (1 - u) * v * self.corners["NW"].lat
        )
        return lat, lon

    def _jacobian(self, u: float, v: float) -> tuple[tuple[float, float], tuple[float, float]]:
        # Partial derivatives of the bilinear surface with respect to u and v.
        dlat_du = (
            (1 - v) * (self.corners["SE"].lat - self.corners["SW"].lat)
            + v * (self.corners["NE"].lat - self.corners["NW"].lat)
        )
        dlat_dv = (
            (1 - u) * (self.corners["NW"].lat - self.corners["SW"].lat)
            + u * (self.corners["NE"].lat - self.corners["SE"].lat)
        )
        dlon_du = (
            (1 - v) * (self.corners["SE"].lon - self.corners["SW"].lon)
            + v * (self.corners["NE"].lon - self.corners["NW"].lon)
        )
        dlon_dv = (
            (1 - u) * (self.corners["NW"].lon - self.corners["SW"].lon)
            + u * (self.corners["NE"].lon - self.corners["SE"].lon)
        )
        return (dlat_du, dlat_dv), (dlon_du, dlon_dv)

    def _uv_from_map(self, x_map: float, y_map: float) -> tuple[float, float]:
        u = self._clamp((x_map + self._half_width) / (self._half_width * 2.0))
        v = self._clamp((y_map + self._half_height) / (self._half_height * 2.0))
        return u, v

    def map_to_latlon(self, x_map: float, y_map: float) -> tuple[float, float]:
        u, v = self._uv_from_map(x_map, y_map)
        return self._latlon_from_uv(u, v)

    def latlon_to_map(
        self,
        latitude_deg: float,
        longitude_deg: float,
        max_iter: int = 12,
        tol: float = 1e-10,
    ) -> tuple[float, float]:
        # Seed u, v using simple linear interpolation along edges.
        lon_span = self.corners["SE"].lon - self.corners["SW"].lon
        lat_span = self.corners["NW"].lat - self.corners["SW"].lat
        u = self._clamp((longitude_deg - self.corners["SW"].lon) / lon_span) if lon_span else 0.5
        v = self._clamp((latitude_deg - self.corners["SW"].lat) / lat_span) if lat_span else 0.5
        for _ in range(max_iter):
            curr_lat, curr_lon = self._latlon_from_uv(u, v)
            err_lat = curr_lat - latitude_deg
            err_lon = curr_lon - longitude_deg
            if abs(err_lat) + abs(err_lon) < tol:
                break
            (dlat_du, dlat_dv), (dlon_du, dlon_dv) = self._jacobian(u, v)
            det = dlat_du * dlon_dv - dlat_dv * dlon_du
            if abs(det) < 1e-15:
                break
            delta_u = (err_lat * dlon_dv - err_lon * dlat_dv) / det
            delta_v = (err_lon * dlat_du - err_lat * dlon_du) / det
            u = self._clamp(u - delta_u)
            v = self._clamp(v - delta_v)
        map_x = (u * 2.0 - 1.0) * self._half_width
        map_y = (v * 2.0 - 1.0) * self._half_height
        return map_x, map_y


FIELD_GEOREF = FieldGeoreference(FIELD_CORNERS, DEFAULT_EKF_ORIGIN_ALTITUDE)
FIELD_CENTER_LAT, FIELD_CENTER_LON = FIELD_GEOREF.map_to_latlon(0.0, 0.0)
MISSION_DEFAULT_ALT = float(os.environ.get("MISSION_DEFAULT_ALT", 15.0))
MISSION_TYPE_CHOICES = ["Takeoff", "Waypoint", "Return To Launch", "Land"]


class MavlinkClient:
    """Thin wrapper around pymavlink to fire SET_POSITION_TARGET_LOCAL_NED."""

    def __init__(self, connection_string: str) -> None:
        self.connection_string = connection_string
        self._link = None
        self._position_thread: Optional[threading.Thread] = None
        self._position_callback: Optional[Callable[[dict], None]] = None
        self._origin_callback: Optional[Callable[[dict], None]] = None
        self._heartbeat_callback: Optional[Callable[[], None]] = None
        self._home_position: Optional[dict[str, float]] = None
        self._stop_event = threading.Event()
        self._pause_event = threading.Event()
        self._paused_event = threading.Event()
        self._mission_lock = threading.Lock()
        if not connection_string or mavutil is None:
            print("[MAVLink] Disabled (missing connection string or pymavlink).")
            return
        try:
            print(f"[MAVLink] Connecting to {connection_string} ...")
            self._link = mavutil.mavlink_connection(connection_string)
            # Try to get a heartbeat so we know system/component IDs.
            self._link.wait_heartbeat(timeout=5)
            print(
                f"[MAVLink] Connected. System {self._link.target_system} / Component {self._link.target_component}."
            )
            self._ensure_local_position_stream()
            self._ensure_attitude_stream()
        except Exception as exc:
            print(f"[MAVLink] Connection failed: {exc}")
            self._link = None

    def _try_set_mode(self, mode: str) -> bool:
        """Attempt to switch the vehicle to the requested ArduPilot mode."""
        if not self._link or mavutil is None:
            return False
        try:
            self._link.set_mode_apm(mode)
            print(f"[MAVLink] Mode request: {mode}.")
            return True
        except Exception as exc:
            print(f"[MAVLink] Mode switch to {mode} failed: {exc}")
            return False

    def set_mode(self, mode: str) -> bool:
        if not self._link:
            print(f"[MAVLink] Cannot set mode to {mode}: no active connection.")
            return False
        return self._try_set_mode(mode)

    def close(self) -> None:
        self._stop_event.set()
        if self._position_thread:
            self._position_thread.join(timeout=1)
        self._position_thread = None
        try:
            if self._link and hasattr(self._link, "close"):
                self._link.close()
        finally:
            self._link = None

    def send_position_target(self, x_m: float, y_m: float, z_m: float) -> None:
        if not self._link:
            print(
                f"[MAVLink] (offline) Target request skipped: x={x_m:.2f} y={y_m:.2f} z={z_m:.2f}"
            )
            return
        # Manual navigation should happen in GUIDED.
        self._try_set_mode("GUIDED")
        # Mask all fields except position.
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        timestamp_ms = int(time.time() * 1_000) & 0xFFFFFFFF
        self._link.mav.set_position_target_local_ned_send(
            timestamp_ms,
            MAVLINK_TARGET_SYSTEM or self._link.target_system,
            MAVLINK_TARGET_COMPONENT or self._link.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            x_m,
            y_m,
            z_m,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        print(f"[MAVLink] Commanded: x={x_m:.2f} y={y_m:.2f} z={z_m:.2f}")

    def send_ekf_origin(self, latitude_deg: float, longitude_deg: float, altitude_m: float) -> None:
        if not self._link:
            print(
                f"[MAVLink] (offline) EKF origin skipped: lat={latitude_deg:.7f} lon={longitude_deg:.7f} alt={altitude_m:.1f}"
            )
            return
        try:
            self._link.mav.set_gps_global_origin_send(
                MAVLINK_TARGET_SYSTEM or self._link.target_system,
                int(latitude_deg * 1e7),
                int(longitude_deg * 1e7),
                int(altitude_m * 1000.0),
            )
            print(
                f"[MAVLink] EKF origin -> lat={latitude_deg:.7f} lon={longitude_deg:.7f} alt={altitude_m:.1f} m"
            )
        except AttributeError:
            print("[MAVLink] set_gps_global_origin not available in this pymavlink build.")

    def send_home_position(self, latitude_deg: float, longitude_deg: float, altitude_m: float) -> None:
        if not self._link or mavutil is None:
            print(
                f"[MAVLink] (offline) Home position skipped: lat={latitude_deg:.7f} lon={longitude_deg:.7f} alt={altitude_m:.1f}"
            )
            return
        try:
            self._link.mav.command_long_send(
                MAVLINK_TARGET_SYSTEM or self._link.target_system,
                MAVLINK_TARGET_COMPONENT or self._link.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_HOME,
                0,
                0,
                0,
                0,
                0,
                float(latitude_deg),
                float(longitude_deg),
                float(altitude_m),
            )
            print(
                f"[MAVLink] Home position -> lat={latitude_deg:.7f} lon={longitude_deg:.7f} alt={altitude_m:.1f} m"
            )
        except Exception as exc:
            print(f"[MAVLink] Failed to set home position: {exc}")

    def start_local_position_feed(
        self,
        callback,
        origin_callback=None,
        heartbeat_callback: Optional[Callable[[], None]] = None,
    ) -> None:
        if not self._link:
            return
        self._position_callback = callback
        self._origin_callback = origin_callback
        self._heartbeat_callback = heartbeat_callback
        self._request_vehicle_origin()
        self._request_home_position()

        def worker() -> None:
            print("[MAVLink] LOCAL_POSITION_NED listener running ...")
            while not self._stop_event.is_set():
                if self._pause_event.is_set():
                    self._paused_event.set()
                    time.sleep(0.05)
                    continue
                elif self._paused_event.is_set():
                    self._paused_event.clear()
                try:
                    msg = self._link.recv_match(
                        type=[
                            "LOCAL_POSITION_NED",
                            "GPS_GLOBAL_ORIGIN",
                            "HOME_POSITION",
                            "ATTITUDE",
                            "HEARTBEAT",
                        ],
                        blocking=True,
                        timeout=1,
                    )
                except Exception as exc:  # pragma: no cover
                    print(f"[MAVLink] recv error: {exc}")
                    continue
                if msg is None:
                    continue
                if msg.get_type() == "LOCAL_POSITION_NED":
                    payload = {"x": float(msg.x), "y": float(msg.y), "z": float(msg.z)}
                    if self._position_callback:
                        self._position_callback(payload)
                elif msg.get_type() == "GPS_GLOBAL_ORIGIN" and self._origin_callback:
                    origin_payload = {
                        "lat": msg.latitude / 1e7,
                        "lon": msg.longitude / 1e7,
                        "alt": msg.altitude / 1000.0,
                    }
                    self._origin_callback(origin_payload)
                elif msg.get_type() == "HOME_POSITION":
                    self._home_position = {
                        "lat": msg.latitude / 1e7,
                        "lon": msg.longitude / 1e7,
                        "alt": msg.altitude / 1000.0,
                    }
                elif msg.get_type() == "ATTITUDE" and self._position_callback:
                    try:
                        self._position_callback({"heading": float(msg.yaw)})
                    except Exception as exc:
                        print(f"[MAVLink] Could not forward ATTITUDE data: {exc}")
                elif msg.get_type() == "HEARTBEAT" and self._heartbeat_callback:
                    self._heartbeat_callback()

        if not self._position_thread:
            self._position_thread = threading.Thread(
                target=worker,
                name="mavlink-pos-listener",
                daemon=True,
            )
            self._position_thread.start()

    def _request_vehicle_origin(self) -> None:
        if not self._link:
            return
        target_sys = MAVLINK_TARGET_SYSTEM or self._link.target_system
        target_comp = MAVLINK_TARGET_COMPONENT or self._link.target_component
        try:
            self._link.mav.command_long_send(
                target_sys,
                target_comp,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                0,
                mavutil.mavlink.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN,
                0,
                0,
                0,
                0,
                0,
                0,
            )
            print("[MAVLink] Requested GPS_GLOBAL_ORIGIN message.")
        except Exception as exc:
            print(f"[MAVLink] Could not request GPS_GLOBAL_ORIGIN: {exc}")

    def _request_home_position(self) -> None:
        if not self._link or mavutil is None:
            return
        target_sys = MAVLINK_TARGET_SYSTEM or self._link.target_system
        target_comp = MAVLINK_TARGET_COMPONENT or self._link.target_component
        try:
            self._link.mav.command_long_send(
                target_sys,
                target_comp,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                0,
                mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION,
                0,
                0,
                0,
                0,
                0,
                0,
            )
            print("[MAVLink] Requested HOME_POSITION message.")
        except Exception as exc:
            print(f"[MAVLink] Could not request HOME_POSITION: {exc}")

    def get_home_position(self) -> Optional[dict[str, float]]:
        if self._home_position is None:
            return None
        return dict(self._home_position)

    def _mission_rows_with_home(self, mission_rows: List[MissionRow]) -> List[MissionRow]:
        if not mission_rows:
            return mission_rows
        home = self._home_position
        if home is None:
            seed = mission_rows[0]
            home = {"lat": seed.lat, "lon": seed.lon, "alt": seed.alt}
        home_row = MissionRow("Home", home.get("lat", mission_rows[0].lat), home.get("lon", mission_rows[0].lon), home.get("alt", mission_rows[0].alt))
        return [home_row] + mission_rows

    def _ensure_local_position_stream(self) -> None:
        if not self._link:
            return
        if MAVLINK_LOCAL_POSITION_RATE_HZ <= 0:
            print("[MAVLink] LOCAL_POSITION_NED stream request skipped (rate <= 0).")
            return
        interval_us = max(1, int(1_000_000 / MAVLINK_LOCAL_POSITION_RATE_HZ))
        target_sys = MAVLINK_TARGET_SYSTEM or self._link.target_system
        target_comp = MAVLINK_TARGET_COMPONENT or self._link.target_component
        try:
            self._link.mav.command_long_send(
                target_sys,
                target_comp,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                interval_us,
                0,
                0,
                0,
                0,
                0,
            )
            print(
                "[MAVLink] Requested LOCAL_POSITION_NED @ "
                f"{MAVLINK_LOCAL_POSITION_RATE_HZ:.1f} Hz via MAV_CMD_SET_MESSAGE_INTERVAL."
            )
        except Exception as exc:
            print(f"[MAVLink] Message interval request failed ({exc}); falling back to REQUEST_DATA_STREAM.")
            try:
                self._link.mav.request_data_stream_send(
                    target_sys,
                    target_comp,
                    mavutil.mavlink.MAV_DATA_STREAM_POSITION,
                    int(max(1.0, MAVLINK_LOCAL_POSITION_RATE_HZ)),
                    1,
                )
                print(
                    "[MAVLink] Requested POSITION data stream @ "
                    f"{MAVLINK_LOCAL_POSITION_RATE_HZ:.1f} Hz."
                )
            except Exception as inner_exc:
                print(f"[MAVLink] Could not request LOCAL_POSITION_NED: {inner_exc}")

    def _ensure_attitude_stream(self) -> None:
        if not self._link or mavutil is None:
            return
        target_sys = MAVLINK_TARGET_SYSTEM or self._link.target_system
        target_comp = MAVLINK_TARGET_COMPONENT or self._link.target_component
        try:
            self._link.mav.command_long_send(
                target_sys,
                target_comp,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,
                int(1_000_000 / max(0.1, MAVLINK_LOCAL_POSITION_RATE_HZ)),
                0,
                0,
                0,
                0,
                0,
            )
            print(
                "[MAVLink] Requested ATTITUDE stream @ "
                f"{MAVLINK_LOCAL_POSITION_RATE_HZ:.1f} Hz via MAV_CMD_SET_MESSAGE_INTERVAL."
            )
        except Exception as exc:
            print(f"[MAVLink] Could not request ATTITUDE stream: {exc}")

    def upload_mission(self, mission_rows: List[MissionRow]) -> tuple[bool, str]:
        if not self._link or mavutil is None:
            return False, "[MAVLink] Mission upload unavailable (no connection)."
        if not mission_rows:
            return False, "[MAVLink] Mission upload skipped (no waypoints)."
        target_sys = MAVLINK_TARGET_SYSTEM or self._link.target_system
        target_comp = MAVLINK_TARGET_COMPONENT or self._link.target_component
        payload_rows = self._mission_rows_with_home(mission_rows)
        self._pause_event.set()
        self._paused_event.wait(timeout=2.0)
        try:
            with self._mission_lock:
                self._link.mav.mission_clear_all_send(target_sys, target_comp)
                time.sleep(0.1)
                self._link.mav.mission_count_send(target_sys, target_comp, len(payload_rows))
                items_sent = 0
                while True:
                    msg = self._link.recv_match(
                        type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"],
                        blocking=True,
                        timeout=5,
                    )
                    if msg is None:
                        return False, "[MAVLink] Mission upload timed out (no request)."
                    msg_type = msg.get_type()
                    if msg_type in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
                        seq = int(getattr(msg, "seq", -1))
                        if seq < 0 or seq >= len(payload_rows):
                            return False, f"[MAVLink] Vehicle requested invalid mission seq {seq}."
                        use_int = msg_type == "MISSION_REQUEST_INT"
                        self._send_mission_item(
                            seq,
                            payload_rows[seq],
                            target_sys,
                            target_comp,
                            use_int,
                        )
                        items_sent += 1
                    elif msg_type == "MISSION_ACK":
                        result = getattr(msg, "type", mavutil.mavlink.MAV_MISSION_ACCEPTED)
                        if items_sent < len(payload_rows):
                            # Ignore ACKs that arrive before we finish sending items (likely from mission_clear_all).
                            continue
                        if result == mavutil.mavlink.MAV_MISSION_ACCEPTED:
                            return True, f"Uploaded {len(mission_rows)} mission items successfully."
                        return False, f"[MAVLink] Mission rejected (code {result})."
        except Exception as exc:
            return False, f"[MAVLink] Mission upload failed: {exc}"
        finally:
            self._pause_event.clear()

    def _send_mission_item(
        self,
        seq: int,
        row: MissionRow,
        target_sys: int,
        target_comp: int,
        use_int: bool,
    ) -> None:
        if mavutil is None:
            raise RuntimeError("pymavlink not available")
        link = self._link
        if link is None:
            raise RuntimeError("MAVLink connection unavailable")
        mav: Any = getattr(link, "mav", None)
        if mav is None:
            raise RuntimeError("MAVLink endpoint missing .mav interface")
        command = self._mission_command_for_kind(row.kind)
        params = self._mission_params_for_kind(row.kind, row.alt)
        frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        current_flag = 1 if seq == 0 else 0
        lat = float(row.lat)
        lon = float(row.lon)
        alt = float(row.alt)
        if use_int:
            mav.mission_item_int_send(
                target_sys,
                target_comp,
                seq,
                frame,
                command,
                current_flag,
                1,
                params[0],
                params[1],
                params[2],
                params[3],
                int(lat * 1e7),
                int(lon * 1e7),
                alt,
            )
        else:
            mav.mission_item_send(
                target_sys,
                target_comp,
                seq,
                frame,
                command,
                current_flag,
                1,
                params[0],
                params[1],
                params[2],
                params[3],
                lat,
                lon,
                alt,
            )

    def _mission_command_for_kind(self, kind: str) -> int:
        if mavutil is None:
            raise RuntimeError("pymavlink not available")
        mapping = {
            "Home": mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            "Takeoff": mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            "Waypoint": mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            "Return To Launch": mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            "Land": mavutil.mavlink.MAV_CMD_NAV_LAND,
        }
        return mapping.get(kind, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT)

    def _mission_params_for_kind(self, kind: str, alt: float) -> tuple:
        presets = {
            "Takeoff": (15.0, 0.0, 0.0, 0.0),
            "Waypoint": (0.0, 2.0, 0.0, 0.0),
            "Return To Launch": (0.0, 0.0, 0.0, 0.0),
            "Land": (0.0, 0.0, 0.0, 0.0),
        }
        return presets.get(kind, presets["Waypoint"])

    def send_emergency_stop(self) -> bool:
        if not self._link or mavutil is None:
            print("[MAVLink] Emergency stop unavailable (no connection).")
            return False
        try:
            self._link.mav.command_long_send(
                MAVLINK_TARGET_SYSTEM or self._link.target_system,
                MAVLINK_TARGET_COMPONENT or self._link.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            )
            print("[MAVLink] Emergency stop requested (disarm).")
            return True
        except Exception as exc:
            print(f"[MAVLink] Emergency stop failed: {exc}")
            return False

    def send_land_now(self) -> bool:
        if not self._link or mavutil is None:
            print("[MAVLink] Land command unavailable (no connection).")
            return False
        try:
            self._link.mav.command_long_send(
                MAVLINK_TARGET_SYSTEM or self._link.target_system,
                MAVLINK_TARGET_COMPONENT or self._link.target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0,
                0,
                0,
                0,
                0,
                float("nan"),
                float("nan"),
                float("nan"),
            )
            print("[MAVLink] Land command sent.")
            return True
        except Exception as exc:
            print(f"[MAVLink] Land command failed: {exc}")
            return False

    def send_zero_velocity(self) -> bool:
        if not self._link or mavutil is None:
            print("[MAVLink] Zero-velocity command unavailable (no connection).")
            return False
        # Stop/hold needs GUIDED mode so AUTO missions relinquish control.
        self._try_set_mode("GUIDED")
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        try:
            self._link.mav.set_position_target_local_ned_send(
                int(time.time() * 1_000) & 0xFFFFFFFF,
                MAVLINK_TARGET_SYSTEM or self._link.target_system,
                MAVLINK_TARGET_COMPONENT or self._link.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            )
            print("[MAVLink] Zero-velocity hold sent.")
            return True
        except Exception as exc:
            print(f"[MAVLink] Zero-velocity command failed: {exc}")
            return False

    def send_arm_and_takeoff(self, altitude_m: float) -> bool:
        if not self._link or mavutil is None:
            print("[MAVLink] Takeoff unavailable (no connection).")
            return False
        try:
            self._try_set_mode("GUIDED")
            self._link.mav.command_long_send(
                MAVLINK_TARGET_SYSTEM or self._link.target_system,
                MAVLINK_TARGET_COMPONENT or self._link.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1,
                0,
                0,
                0,
                0,
                0,
                0,
            )
            time.sleep(0.5)
            takeoff_lat = None
            takeoff_lon = None
            takeoff_alt = None
            if self._home_position:
                takeoff_lat = self._home_position.get("lat")
                takeoff_lon = self._home_position.get("lon")
                home_alt = self._home_position.get("alt", FIELD_GEOREF.alt_m)
                takeoff_alt = home_alt + max(0.0, altitude_m)
            else:
                takeoff_lat = FIELD_CENTER_LAT
                takeoff_lon = FIELD_CENTER_LON
                takeoff_alt = FIELD_GEOREF.alt_m + max(0.0, altitude_m)
            self._link.mav.command_long_send(
                MAVLINK_TARGET_SYSTEM or self._link.target_system,
                MAVLINK_TARGET_COMPONENT or self._link.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0,
                0,
                0,
                0,
                0,
                float(takeoff_lat) if takeoff_lat is not None else float("nan"),
                float(takeoff_lon) if takeoff_lon is not None else float("nan"),
                float(takeoff_alt) if takeoff_alt is not None else max(0.0, altitude_m),
            )
            print(f"[MAVLink] Arm + takeoff to {altitude_m:.1f} m commanded.")
            return True
        except Exception as exc:
            print(f"[MAVLink] Arm/Takeoff failed: {exc}")
            return False

    def start_mission(self) -> bool:
        if not self._link or mavutil is None:
            print("[MAVLink] Mission start unavailable (no connection).")
            return False
        try:
            self._try_set_mode("AUTO")
            self._link.mav.command_long_send(
                MAVLINK_TARGET_SYSTEM or self._link.target_system,
                MAVLINK_TARGET_COMPONENT or self._link.target_component,
                mavutil.mavlink.MAV_CMD_MISSION_START,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            )
            print("[MAVLink] Mission start command sent.")
            return True
        except Exception as exc:
            print(f"[MAVLink] Mission start failed: {exc}")
            return False

    @property
    def is_connected(self) -> bool:
        return self._link is not None


class JsonStreamBridge(QtCore.QObject):
    """Converts queued JSON blobs into Qt signals."""

    data_received = QtCore.pyqtSignal(float, float, float)
    headingReceived = QtCore.pyqtSignal(float)
    tagPositionsReceived = QtCore.pyqtSignal(dict)

    def __init__(self, q: queue.Queue, poll_interval_ms: int = DATA_POLL_INTERVAL_MS) -> None:
        super().__init__()
        self._queue = q
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._poll_queue)
        self._timer.setInterval(poll_interval_ms)

    def start(self) -> None:
        self._timer.start()

    def submit(self, payload: Union[str, bytes, dict]) -> None:
        self._queue.put(payload)

    def _poll_queue(self) -> None:
        while True:
            try:
                payload = self._queue.get_nowait()
            except queue.Empty:
                return
            try:
                data = self._normalize(payload)
                heading = data.get("heading")
                if heading is not None and "x" not in data and "y" not in data:
                    try:
                        self.headingReceived.emit(float(heading))
                    except (TypeError, ValueError):
                        print(f"[JSON] Dropped heading payload: {payload}")
                elif heading is not None:
                    # Ignore headings bundled with PSN payloads so MAVLink yaw wins.
                    pass
                tag_payload = self._extract_tag_positions(data)
                if tag_payload:
                    self.tagPositionsReceived.emit(tag_payload)
                if "x" in data and "y" in data:
                    self.data_received.emit(
                        float(data["x"]),
                        float(data["y"]),
                        float(data.get("z", 0.0)),
                    )
            except (ValueError, KeyError) as exc:
                print(f"[JSON] Dropped malformed payload ({exc}): {payload}")

    @staticmethod
    def _normalize(payload: Union[str, bytes, dict]) -> dict:
        if isinstance(payload, dict):
            return payload
        if isinstance(payload, bytes):
            payload = payload.decode("utf-8")
        if isinstance(payload, str):
            return json.loads(payload)
        raise ValueError("Unsupported payload type")

    @staticmethod
    def _extract_tag_positions(data: dict) -> dict:
        def _extract(prefix: str) -> Optional[tuple[float, float]]:
            value = data.get(prefix)
            if isinstance(value, dict):
                try:
                    return float(value.get("x", 0.0)), float(value.get("y", 0.0))
                except (TypeError, ValueError):
                    return None
            x_key = f"{prefix}_x"
            y_key = f"{prefix}_y"
            if x_key in data and y_key in data:
                try:
                    return float(data[x_key]), float(data[y_key])
                except (TypeError, ValueError):
                    return None
            return None

        tags: dict[str, tuple[float, float]] = {}
        tag_i = _extract("tag_i") or _extract("tagI")
        tag_ii = _extract("tag_ii") or _extract("tagII")
        if tag_i:
            tags["tag_i"] = tag_i
        if tag_ii:
            tags["tag_ii"] = tag_ii
        return tags


class _MissionWaypointHandle(QtWidgets.QGraphicsObject):
    moved = QtCore.pyqtSignal(int, float, float)
    clicked = QtCore.pyqtSignal(int)

    def __init__(
        self,
        viewer: "MapViewer",
        row_index: int,
        label_text: str,
        kind: str,
        scene_point: QtCore.QPointF,
        radius: int = 6,
    ) -> None:
        super().__init__()
        self._viewer = viewer
        self._row_index = row_index
        self._kind = kind
        self._radius = radius
        self._normal_brush = QtGui.QBrush(QtGui.QColor("#ffd21f"))
        self._hover_brush = QtGui.QBrush(QtGui.QColor("#ffb347"))
        self._pen = QtGui.QPen(QtGui.QColor("black"), 1)
        self._is_hovered = False
        self._dragged_since_press = False
        self.setAcceptHoverEvents(True)
        self.setCursor(QtCore.Qt.OpenHandCursor)
        self.setFlag(QtWidgets.QGraphicsItem.ItemIsMovable, True)
        self.setFlag(QtWidgets.QGraphicsItem.ItemSendsGeometryChanges, True)
        self.setZValue(2.5)
        self.setPos(scene_point)

        self._label = QtWidgets.QGraphicsSimpleTextItem(label_text, self)
        self._label.setBrush(QtGui.QBrush(QtGui.QColor("black")))
        self._label.setPos(radius * 0.8, -radius * 1.4)
        self._label.setZValue(0)

    def boundingRect(self) -> QtCore.QRectF:
        circle_rect = QtCore.QRectF(-self._radius, -self._radius, self._radius * 2, self._radius * 2)
        label_rect = self._label.mapRectToParent(self._label.boundingRect()) if self._label else circle_rect
        return circle_rect.united(label_rect)

    def paint(self, painter: QtGui.QPainter, option, widget=None) -> None:
        brush = self._hover_brush if self._is_hovered else self._normal_brush
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        painter.setPen(self._pen)
        painter.setBrush(brush)
        painter.drawEllipse(QtCore.QPointF(0, 0), self._radius, self._radius)

    def row_index(self) -> int:
        return self._row_index

    def set_label_text(self, text: str) -> None:
        self.prepareGeometryChange()
        self._label.setText(text)

    def hoverEnterEvent(self, event: QtWidgets.QGraphicsSceneHoverEvent) -> None:
        self._is_hovered = True
        self.setScale(1.2)
        self.update()
        super().hoverEnterEvent(event)

    def hoverLeaveEvent(self, event: QtWidgets.QGraphicsSceneHoverEvent) -> None:
        self._is_hovered = False
        self.setScale(1.0)
        self.update()
        super().hoverLeaveEvent(event)

    def mousePressEvent(self, event: QtWidgets.QGraphicsSceneMouseEvent) -> None:
        if event.button() == QtCore.Qt.LeftButton:
            self._dragged_since_press = False
        self.setCursor(QtCore.Qt.ClosedHandCursor)
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event: QtWidgets.QGraphicsSceneMouseEvent) -> None:
        self.setCursor(QtCore.Qt.OpenHandCursor)
        if event.button() == QtCore.Qt.LeftButton and not self._dragged_since_press:
            self.clicked.emit(self._row_index)
        super().mouseReleaseEvent(event)

    def itemChange(self, change: QtWidgets.QGraphicsItem.GraphicsItemChange, value):
        if change == QtWidgets.QGraphicsItem.ItemPositionChange:
            return self._clamp_to_scene(value)
        if change == QtWidgets.QGraphicsItem.ItemPositionHasChanged:
            self._dragged_since_press = True
            self._notify_moved()
        return super().itemChange(change, value)

    def _clamp_to_scene(self, value: QtCore.QPointF) -> QtCore.QPointF:
        scene_rect = self._viewer.sceneRect()
        x = max(scene_rect.left() + self._radius, min(scene_rect.right() - self._radius, value.x()))
        y = max(scene_rect.top() + self._radius, min(scene_rect.bottom() - self._radius, value.y()))
        return QtCore.QPointF(x, y)

    def _notify_moved(self) -> None:
        scene_point = self.scenePos()
        map_x, map_y = self._viewer._scene_to_map(scene_point)
        lat, lon = FIELD_GEOREF.map_to_latlon(map_x, map_y)
        self.moved.emit(self._row_index, lat, lon)


class MapViewer(QtWidgets.QGraphicsView):
    """Displays the field background, drone position, and handles navigation."""

    positionSelected = QtCore.pyqtSignal(float, float)
    originChanged = QtCore.pyqtSignal(float, float)  # new EKF origin in map coords
    mousePositionChanged = QtCore.pyqtSignal(float, float)  # cursor map coords
    missionWaypointRequested = QtCore.pyqtSignal(float, float)
    missionWaypointMoved = QtCore.pyqtSignal(int, float, float)
    missionWaypointSelected = QtCore.pyqtSignal(int)
    navigationTargetChanged = QtCore.pyqtSignal(float, float)
    navigationTargetCleared = QtCore.pyqtSignal()

    def __init__(self, background_path: Path) -> None:
        scene = QtWidgets.QGraphicsScene()
        super().__init__(scene)
        self.setRenderHints(QtGui.QPainter.Antialiasing | QtGui.QPainter.SmoothPixmapTransform)
        self.setTransformationAnchor(QtWidgets.QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QtWidgets.QGraphicsView.AnchorViewCenter)
        self.setDragMode(QtWidgets.QGraphicsView.NoDrag)
        self.setViewportUpdateMode(QtWidgets.QGraphicsView.FullViewportUpdate)
        self.setMouseTracking(True)

        pixmap = QtGui.QPixmap(str(background_path))
        if pixmap.isNull():
            pixmap = self._placeholder_pixmap()
            print(f"[Viewer] Could not load {background_path}, using placeholder field.")
        self._pixmap_item = scene.addPixmap(pixmap)
        self._pixmap_item.setZValue(-1)

        self._px_per_meter_x = pixmap.width() / MAP_WIDTH_METERS
        self._px_per_meter_y = pixmap.height() / MAP_HEIGHT_METERS
        if not math.isclose(self._px_per_meter_x, self._px_per_meter_y, rel_tol=0.05):
            print(
                "[Viewer] Warning: stadium.png aspect ratio differs from 40x20 m (grid will stretch)."
            )

        self._scene_center = QtCore.QPointF(pixmap.width() / 2.0, pixmap.height() / 2.0)
        self._ekf_origin_map = QtCore.QPointF(0.0, 0.0)
        self._canvas_bounds = (
            -MAP_WIDTH_METERS / 2.0,
            MAP_WIDTH_METERS / 2.0,
            -MAP_HEIGHT_METERS / 2.0,
            MAP_HEIGHT_METERS / 2.0,
        )
        self._map_bounds = self._canvas_bounds
        self._local_to_map_matrix = ((0.0, 1.0), (1.0, 0.0))
        self._local_to_map_inverse = self._invert_matrix(self._local_to_map_matrix)

        self._grid_lines: list[tuple[str, float, QtWidgets.QGraphicsLineItem]] = []
        self._build_grid(scene)

        self._drone_item = QtWidgets.QGraphicsEllipseItem(
            -DRONE_DOT_RADIUS_PX,
            -DRONE_DOT_RADIUS_PX,
            DRONE_DOT_RADIUS_PX * 2,
            DRONE_DOT_RADIUS_PX * 2,
        )
        drone_color = QtGui.QColor("#ff3333")
        drone_color.setAlpha(200)
        self._drone_item.setBrush(QtGui.QBrush(drone_color))
        self._drone_item.setPen(QtGui.QPen(QtGui.QColor("black"), 1))
        self._drone_item.setOpacity(0.9)
        self._drone_item.setZValue(10)
        scene.addItem(self._drone_item)
        heading_pen = QtGui.QPen(QtGui.QColor("#ffe05c"), 2)
        heading_pen.setCosmetic(True)
        self._drone_heading_item = QtWidgets.QGraphicsLineItem(
            0,
            0,
            DRONE_HEADING_LENGTH_PX,
            0,
            self._drone_item,
        )
        self._drone_heading_item.setPen(heading_pen)
        self._drone_heading_item.setZValue(1)
        self._drone_heading_item.setVisible(False)
        target_pen = QtGui.QPen(QtGui.QColor("#00ffb2"), 2)
        target_pen.setCosmetic(True)
        self._target_marker = QtWidgets.QGraphicsEllipseItem(
            -TARGET_MARKER_RADIUS_PX,
            -TARGET_MARKER_RADIUS_PX,
            TARGET_MARKER_RADIUS_PX * 2,
            TARGET_MARKER_RADIUS_PX * 2,
        )
        self._target_marker.setPen(target_pen)
        self._target_marker.setBrush(QtGui.QBrush(QtCore.Qt.NoBrush))
        self._target_marker.setZValue(1.1)
        self._target_marker.setVisible(False)
        scene.addItem(self._target_marker)
        self._drone_local_position = (0.0, 0.0, 0.0)
        self._drone_map_position = (0.0, 0.0, 0.0)
        self._drone_heading_deg: Optional[float] = None
        self._navigation_target_map: Optional[tuple[float, float]] = None
        tag_i_color = QtGui.QColor("#2196f3")
        tag_ii_color = QtGui.QColor("#e040fb")
        self._tag_markers = {
            "tag_i": _TagMarker("I", tag_i_color),
            "tag_ii": _TagMarker("II", tag_ii_color),
        }
        for marker in self._tag_markers.values():
            scene.addItem(marker)
            marker.setVisible(False)
        tag_pen = QtGui.QPen(QtGui.QColor("#fffb00"), 2)
        tag_pen.setCosmetic(True)
        self._tag_heading_line = QtWidgets.QGraphicsLineItem()
        self._tag_heading_line.setPen(tag_pen)
        self._tag_heading_line.setZValue(2.8)
        self._tag_heading_line.setVisible(False)
        scene.addItem(self._tag_heading_line)
        self._tag_heading_deg: Optional[float] = None
        self._tag_map_positions: dict[str, tuple[float, float]] = {}
        self._apply_drone_scene_pos()

        self._mission_handles: dict[int, _MissionWaypointHandle] = {}
        self._mission_order: list[int] = []
        self._mission_overlay_rows: dict[int, dict[str, Any]] = {}
        self._mission_path_item: Optional[QtWidgets.QGraphicsPathItem] = None

        self._panning = False
        self._pan_start = QtCore.QPoint()
        self._zoom_level = 0
        self.setSceneRect(self._pixmap_item.boundingRect())

    # --- Interaction handlers ------------------------------------------------
    def mousePressEvent(self, event: QtGui.QMouseEvent) -> None:
        def _mission_handle_from_item(item: Optional[QtWidgets.QGraphicsItem]) -> Optional[_MissionWaypointHandle]:
            while item is not None and not isinstance(item, _MissionWaypointHandle):
                item = item.parentItem()
            return item

        if event.button() == QtCore.Qt.LeftButton:
            item = self.itemAt(event.pos())
            if _mission_handle_from_item(item):
                super().mousePressEvent(event)
                return
        if event.button() == QtCore.Qt.MiddleButton:
            self._panning = True
            self._pan_start = event.pos()
            self.setCursor(QtCore.Qt.ClosedHandCursor)
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event: QtGui.QMouseEvent) -> None:
        scene_pos = self.mapToScene(event.pos())
        map_x, map_y = self._scene_to_map(scene_pos)
        self.mousePositionChanged.emit(map_x, map_y)
        if self._panning:
            delta = event.pos() - self._pan_start
            self._pan_start = event.pos()
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - delta.x())
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - delta.y())
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event: QtGui.QMouseEvent) -> None:
        if self._panning and event.button() == QtCore.Qt.MiddleButton:
            self._panning = False
            self.setCursor(QtCore.Qt.ArrowCursor)
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event: QtGui.QWheelEvent) -> None:
        zoom_factor = 1.25 if event.angleDelta().y() > 0 else 0.8
        self.scale(zoom_factor, zoom_factor)
        event.accept()

    def contextMenuEvent(self, event: QtGui.QContextMenuEvent) -> None:
        scene_pos = self.mapToScene(event.pos())
        menu = QtWidgets.QMenu(self)
        set_origin_action = menu.addAction("Set Origin Here")
        goto_action = menu.addAction("Go Here")
        waypoint_action = menu.addAction("Add Mission Waypoint Here")
        chosen = menu.exec_(event.globalPos())
        if chosen is set_origin_action:
            self.set_origin_at_scene_point(scene_pos)
            event.accept()
            return
        if chosen is goto_action:
            map_x, map_y = self._scene_to_map(scene_pos)
            map_x, map_y = self._clamp_map_coords(map_x, map_y)
            x_m, y_m = self.map_to_local(map_x, map_y)
            self.positionSelected.emit(x_m, y_m)
            event.accept()
            return
        if chosen is waypoint_action:
            map_x, map_y = self._scene_to_map(scene_pos)
            map_x, map_y = self._clamp_map_coords(map_x, map_y)
            x_m, y_m = self.map_to_local(map_x, map_y)
            self.missionWaypointRequested.emit(x_m, y_m)
            event.accept()
            return
        super().contextMenuEvent(event)

    def _placeholder_pixmap(self) -> QtGui.QPixmap:
        img = QtGui.QImage(2000, 1000, QtGui.QImage.Format_RGB32)
        img.fill(QtGui.QColor("#2a7f2a"))
        # Intentionally left blank (no field markings) so grid dominates the view.
        return QtGui.QPixmap.fromImage(img)

    def update_drone_position(self, x_m: float, y_m: float, z_m: float) -> None:
        self._drone_local_position = (x_m, y_m, z_m)
        self._apply_drone_scene_pos()

    def update_drone_heading(self, yaw_rad: float) -> None:
        heading_deg = (math.degrees(yaw_rad) + 360.0) % 360.0
        self._drone_heading_deg = heading_deg
        self._drone_heading_item.setVisible(True)
        # Heading 0 deg points north; rotate graphic so zero aligns with +Y (up).
        self._drone_heading_item.setRotation((90.0 - heading_deg) % 360.0)
        self.scene().update()

    def _map_to_scene(self, x_map: float, y_map: float) -> QtCore.QPointF:
        px = self._scene_center.x() + (x_map * self._px_per_meter_x)
        py = self._scene_center.y() - (y_map * self._px_per_meter_y)
        return QtCore.QPointF(px, py)

    def _scene_to_map(self, point: QtCore.QPointF) -> tuple[float, float]:
        dx = (point.x() - self._scene_center.x()) / self._px_per_meter_x
        dy = (self._scene_center.y() - point.y()) / self._px_per_meter_y
        return dx, dy

    def _clamp_map_coords(self, map_x: float, map_y: float) -> tuple[float, float]:
        x_min, x_max, y_min, y_max = self._map_bounds
        clamped_x = max(x_min, min(x_max, map_x))
        clamped_y = max(y_min, min(y_max, map_y))
        return clamped_x, clamped_y

    def local_to_map(self, x_local: float, y_local: float) -> tuple[float, float]:
        # Apply affine transform so calibration can rotate/scale local coordinates.
        a11, a12 = self._local_to_map_matrix[0]
        a21, a22 = self._local_to_map_matrix[1]
        map_x = self._ekf_origin_map.x() + (a11 * x_local + a12 * y_local)
        map_y = self._ekf_origin_map.y() + (a21 * x_local + a22 * y_local)
        return map_x, map_y

    def map_to_local(self, x_map: float, y_map: float) -> tuple[float, float]:
        dx = x_map - self._ekf_origin_map.x()
        dy = y_map - self._ekf_origin_map.y()
        b11, b12 = self._local_to_map_inverse[0]
        b21, b22 = self._local_to_map_inverse[1]
        x_local = b11 * dx + b12 * dy
        y_local = b21 * dx + b22 * dy
        return x_local, y_local

    @staticmethod
    def _invert_matrix(matrix: tuple[tuple[float, float], tuple[float, float]]) -> tuple[tuple[float, float], tuple[float, float]]:
        (a11, a12), (a21, a22) = matrix
        det = a11 * a22 - a12 * a21
        if abs(det) < 1e-9:
            raise ValueError("Transform matrix is singular; calibration invalid.")
        inv_det = 1.0 / det
        return (
            (a22 * inv_det, -a12 * inv_det),
            (-a21 * inv_det, a11 * inv_det),
        )

    def scene_to_local(self, point: QtCore.QPointF) -> tuple[float, float]:
        map_x, map_y = self._scene_to_map(point)
        return self.map_to_local(map_x, map_y)

    def set_origin_map_coords(self, map_x: float, map_y: float, notify: bool = True) -> None:
        self._ekf_origin_map = QtCore.QPointF(map_x, map_y)
        self._apply_drone_scene_pos()
        if notify:
            self.originChanged.emit(map_x, map_y)

    def set_origin_at_scene_point(self, scene_point: QtCore.QPointF) -> None:
        raw_x, raw_y = self._scene_to_map(scene_point)
        self.set_origin_map_coords(raw_x, raw_y, notify=True)

    def _apply_drone_scene_pos(self) -> None:
        map_x, map_y = self.local_to_map(
            self._drone_local_position[0],
            self._drone_local_position[1],
        )
        self._drone_map_position = (map_x, map_y, self._drone_local_position[2])
        scene_pos = self._map_to_scene(map_x, map_y)
        self._drone_item.setPos(scene_pos)
        self.scene().update()
        self.viewport().update()

    def get_drone_map_position(self) -> tuple[float, float, float]:
        return self._drone_map_position

    def get_drone_local_position(self) -> tuple[float, float, float]:
        return self._drone_local_position

    def get_drone_heading_deg(self) -> Optional[float]:
        return self._drone_heading_deg

    def get_origin_map_coords(self) -> tuple[float, float]:
        return self._ekf_origin_map.x(), self._ekf_origin_map.y()

    def get_map_bounds(self) -> tuple[float, float, float, float]:
        return self._map_bounds

    def get_canvas_bounds(self) -> tuple[float, float, float, float]:
        return self._canvas_bounds

    def set_local_to_map_transform(
        self,
        matrix: tuple[tuple[float, float], tuple[float, float]],
        offset: tuple[float, float],
    ) -> bool:
        try:
            inverse = self._invert_matrix(matrix)
        except ValueError:
            return False
        self._local_to_map_matrix = matrix
        self._local_to_map_inverse = inverse
        self._ekf_origin_map = QtCore.QPointF(offset[0], offset[1])
        self._apply_drone_scene_pos()
        return True

    def update_stage_bounds(
        self,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
    ) -> bool:
        if x_min >= x_max or y_min >= y_max:
            return False
        self._map_bounds = (x_min, x_max, y_min, y_max)
        self._refresh_mission_path()
        return True

    def get_tag_heading_deg(self) -> Optional[float]:
        return self._tag_heading_deg

    def get_tag_map_positions(self) -> dict[str, tuple[float, float]]:
        return dict(self._tag_map_positions)

    def get_navigation_target_map(self) -> Optional[tuple[float, float]]:
        return self._navigation_target_map

    def clear_navigation_target(self) -> None:
        self._navigation_target_map = None
        self._target_marker.setVisible(False)
        self.navigationTargetCleared.emit()

    def set_navigation_target(self, map_x: float, map_y: float) -> None:
        map_x, map_y = self._clamp_map_coords(map_x, map_y)
        self._navigation_target_map = (map_x, map_y)
        scene_point = self._map_to_scene(map_x, map_y)
        self._target_marker.setPos(scene_point)
        self._target_marker.setVisible(True)
        self.navigationTargetChanged.emit(map_x, map_y)

    def update_tag_positions(
        self,
        tag_i: Optional[tuple[float, float]],
        tag_ii: Optional[tuple[float, float]],
    ) -> None:
        self._tag_map_positions.clear()
        for key, value in (("tag_i", tag_i), ("tag_ii", tag_ii)):
            marker = self._tag_markers.get(key)
            if marker is None:
                continue
            if value is None:
                marker.setVisible(False)
                continue
            map_x, map_y = self.local_to_map(value[0], value[1])
            scene_point = self._map_to_scene(map_x, map_y)
            marker.setPos(scene_point)
            marker.setVisible(True)
            self._tag_map_positions[key] = (map_x, map_y)
        if tag_i and tag_ii:
            start_scene = self._map_to_scene(*self.local_to_map(tag_i[0], tag_i[1]))
            end_scene = self._map_to_scene(*self.local_to_map(tag_ii[0], tag_ii[1]))
            self._tag_heading_line.setLine(
                start_scene.x(),
                start_scene.y(),
                end_scene.x(),
                end_scene.y(),
            )
            self._tag_heading_line.setVisible(True)
            heading_rad = math.atan2(tag_ii[1] - tag_i[1], tag_ii[0] - tag_i[0])
            self._tag_heading_deg = (math.degrees(heading_rad) + 360.0) % 360.0
        else:
            self._tag_heading_line.setVisible(False)
            self._tag_heading_deg = None

    def _build_grid(self, scene: QtWidgets.QGraphicsScene) -> None:
        minor_pen = QtGui.QPen(QtGui.QColor(255, 255, 255, 60), 0)
        major_pen = QtGui.QPen(QtGui.QColor(255, 255, 255, 160), 0)
        half_w = MAP_WIDTH_METERS / 2.0
        half_h = MAP_HEIGHT_METERS / 2.0

        major_step = max(1, int(round(GRID_MAJOR_EVERY / GRID_SPACING_METERS)))
        vertical_lines = int(round(MAP_WIDTH_METERS / GRID_SPACING_METERS)) + 1
        for idx in range(vertical_lines):
            value = -half_w + idx * GRID_SPACING_METERS
            value = round(value, 6)
            is_major = (
                abs(int(round(value / GRID_SPACING_METERS))) % major_step == 0
            )
            pen = major_pen if is_major else minor_pen
            line = scene.addLine(0, 0, 0, 0, pen)
            line.setZValue(0)
            self._grid_lines.append(("vertical", value, line))

        horizontal_lines = int(round(MAP_HEIGHT_METERS / GRID_SPACING_METERS)) + 1
        for idx in range(horizontal_lines):
            value = -half_h + idx * GRID_SPACING_METERS
            value = round(value, 6)
            is_major = (
                abs(int(round(value / GRID_SPACING_METERS))) % major_step == 0
            )
            pen = major_pen if is_major else minor_pen
            line = scene.addLine(0, 0, 0, 0, pen)
            line.setZValue(0)
            self._grid_lines.append(("horizontal", value, line))

        self._refresh_grid()

    def _refresh_grid(self) -> None:
        half_w = MAP_WIDTH_METERS / 2.0
        half_h = MAP_HEIGHT_METERS / 2.0
        for orientation, value, item in self._grid_lines:
            if orientation == "vertical":
                top = self._map_to_scene(value, half_h)
                bottom = self._map_to_scene(value, -half_h)
                item.setLine(top.x(), top.y(), bottom.x(), bottom.y())
            else:
                left = self._map_to_scene(-half_w, value)
                right = self._map_to_scene(half_w, value)
                item.setLine(left.x(), left.y(), right.x(), right.y())

    def _clear_mission_overlays(self) -> None:
        scene = self.scene()
        if scene is None:
            return
        for handle in self._mission_handles.values():
            scene.removeItem(handle)
        self._mission_handles.clear()
        self._mission_order.clear()
        self._mission_overlay_rows.clear()
        if self._mission_path_item is not None:
            scene.removeItem(self._mission_path_item)
            self._mission_path_item = None

    def set_mission_waypoints(self, waypoints: list[dict[str, Any]]) -> None:
        self._clear_mission_overlays()
        if not waypoints:
            return
        scene = self.scene()
        if scene is None:
            return
        path_pen = QtGui.QPen(QtGui.QColor("#00d7ff"), 2)
        path_pen.setCosmetic(True)
        self._mission_path_item = scene.addPath(QtGui.QPainterPath(), path_pen)
        if self._mission_path_item is not None:
            self._mission_path_item.setZValue(1.5)

        for entry in waypoints:
            row_index = entry.get("row")
            if row_index is None:
                continue
            map_x = entry.get("map_x", 0.0)
            map_y = entry.get("map_y", 0.0)
            scene_point = self._map_to_scene(map_x, map_y)
            label_text = str(entry.get("label", row_index + 1))
            kind = entry.get("kind", "Waypoint")
            handle = _MissionWaypointHandle(self, row_index, label_text, kind, scene_point)
            handle.moved.connect(self._handle_waypoint_handle_moved)
            handle.clicked.connect(self._handle_waypoint_handle_clicked)
            scene.addItem(handle)
            handle.setToolTip(f"{label_text}. {kind}")
            self._mission_handles[row_index] = handle
            self._mission_overlay_rows[row_index] = {
                "map_x": map_x,
                "map_y": map_y,
                "kind": kind,
                "label": label_text,
            }
            self._mission_order.append(row_index)
        self._refresh_mission_path()

    def _refresh_mission_path(self) -> None:
        if not self._mission_path_item:
            return
        path = QtGui.QPainterPath()
        first_point = True
        for row_index in self._mission_order:
            entry = self._mission_overlay_rows.get(row_index)
            if not entry:
                continue
            scene_point = self._map_to_scene(entry["map_x"], entry["map_y"])
            if first_point:
                path.moveTo(scene_point)
                first_point = False
            else:
                path.lineTo(scene_point)
        self._mission_path_item.setPath(path)

    def _handle_waypoint_handle_moved(self, row_index: int, lat: float, lon: float) -> None:
        if row_index not in self._mission_handles:
            return
        map_x, map_y = FIELD_GEOREF.latlon_to_map(lat, lon)
        entry = self._mission_overlay_rows.get(row_index)
        if entry is not None:
            entry["map_x"] = map_x
            entry["map_y"] = map_y
        self._refresh_mission_path()
        self.missionWaypointMoved.emit(row_index, lat, lon)

    def _handle_waypoint_handle_clicked(self, row_index: int) -> None:
        if row_index not in self._mission_handles:
            return
        self.missionWaypointSelected.emit(row_index)


class _TagMarker(QtWidgets.QGraphicsEllipseItem):
    def __init__(self, label: str, color: QtGui.QColor) -> None:
        size = TAG_MARKER_SIZE_PX
        super().__init__(-size / 2, -size / 2, size, size)
        self.setBrush(QtGui.QBrush(color))
        pen = QtGui.QPen(QtGui.QColor("black"))
        pen.setWidthF(1.0)
        self.setPen(pen)
        self.setZValue(3.0)
        self._label = QtWidgets.QGraphicsSimpleTextItem(label, self)
        self._label.setBrush(QtGui.QBrush(QtGui.QColor("white")))
        self._label.setPos(size * 0.6, -size * 0.8)
        self._label.setZValue(0)


class MissionPlanWidget(QtWidgets.QWidget):
    missionUploadRequested = QtCore.pyqtSignal(list)
    missionExecuteRequested = QtCore.pyqtSignal()
    statusMessage = QtCore.pyqtSignal(str)
    rowsChanged = QtCore.pyqtSignal()

    def __init__(self, default_lat: float, default_lon: float, default_alt: float) -> None:
        super().__init__()
        self._default_lat = default_lat
        self._default_lon = default_lon
        self._default_alt = default_alt
        self._change_blockers = 0
        self._map_bounds = (
            -MAP_WIDTH_METERS / 2.0,
            MAP_WIDTH_METERS / 2.0,
            -MAP_HEIGHT_METERS / 2.0,
            MAP_HEIGHT_METERS / 2.0,
        )
        self._build_ui()

    def _build_ui(self) -> None:
        layout = QtWidgets.QVBoxLayout(self)
        intro = QtWidgets.QLabel(
            "Plan autonomous missions similar to Mission Planner's Plan tab. "
            "Add commands, edit values directly in the table, then save, open, or upload to ArduPilot."
        )
        intro.setWordWrap(True)
        layout.addWidget(intro)

        control_row = QtWidgets.QHBoxLayout()
        self._add_takeoff_btn = QtWidgets.QPushButton("Add Takeoff")
        self._add_wp_btn = QtWidgets.QPushButton("Add Waypoint")
        self._add_rtl_btn = QtWidgets.QPushButton("Add RTL")
        self._add_land_btn = QtWidgets.QPushButton("Add Land")
        self._remove_btn = QtWidgets.QPushButton("Remove Selected")
        self._move_up_btn = QtWidgets.QPushButton("Move Up")
        self._move_down_btn = QtWidgets.QPushButton("Move Down")
        for btn in (
            self._add_takeoff_btn,
            self._add_wp_btn,
            self._add_rtl_btn,
            self._add_land_btn,
            self._remove_btn,
            self._move_up_btn,
            self._move_down_btn,
        ):
            control_row.addWidget(btn)
        control_row.addStretch(1)
        layout.addLayout(control_row)

        self.table = QtWidgets.QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["Type", "X (m)", "Y (m)", "Alt (m)"])
        self.table.verticalHeader().setVisible(True)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeToContents)
        for col in range(1, 4):
            header.setSectionResizeMode(col, QtWidgets.QHeaderView.Stretch)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(
            QtWidgets.QAbstractItemView.DoubleClicked | QtWidgets.QAbstractItemView.SelectedClicked
        )
        self.table.itemChanged.connect(self._handle_table_item_changed)
        layout.addWidget(self.table)

        file_row = QtWidgets.QHBoxLayout()
        self._open_btn = QtWidgets.QPushButton("Open…")
        self._save_btn = QtWidgets.QPushButton("Save…")
        self._upload_btn = QtWidgets.QPushButton("Upload to Vehicle")
        self._execute_btn = QtWidgets.QPushButton("Execute Mission")
        for btn in (self._open_btn, self._save_btn, self._upload_btn, self._execute_btn):
            file_row.addWidget(btn)
        file_row.addStretch(1)
        layout.addLayout(file_row)

        self._add_takeoff_btn.clicked.connect(lambda: self._add_row("Takeoff"))
        self._add_wp_btn.clicked.connect(lambda: self._add_row("Waypoint"))
        self._add_rtl_btn.clicked.connect(lambda: self._add_row("Return To Launch"))
        self._add_land_btn.clicked.connect(lambda: self._add_row("Land"))
        self._remove_btn.clicked.connect(self._remove_selected)
        self._move_up_btn.clicked.connect(lambda: self._move_selected(-1))
        self._move_down_btn.clicked.connect(lambda: self._move_selected(1))
        self._save_btn.clicked.connect(self._save_mission)
        self._open_btn.clicked.connect(self._open_mission)
        self._upload_btn.clicked.connect(self._emit_upload)
        self._execute_btn.clicked.connect(self._emit_execute)
        selection_model = self.table.selectionModel()
        if selection_model:
            selection_model.selectionChanged.connect(self._update_button_states)
        self._update_button_states()

    def set_map_bounds(self, x_min: float, x_max: float, y_min: float, y_max: float) -> None:
        if x_min >= x_max or y_min >= y_max:
            return
        self._map_bounds = (x_min, x_max, y_min, y_max)

    def _clamp_map_axis(self, value: float, axis: str) -> float:
        x_min, x_max, y_min, y_max = self._map_bounds
        if axis == "x":
            return max(x_min, min(x_max, value))
        return max(y_min, min(y_max, value))

    def _latlon_to_map(self, lat: float, lon: float) -> tuple[float, float]:
        try:
            map_x, map_y = FIELD_GEOREF.latlon_to_map(lat, lon)
        except Exception:
            map_x, map_y = 0.0, 0.0
        return self._clamp_map_axis(map_x, "x"), self._clamp_map_axis(map_y, "y")

    def _map_to_latlon(self, map_x: float, map_y: float) -> tuple[float, float]:
        map_x = self._clamp_map_axis(map_x, "x")
        map_y = self._clamp_map_axis(map_y, "y")
        try:
            return FIELD_GEOREF.map_to_latlon(map_x, map_y)
        except Exception as exc:
            raise ValueError(
                f"Cannot convert map coords ({map_x:.2f}, {map_y:.2f}) to lat/lon: {exc}"
            )

    @contextmanager
    def _suspend_change_signals(self):
        self._change_blockers += 1
        try:
            yield
        finally:
            self._change_blockers = max(0, self._change_blockers - 1)

    def _emit_rows_changed(self) -> None:
        if self._change_blockers == 0:
            self.rowsChanged.emit()

    def _handle_table_item_changed(self, _item: QtWidgets.QTableWidgetItem) -> None:
        if _item is None:
            return
        self._sanitize_numeric_cell(_item.row(), _item.column())
        self._emit_rows_changed()

    def _handle_combo_changed(self, _value: str) -> None:
        self._emit_rows_changed()

    def _sanitize_numeric_cell(self, row: int, column: int) -> None:
        if column not in (1, 2, 3):
            return
        item = self.table.item(row, column)
        if item is None:
            return
        raw = item.text().strip()
        if not raw:
            return
        normalized = raw.replace(",", ".")
        try:
            value = float(normalized)
        except ValueError:
            self.statusMessage.emit(f"Row {row}: invalid number '{raw}', reverting.")
            with self._suspend_change_signals():
                fallback = 0.0 if column in (1, 2) else self._default_alt
                self._set_numeric_cell(row, column, fallback)
            return
        if column == 1:
            value = self._clamp_map_axis(value, "x")
            decimals = 2
        elif column == 2:
            value = self._clamp_map_axis(value, "y")
            decimals = 2
        else:
            decimals = 2
        with self._suspend_change_signals():
            self._set_numeric_cell(row, column, value, decimals=decimals)

    def _add_row(
        self,
        kind: str,
        preset: Optional[MissionRow] = None,
        notify: bool = True,
        emit_change: bool = True,
    ) -> None:
        data = preset or MissionRow(kind, self._default_lat, self._default_lon, self._default_alt)
        lat = max(FIELD_LAT_MIN, min(FIELD_LAT_MAX, data.lat))
        lon = max(FIELD_LON_MIN, min(FIELD_LON_MAX, data.lon))
        alt = data.alt
        map_x, map_y = self._latlon_to_map(lat, lon)
        row = self.table.rowCount()
        with self._suspend_change_signals():
            self.table.insertRow(row)
            combo = QtWidgets.QComboBox()
            combo.addItems(MISSION_TYPE_CHOICES)
            combo.setCurrentText(data.kind if data.kind in MISSION_TYPE_CHOICES else "Waypoint")
            combo.currentTextChanged.connect(self._handle_combo_changed)
            self.table.setCellWidget(row, 0, combo)
            self._set_numeric_cell(row, 1, map_x, decimals=2)
            self._set_numeric_cell(row, 2, map_y, decimals=2)
            self._set_numeric_cell(row, 3, alt, decimals=2)
        self._refresh_row_headers()
        self.table.selectRow(row)
        if notify:
            self.statusMessage.emit(f"Added {data.kind} command at row {row}.")
        self._update_button_states()
        if emit_change:
            self._emit_rows_changed()

    def _set_numeric_cell(self, row: int, column: int, value: float, decimals: Optional[int] = None) -> None:
        if decimals is None:
            decimals = 2
        text = f"{float(value):.{decimals}f}"
        item = self.table.item(row, column)
        if item is None:
            item = QtWidgets.QTableWidgetItem()
            self.table.setItem(row, column, item)
        item.setData(QtCore.Qt.EditRole, float(value))
        item.setText(text)

    def _refresh_row_headers(self) -> None:
        for idx in range(self.table.rowCount()):
            header_item = QtWidgets.QTableWidgetItem(str(idx))
            self.table.setVerticalHeaderItem(idx, header_item)

    def _selected_row(self) -> Optional[int]:
        selection_model = self.table.selectionModel()
        if not selection_model:
            return None
        rows = selection_model.selectedRows()
        return rows[0].row() if rows else None

    def _remove_selected(self) -> None:
        row = self._selected_row()
        if row is None:
            return
        with self._suspend_change_signals():
            self.table.removeRow(row)
        self._refresh_row_headers()
        self.statusMessage.emit(f"Removed row {row}.")
        self._update_button_states()
        self._emit_rows_changed()

    def _move_selected(self, delta: int) -> None:
        row = self._selected_row()
        if row is None:
            return
        new_row = row + delta
        if new_row < 0 or new_row >= self.table.rowCount():
            return
        rows = self.collect_rows()
        rows[row], rows[new_row] = rows[new_row], rows[row]
        self.set_rows(rows)
        self.table.selectRow(new_row)
        self.statusMessage.emit(f"Moved row {row} to position {new_row}.")

    def _update_button_states(self) -> None:
        has_rows = self.table.rowCount() > 0
        row = self._selected_row()
        self._remove_btn.setEnabled(row is not None)
        self._move_up_btn.setEnabled(row is not None and row > 0)
        self._move_down_btn.setEnabled(row is not None and row < self.table.rowCount() - 1)
        self._save_btn.setEnabled(has_rows)
        self._upload_btn.setEnabled(has_rows)
        self._execute_btn.setEnabled(has_rows)

    def set_rows(self, rows: List[MissionRow]) -> None:
        with self._suspend_change_signals():
            self.table.setRowCount(0)
            for row in rows:
                self._add_row(row.kind, preset=row, notify=False, emit_change=False)
        self._refresh_row_headers()
        self._update_button_states()
        self._emit_rows_changed()

    def collect_rows(self) -> List[MissionRow]:
        collected: List[MissionRow] = []
        for row in range(self.table.rowCount()):
            combo = self.table.cellWidget(row, 0)
            kind = combo.currentText() if isinstance(combo, QtWidgets.QComboBox) else "Waypoint"
            map_x = self._cell_float(row, 1)
            map_y = self._cell_float(row, 2)
            alt = self._cell_float(row, 3)
            lat, lon = self._map_to_latlon(map_x, map_y)
            collected.append(MissionRow(kind, lat, lon, alt))
        return collected

    def _cell_float(self, row: int, column: int) -> float:
        item = self.table.item(row, column)
        if item is None:
            raise ValueError(f"Row {row} column {column} has no value.")
        text = item.text().strip()
        if not text:
            raise ValueError(f"Row {row} column {column} is empty.")
        normalized = text.replace(",", ".")
        try:
            return float(normalized)
        except ValueError as exc:
            raise ValueError(f"Row {row} column {column} has invalid number '{text}'.") from exc

    def _save_mission(self) -> None:
        try:
            rows = self.collect_rows()
        except ValueError as exc:
            self.statusMessage.emit(str(exc))
            return
        if not rows:
            self.statusMessage.emit("Nothing to save.")
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            "Save Mission",
            str(PROJECT_ROOT / "missions.json"),
            "Mission Files (*.json);;All Files (*.*)",
        )
        if not path:
            return
        serializable = [row.__dict__ for row in rows]
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(serializable, handle, indent=2)
        self.statusMessage.emit(f"Mission saved to {path}.")

    def _open_mission(self) -> None:
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Open Mission",
            str(PROJECT_ROOT),
            "Mission Files (*.json);;All Files (*.*)",
        )
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as handle:
                payload = json.load(handle)
            rows = [MissionRow(**entry) for entry in payload]
        except (OSError, ValueError, TypeError) as exc:
            self.statusMessage.emit(f"Failed to open mission: {exc}")
            return
        self.set_rows(rows)
        self.statusMessage.emit(f"Loaded mission from {path}.")

    def _emit_upload(self) -> None:
        try:
            rows = self.collect_rows()
        except ValueError as exc:
            self.statusMessage.emit(str(exc))
            return
        if not rows:
            self.statusMessage.emit("Add at least one mission item before uploading.")
            return
        self.missionUploadRequested.emit(rows)

    def _emit_execute(self) -> None:
        self.missionExecuteRequested.emit()

    def add_waypoint(self, lat: float, lon: float, alt: Optional[float] = None, kind: str = "Waypoint") -> None:
        mission_row = MissionRow(kind, lat, lon, alt if alt is not None else self._default_alt)
        self._add_row(kind, preset=mission_row, notify=True)

    def try_collect_rows(self) -> Optional[List[MissionRow]]:
        try:
            return self.collect_rows()
        except ValueError:
            return None

    def update_row_coordinates(
        self,
        row: int,
        lat: float,
        lon: float,
        emit_change: bool = True,
    ) -> None:
        if row < 0 or row >= self.table.rowCount():
            return
        map_x, map_y = self._latlon_to_map(lat, lon)
        with self._suspend_change_signals():
            self._set_numeric_cell(row, 1, map_x, decimals=2)
            self._set_numeric_cell(row, 2, map_y, decimals=2)
        if emit_change:
            self._emit_rows_changed()

    def select_row(self, row: int) -> None:
        if row < 0 or row >= self.table.rowCount():
            return
        self.table.selectRow(row)
        item = self.table.item(row, 1)
        if item is not None:
            self.table.scrollToItem(item, QtWidgets.QAbstractItemView.PositionAtCenter)


class CalibrationWizard(QtWidgets.QDialog):
    stepRequested = QtCore.pyqtSignal(int)

    def __init__(self, steps: list[str], parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__(parent)
        self._steps = steps
        self._index = 0
        self.setWindowTitle("Stage Calibration")
        self.setModal(True)

        self._instruction_label = QtWidgets.QLabel()
        self._instruction_label.setWordWrap(True)
        self._progress_label = QtWidgets.QLabel()

        self._next_btn = QtWidgets.QPushButton("Next")
        self._cancel_btn = QtWidgets.QPushButton("Cancel")
        self._next_btn.clicked.connect(self._handle_next)
        self._cancel_btn.clicked.connect(self.reject)

        button_row = QtWidgets.QHBoxLayout()
        button_row.addStretch(1)
        button_row.addWidget(self._cancel_btn)
        button_row.addWidget(self._next_btn)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(self._progress_label)
        layout.addWidget(self._instruction_label)
        layout.addLayout(button_row)

        self._update_text()

    def _handle_next(self) -> None:
        self.stepRequested.emit(self._index)

    def mark_step_complete(self) -> None:
        self._index += 1
        if self._index >= len(self._steps):
            self.accept()
            return
        self._update_text()

    def _update_text(self) -> None:
        total = len(self._steps)
        self._progress_label.setText(f"Step {self._index + 1} of {total}")
        self._instruction_label.setText(self._steps[self._index])


class MainWindow(QtWidgets.QMainWindow):
    vehicleOriginReceived = QtCore.pyqtSignal(dict)

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Local Map Viewer (NED)")
        self.resize(1100, 800)

        self.viewer = MapViewer(BACKGROUND_IMAGE)
        self.setCentralWidget(self.viewer)
        self.mission_panel = MissionPlanWidget(
            default_lat=FIELD_CENTER_LAT,
            default_lon=FIELD_CENTER_LON,
            default_alt=MISSION_DEFAULT_ALT,
        )
        self.mission_dock = QtWidgets.QDockWidget("Mission Plan", self)
        self.mission_dock.setAllowedAreas(
            QtCore.Qt.LeftDockWidgetArea | QtCore.Qt.RightDockWidgetArea
        )
        self.mission_dock.setWidget(self.mission_panel)
        self.addDockWidget(QtCore.Qt.RightDockWidgetArea, self.mission_dock)
        self.mission_panel.set_map_bounds(*self.viewer.get_map_bounds())
        self._build_toolbars()

        self._status = self.statusBar()
        self._status.showMessage("Waiting for telemetry ...")
        self._setup_status_widgets()
        self._last_psn_timestamp = 0.0
        self._psn_samples: deque[float] = deque(maxlen=PSN_RATE_ROLLING_WINDOW)
        self._last_heartbeat_timestamp = 0.0
        self._psn_timer = QtCore.QTimer(self)
        self._psn_timer.timeout.connect(self._update_health_indicators)
        self._psn_timer.start(250)

        self._queue: queue.Queue = queue.Queue()
        self.json_bridge = JsonStreamBridge(self._queue)
        self.json_bridge.data_received.connect(self._handle_drone_update)
        self.json_bridge.headingReceived.connect(self._handle_drone_heading_update)
        self.json_bridge.tagPositionsReceived.connect(self._handle_tag_positions)
        self.vehicleOriginReceived.connect(self._handle_vehicle_origin)
        self.viewer.positionSelected.connect(self._handle_position_request)
        self.viewer.originChanged.connect(self._handle_origin_changed)
        self.viewer.mousePositionChanged.connect(self._handle_mouse_position)
        self.viewer.navigationTargetChanged.connect(self._handle_navigation_target_changed)
        self.viewer.navigationTargetCleared.connect(self._handle_navigation_target_cleared)
        self.viewer.missionWaypointRequested.connect(self._handle_mission_waypoint_request)
        self.viewer.missionWaypointMoved.connect(self._handle_mission_waypoint_moved)
        self.viewer.missionWaypointSelected.connect(self._handle_mission_waypoint_selected)
        self.mission_panel.missionUploadRequested.connect(self._handle_mission_upload)
        self.mission_panel.missionExecuteRequested.connect(self._handle_mission_execute)
        self.mission_panel.statusMessage.connect(self._status.showMessage)
        self.mission_panel.rowsChanged.connect(self._handle_mission_plan_change)

        self.mavlink: Optional[MavlinkClient] = None
        self._origin_from_vehicle = False
        self._vehicle_origin_alt: Optional[float] = None
        self._calibration_loaded = False
        self.json_bridge.start()

        if ENABLE_SIMULATION:
            simulate_psn_stream(self.json_bridge)

        self._load_calibration()
        self._handle_mission_plan_change()
        self._calibration_dialog: Optional[CalibrationWizard] = None
        self._calibration_samples_local: dict[str, tuple[float, float]] = {}
        self._calibration_sequence: list[str] = []

        if MAVLINK_AUTOCONNECT:
            QtCore.QTimer.singleShot(
                0, lambda: self._establish_mavlink(MAVLINK_CONNECTION_STRING)
            )
        else:
            self._status.showMessage(
                "MAVLink disconnected. Enter an endpoint and press Connect."
            )

    def _handle_drone_update(self, x_m: float, y_m: float, z_m: float) -> None:
        now = time.time()
        self._last_psn_timestamp = now
        self._psn_samples.append(now)
        if len(self._psn_samples) > PSN_RATE_ROLLING_WINDOW:
            self._psn_samples.popleft()
        self.viewer.update_drone_position(x_m, y_m, z_m)
        self._update_drone_status_label()

    def _handle_drone_heading_update(self, yaw_rad: float) -> None:
        self.viewer.update_drone_heading(yaw_rad)
        self._update_drone_status_label()

    def _handle_navigation_target_changed(self, map_x: float, map_y: float) -> None:
        self._update_target_indicator()

    def _handle_navigation_target_cleared(self) -> None:
        self._update_target_indicator()

    def _handle_tag_positions(self, payload: dict) -> None:
        def _as_tuple(value: Any) -> Optional[tuple[float, float]]:
            if isinstance(value, (tuple, list)) and len(value) >= 2:
                try:
                    return float(value[0]), float(value[1])
                except (TypeError, ValueError):
                    return None
            return None

        tag_i = _as_tuple(payload.get("tag_i"))
        tag_ii = _as_tuple(payload.get("tag_ii"))
        self.viewer.update_tag_positions(tag_i, tag_ii)

    def _handle_position_request(self, x_m: float, y_m: float) -> None:
        map_x, map_y = self.viewer.local_to_map(x_m, y_m)
        self._status.showMessage(
            "Target -> "
            f"local x={x_m:+.2f} m y={y_m:+.2f} m | "
            f"map x={map_x:+.2f} m y={map_y:+.2f} m"
        )
        self.viewer.set_navigation_target(map_x, map_y)
        client = self._get_active_mavlink("send navigation target")
        if not client:
            return
        client.send_position_target(x_m, y_m, DEFAULT_COMMAND_ALTITUDE)

    def _handle_origin_changed(self, map_x: float, map_y: float) -> None:
        lat, lon = FIELD_GEOREF.map_to_latlon(map_x, map_y)
        client = self._get_active_mavlink("set EKF origin")
        if not client:
            return
        altitude_m = self._resolve_origin_altitude(client)
        client.send_ekf_origin(lat, lon, altitude_m)
        client.send_home_position(lat, lon, altitude_m)
        self._vehicle_origin_alt = altitude_m
        self._status.showMessage(
            f"Origin/Home -> map x={map_x:+.2f} m y={map_y:+.2f} m"
        )

    def _resolve_origin_altitude(self, client: Optional[MavlinkClient]) -> float:
        if self._vehicle_origin_alt is not None and math.isfinite(self._vehicle_origin_alt):
            return self._vehicle_origin_alt
        if client:
            home = client.get_home_position()
            if home is not None:
                alt = home.get("alt")
                if isinstance(alt, (int, float)) and math.isfinite(float(alt)):
                    self._vehicle_origin_alt = float(alt)
                    return self._vehicle_origin_alt
        return FIELD_GEOREF.alt_m

    def _handle_mouse_position(self, map_x: float, map_y: float) -> None:
        local_x, local_y = self.viewer.map_to_local(map_x, map_y)
        self._mouse_label.setText(
            "Mouse: map x={:+.2f} m y={:+.2f} m | local x={:+.2f} m y={:+.2f} m".format(
                map_x, map_y, local_x, local_y
            )
        )

    def _update_drone_status_label(self) -> None:
        map_x, map_y, map_z = self.viewer.get_drone_map_position()
        heading_deg = self.viewer.get_drone_heading_deg()
        heading_str = (
            f" | hdg={heading_deg:06.2f} deg"
            if heading_deg is not None
            else ""
        )
        self._drone_label.setText(
            "Drone: map x={:+.2f} m y={:+.2f} m | z={:+.2f} m{}".format(
                map_x,
                map_y,
                map_z,
                heading_str,
            )
        )
        self._update_target_indicator()

    def _handle_mission_upload(self, rows: List[MissionRow]) -> None:
        self._status.showMessage("Uploading mission to vehicle …")
        client = self._get_active_mavlink("upload mission")
        if not client:
            return
        success, detail = client.upload_mission(rows)
        self._status.showMessage(detail)
        if success:
            self.viewer.setFocus()

    def _handle_mission_execute(self) -> None:
        client = self._get_active_mavlink("execute mission")
        if not client:
            return
        if client.start_mission():
            self._status.showMessage("Mission execution started.")

    def _handle_mission_waypoint_request(self, local_x: float, local_y: float) -> None:
        map_x, map_y = self.viewer.local_to_map(local_x, local_y)
        lat, lon = FIELD_GEOREF.map_to_latlon(map_x, map_y)
        self.mission_panel.add_waypoint(lat, lon)
        self._status.showMessage(
            "Mission waypoint added -> "
            f"map x={map_x:+.2f} m y={map_y:+.2f} m"
        )
        if not self.mission_dock.isVisible():
            self.mission_dock.show()
            self._mission_action.setChecked(True)

    def _handle_mission_waypoint_moved(self, row_index: int, lat: float, lon: float) -> None:
        self.mission_panel.update_row_coordinates(row_index, lat, lon, emit_change=False)
        try:
            map_x, map_y = FIELD_GEOREF.latlon_to_map(lat, lon)
            self._status.showMessage(
                f"Waypoint {row_index + 1} moved -> map x={map_x:+.2f} m y={map_y:+.2f} m"
            )
        except Exception:
            self._status.showMessage(f"Waypoint {row_index + 1} moved -> lat/lon updated")

    def _handle_mission_waypoint_selected(self, row_index: int) -> None:
        self.mission_panel.select_row(row_index)
        if not self.mission_dock.isVisible():
            self.mission_dock.show()
            self._mission_action.setChecked(True)
        self._status.showMessage(f"Waypoint {row_index + 1} highlighted from map click.")

    def _handle_mission_plan_change(self) -> None:
        rows = self.mission_panel.try_collect_rows()
        if rows is None:
            return
        overlays: list[dict[str, Any]] = []
        for idx, row in enumerate(rows):
            try:
                map_x, map_y = FIELD_GEOREF.latlon_to_map(row.lat, row.lon)
            except Exception:
                continue
            overlays.append(
                {
                    "row": idx,
                    "map_x": map_x,
                    "map_y": map_y,
                    "kind": row.kind,
                    "label": idx + 1,
                }
            )
        self.viewer.set_mission_waypoints(overlays)

    def _handle_vehicle_origin(self, payload: dict) -> None:
        lat = payload.get("lat")
        lon = payload.get("lon")
        alt = payload.get("alt", FIELD_GEOREF.alt_m)
        if isinstance(alt, (int, float)) and math.isfinite(float(alt)):
            self._vehicle_origin_alt = float(alt)

        if self._calibration_loaded:
            # If we have a calibrated map, we enforce the map's origin (Lat/Lon)
            # but use the drone's reported altitude to avoid ground crashes.
            map_x, map_y = self.viewer.get_origin_map_coords()
            cal_lat, cal_lon = FIELD_GEOREF.map_to_latlon(map_x, map_y)
            client = self._get_active_mavlink("sync calibrated origin")
            if client:
                # Use the drone's altitude for the new origin
                origin_alt = self._vehicle_origin_alt if self._vehicle_origin_alt is not None else FIELD_GEOREF.alt_m
                client.send_ekf_origin(cal_lat, cal_lon, origin_alt)
                client.send_home_position(cal_lat, cal_lon, origin_alt)
                self._status.showMessage(
                    f"Synced drone origin to calibration (Alt: {origin_alt:.1f} m)"
                )
            return

        if self._origin_from_vehicle:
            return
        if lat is None or lon is None:
            print("[Viewer] Vehicle origin message missing lat/lon fields; ignoring.")
            return
        try:
            map_x, map_y = FIELD_GEOREF.latlon_to_map(lat, lon)
        except Exception as exc:
            print(f"[Viewer] Could not project vehicle origin onto field ({exc}).")
            return
        self._origin_from_vehicle = True
        self.viewer.set_origin_map_coords(map_x, map_y, notify=False)
        self._status.showMessage(
            "Vehicle EKF origin detected -> "
            f"map x={map_x:+.2f} m y={map_y:+.2f} m | alt={alt:+.1f} m"
        )

    def _setup_status_widgets(self) -> None:
        self._connection_status_label = QtWidgets.QLabel("MAVLink: Disconnected")
        self._heartbeat_label = QtWidgets.QLabel("HB: --")
        self._psn_label = QtWidgets.QLabel("PSN: --")
        self._target_label = QtWidgets.QLabel("Target: --")
        self._drone_label = QtWidgets.QLabel("Drone: x=-- m  y=-- m  z=-- m")
        self._mouse_label = QtWidgets.QLabel("Mouse: x=-- m  y=-- m")
        labels = [
            self._connection_status_label,
            self._heartbeat_label,
            self._psn_label,
            self._target_label,
            self._drone_label,
            self._mouse_label,
        ]
        for label in labels:
            label.setStyleSheet("padding: 0 8px")
            self._status.addPermanentWidget(label)

    def _build_toolbars(self) -> None:
        self._build_panel_toolbar()
        self._build_connection_toolbar()
        self._build_safety_toolbar()

    def _build_panel_toolbar(self) -> None:
        toolbar = self.addToolBar("Panels")
        toolbar.setMovable(False)
        self._mission_action = self.mission_dock.toggleViewAction()
        self._mission_action.setText("Show Mission Plan")
        self._mission_action.setChecked(self.mission_dock.isVisible())
        toolbar.addAction(self._mission_action)

    def _build_connection_toolbar(self) -> None:
        toolbar = self.addToolBar("Connection")
        toolbar.setMovable(False)
        container = QtWidgets.QWidget()
        layout = QtWidgets.QHBoxLayout(container)
        layout.setContentsMargins(4, 0, 4, 0)
        layout.setSpacing(6)
        layout.addWidget(QtWidgets.QLabel("Endpoint:"))
        self._endpoint_edit = QtWidgets.QLineEdit(MAVLINK_CONNECTION_STRING)
        self._endpoint_edit.setMinimumWidth(220)
        layout.addWidget(self._endpoint_edit)
        connect_btn = QtWidgets.QPushButton("Connect")
        connect_btn.clicked.connect(self._connect_to_endpoint)
        layout.addWidget(connect_btn)
        disconnect_btn = QtWidgets.QPushButton("Disconnect")
        disconnect_btn.clicked.connect(self._disconnect_mavlink)
        layout.addWidget(disconnect_btn)
        discover_btn = QtWidgets.QPushButton("Discover")
        discover_btn.clicked.connect(self._discover_mavlink)
        layout.addWidget(discover_btn)
        layout.addStretch(1)
        toolbar.addWidget(container)

    def _build_safety_toolbar(self) -> None:
        toolbar = self.addToolBar("Safety")
        toolbar.setMovable(False)
        takeoff_btn = QtWidgets.QPushButton("Arm + Takeoff")
        takeoff_btn.clicked.connect(self._handle_takeoff_and_arm)
        toolbar.addWidget(takeoff_btn)
        land_btn = QtWidgets.QPushButton("Land")
        land_btn.clicked.connect(self._handle_emergency_land)
        toolbar.addWidget(land_btn)
        hold_btn = QtWidgets.QPushButton("Stop Movement")
        hold_btn.clicked.connect(self._handle_zero_velocity)
        toolbar.addWidget(hold_btn)
        clear_target_btn = QtWidgets.QPushButton("Clear Target")
        clear_target_btn.clicked.connect(self._handle_clear_target)
        toolbar.addWidget(clear_target_btn)
        calibrate_btn = QtWidgets.QPushButton("Calibrate Field")
        calibrate_btn.clicked.connect(self._start_calibration)
        toolbar.addWidget(calibrate_btn)
        toolbar.addSeparator()
        toolbar.addWidget(QtWidgets.QLabel("Flight Mode:"))
        self._mode_combo = QtWidgets.QComboBox()
        self._mode_combo.addItems(["GUIDED", "LOITER", "BRAKE", "LAND"])
        toolbar.addWidget(self._mode_combo)
        mode_btn = QtWidgets.QPushButton("Set Mode")
        mode_btn.clicked.connect(self._handle_set_mode)
        toolbar.addWidget(mode_btn)

    def _start_calibration(self) -> None:
        if self._calibration_dialog:
            self._calibration_dialog.raise_()
            self._calibration_dialog.activateWindow()
            return
        if not self._get_active_mavlink("calibrate field"):
            return
        if not self._last_psn_timestamp:
            QtWidgets.QMessageBox.warning(
                self,
                "Waiting for telemetry",
                "Live local-position data has not arrived yet. "
                "Move the drone or wait for the PSN feed before starting calibration.",
            )
            return

        self._calibration_samples_local.clear()
        self._calibration_sequence = [
            "top_left",
            "top_right",
            "bottom_right",
            "bottom_left",
        ]
        instructions = [
            (
                "Move the drone to the physical CENTER of the field. Keep it steady, "
                "then click Next to capture that point (it becomes the EKF/map origin)."
            )
        ]
        for label in self._calibration_sequence:
            friendly = self._friendly_corner_name(label)
            instructions.append(
                (
                    f"Move the drone to the {friendly} of the playable field (refer to the map). "
                    "Hold position and click Next to record that corner."
                )
            )

        dialog = CalibrationWizard(instructions, self)
        dialog.stepRequested.connect(self._handle_calibration_step)
        dialog.finished.connect(self._finalize_calibration)
        self._calibration_dialog = dialog
        dialog.show()
        dialog.raise_()
        dialog.activateWindow()
        self._status.showMessage(
            "Calibration started – follow the wizard to capture center and corners."
        )

    def _save_calibration(self, matrix: tuple, offset: tuple) -> None:
        data = {
            "matrix": matrix,
            "offset": offset,
        }
        try:
            with open(CALIBRATION_FILE, "w") as f:
                json.dump(data, f, indent=2)
            print(f"[Viewer] Calibration saved to {CALIBRATION_FILE}")
        except Exception as exc:
            print(f"[Viewer] Failed to save calibration: {exc}")

    def _load_calibration(self) -> None:
        if not CALIBRATION_FILE.exists():
            return
        try:
            with open(CALIBRATION_FILE, "r") as f:
                data = json.load(f)
            matrix = tuple(tuple(row) for row in data["matrix"])
            offset = tuple(data["offset"])
            if self.viewer.set_local_to_map_transform(matrix, offset):
                print(f"[Viewer] Loaded calibration from {CALIBRATION_FILE}")
                self._calibration_loaded = True
                canvas_bounds = self.viewer.get_canvas_bounds()
                self.viewer.update_stage_bounds(*canvas_bounds)
                self.mission_panel.set_map_bounds(*canvas_bounds)
                map_center_x = (canvas_bounds[0] + canvas_bounds[1]) / 2.0
                map_center_y = (canvas_bounds[2] + canvas_bounds[3]) / 2.0
                self._handle_origin_changed(map_center_x, map_center_y)
        except Exception as exc:
            print(f"[Viewer] Failed to load calibration: {exc}")

    def _handle_calibration_step(self, step_index: int) -> None:
        dialog = self._calibration_dialog
        if not dialog:
            return
        local_xy = self._fetch_recent_local_xy()
        if local_xy is None:
            return
        local_x, local_y = local_xy

        if step_index == 0:
            if self._apply_calibration_center(local_x, local_y):
                dialog.mark_step_complete()
            return

        corner_idx = step_index - 1
        if corner_idx < 0 or corner_idx >= len(self._calibration_sequence):
            dialog.mark_step_complete()
            return
        label = self._calibration_sequence[corner_idx]
        if self._record_calibration_corner(label, local_x, local_y):
            dialog.mark_step_complete()

    def _finalize_calibration(self, result: int) -> None:
        dialog = self._calibration_dialog
        self._calibration_dialog = None
        if result == QtWidgets.QDialog.Accepted:
            self._apply_calibration_solution()
        else:
            self._status.showMessage("Calibration cancelled.")

    def _fetch_recent_local_xy(self) -> Optional[tuple[float, float]]:
        if not self._last_psn_timestamp:
            self._status.showMessage(
                "Calibration paused: no local-position telemetry is available yet."
            )
            return None
        age = time.time() - self._last_psn_timestamp
        if age > CALIBRATION_POSITION_MAX_AGE:
            self._status.showMessage(
                f"Calibration warning: telemetry is {age:.1f} s old; data may be stale."
            )
        local_x, local_y, _ = self.viewer.get_drone_local_position()
        return local_x, local_y

    def _apply_calibration_center(self, local_x: float, local_y: float) -> bool:
        self._calibration_samples_local["center"] = (local_x, local_y)
        self._status.showMessage(
            "Calibration: center sample captured (local x={:+.2f} m y={:+.2f} m).".format(
                local_x, local_y
            )
        )
        return True

    def _record_calibration_corner(
        self, label: str, local_x: float, local_y: float
    ) -> bool:
        self._calibration_samples_local[label] = (local_x, local_y)
        friendly = self._friendly_corner_name(label)
        self._status.showMessage(
            f"Calibration: {friendly} recorded (local x={local_x:+.2f} m y={local_y:+.2f} m)"
        )
        return True

    def _apply_calibration_solution(self) -> None:
        try:
            matrix, offset = self._compute_calibration_transform()
        except ValueError as exc:
            QtWidgets.QMessageBox.warning(self, "Calibration incomplete", str(exc))
            return

        if not self.viewer.set_local_to_map_transform(matrix, offset):
            QtWidgets.QMessageBox.warning(
                self,
                "Calibration failed",
                "Calculated transform is singular. Repeat the calibration with wider separation between corners.",
            )
            return

        self._save_calibration(matrix, offset)
        self._calibration_loaded = True

        canvas_bounds = self.viewer.get_canvas_bounds()
        self.viewer.update_stage_bounds(*canvas_bounds)
        self.mission_panel.set_map_bounds(*canvas_bounds)
        map_center_x = (canvas_bounds[0] + canvas_bounds[1]) / 2.0
        map_center_y = (canvas_bounds[2] + canvas_bounds[3]) / 2.0
        self._handle_origin_changed(map_center_x, map_center_y)
        self._status.showMessage(
            "Calibration complete: go-to commands now use the full map spanning "
            f"X[{canvas_bounds[0]:+.2f}, {canvas_bounds[1]:+.2f}] m and "
            f"Y[{canvas_bounds[2]:+.2f}, {canvas_bounds[3]:+.2f}] m"
        )
        QtWidgets.QMessageBox.information(
            self,
            "Calibration complete",
            "Stage alignment updated. The full map now matches the calibrated field and all go-to commands stay inside that range.",
        )

    def _compute_calibration_transform(
        self,
    ) -> tuple[tuple[tuple[float, float], tuple[float, float]], tuple[float, float]]:
        required = ["center", *self._calibration_sequence]
        missing = [label for label in required if label not in self._calibration_samples_local]
        if missing:
            raise ValueError(
                "Missing samples for: " + ", ".join(self._friendly_corner_name(m) for m in missing)
            )

        center_local = self._calibration_samples_local["center"]

        def _relative(label: str) -> tuple[float, float]:
            sample = self._calibration_samples_local[label]
            return (sample[0] - center_local[0], sample[1] - center_local[1])

        rel_points = {label: _relative(label) for label in self._calibration_sequence}

        def _midpoint(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
            return ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)

        left_mid = _midpoint(rel_points["top_left"], rel_points["bottom_left"])
        right_mid = _midpoint(rel_points["top_right"], rel_points["bottom_right"])
        bottom_mid = _midpoint(rel_points["bottom_left"], rel_points["bottom_right"])
        top_mid = _midpoint(rel_points["top_left"], rel_points["top_right"])
        vector_right = (right_mid[0] - left_mid[0], right_mid[1] - left_mid[1])
        vector_up = (top_mid[0] - bottom_mid[0], top_mid[1] - bottom_mid[1])

        right_norm = math.hypot(*vector_right)
        up_norm = math.hypot(*vector_up)
        if right_norm < 1e-3 or up_norm < 1e-3:
            raise ValueError(
                "Captured corners are too close together. Move the drone all the way to each edge before clicking Next."
            )

        det = vector_right[0] * vector_up[1] - vector_right[1] * vector_up[0]
        if abs(det) < 1e-3:
            raise ValueError(
                "Corners do not form a valid rectangle (vectors are nearly collinear). Repeat the calibration."
            )

        inv_det = 1.0 / det
        inverse = (
            (vector_up[1] * inv_det, -vector_up[0] * inv_det),
            (-vector_right[1] * inv_det, vector_right[0] * inv_det),
        )

        canvas_bounds = self.viewer.get_canvas_bounds()
        x_min, x_max, y_min, y_max = canvas_bounds
        width = x_max - x_min
        height = y_max - y_min
        if width <= 0 or height <= 0:
            raise ValueError("Map bounds are invalid; check MAP_WIDTH_METERS / MAP_HEIGHT_METERS values.")

        matrix = (
            (width * inverse[0][0], width * inverse[0][1]),
            (height * inverse[1][0], height * inverse[1][1]),
        )
        map_center = ((x_min + x_max) / 2.0, (y_min + y_max) / 2.0)
        offset = (
            map_center[0] - (matrix[0][0] * center_local[0] + matrix[0][1] * center_local[1]),
            map_center[1] - (matrix[1][0] * center_local[0] + matrix[1][1] * center_local[1]),
        )
        return matrix, offset

    def _friendly_corner_name(self, label: str) -> str:
        mapping = {
            "top_left": "Top-left corner (north-west)",
            "top_right": "Top-right corner (north-east)",
            "bottom_right": "Bottom-right corner (south-east)",
            "bottom_left": "Bottom-left corner (south-west)",
        }
        return mapping.get(label, label.replace("_", " ").title())

    def _connect_to_endpoint(self) -> None:
        endpoint = self._endpoint_edit.text().strip()
        if not endpoint:
            self._status.showMessage("Enter a MAVLink endpoint to connect.")
            return
        if self._establish_mavlink(endpoint):
            self._endpoint_edit.setText(endpoint)

    def _discover_mavlink(self) -> None:
        attempts: list[str] = []
        typed = self._endpoint_edit.text().strip()
        if typed:
            attempts.append(typed)
        for candidate in DEFAULT_DISCOVERY_ENDPOINTS:
            if candidate not in attempts:
                attempts.append(candidate)
        for endpoint in attempts:
            if self._establish_mavlink(endpoint):
                self._endpoint_edit.setText(endpoint)
                return
        self._status.showMessage("Discovery failed: no MAVLink endpoints responded.")

    def _establish_mavlink(self, endpoint: str) -> bool:
        endpoint = endpoint.strip()
        if not endpoint:
            self._status.showMessage("Cannot connect: endpoint is empty.")
            return False
        if mavutil is None:
            self._status.showMessage("pymavlink is not installed; connection unavailable.")
            return False
        self._status.showMessage(f"Connecting to {endpoint} …")
        candidate = MavlinkClient(endpoint)
        if not candidate.is_connected:
            candidate.close()
            self._connection_status_label.setText("MAVLink: Disconnected")
            self._connection_status_label.setStyleSheet("padding: 0 8px; color: #ff7043")
            self._status.showMessage(f"Failed to connect to {endpoint}.")
            return False
        self._disconnect_mavlink()
        self.mavlink = candidate
        self._origin_from_vehicle = False
        self._vehicle_origin_alt = None
        candidate.start_local_position_feed(
            self.json_bridge.submit,
            origin_callback=self.vehicleOriginReceived.emit,
            heartbeat_callback=self._handle_heartbeat_tick,
        )
        self._connection_status_label.setText(f"MAVLink: Connected ({endpoint})")
        self._connection_status_label.setStyleSheet("padding: 0 8px; color: #1de9b6")
        self._status.showMessage(f"Connected to {endpoint}.")
        return True

    def _disconnect_mavlink(self) -> None:
        if self.mavlink:
            self.mavlink.close()
            self.mavlink = None
        self._connection_status_label.setText("MAVLink: Disconnected")
        self._connection_status_label.setStyleSheet("padding: 0 8px; color: #ff7043")
        self._last_heartbeat_timestamp = 0.0
        self._vehicle_origin_alt = None
        self._status.showMessage("MAVLink disconnected.")

    def _get_active_mavlink(self, action: str) -> Optional[MavlinkClient]:
        if self.mavlink and self.mavlink.is_connected:
            return self.mavlink
        self._status.showMessage(f"Cannot {action}: MAVLink not connected.")
        return None

    def _handle_takeoff_and_arm(self) -> None:
        client = self._get_active_mavlink("arm and takeoff")
        if client and client.send_arm_and_takeoff(DEFAULT_TAKEOFF_ALTITUDE):
            self._status.showMessage(
                f"Arm + Takeoff command sent ({DEFAULT_TAKEOFF_ALTITUDE:.1f} m)."
            )

    def _handle_emergency_land(self) -> None:
        client = self._get_active_mavlink("initiate land")
        if client and client.send_land_now():
            self._status.showMessage("Land command sent.")

    def _handle_zero_velocity(self) -> None:
        client = self._get_active_mavlink("issue zero-velocity hold")
        if client and client.send_zero_velocity():
            self._status.showMessage("Zero-velocity hold command sent.")

    def _handle_clear_target(self) -> None:
        self.viewer.clear_navigation_target()
        self._update_target_indicator()
        self._status.showMessage("Navigation target cleared.")

    def _handle_set_mode(self) -> None:
        mode = self._mode_combo.currentText().strip().upper() if hasattr(self, "_mode_combo") else ""
        if not mode:
            self._status.showMessage("Select a flight mode before sending the request.")
            return
        client = self._get_active_mavlink(f"switch to {mode}")
        if not client:
            return
        if client.set_mode(mode):
            self._status.showMessage(f"Mode change requested: {mode}.")
        else:
            self._status.showMessage(f"Failed to set mode to {mode}. Check MAVLink logs.")

    def _handle_heartbeat_tick(self) -> None:
        self._last_heartbeat_timestamp = time.time()

    def _update_target_indicator(self) -> None:
        target = self.viewer.get_navigation_target_map()
        if not target:
            self._target_label.setText("Target: --")
            return
        map_x, map_y, _ = self.viewer.get_drone_map_position()
        dist = math.hypot(target[0] - map_x, target[1] - map_y)
        self._target_label.setText(f"Target: Δ={dist:05.2f} m")

    def _update_health_indicators(self) -> None:
        now = time.time()
        # Heartbeat indicator
        if self._last_heartbeat_timestamp:
            delta = now - self._last_heartbeat_timestamp
            hb_color = "#1de9b6" if delta < 2.0 else "#ffa000"
            hb_text = f"HB: {delta * 1000.0:04.0f} ms"
        else:
            hb_color = "#90a4ae"
            hb_text = "HB: --"
        self._heartbeat_label.setStyleSheet(f"padding: 0 8px; color: {hb_color}")
        self._heartbeat_label.setText(hb_text)

        # PSN rate indicator
        while self._psn_samples and now - self._psn_samples[0] > 1.0:
            self._psn_samples.popleft()
        if not self._psn_samples:
            rate_hz = 0.0
        elif len(self._psn_samples) == 1:
            rate_hz = 1.0
        else:
            window = max(self._psn_samples[-1] - self._psn_samples[0], 1e-6)
            rate_hz = len(self._psn_samples) / window
        stale = (
            self._last_psn_timestamp > 0.0
            and (now - self._last_psn_timestamp) > PSN_QUALITY_STALE_SEC
        )
        psn_color = "#1de9b6"
        if stale:
            psn_color = "#ff7043"
        elif rate_hz < 10.0:
            psn_color = "#ffa000"
        rate_text = f"{rate_hz:04.1f} Hz" if rate_hz > 0 else "--"
        extra = " (STALE)" if stale else ""
        self._psn_label.setStyleSheet(f"padding: 0 8px; color: {psn_color}")
        self._psn_label.setText(f"PSN: {rate_text}{extra}")


def simulate_psn_stream(bridge: JsonStreamBridge, radius_m: float = 8.0) -> None:
    """Move a point around a circle and emit JSON payloads for testing."""

    def worker() -> None:
        angle = 0.0
        print("[Sim] PSN simulation running (Ctrl+C to stop)")
        while True:
            x = math.cos(angle) * radius_m
            y = math.sin(angle * 0.8) * radius_m
            payload: dict[str, Any] = {
                "x": x + random.uniform(-0.1, 0.1),
                "y": y + random.uniform(-0.1, 0.1),
                "z": 0.0,
                "heading": angle % (2 * math.pi),
            }
            payload["tag_i"] = {"x": x - 0.4, "y": y}
            payload["tag_ii"] = {"x": x + 0.4, "y": y + 0.2}
            bridge.submit(payload)
            angle += 0.15
            time.sleep(SIMULATION_INTERVAL_S)

    thread = threading.Thread(target=worker, name="psn-sim", daemon=True)
    thread.start()


def main(argv: Optional[Iterable[str]] = None) -> int:
    app = QtWidgets.QApplication(list(argv or sys.argv))
    window = MainWindow()
    window.showMaximized()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
