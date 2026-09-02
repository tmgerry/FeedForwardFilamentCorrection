"""Expose M117 and Klipper's requested extruder velocity over a Unix socket.

Install this file in ``klippy/extras`` and add a ``[thermal_m117]`` section to
printer.cfg. The module is read-only and does not interact with the telemetry
server.
"""

import json
import logging
import os
import socket
import time


class ThermalM117:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.socket_path = config.get(
            "socket_path",
            "/tmp/thermal_m117.sock",
        )
        # load_object ensures display_status exists even on a printer without a
        # physical display configured.
        self.display_status = self.printer.load_object(config, "display_status")
        self.motion_report = None
        self.socket = None
        self.socket_handler = None

        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        self.printer.register_event_handler(
            "klippy:disconnect",
            self._handle_shutdown,
        )

    def _handle_ready(self):
        self.motion_report = self.printer.lookup_object("motion_report")
        self._remove_socket_file()

        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.socket.bind(self.socket_path)

        # Permit a standalone worker running under a different local user to
        # query this read-only socket.
        try:
            os.chmod(self.socket_path, 0o666)
        except OSError:
            logging.warning(
                "Unable to broaden permissions on %s; the thermal worker "
                "must run as a user that can access the socket.",
                self.socket_path,
            )
        self.socket_handler = self.reactor.register_fd(
            self.socket.fileno(),
            self._handle_socket_request,
        )
        logging.info("thermal_m117 listening on %s", self.socket_path)

    def _handle_socket_request(self, eventtime):
        if self.socket is None:
            return

        # Drain all pending datagrams each time Klipper marks the fd readable.
        while True:
            try:
                request_data, client_address = self.socket.recvfrom(1024)
            except BlockingIOError:
                break
            except OSError:
                logging.exception("thermal_m117 socket receive failed")
                break

            try:
                request_id = None
                frame_wall_time = None
                include_motion = False
                try:
                    request = json.loads(request_data.decode("utf-8"))
                    request_id = request.get("request_id")
                    frame_wall_time = request.get("frame_wall_time")
                    include_motion = bool(request.get("include_motion", False))
                except (UnicodeDecodeError, ValueError, AttributeError):
                    # A plain GET datagram remains valid for manual testing.
                    pass

                status = self.display_status.get_status(eventtime)
                message = status.get("message", "") or ""

                live_extruder_velocity = None
                motion_sample_eventtime = None
                if include_motion and self.motion_report is not None:
                    motion_sample_eventtime = eventtime
                    if isinstance(frame_wall_time, (int, float)):
                        motion_sample_eventtime = max(
                            eventtime - (time.time() - frame_wall_time),
                            0.0,
                        )

                    # Klipper caches motion_report status for 0.25 seconds.
                    # Force interpolation at the requested frame time so this
                    # value follows the extrusion ramps at camera frame rate.
                    self.motion_report.next_status_time = 0.0
                    motion_status = self.motion_report.get_status(
                        motion_sample_eventtime
                    )
                    live_extruder_velocity = float(
                        motion_status.get("live_extruder_velocity", 0.0)
                    )

                response = json.dumps(
                    {
                        "request_id": request_id,
                        "frame_wall_time": frame_wall_time,
                        "message": str(message),
                        "live_extruder_velocity_mm_s": live_extruder_velocity,
                        "motion_sample_eventtime": motion_sample_eventtime,
                        "klipper_eventtime": float(eventtime),
                        "server_wall_time": time.time(),
                    },
                    separators=(",", ":"),
                ).encode("utf-8")
                self.socket.sendto(response, client_address)
            except Exception:
                logging.exception("thermal_m117 response failed")

    def _handle_shutdown(self):
        if self.socket_handler is not None:
            try:
                self.reactor.unregister_fd(self.socket_handler)
            except Exception:
                logging.exception("thermal_m117 fd cleanup failed")
            self.socket_handler = None

        if self.socket is not None:
            try:
                self.socket.close()
            except OSError:
                pass
            self.socket = None

        self._remove_socket_file()

    def _remove_socket_file(self):
        try:
            if os.path.exists(self.socket_path):
                os.remove(self.socket_path)
        except OSError:
            logging.exception(
                "Unable to remove thermal_m117 socket %s",
                self.socket_path,
            )


def load_config(config):
    return ThermalM117(config)