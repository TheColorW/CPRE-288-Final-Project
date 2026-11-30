"""
This is based on the initial design - it uses "threads" to allow for background work and doesn't
freeze up the system. It also displays the arena, racks, telemetry, scanned objects, and hazards
accurately, and is ready for an "error over time" system to account for drift.

Author: Joseph Rial & Jonas Jaritz
"""

# ---------------------------------------------------------------------------
# IMPORTS
# ---------------------------------------------------------------------------
import math
import queue
import sys
import threading
import socket
import tkinter as tk
from tkinter import ttk

# ---------------------------------------------------------------------------
# CONSTANTS
# ---------------------------------------------------------------------------

# IP Address and Port
# HOST = "127.0.0.1"  # TODO "192.168.1.1"
# PORT = 65432        # TODO 288
HOST = "192.168.1.1"
PORT = 288

# Width and height of testing area in cm & bot and racks
ARENA_W_CM = 462.0
ARENA_H_CM = 262.0
ROBOT_RADIUS_CM = 17.0
RACK_W_CM = 31.0
RACK_H_CM = 62.0
DEST_SIZE_CM = 61.0
HOLE_SIZE_CM = 61.0
BOX_DIAM_CM = 13.0

# ALL CM VALUES NEED TO BE FIXED BECAUSE I MEASURED EVERYTHING WRONG

# How many px on the canvas represent 1 cm
PX_PER_CM = 1.35

# Pixels left around the arena inside the canvas so outlines & N/S rack badges aren't cut off
CANVAS_MARGIN = 36

# Exact rack centers (cm): (x_center, y_center, short_label)
RACK_GEOMETRY = {
    0: (182.0,  31.0, "BL (0)"),
    1: (182.0, 231.0, "TL (1)"),
    2: (343.0,  31.0, "BR (2)"),
    3: (343.0, 231.0, "TR (3)"),
}

# Rack numbers
# BL - 0
# TL - 1
# BR - 2
# TR - 3
RACKS = {
    "Bottom-Left (0)": 0,
    "Top-Left (1)": 1,
    "Bottom-Right (2)": 2,
    "Top-Right (3)": 3,
}

# Side letters
SIDES = {
    "LEFT (West)": "L",
    "RIGHT (East)": "R",
    "NORTH": "N",
    "SOUTH": "S",
}

MANUAL_KEYS = set("qwesadzcxmipfrh")

# ---------------------------------------------------------------------------
# SHARED STATE & GLOBALS
# ---------------------------------------------------------------------------

state = {
    "x": 22.5,
    "y": 22.5,
    "hdg": 0.0,
    "compass": "N",
    "front": "--",
    "status": "Disconnected",
    "cliffs": ("--", "--", "--", "--"),
    "picked": 0,
    "delivered": 0,
    "dest": None,           # (x_cm, y_cm) when found
    "trail": [(22.5, 22.5)],
    "scan_objects": [],     # list of dicts: {x, y, w, dist, kind, ang}
    "latest_scan": [],      # objects from most recent 'm' scan
    "hazards": [],          # list of dicts: {x, y, kind} ('bump' or 'hole')
}

cybot_socket = None
reader_thread = None
reader_stop_event = None
is_busy_state = False
busy_timeout_id = None
busy_buttons = []

# ---------------------------------------------------------------------------
# HELPER FUNCTIONS
# ---------------------------------------------------------------------------


def cm_len_to_px(length_cm):
    #Convert a physical distance/size in cm to canvas pixels.
    return length_cm * PX_PER_CM


def project_point(bot_x, bot_y, bot_hdg_deg, servo_or_offset_deg, dist_cm, is_servo=True):
    """Project a sensor reading into arena (x, y) coordinates.
    bot_hdg_deg: 0=N (+Y), 90=E (+X), 180=S (-Y), 270=W (-X).
    If is_servo=True: servo 90=front, 0=right (+90 CW), 180=left (-90 CCW).
    If is_servo=False: servo_or_offset_deg is a CW angle offset from forward.
    """
    if is_servo:
        ray_bearing = (bot_hdg_deg + (90.0 - servo_or_offset_deg)) % 360.0
    else:
        ray_bearing = (bot_hdg_deg + servo_or_offset_deg) % 360.0
    rad = math.radians(ray_bearing)
    ox = bot_x + dist_cm * math.sin(rad)
    oy = bot_y + dist_cm * math.cos(rad)
    return ox, oy


def point_near_known_rack(x, y, margin=12.0): #what is this for?
    for cx, cy, _ in RACK_GEOMETRY.values():
        if (cx - RACK_W_CM / 2.0 - margin <= x <= cx + RACK_W_CM / 2.0 + margin and
                cy - RACK_H_CM / 2.0 - margin <= y <= cy + RACK_H_CM / 2.0 + margin):
            return True
    return False


def parse_cybot_line(line):
    #go through the data being sent into the Gui
    s = line.strip()
    if not s:
        return None

    parts = [p.strip() for p in s.split(",")]
    tag = parts[0].upper()

    try:
        if tag == "END":
            return {"type": "end"}

        if tag == "HUD":
            hud_parts = [p.strip() for p in s.split(",", 6)]
            if len(hud_parts) == 7:
                return {
                    "type": "hud",
                    "hdg": float(hud_parts[1]),
                    "compass": hud_parts[2],
                    "x": float(hud_parts[3]),
                    "y": float(hud_parts[4]),
                    "front": hud_parts[5],
                    "status": hud_parts[6],
                }

        if tag in ("SCAN", "SCAN_START", "SCAN_HEADER"):
            return {"type": "scan_header"}

        if tag == "OBJ" and len(parts) == 7:
            return {
                "type": "scan_obj",
                "id": int(parts[1]),
                "angle": float(parts[2]),
                "dist": float(parts[3]),
                "ang_w": float(parts[4]),
                "lin_w": float(parts[5]),
                "kind": parts[6].upper(),
            }

        if tag == "DEST" and len(parts) == 3:
            return {"type": "dest", "x": float(parts[1]), "y": float(parts[2])}

        if tag == "CLIFF" and len(parts) == 5:
            return {
                "type": "cliff",
                "vals": (parts[1], parts[2], parts[3], parts[4]),
            }

        if tag == "PICKUP" and len(parts) >= 2:
            return {"type": "pickup", "count": int(parts[1])}

        if tag == "DROPOFF" and len(parts) >= 2:
            return {"type": "dropoff", "count": int(parts[1])}

        if tag == "COMPLETE":
            return {"type": "complete"}

        if tag == "HAZARD" and len(parts) >= 3:
            haz_parts = [p.strip() for p in s.split(",", 3)]
            kind = haz_parts[1].lower()
            offset = float(haz_parts[2])
            text = haz_parts[3] if len(haz_parts) == 4 and haz_parts[3] else f"HAZARD detected ({kind})"
            return {"type": "hazard", "kind": kind, "offset": offset, "text": text}

        if tag in ("WALL", "WALL_ALERT") and len(parts) >= 2:
            wall_parts = [p.strip() for p in s.split(",", 1)]
            return {"type": "wall_alert", "text": wall_parts[1]}

        if tag == "RESET":
            return {"type": "reset"}
    except (ValueError, IndexError):
        return None

    return None


# ---------------------------------------------------------------------------
# MAIN WINDOW
# ---------------------------------------------------------------------------
def build_and_run_gui():
    global cybot_socket, reader_thread, reader_stop_event, is_busy_state, busy_timeout_id

    busy_buttons.clear()
    is_closing = False
    dynamic_log_tags = set()
    incoming_queue = queue.Queue()
    poll_job_id = None

    root = tk.Tk()  # Main window
    root.title("Galumph's Robo Delivery v0.2")
    root.geometry("1120x780")
    root.minsize(980, 700)

    # ---------------------------------------------------------------------------
    # LOGGING & BUSY STATE
    # ---------------------------------------------------------------------------

    def log(msg, tag=None, bg=None, fg=None):
        if is_closing or not root.winfo_exists():
            return
        use_tag = tag
        if bg is not None or fg is not None:
            use_tag = f"style_{bg}_{fg}"
            if use_tag not in dynamic_log_tags:
                cfg = {}
                if bg is not None:
                    cfg["background"] = bg
                if fg is not None:
                    cfg["foreground"] = fg
                log_output.tag_configure(use_tag, **cfg)
                dynamic_log_tags.add(use_tag)

        log_output.configure(state="normal")
        if use_tag:
            log_output.insert("end", msg + "\n", use_tag)
        else:
            log_output.insert("end", msg + "\n")
        log_output.see("end")
        log_output.configure(state="disabled")

    #setting a busy state when something else is happening to make sure nothing gets in the way
    def set_busy(busy):
        global is_busy_state, busy_timeout_id
        is_busy_state = busy
        if busy_timeout_id is not None:
            try:
                root.after_cancel(busy_timeout_id)
            except tk.TclError:
                pass
            busy_timeout_id = None
        if is_closing or not root.winfo_exists():
            return
        for btn in busy_buttons:
            if busy:
                btn.state(["disabled"])
            else:
                btn.state(["!disabled"])
        if busy:
            # it will only stay busy for 8 seconds max
            busy_timeout_id = root.after(8000, lambda: set_busy(False))

    #updatees the live telemetry info (heading angle, position, ping...etc)
    def update_telemetry_labels():
        if is_closing or not root.winfo_exists():
            return
        hdg_var.set(f"{state['hdg']:.1f}° ({state['compass']})")
        pos_var.set(f"({state['x']:.1f}, {state['y']:.1f}) cm")
        front_var.set(f"{state['front']} cm")
        status_var.set(state["status"])
        dest_str = (
            f"FOUND ({int(state['dest'][0])}, {int(state['dest'][1])})"
            if state["dest"] else "Not found"
        )
        mission_var.set(
            f"Pickups: {state['picked']}/2  |  Delivered: {state['delivered']}/2  |  Dest: {dest_str}"
        )
        c = state["cliffs"]
        cliff_var.set(f"Cliffs  L:{c[0]}  FL:{c[1]}  FR:{c[2]}  R:{c[3]}")

    def cm_to_px(x_cm, y_cm):
        px = CANVAS_MARGIN + x_cm * PX_PER_CM
        py = CANVAS_MARGIN + (ARENA_H_CM - y_cm) * PX_PER_CM
        return px, py

    def draw_rack_side_highlight(rack_id, side_code, color, badge_text):
        cx, cy, _ = RACK_GEOMETRY[rack_id]
        hw, hh = RACK_W_CM / 2.0, RACK_H_CM / 2.0

        if side_code == "L":
            x1, y1, x2, y2 = cx - hw - 10, cy - hh, cx - hw, cy + hh
            bx, by = cx - hw - 18, cy
        elif side_code == "R":
            x1, y1, x2, y2 = cx + hw, cy - hh, cx + hw + 10, cy + hh
            bx, by = cx + hw + 18, cy
        elif side_code == "N":
            x1, y1, x2, y2 = cx - hw, cy + hh, cx + hw, cy + hh + 10
            bx, by = cx, cy + hh + 18
        else:  # S
            x1, y1, x2, y2 = cx - hw, cy - hh - 10, cx + hw, cy - hh
            bx, by = cx, cy - hh - 18

        px1, py1 = cm_to_px(x1, y2)
        px2, py2 = cm_to_px(x2, y1)
        field_canvas.create_rectangle(px1, py1, px2, py2, fill=color, outline=color)

        bpx, bpy = cm_to_px(bx, by)
        field_canvas.create_oval(bpx - 9, bpy - 9, bpx + 9, bpy + 9, fill=color, outline="white", width=1.5)
        field_canvas.create_text(bpx, bpy, text=badge_text, fill="white", font=("TkDefaultFont", 8, "bold"))

    def redraw_map():
        if is_closing or not root.winfo_exists():
            return
        field_canvas.delete("all")

        # Arena floor
        x0, y0 = cm_to_px(0, ARENA_H_CM)
        x1, y1 = cm_to_px(ARENA_W_CM, 0)
        field_canvas.create_rectangle(x0, y0, x1, y1, fill="white", outline="black", width=3)


        # 2. Four known storage racks
        for _rid, (cx, cy, label) in RACK_GEOMETRY.items():
            rx1, ry1 = cm_to_px(cx - RACK_W_CM / 2.0, cy + RACK_H_CM / 2.0)
            rx2, ry2 = cm_to_px(cx + RACK_W_CM / 2.0, cy - RACK_H_CM / 2.0)
            field_canvas.create_rectangle(rx1, ry1, rx2, ry2, fill="#4a6877", outline="black", width=2)
            cpx, cpy = cm_to_px(cx, cy)
            field_canvas.create_text(cpx, cpy, text=label, fill="white")

        # add the color of the selected area of racks
        try:
            draw_rack_side_highlight(RACKS[m_rack1.get()], SIDES[m_side1.get()], "green", "1")
            draw_rack_side_highlight(RACKS[m_rack2.get()], SIDES[m_side2.get()], "orange", "2")
        except KeyError:
            pass

        # 3. Breadcrumb path trail
        if len(state["trail"]) >= 2:
            pts = []
            for tx, ty in state["trail"]:
                px, py = cm_to_px(tx, ty)
                pts.extend([px, py])
            field_canvas.create_line(*pts, fill="#64b5f6", width=2, dash=(4, 3))

         # Final destination mat
        if state["dest"] is not None:
            dx, dy = state["dest"]
            dpx, dpy = cm_to_px(dx, dy)
            half_dest = cm_len_to_px(DEST_SIZE_CM / 2.0)
            field_canvas.create_rectangle(
                dpx - half_dest, dpy - half_dest,
                dpx + half_dest, dpy + half_dest,
                fill="#ffd54f", outline="#f57f17", width=2,
            )
            field_canvas.create_text(dpx, dpy, text="DEST", fill="black", font=("TkDefaultFont", 8, "bold"))

        # hazards - bumped fallen boxes & black holes 
        for haz in state["hazards"]:
            hpx, hpy = cm_to_px(haz["x"], haz["y"])
            if haz["kind"] == "hole":
                half_hole = cm_len_to_px(HOLE_SIZE_CM / 2.0)
                field_canvas.create_rectangle(
                    hpx - half_hole, hpy - half_hole,
                    hpx + half_hole, hpy + half_hole,
                    fill="black", outline="red", width=2,
                )
                field_canvas.create_text(hpx, hpy, text="HOLE", fill="red", font=("TkDefaultFont", 8, "bold"))
            else:
                box_r = cm_len_to_px(BOX_DIAM_CM / 2.0)
                field_canvas.create_oval(
                    hpx - box_r, hpy - box_r,
                    hpx + box_r, hpy + box_r,
                    fill="#ec407a", outline="#880e4f", width=2,
                )
                field_canvas.create_text(
                    hpx, hpy - box_r - 8, text="BOX",
                    fill="#880e4f", font=("TkDefaultFont", 7, "bold"),
                )

        # Scanned objects (pillars / obstacles)
        for obj in state["scan_objects"]:  #need to differentiate between different sized objects - things fade away over time
            opx, opy = cm_to_px(obj["x"], obj["y"])
            rad = max(5.0, min(14.0, cm_len_to_px(obj["w"] / 2.0)))
            fill = "#90a4ae" if obj["kind"] == "RACK" else "#ffb300"
            outline = "#37474f" if obj["kind"] == "RACK" else "#e65100"
            field_canvas.create_oval(
                opx - rad, opy - rad, opx + rad, opy + rad,
                fill=fill, outline=outline, width=1.5,
            )

        # This makes the latest scanned objects be brighter to know what is new
        bx, by = cm_to_px(state["x"], state["y"])
        for obj in state["latest_scan"]:
            opx, opy = cm_to_px(obj["x"], obj["y"])
            field_canvas.create_line(bx, by, opx, opy, fill="#ffe082", width=1, dash=(2, 2))
            field_canvas.create_oval(opx - 7, opy - 7, opx + 7, opy + 7, outline="#d84315", width=2)
            field_canvas.create_text(
                opx, opy - 12, text=f"{obj['dist']:.0f}cm",
                fill="#bf360c", font=("TkDefaultFont", 7, "bold"),
            )

        # Robot body (17 cm radius) + heading arrow 
        rr = cm_len_to_px(ROBOT_RADIUS_CM)
        field_canvas.create_oval(bx - rr, by - rr, bx + rr, by + rr,
                                 fill="#1e88e5", outline="#0d47a1", width=2)

        hdg_rad = math.radians(state["hdg"])
        ax = bx + (rr + 8) * math.sin(hdg_rad)
        ay = by - (rr + 8) * math.cos(hdg_rad)
        field_canvas.create_line(bx, by, ax, ay, fill="white", width=3, arrow="last")


    def handle_incoming_line(raw_line):
        #Runs on the Tkinter main thread from root.after()
        if is_closing or not root.winfo_exists():
            return

        ev = parse_cybot_line(raw_line)
        s = raw_line.strip()

        # Log everything except END terminator
        if s and s.upper() != "END":
            tag = None
            if "!!" in s:
                tag = "alert"
            elif "***" in s:
                tag = "success"
            elif s.startswith("[HDG:") or s.upper().startswith("HUD,"):
                tag = "hud"
            log(s, tag=tag)

        if ev is None:
            return

        etype = ev["type"]

        if etype == "end":
            set_busy(False)
            return

        if etype == "hud":
            state["hdg"] = ev["hdg"]
            state["compass"] = ev["compass"]
            state["x"] = ev["x"]
            state["y"] = ev["y"]
            state["front"] = ev["front"]
            state["status"] = ev["status"]

            if not state["trail"]:
                state["trail"].append((ev["x"], ev["y"]))
            else:
                last_x, last_y = state["trail"][-1]
                if math.hypot(ev["x"] - last_x, ev["y"] - last_y) >= 3.0:
                    state["trail"].append((ev["x"], ev["y"]))

            if "!!" in ev["status"]:
                log(ev["status"], bg="#ffebee", fg="#b71c1c")
            elif "DESTINATION" in ev["status"].upper():
                log("FINAL DESTINATION REACHED! Press 'f' to confirm drop-off.", bg="#fff8e1", fg="#e65100")
            else:
                log(f"OK — {ev['status']}", bg="#e8f5e9", fg="#1b5e20")

            update_telemetry_labels()
            redraw_map()

        elif etype == "scan_header":
            state["latest_scan"] = []
            redraw_map()

        elif etype == "scan_obj":
            ox, oy = project_point(state["x"], state["y"], state["hdg"],
                                   ev["angle"], ev["dist"] + 10.0, is_servo=True)
            item = {
                "x": ox, "y": oy, "w": ev["lin_w"], "dist": ev["dist"],
                "kind": ev["kind"], "ang": ev["angle"],
            }
            state["latest_scan"].append(item)
            # Only persist non-rack objects inside the arena (racks are already drawn)
            if (0.0 <= ox <= ARENA_W_CM and 0.0 <= oy <= ARENA_H_CM and
                    not point_near_known_rack(ox, oy, margin=12.0)):
                # Deduplicate near existing scanned object
                if not any(math.hypot(ox - o["x"], oy - o["y"]) < 16.0 for o in state["scan_objects"]):
                    state["scan_objects"].append(item)
            redraw_map()

        elif etype == "dest":
            state["dest"] = (ev["x"], ev["y"])
            log(f"FINAL DESTINATION FOUND at ({ev['x']:.0f}, {ev['y']:.0f}) cm!",
                      bg="#fff8e1", fg="#e65100")
            update_telemetry_labels()
            redraw_map()

        elif etype == "cliff":
            state["cliffs"] = ev["vals"]
            update_telemetry_labels()

        elif etype == "pickup":
            state["picked"] = ev["count"]
            log(f"Rack Pickup #{ev['count']} confirmed!", bg="#e3f2fd", fg="#0d47a1")
            update_telemetry_labels()

        elif etype == "dropoff":
            state["delivered"] = ev["count"]
            if ev["count"] < 2:
                log(f"Drop-off #{ev['count']} confirmed! Head to Rack #2.", bg="#e8f5e9", fg="#1b5e20")
            else:
                log(f"Drop-off #{ev['count']} confirmed!", bg="#e8f5e9", fg="#1b5e20")
            update_telemetry_labels()

        elif etype == "complete":
            state["delivered"] = 2
            log("★★★ ORDER COMPLETE! (2/2 DELIVERED) ★★★", bg="#c8e6c9", fg="#1b5e20")
            update_telemetry_labels()

        elif etype == "hazard":
            hx, hy = project_point(state["x"], state["y"], state["hdg"],
                                   ev["offset"], ROBOT_RADIUS_CM + 6.0, is_servo=False)
            state["hazards"].append({"x": hx, "y": hy, "kind": ev["kind"]})
            log(ev["text"], bg="#ffebee", fg="#b71c1c")
            redraw_map()

        elif etype == "wall_alert":
            log(ev["text"], bg="#fff3e0", fg="#e65100")

        elif etype == "reset":
            state["x"] = 22.5
            state["y"] = 22.5
            state["hdg"] = 0.0
            state["compass"] = "N"
            state["front"] = "--"
            state["status"] = "Reset"
            state["cliffs"] = ("--", "--", "--", "--")
            state["picked"] = 0
            state["delivered"] = 0
            state["dest"] = None
            state["trail"] = [(22.5, 22.5)]
            state["scan_objects"] = []
            state["latest_scan"] = []
            state["hazards"] = []
            log("Pose & Map Reset to SW Corner (22.5, 22.5) facing North", bg="#e3f2fd", fg="#0d47a1")
            update_telemetry_labels()
            redraw_map()
    #this is set like this so that it doesn't get everything byte by byte but reads all of it
    def socket_reader_loop(sock, stop_event): #could this change if we use the old cybot object?
        buf = ""
        try:
            while not stop_event.is_set():
                chunk = sock.recv(1024)
                if not chunk:
                    break
                buf += chunk.decode("utf-8", errors="replace")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    incoming_queue.put(("line", sock, line))
        except OSError:
            pass
        finally:
            if not stop_event.is_set():
                incoming_queue.put(("eof", sock, None))

    def poll_incoming_queue():
        #Runs on the Tkinter main thread to safely drain messages from the reader thread
        nonlocal poll_job_id
        if is_closing or not root.winfo_exists():
            return
        while True:
            try:
                kind, sock, payload = incoming_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "line":
                if sock is cybot_socket:
                    handle_incoming_line(payload)
            elif kind == "eof":
                disconnect_from_cybot(expected_sock=sock)
        if not is_closing and root.winfo_exists():
            poll_job_id = root.after(20, poll_incoming_queue)

    def connect_to_cybot():
        global cybot_socket, reader_thread, reader_stop_event

        if cybot_socket is not None:
            return

        sock = None
        try:
            # Create a socket object
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            # Avoids freezing if invalid IP
            sock.settimeout(3)
            # Connect to the socket  (Note: Server must first be running)
            sock.connect((HOST, PORT))
            # Set back to normal blocking
            sock.settimeout(None)

            stop_event = threading.Event()
            cybot_socket = sock
            reader_stop_event = stop_event

            reader_thread = threading.Thread(
                target=socket_reader_loop, args=(sock, stop_event), daemon=True
            )
            reader_thread.start()

            state["status"] = "Connected"
            update_telemetry_labels()
            connect_button.configure(text="Disconnect", command=disconnect_from_cybot)
            log(f"Connected to {HOST}:{PORT}", tag="success")

        except Exception as e:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
            cybot_socket = None
            reader_stop_event = None
            log(f"Connection failed: {e}", tag="alert")

    def disconnect_from_cybot(expected_sock=None, silent=False):
        global cybot_socket, reader_stop_event

        # Ignore disconnect callbacks triggered by an older, already-replaced socket
        if expected_sock is not None and cybot_socket is not expected_sock:
            return

        was_connected = cybot_socket is not None

        if reader_stop_event is not None:
            reader_stop_event.set()
            reader_stop_event = None

        sock = cybot_socket
        cybot_socket = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

        set_busy(False)
        state["status"] = "Disconnected"

        if not is_closing and root.winfo_exists():
            update_telemetry_labels()
            connect_button.configure(text="Connect", command=connect_to_cybot)
            if was_connected and not silent:
                log("Disconnected")

    def send_command(text):
        if cybot_socket is None:
            log("ERROR: Not Connected", tag="alert")
            return
        if is_busy_state:
            return
        try:
            set_busy(True)
            cybot_socket.sendall((text + "\n").encode("utf-8"))
            log(f"Command sent: {text}", tag="sent")
        except Exception as e:
            log(f"Send Failed: {e}", tag="alert")
            disconnect_from_cybot()

    def clear_map_objects():
        state["scan_objects"] = []
        state["latest_scan"] = []
        state["hazards"] = []
        redraw_map()
        log("Cleared scanned objects & hazard markers from map.")

    def keystrokes(event):
        letter = event.char
        send_command(event.char)

    # ---------------------------------------------------------------------------
    # TOP LEVEL LAYOUT
    # ---------------------------------------------------------------------------

    # Left frame with controls for the user to configure the cybot
    control_frame = ttk.Frame(root, padding=10, relief="solid", borderwidth=1)
    control_frame.pack(side="left", fill="y")

    # Right frame with output
    output_frame = ttk.Frame(root, padding=10, relief="solid", borderwidth=1)
    output_frame.pack(side="left", fill="both", expand=True)


    # ---------------------------------------------------------------------------
    # OUTPUT LOG PANE (child of output_frame)
    # ---------------------------------------------------------------------------

    # Output log widget
    log_frame = ttk.Frame(output_frame)
    log_frame.pack(side="top", fill="both", expand=True)

    # text box
    log_output = tk.Text(log_frame, width=60, height=12, state="disabled")
    log_output.pack(side="left", fill="both", expand=True)

    # Log scrollbar
    log_scroll = ttk.Scrollbar(log_frame, orient="vertical", command=log_output.yview)
    log_output.configure(yscrollcommand=log_scroll.set)
    log_scroll.pack(side="right", fill="y")

    # Configure log color tags
    log_output.tag_configure("alert", foreground="#b71c1c", background="#ffebee")
    log_output.tag_configure("success", foreground="#1b5e20", background="#e8f5e9")
    log_output.tag_configure("hud", foreground="#37474f")
    log_output.tag_configure("sent", foreground="#0d47a1")


    # ---------------------------------------------------------------------------
    # CONTROL PANE (child of control_frame)
    # ---------------------------------------------------------------------------

    # Label
    ttk.Label(control_frame, text="Controls", font=("TkDefaultFont", 12, "bold")).pack(pady=(0, 8))

    # --- Connect the bot ---
    connect_button = ttk.Button(control_frame, text="Connect", command=connect_to_cybot)
    connect_button.pack()


    # --- This just labels where the target rack is ---
    mission_form = ttk.LabelFrame(control_frame, text="Update map", padding=8)
    mission_form.pack(fill="x", pady=5)

    # Location drop down options
    # Defaults


    m_rack1 = tk.StringVar(value="Bottom-Left (0)")
    m_side1 = tk.StringVar(value="LEFT (West)")
    m_rack2 = tk.StringVar(value="Top-Right (3)")
    m_side2 = tk.StringVar(value="RIGHT (East)")

    # First rack and side
    ttk.Label(mission_form, text="Rack 1 (Green):", foreground="green").grid(row=0, column=0, sticky="w", pady=2)
    ttk.Combobox(mission_form,
                textvariable=m_rack1,
                values=list(RACKS.keys()),
                state="readonly",
                width=14).grid(row=0, column=1, pady=2)
    ttk.Combobox(mission_form,
                textvariable=m_side1,
                values=list(SIDES.keys()),
                state="readonly",
                width=11).grid(row=0, column=2, pady=2, padx=(4, 0))

    # Second rack and side
    ttk.Label(mission_form, text="Rack 2 (Orange):", foreground="orange").grid(row=1, column=0, sticky="w", pady=2)
    ttk.Combobox(mission_form,
                textvariable=m_rack2,
                values=list(RACKS.keys()),
                state="readonly",
                width=14).grid(row=1, column=1, pady=2)
    ttk.Combobox(mission_form,
                textvariable=m_side2,
                values=list(SIDES.keys()),
                state="readonly",
                width=6).grid(row=1, column=2, pady=2, padx=(4, 0))

    for var in (m_rack1, m_side1, m_rack2, m_side2):
        var.trace_add("write", lambda *_: redraw_map()) #make function for redrawing map



    ttk.Label(control_frame, text="Manual Controls",
                font=("TkDefaultFont", 12, "bold")).pack(pady=(0, 4))
    ttk.Label(control_frame, text="(Keyboard shortcuts active!)",
                foreground="#555").pack(pady=(0, 6))

    # --- Drive Pad ---
    drive_box = ttk.LabelFrame(control_frame, text="Drive (Auto-Stops on Hazards)", padding=8)
    drive_box.pack(fill="x", pady=4)

    btn_e = ttk.Button(drive_box, text="Cruise 45cm (e)", command=lambda: send_command("e"))
    btn_w = ttk.Button(drive_box, text="Forward 20cm (w)", command=lambda: send_command("w"))
    btn_q = ttk.Button(drive_box, text="Creep 5cm (q)", command=lambda: send_command("q"))
    btn_s = ttk.Button(drive_box, text="Back 10cm (s)", command=lambda: send_command("s"))

    btn_e.grid(row=0, column=0, columnspan=2, sticky="ew", pady=2)
    btn_w.grid(row=1, column=0, columnspan=2, sticky="ew", pady=2)
    btn_q.grid(row=2, column=0, sticky="ew", padx=(0, 2), pady=2)
    btn_s.grid(row=2, column=1, sticky="ew", padx=(2, 0), pady=2)
    drive_box.columnconfigure(0, weight=1)
    drive_box.columnconfigure(1, weight=1)

    # --- Turn Pad ---
    turn_box = ttk.LabelFrame(control_frame, text="Turn (Calibrated)", padding=8)
    turn_box.pack(fill="x", pady=4)

    btn_a = ttk.Button(turn_box, text="◀ Left 15° (a)", command=lambda: send_command("a"))
    btn_d = ttk.Button(turn_box, text="Right 15° (d) ▶", command=lambda: send_command("d"))
    btn_z = ttk.Button(turn_box, text="⟲ Left 90° (z)", command=lambda: send_command("z"))
    btn_c = ttk.Button(turn_box, text="Right 90° (c) ⟳", command=lambda: send_command("c"))
    btn_x = ttk.Button(turn_box, text="U-Turn 180° (x)", command=lambda: send_command("x"))

    btn_a.grid(row=0, column=0, sticky="ew", padx=(0, 2), pady=2)
    btn_d.grid(row=0, column=1, sticky="ew", padx=(2, 0), pady=2)
    btn_z.grid(row=1, column=0, sticky="ew", padx=(0, 2), pady=2)
    btn_c.grid(row=1, column=1, sticky="ew", padx=(2, 0), pady=2)
    btn_x.grid(row=2, column=0, columnspan=2, sticky="ew", pady=2)
    turn_box.columnconfigure(0, weight=1)
    turn_box.columnconfigure(1, weight=1)

    # --- Sensors & Mission Actions ---
    action_box = ttk.LabelFrame(control_frame, text="Sensors & Mission", padding=8)
    action_box.pack(fill="x", pady=4)

    btn_m = ttk.Button(action_box, text="Scan 180° + Radar (m)", command=lambda: send_command("m"))
    btn_i = ttk.Button(action_box, text="Full Status / Cliffs (i)", command=lambda: send_command("i"))
    btn_p = ttk.Button(action_box, text="Confirm Rack Pickup (p)", command=lambda: send_command("p"))
    btn_f = ttk.Button(action_box, text="Confirm Drop-Off / Finish (f)", command=lambda: send_command("f"))
    btn_r = ttk.Button(action_box, text="Reset SW Corner & HDG (r)", command=lambda: send_command("r"))

    for b in (btn_m, btn_i, btn_p, btn_f, btn_r):
        b.pack(fill="x", pady=2)

    busy_buttons.extend([
        btn_e, btn_w, btn_q, btn_s,
        btn_a, btn_d, btn_z, btn_c, btn_x,
        btn_m, btn_i, btn_p, btn_f, btn_r,
    ])

    # Bind keys so that keyboard can call commands
    root.bind('<Key>', keystrokes)


    # ---------------------------------------------------------------------------
    # TESTFIELD CANVAS
    # ---------------------------------------------------------------------------

    #---  this gives extra info at all times when navigating  ----
    telem_frame = ttk.LabelFrame(output_frame, text="Live Telemetry", padding=6)
    telem_frame.pack(side="top", fill="x", pady=(0, 6))

    hdg_var = tk.StringVar(value="0.0° (N)")
    pos_var = tk.StringVar(value="(22, 22) cm") #this will probably need to change because we won't know where it starts from
    front_var = tk.StringVar(value="-- cm")
    status_var = tk.StringVar(value="Disconnected")
    mission_var = tk.StringVar(value="Pickups: 0/2  |  Delivered: 0/2  |  Dest: Not found")
    cliff_var = tk.StringVar(value="Cliffs  L:--  FL:--  FR:--  R:--")

    row1 = ttk.Frame(telem_frame)
    row1.pack(fill="x")
    ttk.Label(row1, text="Heading:", font=("TkDefaultFont", 9, "bold")).pack(side="left")
    ttk.Label(row1, textvariable=hdg_var, width=12).pack(side="left", padx=(2, 12))
    ttk.Label(row1, text="Est Pos:", font=("TkDefaultFont", 9, "bold")).pack(side="left")
    ttk.Label(row1, textvariable=pos_var, width=13).pack(side="left", padx=(2, 12))
    ttk.Label(row1, text="Front PING:", font=("TkDefaultFont", 9, "bold")).pack(side="left")
    ttk.Label(row1, textvariable=front_var, width=10).pack(side="left", padx=(2, 12))
    ttk.Label(row1, textvariable=cliff_var, foreground="black").pack(side="right")

    row2 = ttk.Frame(telem_frame)
    row2.pack(fill="x", pady=(3, 0))
    ttk.Label(row2, textvariable=mission_var, font=("TkDefaultFont", 9, "bold"),
              foreground="#1565c0").pack(side="left")
    ttk.Label(row2, textvariable=status_var).pack(side="right")
    ttk.Label(row2, text="Status:", font=("TkDefaultFont", 9, "bold")).pack(side="right", padx=(10, 2))

    
    # Canvas
    canvas_width = int(ARENA_W_CM * PX_PER_CM) + 2 * CANVAS_MARGIN
    canvas_height = int(ARENA_H_CM * PX_PER_CM) + 2 * CANVAS_MARGIN

    canvas_title = ttk.Label(output_frame, text="Test Field Visualization")
    canvas_title.pack(side="top", anchor="w", pady=(10, 2))

    field_canvas = tk.Canvas(output_frame, width=canvas_width, height=canvas_height,
                            background="white", highlightthickness=1,
                            highlightbackground="gray")
    field_canvas.pack(side="top", pady=(0, 6))
    
    #this makes sure that it only inputs the key pressed when on the textbox
    def on_key_press(event):
        focused = root.focus_get()
        if isinstance(focused, ttk.Combobox) and str(focused.cget("state")) == "readonly":
            pass
        elif isinstance(focused, (tk.Entry, ttk.Entry, ttk.Spinbox, tk.Text)):
            return
        # Ignore Control shortcuts (all platforms) and Command shortcuts (macOS)
        mod_mask = 0x4 | (0x8 if sys.platform == "darwin" else 0)
        if event.state & mod_mask:
            return
        ch = event.char.lower()
        if ch and ch in MANUAL_KEYS:
            send_command(ch)

    def on_close():
        nonlocal is_closing, poll_job_id
        is_closing = True
        if poll_job_id is not None:
            try:
                root.after_cancel(poll_job_id)
            except tk.TclError:
                pass
            poll_job_id = None
        disconnect_from_cybot(silent=True)
        root.destroy()

    root.bind("<KeyPress>", on_key_press)
    root.protocol("WM_DELETE_WINDOW", on_close)

    # Start main-thread queue poller & initial draw
    poll_job_id = root.after(20, poll_incoming_queue)
    update_telemetry_labels()
    redraw_map()

    # ---------------------------------------------------------------------------
    # START
    # ---------------------------------------------------------------------------
    log("Click \"Connect\" to try to connect to the server/cybot. START SERVER FIRST!")
    root.mainloop()


if __name__ == "__main__":
    build_and_run_gui()
