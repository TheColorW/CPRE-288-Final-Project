"""
This is based on v.1 it uses "threads" to allow for background work and doesn't
freeze up the system. It also displays the arena, racks, telemetry, scanned objects, and hazards
accurately.

Author: Joseph Rial & Jonas Jaritz
"""

# ---------------------------------------------------------------------------
# IMPORTS
# ---------------------------------------------------------------------------
import math
import queue
import socket
import threading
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

# Sizes in cm
ARENA_W_CM = 427.0
ARENA_H_CM = 244.0
ROBOT_RADIUS_CM = 17.0
RACK_W_CM = 31.0
RACK_H_CM = 62.0
DEST_SIZE_CM = 61.0
HOLE_SIZE_CM = 61.0
BOX_DIAM_CM = 13.0

PX_PER_CM = 1.5     # canvas pixels per cm
MARGIN = 36         # extra space around the arena so the badges don't get cut off

START_X = 22.5
START_Y = 22.5
CENTER_X = ARENA_W_CM / 2
CENTER_Y = ARENA_H_CM / 2

# Known arena corners -- to help set up? =====================
CORNERS = {
    "SW Corner (BL)": (START_X, START_Y),
    "NW Corner (TL)": (START_X, ARENA_H_CM - START_Y),
    "SE Corner (BR)": (ARENA_W_CM - START_X, START_Y),
    "NE Corner (TR)": (ARENA_W_CM - START_X, ARENA_H_CM - START_Y),
}

# Rack centers in cm: (x, y, label)
RACK_GEOMETRY = {
    0: (260.0, 31.0, "BL (0)"),
    1: (76.0, 213.0, "TL (1)"),
    2: (352.0, 31.0, "BR (2)"),
    3: (167.0, 213.0, "TR (3)"),
}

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

MANUAL_KEYS = "qwesadzcxmipfrh"

# ---------------------------------------------------------------------------
# GLOBALS
# ---------------------------------------------------------------------------
state = {}                      # filled in by reset_state()
cybot_socket = None
incoming = queue.Queue()        # reader thread puts lines here, GUI thread reads them
busy = False
busy_job = None
busy_buttons = []


def reset_state():
    state["localized"] = False
    state["has_hud"] = False
    state["raw_x"] = START_X
    state["raw_y"] = START_Y
    state["offset_x"] = CENTER_X - START_X
    state["offset_y"] = CENTER_Y - START_Y
    state["x"] = CENTER_X
    state["y"] = CENTER_Y
    state["hdg"] = 0.0
    state["compass"] = "N"
    state["front"] = "--"
    state["status"] = "Disconnected"
    state["cliffs"] = ["--", "--", "--", "--"]
    state["picked"] = 0
    state["delivered"] = 0
    state["dest"] = None        # (x, y) once found
    state["trail"] = [(CENTER_X, CENTER_Y)]
    state["scan_objects"] = []  # all objects seen so far
    state["latest_scan"] = []   # objects from the most recent scan
    state["hazards"] = []       # {x, y, kind} where kind is "bump" or "hole"


reset_state()


# ---------------------------------------------------------------------------
# HELPER FUNCTIONS
# ---------------------------------------------------------------------------
def cm_to_px(x_cm, y_cm):
    # Canvas y goes down while arena y goes up, so flip y
    px = MARGIN + x_cm * PX_PER_CM
    py = MARGIN + (ARENA_H_CM - y_cm) * PX_PER_CM
    return px, py


def project_point(x, y, bearing_deg, dist):
    # Project a point from (x, y) at bearing_deg (0 = North/+y, 90 = East/+x)
    rad = math.radians(bearing_deg)
    return x + dist * math.sin(rad), y + dist * math.cos(rad)


def near_rack(x, y, margin=12.0):
    # Racks are already drawn on the map, so skip scanned hits that overlap a known rack
    for cx, cy, _label in RACK_GEOMETRY.values():
        if abs(x - cx) <= RACK_W_CM / 2 + margin and abs(y - cy) <= RACK_H_CM / 2 + margin:
            return True
    return False


# ---------------------------------------------------------------------------
# to socket functions
# ---------------------------------------------------------------------------
def log(msg, tag=None):
    log_output.configure(state="normal")
    if tag:
        log_output.insert("end", msg + "\n", tag)
    else:
        log_output.insert("end", msg + "\n")
    log_output.see("end")
    log_output.configure(state="disabled")


def set_busy(value):
    # Disable command buttons while the CyBot is executing a command
    global busy, busy_job
    busy = value
    if busy_job is not None:
        root.after_cancel(busy_job)
        busy_job = None
    for btn in busy_buttons:
        if busy:
            btn.state(["disabled"])
        else:
            btn.state(["!disabled"])
    if busy:
        busy_job = root.after(8000, lambda: set_busy(False))  # timeout after 8 sec


def update_telemetry():
    hdg_var.set(f"{state['hdg']:.1f}° ({state['compass']})")
    if state["localized"]:
        pos_var.set(f"({state['x']:.1f}, {state['y']:.1f}) cm")
    else:
        pos_var.set(f"? ({state['x']:.1f}, {state['y']:.1f})")
    front_var.set(f"{state['front']} cm")
    status_var.set(state["status"])

    if state["dest"] is None:
        dest_str = "Not found"
    else:
        dest_str = f"FOUND ({state['dest'][0]:.0f}, {state['dest'][1]:.0f})"
    mission_var.set(f"Pickups: {state['picked']}/2  |  Delivered: {state['delivered']}/2  |  Dest: {dest_str}")

    c = state["cliffs"]
    cliff_var.set(f"Cliffs  L:{c[0]}  FL:{c[1]}  FR:{c[2]}  R:{c[3]}")


# ---------------------------------------------------------------------------
# DRAWING
# ---------------------------------------------------------------------------
def draw_rack_side(rack_id, side, color, badge):
    # Colored strip on the target side of the rack + a numbered badge
    cx, cy, _label = RACK_GEOMETRY[rack_id]
    hw = RACK_W_CM / 2
    hh = RACK_H_CM / 2

    if side == "L":
        x1, y1, x2, y2 = cx - hw - 10, cy - hh, cx - hw, cy + hh
        bx, by = cx - hw - 18, cy
    elif side == "R":
        x1, y1, x2, y2 = cx + hw, cy - hh, cx + hw + 10, cy + hh
        bx, by = cx + hw + 18, cy
    elif side == "N":
        x1, y1, x2, y2 = cx - hw, cy + hh, cx + hw, cy + hh + 10
        bx, by = cx, cy + hh + 18
    else:  # S
        x1, y1, x2, y2 = cx - hw, cy - hh - 10, cx + hw, cy - hh
        bx, by = cx, cy - hh - 18

    px1, py1 = cm_to_px(x1, y2)
    px2, py2 = cm_to_px(x2, y1)
    field_canvas.create_rectangle(px1, py1, px2, py2, fill=color, outline=color)

    bpx, bpy = cm_to_px(bx, by)
    field_canvas.create_oval(bpx - 9, bpy - 9, bpx + 9, bpy + 9, fill=color, outline="white")
    field_canvas.create_text(bpx, bpy, text=badge, fill="white", font=("TkDefaultFont", 8, "bold"))


def redraw_map(): #change to update other corners?
    field_canvas.delete("all")

    # Arena floor
    x0, y0 = cm_to_px(0, ARENA_H_CM)
    x1, y1 = cm_to_px(ARENA_W_CM, 0)
    field_canvas.create_rectangle(x0, y0, x1, y1, fill="white", outline="black", width=3)

    # Known racks
    for cx, cy, label in RACK_GEOMETRY.values():
        rx1, ry1 = cm_to_px(cx - RACK_W_CM / 2, cy + RACK_H_CM / 2)
        rx2, ry2 = cm_to_px(cx + RACK_W_CM / 2, cy - RACK_H_CM / 2)
        field_canvas.create_rectangle(rx1, ry1, rx2, ry2, fill="#4a6877", outline="black", width=2)
        cpx, cpy = cm_to_px(cx, cy)
        field_canvas.create_text(cpx, cpy, text=label, fill="white")

    # Selected target rack sides
    draw_rack_side(RACKS[m_rack1.get()], SIDES[m_side1.get()], "green", "1")
    draw_rack_side(RACKS[m_rack2.get()], SIDES[m_side2.get()], "orange", "2")

    # Path trail
    if len(state["trail"]) >= 2:
        pts = []
        for tx, ty in state["trail"]:
            px, py = cm_to_px(tx, ty)
            pts.extend([px, py])
        field_canvas.create_line(*pts, fill="#64b5f6", width=2, dash=(4, 3))

    # Destination mat
    if state["dest"] is not None:
        dpx, dpy = cm_to_px(state["dest"][0], state["dest"][1])
        half = DEST_SIZE_CM / 2 * PX_PER_CM
        field_canvas.create_rectangle(
            dpx - half, dpy - half, dpx + half, dpy + half,
            fill="#ffd54f", outline="#f57f17", width=2,
        )
        field_canvas.create_text(dpx, dpy, text="DEST", font=("TkDefaultFont", 8, "bold"))

    # Hazards (black holes and bumped fallen boxes)
    for haz in state["hazards"]:
        hpx, hpy = cm_to_px(haz["x"], haz["y"])
        if haz["kind"] == "hole":
            half = HOLE_SIZE_CM / 2 * PX_PER_CM
            field_canvas.create_rectangle(
                hpx - half, hpy - half, hpx + half, hpy + half,
                fill="black", outline="red", width=2,
            )
            field_canvas.create_text(hpx, hpy, text="HOLE", fill="red", font=("TkDefaultFont", 8, "bold"))
        else:
            r = BOX_DIAM_CM / 2 * PX_PER_CM
            field_canvas.create_oval(
                hpx - r, hpy - r, hpx + r, hpy + r,
                fill="#ec407a", outline="#880e4f", width=2,
            )
            field_canvas.create_text(
                hpx, hpy - r - 8, text="BOX", fill="#880e4f",
                font=("TkDefaultFont", 7, "bold"),
            )

    # Scanned objects
    for obj in state["scan_objects"]:
        opx, opy = cm_to_px(obj["x"], obj["y"])
        r = max(5, min(14, obj["w"] / 2 * PX_PER_CM))  # clamp dot size so it stays readable
        field_canvas.create_oval(opx - r, opy - r, opx + r, opy + r, fill="#ffb300", outline="#e65100", width=2)

    # Highlight objects from the newest scan with a red ring and distance label
    for obj in state["latest_scan"]:
        opx, opy = cm_to_px(obj["x"], obj["y"])
        field_canvas.create_oval(opx - 7, opy - 7, opx + 7, opy + 7, outline="#d84315", width=2)
        field_canvas.create_text(
            opx, opy - 12, text=f"{obj['dist']:.0f}cm", fill="#bf360c",
            font=("TkDefaultFont", 7, "bold"),
        )

    # Robot body + heading arrow
    bx, by = cm_to_px(state["x"], state["y"])
    rr = ROBOT_RADIUS_CM * PX_PER_CM
    field_canvas.create_oval(bx - rr, by - rr, bx + rr, by + rr, fill="#1e88e5", outline="#0d47a1", width=2)
    hdg = math.radians(state["hdg"])
    ax = bx + (rr + 8) * math.sin(hdg)
    ay = by - (rr + 8) * math.cos(hdg)
    field_canvas.create_line(bx, by, ax, ay, fill="white", width=3, arrow="last")


# ---------------------------------------------------------------------------
# Getting data from bot
# ---------------------------------------------------------------------------
def handle_line(line):
    # Runs on the GUI thread check_queue
    line = line.strip()
    if line == "":
        return

    parts = [p.strip() for p in line.split(",", 6)]
    tag = parts[0].upper()

    if tag == "END":
        set_busy(False)
        return

    # Log the raw line with color based on message type
    if "!!" in line:
        log(line, "alert")
    elif "***" in line:
        log(line, "success")
    elif tag == "HUD":
        log(line, "hud")
    else:
        log(line)

    try:
        if tag == "HUD" and len(parts) == 7:
            state["hdg"] = float(parts[1])
            state["compass"] = parts[2]
            raw_x = float(parts[3])
            raw_y = float(parts[4])
            state["raw_x"] = raw_x
            state["raw_y"] = raw_y

            # On the very first HUD while unlocalized, anchor it to the arena center
            if not state["has_hud"] and not state["localized"]:
                state["offset_x"] = CENTER_X - raw_x
                state["offset_y"] = CENTER_Y - raw_y
                state["trail"] = [(CENTER_X, CENTER_Y)]
            state["has_hud"] = True

            state["x"] = raw_x + state["offset_x"]
            state["y"] = raw_y + state["offset_y"]
            state["front"] = parts[5]
            state["status"] = parts[6]

            # Only add to the trail if the bot moved at least 3 cm
            last_x, last_y = state["trail"][-1]
            if math.hypot(state["x"] - last_x, state["y"] - last_y) >= 3.0:
                state["trail"].append((state["x"], state["y"]))

            if "DESTINATION" in state["status"].upper():
                log("FINAL DESTINATION REACHED! Press 'f' to confirm drop-off.", "gold")
            update_telemetry()
            redraw_map()

        elif tag in ("SCAN", "SCAN_START", "SCAN_HEADER"):
            state["latest_scan"] = []
            redraw_map()

        elif tag == "OBJ" and len(parts) == 7:
            angle = float(parts[2])
            dist = float(parts[3])
            width = float(parts[5])
            kind = parts[6].upper()

            # Servo 90 = straight ahead, 0 = right, 180 = left
            bearing = state["hdg"] + (90 - angle)
            ox, oy = project_point(state["x"], state["y"], bearing, dist + 10)
            obj = {"x": ox, "y": oy, "w": width, "dist": dist, "kind": kind}
            state["latest_scan"].append(dict(obj))

            # Deduplicate nearby hits; only filter out-of-arena and known racks once localized
            is_new = True
            for old in state["scan_objects"]:
                if math.hypot(ox - old["x"], oy - old["y"]) < 16:
                    is_new = False
                    break
            if is_new:
                if not state["localized"]:
                    state["scan_objects"].append(obj)
                else:
                    in_arena = 0 <= ox <= ARENA_W_CM and 0 <= oy <= ARENA_H_CM
                    if in_arena and not near_rack(ox, oy):
                        state["scan_objects"].append(obj)
            redraw_map()

        elif tag == "DEST" and len(parts) == 3:
            dx_pos = float(parts[1]) + state["offset_x"]
            dy_pos = float(parts[2]) + state["offset_y"]
            state["dest"] = (dx_pos, dy_pos)
            log(f"FINAL DESTINATION FOUND at ({dx_pos:.0f}, {dy_pos:.0f}) cm!", "gold")
            update_telemetry()
            redraw_map()

        elif tag == "CLIFF" and len(parts) == 5:
            state["cliffs"] = parts[1:5]
            update_telemetry()

        elif tag == "PICKUP" and len(parts) >= 2:
            state["picked"] = int(parts[1])
            log(f"Rack Pickup #{state['picked']} confirmed!", "info")
            update_telemetry()

        elif tag == "DROPOFF" and len(parts) >= 2:
            state["delivered"] = int(parts[1])
            if state["delivered"] < 2:
                log(f"Drop-off #{state['delivered']} confirmed! Head to Rack #2.", "success")
            else:
                log(f"Drop-off #{state['delivered']} confirmed!", "success")
            update_telemetry()

        elif tag == "COMPLETE":
            state["delivered"] = 2
            log("ORDER COMPLETE! (2/2 DELIVERED)", "success")
            update_telemetry()

        elif tag == "HAZARD" and len(parts) >= 3:
            kind = parts[1].lower()
            offset = float(parts[2])   # degrees clockwise from the front of the bot
            bearing = state["hdg"] + offset
            hx, hy = project_point(state["x"], state["y"], bearing, ROBOT_RADIUS_CM + 6)
            state["hazards"].append({"x": hx, "y": hy, "kind": kind})
            redraw_map()

        elif tag in ("WALL", "WALL_ALERT"):
            msg = parts[1] if len(parts) >= 2 and parts[1] else "Wall alert"
            if "!!" not in line:
                log(msg, "warn")

        elif tag == "RESET":
            reset_state()
            state["status"] = "Reset (Unlocalized)"
            log("Pose & map reset to center (unlocalized). Pick a corner", "info")
            update_telemetry()
            redraw_map()

    except ValueError:
        log("Bad line from cybot: " + line, "alert")


def socket_reader(sock):
    # Runs in the background thread. Reads one line at a time and hands it to the GUI.
    cybot = sock.makefile("rb")
    try:
        while True:
            line = cybot.readline()
            if line == b"":     # empty means the other side closed
                break
            incoming.put(("line", sock, line.decode(errors="replace")))
    except OSError:
        pass                    # socket was closed by us
    finally:
        cybot.close()
    incoming.put(("eof", sock, ""))


def check_queue():
    # Runs on the GUI thread every 20 ms because Tkinter widgets aren't thread-safe.**cover more in depth
    while not incoming.empty():
        kind, sock, line = incoming.get()
        if sock is not cybot_socket:
            continue            # ignore leftover messages from an old connection
        if kind == "line":
            handle_line(line)
        else:
            disconnect()
    root.after(20, check_queue)


# ---------------------------------------------------------------------------
# CONNECTION
# ---------------------------------------------------------------------------
def connect():
    global cybot_socket
    if cybot_socket is not None:
        return
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(3)          # avoid freezing forever on a bad IP
    try:
        sock.connect((HOST, PORT))   # server has to be running first
    except OSError as e:
        sock.close()
        log(f"Connection failed: {e}", "alert")
        return
    sock.settimeout(None)

    cybot_socket = sock
    threading.Thread(target=socket_reader, args=(sock,), daemon=True).start()

    state["status"] = "Connected"
    update_telemetry()
    connect_button.configure(text="Disconnect", command=disconnect)
    log(f"Connected to {HOST}:{PORT}", "success")


def disconnect():
    global cybot_socket
    if cybot_socket is not None:
        sock = cybot_socket
        cybot_socket = None
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        sock.close()
        log("Disconnected")
    set_busy(False)
    state["status"] = "Disconnected"
    update_telemetry()
    connect_button.configure(text="Connect", command=connect)


def send_command(text):
    if cybot_socket is None:
        log("ERROR: Not Connected", "alert")
        return
    if busy:
        return
    try:
        cybot_socket.sendall((text + "\n").encode())
    except OSError as e:
        log(f"Send failed: {e}", "alert")
        disconnect()
        return
    set_busy(True)
    log(f"Command sent: {text}", "sent")


def on_key(event):
    if isinstance(root.focus_get(), (tk.Entry, ttk.Entry)):
        return
    if event.char != "" and event.char.lower() in MANUAL_KEYS:
        send_command(event.char.lower())


def clear_map_objects():
    state["scan_objects"] = []
    state["latest_scan"] = []
    state["hazards"] = []
    redraw_map()
    log("Cleared scanned objects & hazard markers from map.")


def localize_at(target_x, target_y, label=None):
    # Lock the robot's real arena position and shift everything mapped so far by (dx, dy)
    dx = target_x - state["x"]
    dy = target_y - state["y"]

    state["offset_x"] = target_x - state["raw_x"]
    state["offset_y"] = target_y - state["raw_y"]
    state["x"] = target_x
    state["y"] = target_y
    state["localized"] = True

    state["trail"] = [(tx + dx, ty + dy) for tx, ty in state["trail"]]
    if state["dest"] is not None:
        state["dest"] = (state["dest"][0] + dx, state["dest"][1] + dy)
    for haz in state["hazards"]:
        haz["x"] += dx
        haz["y"] += dy
    for obj in state["latest_scan"]:
        obj["x"] += dx
        obj["y"] += dy

    # Shift persisted scan objects and now filter out known racks and out-of-arena hits
    filtered = []
    for obj in state["scan_objects"]:
        nx = obj["x"] + dx
        ny = obj["y"] + dy
        if 0 <= nx <= ARENA_W_CM and 0 <= ny <= ARENA_H_CM and not near_rack(nx, ny):
            obj["x"] = nx
            obj["y"] = ny
            filtered.append(obj)
    state["scan_objects"] = filtered

    where = f"{label} " if label else ""
    log(f"Localized at {where}({target_x:.1f}, {target_y:.1f}) cm", "info")
    root.focus_set()
    update_telemetry()
    redraw_map()


def localize_corner():
    name = loc_corner_var.get()
    cx, cy = CORNERS[name]
    localize_at(cx, cy, label=name)


def localize_xy(_event=None):
    try:
        x_cm = float(loc_x_var.get())
        y_cm = float(loc_y_var.get())
    except ValueError:
        log("Enter valid numbers for X and Y (in cm).", "alert")
        return
    x_cm = max(0.0, min(ARENA_W_CM, x_cm))
    y_cm = max(0.0, min(ARENA_H_CM, y_cm))
    localize_at(x_cm, y_cm)


def on_close():
    disconnect()
    root.destroy()


def make_button(parent, text, key):
    # Create a command button and track it so set_busy can disable/enable it
    btn = ttk.Button(parent, text=text, command=lambda: send_command(key))
    busy_buttons.append(btn)
    return btn


# ---------------------------------------------------------------------------
# WINDOW LAYOUT
# ---------------------------------------------------------------------------
root = tk.Tk()
root.title("Galumph's Robo Delivery v0.2")
root.geometry("1120x780")
root.minsize(980, 700)

# Left = controls, Right = output
control_frame = ttk.Frame(root, padding=10, relief="solid", borderwidth=1)
control_frame.pack(side="left", fill="y")

output_frame = ttk.Frame(root, padding=10, relief="solid", borderwidth=1)
output_frame.pack(side="left", fill="both", expand=True)

# ---- log ----
log_frame = ttk.Frame(output_frame)
log_frame.pack(side="top", fill="both", expand=True)

log_output = tk.Text(log_frame, width=60, height=12, state="disabled")
log_output.pack(side="left", fill="both", expand=True)

log_scroll = ttk.Scrollbar(log_frame, orient="vertical", command=log_output.yview)
log_output.configure(yscrollcommand=log_scroll.set)
log_scroll.pack(side="right", fill="y")

log_output.tag_configure("alert", foreground="#b71c1c", background="#ffebee")
log_output.tag_configure("success", foreground="#1b5e20", background="#e8f5e9")
log_output.tag_configure("hud", foreground="#37474f")
log_output.tag_configure("sent", foreground="#0d47a1")
log_output.tag_configure("info", foreground="#0d47a1", background="#e3f2fd")
log_output.tag_configure("warn", foreground="#e65100", background="#fff3e0")
log_output.tag_configure("gold", foreground="#e65100", background="#fff8e1")

# ---- telemetry ----
telem_frame = ttk.LabelFrame(output_frame, text="Live Telemetry", padding=6)
telem_frame.pack(side="top", fill="x", pady=(0, 6))

hdg_var = tk.StringVar(value="0.0° (N)")
pos_var = tk.StringVar(value=f"? ({CENTER_X:.1f}, {CENTER_Y:.1f})")
front_var = tk.StringVar(value="-- cm")
status_var = tk.StringVar(value="Disconnected")
mission_var = tk.StringVar(value="Pickups: 0/2  |  Delivered: 0/2  |  Dest: Not found")
cliff_var = tk.StringVar(value="Cliffs  L:--  FL:--  FR:--  R:--")

row1 = ttk.Frame(telem_frame)
row1.pack(fill="x")
ttk.Label(row1, text="Heading:").pack(side="left")
ttk.Label(row1, textvariable=hdg_var, width=12).pack(side="left", padx=(2, 12))
ttk.Label(row1, text="Est Pos:").pack(side="left")
ttk.Label(row1, textvariable=pos_var, width=15).pack(side="left", padx=(2, 12))
ttk.Label(row1, text="Front PING:").pack(side="left")
ttk.Label(row1, textvariable=front_var, width=10).pack(side="left", padx=(2, 12))
ttk.Label(row1, textvariable=cliff_var).pack(side="right")

row2 = ttk.Frame(telem_frame)
row2.pack(fill="x", pady=(3, 0))
ttk.Label(row2, textvariable=mission_var, foreground="#1565c0").pack(side="left")
ttk.Label(row2, textvariable=status_var).pack(side="right")
ttk.Label(row2, text="Status:").pack(side="right", padx=(10, 2))

# ---- canvas ----
canvas_w = int(ARENA_W_CM * PX_PER_CM) + 2 * MARGIN
canvas_h = int(ARENA_H_CM * PX_PER_CM) + 2 * MARGIN

ttk.Label(output_frame, text="Test Field Visualization").pack(side="top", anchor="w", pady=(10, 2))
field_canvas = tk.Canvas(output_frame, width=canvas_w, height=canvas_h, background="white")
field_canvas.pack(side="top", pady=(0, 6))

# ---- controls ----
ttk.Label(control_frame, text="Controls", font=("TkDefaultFont", 12, "bold")).pack(pady=(0, 8))

connect_button = ttk.Button(control_frame, text="Connect", command=connect)
connect_button.pack()

# Rack target selection dropdowns
mission_form = ttk.LabelFrame(control_frame, text="Update map", padding=8)
mission_form.pack(fill="x", pady=5)

m_rack1 = tk.StringVar(value="Bottom-Left (0)")
m_side1 = tk.StringVar(value="LEFT (West)")
m_rack2 = tk.StringVar(value="Top-Right (3)")
m_side2 = tk.StringVar(value="RIGHT (East)")

ttk.Label(mission_form, text="Rack 1 (Green):", foreground="green").grid(row=0, column=0, sticky="w", pady=2)
ttk.Combobox(mission_form, textvariable=m_rack1, values=list(RACKS), state="readonly", width=14).grid(row=0, column=1)
ttk.Combobox(mission_form, textvariable=m_side1, values=list(SIDES), state="readonly", width=11).grid(row=0, column=2, padx=(4, 0))

ttk.Label(mission_form, text="Rack 2 (Orange):", foreground="orange").grid(row=1, column=0, sticky="w", pady=2)
ttk.Combobox(mission_form, textvariable=m_rack2, values=list(RACKS), state="readonly", width=14).grid(row=1, column=1)
ttk.Combobox(mission_form, textvariable=m_side2, values=list(SIDES), state="readonly", width=11).grid(row=1, column=2, padx=(4, 0))

# Redraw the map whenever a dropdown changes
for var in (m_rack1, m_side1, m_rack2, m_side2):
    var.trace_add("write", lambda *args: redraw_map())

# Localize robot position (snap to a corner or type X, Y in cm)
loc_box = ttk.LabelFrame(control_frame, text="Localize Position", padding=6)
loc_box.pack(fill="x", pady=4)

loc_corner_var = tk.StringVar(value="SW Corner (BL)")
ttk.Combobox(loc_box, textvariable=loc_corner_var, values=list(CORNERS), state="readonly", width=16).grid(row=0, column=0, columnspan=4, sticky="ew")
ttk.Button(loc_box, text="Set Corner", command=localize_corner).grid(row=0, column=4, padx=(4, 0), sticky="ew")

loc_x_var = tk.StringVar(value="22.5")
loc_y_var = tk.StringVar(value="22.5")
ttk.Label(loc_box, text="X:").grid(row=1, column=0, sticky="w", pady=(4, 0))
loc_x_entry = ttk.Entry(loc_box, textvariable=loc_x_var, width=6)
loc_x_entry.grid(row=1, column=1, sticky="ew", padx=(2, 6), pady=(4, 0))
ttk.Label(loc_box, text="Y:").grid(row=1, column=2, sticky="w", pady=(4, 0))
loc_y_entry = ttk.Entry(loc_box, textvariable=loc_y_var, width=6)
loc_y_entry.grid(row=1, column=3, sticky="ew", padx=(2, 0), pady=(4, 0))
ttk.Button(loc_box, text="Set XY", command=localize_xy).grid(row=1, column=4, padx=(4, 0), pady=(4, 0), sticky="ew")

loc_x_entry.bind("<Return>", localize_xy)
loc_y_entry.bind("<Return>", localize_xy)
loc_box.columnconfigure(1, weight=1)
loc_box.columnconfigure(3, weight=1)

ttk.Label(control_frame, text="Manual Controls", font=("TkDefaultFont", 12, "bold")).pack(pady=(0, 4))
ttk.Label(control_frame, text="(Keyboard shortcuts active!)").pack(pady=(0, 6))

# Drive buttons
drive_box = ttk.LabelFrame(control_frame, text="Drive", padding=8)
drive_box.pack(fill="x", pady=4)
make_button(drive_box, "Cruise 45cm (e)", "e").grid(row=0, column=0, columnspan=2, sticky="ew", pady=2)
make_button(drive_box, "Forward 20cm (w)", "w").grid(row=1, column=0, columnspan=2, sticky="ew", pady=2)
make_button(drive_box, "Creep 5cm (q)", "q").grid(row=2, column=0, sticky="ew", padx=(0, 2), pady=2)
make_button(drive_box, "Back 10cm (s)", "s").grid(row=2, column=1, sticky="ew", padx=(2, 0), pady=2)
drive_box.columnconfigure(0, weight=1)
drive_box.columnconfigure(1, weight=1)

# Turn buttons
turn_box = ttk.LabelFrame(control_frame, text="Turn (Calibrated)", padding=8)
turn_box.pack(fill="x", pady=4)
make_button(turn_box, "◀ Left 15° (a)", "a").grid(row=0, column=0, sticky="ew", padx=(0, 2), pady=2)
make_button(turn_box, "Right 15° (d) ▶", "d").grid(row=0, column=1, sticky="ew", padx=(2, 0), pady=2)
make_button(turn_box, "⟲ Left 90° (z)", "z").grid(row=1, column=0, sticky="ew", padx=(0, 2), pady=2)
make_button(turn_box, "Right 90° (c) ⟳", "c").grid(row=1, column=1, sticky="ew", padx=(2, 0), pady=2)
make_button(turn_box, "U-Turn 180° (x)", "x").grid(row=2, column=0, columnspan=2, sticky="ew", pady=2)
make_button(turn_box, "Face North (n)", "n").grid(row=3, column=0, columnspan=2, sticky="ew", pady=2)
turn_box.columnconfigure(0, weight=1)
turn_box.columnconfigure(1, weight=1)

# Sensors + mission
action_box = ttk.LabelFrame(control_frame, text="Sensors & Mission", padding=8)
action_box.pack(fill="x", pady=4)
make_button(action_box, "Scan 180° + Radar (m)", "m").pack(fill="x", pady=2)
make_button(action_box, "Full Status / Cliffs (i)", "i").pack(fill="x", pady=2)
make_button(action_box, "Confirm Rack Pickup (p)", "p").pack(fill="x", pady=2)
make_button(action_box, "Confirm Drop-Off / Finish (f)", "f").pack(fill="x", pady=2)
make_button(action_box, "Reset SW Corner & HDG (r)", "r").pack(fill="x", pady=2)

ttk.Button(control_frame, text="Clear Scanned Objects", command=clear_map_objects).pack(fill="x", pady=4)

# Keyboard + closing
root.bind("<Key>", on_key)
root.protocol("WM_DELETE_WINDOW", on_close)

# ---------------------------------------------------------------------------
# START
# ---------------------------------------------------------------------------
log('Click "Connect" to connect to the cybot. START SERVER FIRST!')
update_telemetry()
redraw_map()
check_queue()
root.mainloop()
