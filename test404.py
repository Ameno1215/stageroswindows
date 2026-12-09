import math
import time
import csv
from datetime import datetime
from motion_http_client import MotionRobotClient
from math import pi
from utils.plate import load_reader_plate_from_file
from utils.spiral_map import build_points, describe, write_points_csv, build_excel
from pathlib import Path
import json
import urllib.parse
from utils.logger_worker import tail_linux_logs, win_logger, LINUX_LOG_PATH
import threading
import argparse


parser = argparse.ArgumentParser(description="Reader mapping test: square spirals on several heights above each reader position")
parser.add_argument("--real-robot", action="store_false",
                    help="Connect to the real robot (default: simulation)")
parser.add_argument("--export-only", action="store_true",
                    help="Only write the point list (CSV) and the Excel template, do not move the robot")
parser.add_argument("--no-wait", action="store_true",
                    help="Do not wait for the operator at each point (dry run in simulation)")

args = parser.parse_args()

SIM = args.real_robot
MODEL = "vs060"             # DENSO VS060 only


# CARTESIAN_PATH = False

CARTESIAN_PATH = False      # planning of the approach move (joint space)
CARTESIAN_ALL = True        # all the small moves of the spiral are cartesian
SPEED = 0.5
ACCEL = 0.5
PLATES = "plates2"

base_path = Path.cwd()

# =============================================================================
#                         MAPPING PARAMETERS  (metres)
# =============================================================================
# Plate JSON: only the readers with "include_in_test": true are tested
PLATE_JSON = base_path / PLATES / "plate2" / "plate_2_params.json"

# Square spiral in the TOOL frame, centred on the JSON position
STEP_XY = 0.01             # m, distance between two points of the spiral
MAX_X = 0.020               # m, the spiral covers dx in [-MAX_X, +MAX_X]
MAX_Y = 0.040               # m, the spiral covers dy in [-MAX_Y, +MAX_Y]

# Heights above the JSON position (along the tool Z axis)
Z_START = 0.000             # m, lowest height (0 = exactly the JSON position)
STEP_Z = 0.010              # m, distance between two heights
MAX_Z = 0.000               # m, highest height  -> heights = Z_START, Z_START+STEP_Z, ... <= MAX_Z

APPROACH_Z = 0.05           # m, approach height above the position (same as before)
HOP_Z = 0.000               # m, lift between two points of the same spiral (0 = slide directly)
TOOL_Z_SIGN = 1             # +1: tool +Z points towards the reader (as in the old test). Set -1 if it goes the wrong way

N_TESTS = 20                # manual tests per point (only written in the Excel)
START_AT_ID = None          # e.g. "R0P0-H01-SX+10Y-05" to restart from a point after a stop; None = from the start
RESULTS_DIR = base_path / "results_mapping"
# =============================================================================

# =============================================================================
#                 CARD PICK / DROP  (same moves as test.py)
# =============================================================================
# Start: the robot takes the card in PICK_BOX. End (or after 'q'): it drops it in DROP_BOX.
USE_PUMP = True             # pump_grab / pump_release on the real robot (never in simulation)
OFFSET = 0.0
CARD_THICKNESS = 0.0008        # m, thickness of one card (align with getCardHeightRos)
APPROACH_HEIGHT = 0.2          # m, height above the stack before descending
DROP_MARGIN = 0.0              # m, extra height when releasing (0.01 in the app)
CARDS_IN_PICK_BOX = 1          # cards in PICK_BOX before the test (the top one is taken)
CARDS_IN_DROP_BOX = 0          # cards already in DROP_BOX before the test

box1 = {
    "box_number": 1,
    "position": {
        "x": 0.2581,
        "y": 0.1361,
        "z": 0.008,
        "rx": 180*pi/180,
        "ry": 0,
        "rz": -90*pi/180
    }
}
box2 = {
    "box_number": 2,
    "position": {
        "x": 0.2618,
        "y": -0.1192,
        "z": 0.008,
        "rx": 180*pi/180,
        "ry": 0,
        "rz": -90*pi/180
    }
}
PICK_BOX = box1
DROP_BOX = box2
# =============================================================================


def to_path_real(input):
    abs_path_to_stl = base_path / input

    posix_path = abs_path_to_stl.as_posix()

    if posix_path.lower().startswith("c:/"):
        wsl_path = "/mnt/c/" + posix_path[3:]
    else:
        wsl_path = posix_path

    return f"file://{urllib.parse.quote(wsl_path)}"


# #############################################################################
# #############################################################################
# ##                                                                         ##
# ##                >>>>>>>   PASTE YOUR RELAY CODE HERE   <<<<<<<           ##
# ##                                                                         ##
# ##   Called when you type "relay" while the robot waits on a point.        ##
# ##   Must switch the relay(s) OFF, wait, then switch them back ON.         ##
# ##   relay_number and wait_power_ms come from the reader in the JSON       ##
# ##   ("relay_number", "wait_power"), use them or ignore them.              ##
# ##                                                                         ##
# #############################################################################
# #############################################################################
def relay_off_on(relay_number, wait_power_ms):
    win_logger.info(f"RELAY {relay_number}: OFF -> ON (wait_power = {wait_power_ms} ms)")

    # ---------------------------------------------------------------------
    # >>> relay OFF <<<
    # ---------------------------------------------------------------------

    # ---------------------------------------------------------------------
    # >>> wait (e.g. time.sleep(1)) <<<
    # ---------------------------------------------------------------------

    # ---------------------------------------------------------------------
    # >>> relay ON  <<<
    # ---------------------------------------------------------------------

    # ---------------------------------------------------------------------
    # >>> wait for the reader to boot (e.g. time.sleep(wait_power_ms / 1000)) <<<
    # ---------------------------------------------------------------------

    win_logger.warning("relay_off_on() is still a placeholder: paste your relay code in test404.py")


def operator_wait(point):
    """Robot is on the point: wait for the operator.
    ENTER -> next point | 'relay' -> relays OFF/ON then wait again | 'q' -> stop the test.
    Returns (continue?, number of relay cycles done on this point)."""
    relay_cycles = 0
    if args.no_wait:
        return True, relay_cycles
    while True:
        ans = input(f"  [{point['id']}]  ENTER = next point | 'relay' = relays OFF/ON | 'q' = stop  > ").strip().lower()
        if ans == "":
            return True, relay_cycles
        if ans == "relay":
            relay_off_on(point["relay_number"], point["_raw"].get("wait_power"))
            relay_cycles += 1
            print(f"  [{point['id']}]  relays cycled ({relay_cycles}x on this point), run your {N_TESTS} tests")
            continue
        if ans in ("q", "quit", "stop"):
            return False, relay_cycles
        print("  unknown command (ENTER / relay / q)")


def move_world_rel_z(robot, dz):
    """Relative cartesian move along the WORLD Z axis (as in test.py)."""
    robot.move_to_pose(
        x=0, y=0, z=dz,
        r1=0, r2=0, r3=0,
        rotation_format="RPY",
        reference_frame="WORLD",
        is_relative=True,
        cartesian_path=CARTESIAN_ALL,
        execute=True
    )


def move_above_box(robot, box, level_z):
    """Joint-space move APPROACH_HEIGHT above the stack of the box (level_z = height of the stack top)."""
    robot.move_to_pose(
        x=box["position"]["x"],
        y=box["position"]["y"],
        z=box["position"]["z"] + OFFSET + level_z + APPROACH_HEIGHT,
        r1=box["position"]["rx"],
        r2=box["position"]["ry"],
        r3=box["position"]["rz"],
        rotation_format="RPY",
        reference_frame="WORLD",
        is_relative=False,
        cartesian_path=CARTESIAN_PATH,
        execute=True
    )


def pick_card(robot):
    """Take the top card of PICK_BOX (same moves as test.py)."""
    input_level = CARDS_IN_PICK_BOX - 1
    win_logger.info(f"Taking the card in box {PICK_BOX['box_number']} (level {input_level})")

    # ################################################################
    # ##  MOVE: above the pick box                                  ##
    # ################################################################
    move_above_box(robot, PICK_BOX, input_level * CARD_THICKNESS)

    # ################################################################
    # ##  MOVE: down onto the card                                  ##
    # ################################################################
    move_world_rel_z(robot, -APPROACH_HEIGHT)

    if USE_PUMP and not SIM:
        robot.pump_grab()
        t = time.time()
        grabbed = False
        while time.time() - t < 5:
            if robot.pump_is_grabbed()["grabbed"]:
                grabbed = True
                win_logger.info("Card is grabbed")
                break
        if not grabbed:
            robot.pump_release()
            move_world_rel_z(robot, APPROACH_HEIGHT)
            raise RuntimeError(f"Card not grabbed in box {PICK_BOX['box_number']}")

    # ################################################################
    # ##  MOVE: back up with the card                               ##
    # ################################################################
    move_world_rel_z(robot, APPROACH_HEIGHT)


def drop_card(robot):
    """Put the card on top of DROP_BOX (same moves as test.py)."""
    output_level = CARDS_IN_DROP_BOX
    win_logger.info(f"Dropping the card in box {DROP_BOX['box_number']} (level {output_level})")

    # ################################################################
    # ##  MOVE: above the drop box                                  ##
    # ################################################################
    move_above_box(robot, DROP_BOX, output_level * CARD_THICKNESS + DROP_MARGIN)

    # ################################################################
    # ##  MOVE: down onto the stack                                 ##
    # ################################################################
    move_world_rel_z(robot, -APPROACH_HEIGHT)

    if USE_PUMP and not SIM:
        robot.pump_release()

    # ################################################################
    # ##  MOVE: back up without the card                            ##
    # ################################################################
    move_world_rel_z(robot, APPROACH_HEIGHT)


def move_tool(robot, dx, dy, dz):
    """Relative cartesian move in the TOOL frame. dz > 0 = towards the reader (when TOOL_Z_SIGN = 1)."""
    if abs(dx) < 1e-9 and abs(dy) < 1e-9 and abs(dz) < 1e-9:
        return
    robot.move_to_pose(
        x=dx, y=dy, z=TOOL_Z_SIGN * dz,
        r1=0, r2=0, r3=0,
        rotation_format="RPY",
        reference_frame="TOOL",
        cartesian_path=CARTESIAN_ALL,
        is_relative=True,
        execute=True
    )


def go_to(robot, cur, tx, ty, th):
    """Move from the current offset cur = [x, y, height] to (tx, ty, th), all in the TOOL frame,
    relative to the JSON position (height = distance above it).
    Going up: Z first then XY. Going down: XY first then Z (never slide sideways at a lower height)."""
    cx, cy, ch = cur
    if th > ch + 1e-9:
        move_tool(robot, 0, 0, -(th - ch))          # up
        move_tool(robot, tx - cx, ty - cy, 0)       # sideways at the new height
    elif th < ch - 1e-9:
        move_tool(robot, tx - cx, ty - cy, 0)       # sideways at the current (higher) height
        move_tool(robot, 0, 0, ch - th)             # down
    else:
        if HOP_Z > 0 and (abs(tx - cx) > 1e-9 or abs(ty - cy) > 1e-9):
            move_tool(robot, 0, 0, -HOP_Z)          # small lift
            move_tool(robot, tx - cx, ty - cy, 0)
            move_tool(robot, 0, 0, HOP_Z)           # back down
        else:
            move_tool(robot, tx - cx, ty - cy, 0)   # slide on the same height
    cur[:] = [tx, ty, th]


def load_included_readers(json_path):
    plate = load_reader_plate_from_file(json_path)
    with open(json_path, "r") as f:
        raw_readers = json.load(f).get("list_readers", [])
    included = [(i, reader, raw_readers[i]) for i, reader in enumerate(plate.readers) if reader.include_in_test]
    return plate, included


def export_points(points):
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    params = {
        "Plate JSON": str(PLATE_JSON.name),
        "Robot model": MODEL,
        "STEP_XY (mm)": STEP_XY * 1000,
        "MAX_X (mm)": MAX_X * 1000,
        "MAX_Y (mm)": MAX_Y * 1000,
        "Z_START (mm)": Z_START * 1000,
        "STEP_Z (mm)": STEP_Z * 1000,
        "MAX_Z (mm)": MAX_Z * 1000,
        "HOP_Z (mm)": HOP_Z * 1000,
        "Generated": stamp,
    }
    csv_path = write_points_csv(points, RESULTS_DIR / f"points_{stamp}.csv")
    win_logger.info(f"Point list written: {csv_path}")
    try:
        xlsx_path = build_excel(points, RESULTS_DIR / f"mapping_results_{stamp}.xlsx", params, n_tests=N_TESTS)
        win_logger.info(f"Excel template written: {xlsx_path}")
    except ImportError:
        win_logger.warning("openpyxl not installed (pip install openpyxl): Excel template not written, CSV only")
    return stamp


def run():
    # ------------------------------------------------------------------
    # Point list (same list for the robot and for the Excel rows)
    # ------------------------------------------------------------------
    plate, included = load_included_readers(PLATE_JSON)
    if not included:
        win_logger.error(f"No reader with include_in_test = true in {PLATE_JSON}")
        return
    for r_idx, reader, _ in included:
        win_logger.info(f"Reader included: #{r_idx} {reader.reader_model} ({reader.reader_name}), "
                        f"{len(reader.positions)} position(s)")

    points = build_points(included, STEP_XY, MAX_X, MAX_Y, STEP_Z, MAX_Z, Z_START)
    n_spiral = len({p["spiral_idx"] for p in points})
    n_height = len({p["height_idx"] for p in points})
    win_logger.info(f"{len(points)} points = {n_spiral} spiral points x {n_height} heights x positions")

    stamp = export_points(points)
    if args.export_only:
        return

    start_index = 0
    if START_AT_ID is not None:
        ids = [p["id"] for p in points]
        if START_AT_ID not in ids:
            win_logger.error(f"START_AT_ID {START_AT_ID} is not in the point list")
            return
        start_index = ids.index(START_AT_ID)
        win_logger.info(f"Restarting from {START_AT_ID} (point {start_index + 1}/{len(points)})")

    visit_log_path = RESULTS_DIR / f"visits_{stamp}.csv"

    # ------------------------------------------------------------------
    # Robot init
    # ------------------------------------------------------------------
    linux_log_path = LINUX_LOG_PATH

    time.sleep(3)

    # Start the log reader in a background daemon thread
    log_thread = threading.Thread(
        target=tail_linux_logs,
        args=(linux_log_path,),
        daemon=True
    )
    log_thread.start()

    robot = MotionRobotClient("http://localhost:8000", SIM)

    win_logger.info(f"Health: {robot.health()}")
    win_logger.info(f"Initialising robot")
    robot.init_robot(model=MODEL,
                           velocity_scale=0.1,
                           accel_scale=0.1,
                           planning_time=10,
                           planning_attempts=20,
                           allow_replanning=True,
                           planner_id="RRTConnect")

    robot.set_scaling(velocity_scale=SPEED, accel_scale=ACCEL)

    robot.clear_environment()

    robot.load_environnement("/home/antonin/Documents/ROBOT IN GROUPE/stageroswindows/env/vs060.json")
    robot.clear_trace()


    time.sleep(2)

    print(robot.set_servo_on(True))
    # robot.move_joints([-0.95, 46.5, 117.64, 132.64, 39.33, 15], angle_format="DEG")
    # robot.get_current_pose()
    # time.sleep(5)
    # robot.move_to_home()
    # robot.move_joints([5.21, 60.87, 105.83, -123.68, 57.58, -13.24], angle_format="DEG")
    # robot.get_current_pose()
    # time.sleep(5)
    # robot.move_to_home()

    # return

    # robot.start_trace()

    robot.move_to_home()

    # Reader boxes in the scene (only the tested readers)
    for r_idx, reader, _ in included:
        for p_idx, pos in enumerate(reader.positions):
            robot.manage_box(
                box_id=f"R{r_idx}P{p_idx}",
                x=pos.x, y=pos.y, z=pos.z,
                r1=pos.rx, r2=pos.ry, r3=pos.rz,
                size_x=0.06, size_y=0.09, size_z=0.02, a=0.7,
                action="ADD",
                enable_collision=False
            )

    # ------------------------------------------------------------------
    # Take the card (box PICK_BOX), the first ENTER comes once the card
    # is at the approach position of the first reader position
    # ------------------------------------------------------------------
    pick_card(robot)
    first_approach = True

    # ------------------------------------------------------------------
    # Mapping loop: reader -> position -> height -> spiral point
    # ------------------------------------------------------------------
    cur = None              # current offset [x, y, height] in the TOOL frame of the current position
    current_pos_key = None  # (reader_idx, pos_idx) the robot is currently on
    stopped = False

    robot.start_trace()

    with open(visit_log_path, "w", newline="", encoding="utf-8") as vf:
        visits = csv.writer(vf, delimiter=";")
        visits.writerow(["id", "arrived_at", "left_at", "relay_cycles"])

        for n, point in enumerate(points[start_index:], start=start_index + 1):
            pos = point["_pos"]
            pos_key = (point["reader_idx"], point["pos_idx"])

            # ---- new reader position: approach it (no return to home between positions) ----
            if pos_key != current_pos_key:
                if cur is not None:
                    go_to(robot, cur, 0.0, 0.0, APPROACH_Z)   # leave the previous position from above

                win_logger.info(f"===== Approaching reader #{point['reader_idx']} {point['reader_model']} "
                                f"position {point['pos_idx']} '{point['pos_label']}' =====")
                robot.move_approach(
                    x=pos.x, y=pos.y, z=pos.z,
                    r1=pos.rx, r2=pos.ry, r3=pos.rz,
                    z_offset=APPROACH_Z,
                    rotation_format="RPY",
                    cartesian_path=CARTESIAN_PATH,
                    execute=True
                )
                # ###########################################################
                # ##  ROBOT IS ABOVE THE POSITION (APPROACH_Z above it)    ##
                # ##  -> from here every move is relative, in TOOL frame   ##
                # ###########################################################
                cur = [0.0, 0.0, APPROACH_Z]
                current_pos_key = pos_key

                if first_approach:
                    first_approach = False
                    if not args.no_wait:
                        ans = input(f"Card at the approach position of {point['id']}. "
                                    f"ENTER = start the mapping | 'q' = stop  > ").strip().lower()
                        if ans in ("q", "quit", "stop"):
                            win_logger.info("Stopped by the operator before the first point")
                            stopped = True
                            break

            # ---- move to the point (TOOL frame, relative to the JSON position) ----
            go_to(robot, cur, point["_dx"], point["_dy"], point["_dz"])

            # #################################################################
            # #################################################################
            # ##                                                             ##
            # ##     ROBOT IS ON THE POINT  ->  OPERATOR                     ##
            # ##       1. type "relay" to switch the relays OFF then ON      ##
            # ##          (code to paste in relay_off_on() above)            ##
            # ##       2. run the 20 tests in the test software              ##
            # ##       3. write the successes in the Excel (row = ID)        ##
            # ##       4. press ENTER to go to the next point                ##
            # ##                                                             ##
            # #################################################################
            # #################################################################
            print()
            print("=" * 110)
            print(f"  POINT {n}/{len(points)}   {describe(point)}")
            print("=" * 110)
            arrived = datetime.now().isoformat(timespec="seconds")
            win_logger.info(f"On point {describe(point)}")

            go_on, relay_cycles = operator_wait(point)

            visits.writerow([point["id"], arrived, datetime.now().isoformat(timespec="seconds"), relay_cycles])
            vf.flush()

            if not go_on:
                win_logger.info(f"Stopped by the operator on {point['id']}. "
                                f"To restart from here: START_AT_ID = \"{point['id']}\"")
                stopped = True
                break

        # leave the last position from above before going home
        if cur is not None:
            go_to(robot, cur, 0.0, 0.0, APPROACH_Z)

    if not stopped:
        win_logger.info("Mapping finished")
    win_logger.info(f"Visit log: {visit_log_path}")

    robot.stop_trace()

    # ------------------------------------------------------------------
    # Drop the card (box DROP_BOX), also after 'q'
    # ------------------------------------------------------------------
    drop_card(robot)

    win_logger.info("Going home")
    robot.move_to_home()

    for r_idx, reader, _ in included:
        for p_idx, _pos in enumerate(reader.positions):
            robot.manage_box(box_id=f"R{r_idx}P{p_idx}", action="REMOVE")

    time.sleep(2)

    print(robot.set_servo_on(False))
    # robot.stop_trace()

    robot.clear_environment()




if __name__ == "__main__":
    try:
        run()
    except RuntimeError as e:
        win_logger.error(f"Program stopped due to motion error: {e}")
    except KeyboardInterrupt:
        win_logger.info("Program interrupted by user.")
    except Exception as e:
        win_logger.error(f"Unexpected error: {e}")
