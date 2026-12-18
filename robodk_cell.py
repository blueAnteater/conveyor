"""RoboDK station and robot motion for the pick cell.

Builds a simple cell (all sizes in mm, station frame = floor under the robot):
    FANUC robot on a pedestal, conveyor along Y in front of it (+X),
    a part sensor at the pick point, and a place table to the side (-Y).

RoboDKMotion moves the robot without blocking, so the Modbus loop and its
heartbeat keep running while the robot moves. Start RoboDK before using it.
"""
from collections import deque

from robodk.robolink import Robolink, ITEM_TYPE_ROBOT, ITEM_TYPE_STATION
from robodk.robomath import Mat, transl, rotx, pi

ROBOT_FILE = "/home/mojojojo/RoboDK/Library/04-Robot arc welding - CFP/Parts/Fanuc-ARC-Mate-120iB-10L.robot"
STATION = "Pick Cell"

PART = 150                # part cube size
PEDESTAL_H = 500          # robot mounting face height above the floor
BELT_TOP = 850            # conveyor surface height above the floor
CONV_X = 1100             # conveyor centre line
CONV_Y = (-1300, 500)     # conveyor extent
PART_START_Y = -1200      # where new parts appear
PICK_Y = 0                # part stops here (sensor position)
TABLE = (0, -1100, 750)   # place table top centre
TOOL_LEN = 150            # vacuum gripper length
CLEARANCE = 200           # approach height above pick/place points
HOME = [0, 0, 0, 0, -90, 0]

GREY, BLUE, ORANGE = [0.6, 0.6, 0.6, 1], [0.2, 0.4, 0.8, 1], [1.0, 0.55, 0.1, 1]
RED, GREEN = [0.9, 0.1, 0.1, 1], [0.1, 0.8, 0.1, 1]


def box_triangles(sx, sy, sz):
    """Triangles of a box centred on X/Y, from z=0 up to z=sz."""
    x, y = sx / 2, sy / 2
    v = [[-x, -y, 0], [x, -y, 0], [x, y, 0], [-x, y, 0],
         [-x, -y, sz], [x, -y, sz], [x, y, sz], [-x, y, sz]]
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
             (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return Mat([v[i] for f in faces for i in f]).tr()   # 3xN, as RoboDK expects


def add_box(rdk, name, size, pose, color, parent=None):
    item = rdk.AddShape(box_triangles(*size))   # 2nd arg would merge into an object
    if parent is not None:
        item.setParent(parent)
    item.setName(name)
    item.setPose(pose)
    item.setColor(color)
    return item


def top_down(x, y, z):
    """Tool pose pointing straight down at (x, y, z)."""
    return transl(x, y, z) * rotx(pi)


class RoboDKMotion:
    def __init__(self):
        self.rdk = Robolink()
        self.build()
        self.steps = deque()
        self.moving = False
        self.cleared = False
        self.gripped = False
        self.placed = None

    # ---- station ----------------------------------------------------------
    def build(self):
        rdk = self.rdk
        old = rdk.Item(STATION, ITEM_TYPE_STATION)
        if old.Valid():
            old.Delete()
        self.station = rdk.AddStation(STATION)
        rdk.Render(False)

        add_box(rdk, "Pedestal", (400, 400, PEDESTAL_H), transl(0, 0, 0), GREY)
        length = CONV_Y[1] - CONV_Y[0]
        add_box(rdk, "Conveyor", (400, length, BELT_TOP),
                transl(CONV_X, sum(CONV_Y) / 2, 0), GREY)
        add_box(rdk, "Place table", (600, 600, TABLE[2]),
                transl(TABLE[0], TABLE[1], 0), BLUE)
        self.sensor_item = add_box(rdk, "Part sensor", (40, 40, 40),
                                   transl(CONV_X + 230, PICK_Y, BELT_TOP + PART / 2 - 20), RED)

        self.robot = rdk.AddFile(ROBOT_FILE, self.station)
        self.robot = rdk.Item(self.robot.Name(), ITEM_TYPE_ROBOT)
        self.base = self.robot.Parent()
        # The robot's reference frame is not its mounting face (on FANUC models it
        # is at J2 height). Link 0 is the base casting: lift the robot so its
        # bottom sits on the pedestal top.
        mount_z = self.robot.JointPoses(HOME)[0].Pos()[2]
        self.base.setPose(transl(0, 0, PEDESTAL_H - mount_z))
        # Targets are given in this frame, at the floor origin like everything else.
        self.cell_frame = rdk.AddFrame("Cell frame", self.station)
        self.cell_frame.setPose(transl(0, 0, 0))   # RoboDK offsets new frames otherwise
        self.tool = self.robot.AddTool(transl(0, 0, TOOL_LEN), "Vacuum gripper")
        cup = add_box(rdk, "cup", (70, 70, TOOL_LEN), transl(0, 0, 0), GREY)
        self.tool.AddGeometry(cup, transl(0, 0, 0))
        cup.Delete()

        self.robot.setPoseFrame(self.cell_frame)
        self.robot.setPoseTool(self.tool)
        self.robot.setSpeed(800)
        self.robot.setSpeedJoints(180)
        self.robot.setJoints(HOME)

        self.part = None
        self.new_part()
        rdk.Render(True)
        rdk.setSimulationSpeed(1)

    def new_part(self):
        self.part = add_box(self.rdk, "Part", (PART, PART, PART),
                            transl(CONV_X, PART_START_Y, BELT_TOP), ORANGE, self.station)

    def conveyor(self, fraction):
        """Show the part `fraction` (0-1) of the way to the sensor."""
        y = PART_START_Y + min(fraction, 1.0) * (PICK_Y - PART_START_Y)
        self.part.setPose(transl(CONV_X, y, BELT_TOP))

    def sensor(self, on):
        self.sensor_item.setColor(GREEN if on else RED)

    # ---- motion queue -----------------------------------------------------
    def _move(self, kind, target):
        def step():
            (self.robot.MoveJ if kind == "J" else self.robot.MoveL)(target, False)
            return "move"
        return step

    def _poll(self):
        """Run queued steps; a move waits until the robot stops."""
        if self.moving:
            if self.robot.Busy():
                return
            self.moving = False
        while self.steps:
            if self.steps.popleft()() == "move":
                self.moving = True
                return

    def _grip(self):
        self.part.setParentStatic(self.tool)
        self.gripped = True

    def _clear(self):
        self.cleared = True

    def _release(self):
        self.held.setParentStatic(self.station)
        if self.placed is not None:
            self.placed.Delete()     # keep only the latest placed part
        self.placed, self.held = self.held, None

    def idle(self):
        self._poll()
        return not self.steps and not self.moving

    # ---- what the robot logic calls --------------------------------------
    def start_pick(self):
        pick = top_down(CONV_X, PICK_Y, BELT_TOP + PART)
        above = top_down(CONV_X, PICK_Y, BELT_TOP + PART + CLEARANCE)
        self.cleared = False
        self.steps = deque([self._move("J", above), self._move("L", pick), self._grip,
                            self._move("L", above), self._clear])

    def pick_clear(self):
        """True once the part is lifted clear of the conveyor."""
        self._poll()
        if not self.cleared:
            return False
        self.cleared = False
        self.held, self.gripped = self.part, False
        self.new_part()
        return True

    def start_place(self):
        x, y, z = TABLE
        place = top_down(x, y, z + PART)
        above = top_down(x, y, z + PART + CLEARANCE)
        self.steps = deque([self._move("J", above), self._move("L", place), self._release,
                            self._move("L", above), self._move("J", HOME)])

    def place_done(self):
        return self.idle()

    def stop(self):
        """Stop immediately (fault or abort)."""
        self.robot.Stop()
        self.steps.clear()
        self.moving = False
        if self.gripped:     # put the part back where it was
            self.part.setParentStatic(self.station)
            self.part.setPose(transl(CONV_X, PICK_Y, BELT_TOP))
            self.gripped = False

    def go_home(self):
        self.steps = deque([self._move("J", HOME)])
