
import matplotlib.pyplot as plt
import numpy as np
import ctypes
import os

from matplotlib.widgets import TextBox, Button
from matplotlib.ticker import MultipleLocator


library_path = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "libik.dylib"
)

lib = ctypes.CDLL(library_path)


class IKResult(ctypes.Structure):

    _fields_ = [
        ("reachable", ctypes.c_bool),
        ("error", ctypes.c_int),
        ("edge_case", ctypes.c_int),

        ("angle1_config1", ctypes.c_double),
        ("angle2_config1", ctypes.c_double),

        ("angle1_config2", ctypes.c_double),
        ("angle2_config2", ctypes.c_double),
    ]



lib.solve_ik.argtypes = [
    ctypes.c_double, ctypes.c_double,
    ctypes.c_double, ctypes.c_double,
    ctypes.c_double, ctypes.c_double
]

lib.solve_ik.restype = IKResult



target_x = 10.0
target_y = 5.0

base_x = 0.0
base_y = 0.0

segment_length1 = 8.0
segment_length2 = 8.0

config1_angles = None
config2_angles = None

current_angles = None

active_config = 1
target_config = 1

animation_timer = None
animation_start = None
animation_end = None
animation_frame = 0




animation_frames = 20
animation_interval = 10



grid_spacing = 2
graph_margin_factor = 0.2




error_messages = {
    0: "No error",
    1: "Target at base, unequal segment lengths",
    2: "Invalid segment lengths",
    3: "Invalid numerical input",
    4: "Invalid cosine-rule value",
    5: "Target unreachable"
}


def forward_kinematics(angles):

    a1 = np.radians(angles[0])
    a2 = np.radians(angles[1])

    elbow_x = (
        base_x + segment_length1 * np.cos(a1)
    )

    elbow_y = (
        base_y + segment_length1 * np.sin(a1)
    )

    end_x = (
        elbow_x + segment_length2 * np.cos(a1 + a2)
    )

    end_y = (
        elbow_y + segment_length2 * np.sin(a1 + a2)
    )

    return elbow_x, elbow_y, end_x, end_y




def update_graph_limits(all_x, all_y):

    margin = max(
        segment_length1 + segment_length2,
        1
    ) * graph_margin_factor

    x_min = min(all_x) - margin
    x_max = max(all_x) + margin

    y_min = min(all_y) - margin
    y_max = max(all_y) + margin


    x_range = x_max - x_min
    y_range = y_max - y_min


    graph_range = max(
        x_range,
        y_range,
        1
    )


    center_x = (x_min + x_max) / 2
    center_y = (y_min + y_max) / 2


    ax.set_xlim(
        center_x - graph_range / 2,
        center_x + graph_range / 2
    )

    ax.set_ylim(
        center_y - graph_range / 2,
        center_y + graph_range / 2
    )



    ax.set_aspect(
        "equal",
        adjustable="box"
    )




fig = plt.figure(figsize=(15, 9))

fig.suptitle(
    "INVERSE KINEMATICS SOLVER",
    fontsize=16,
    fontweight="bold"
)



# INPUT PANEL

fig.text(
    0.04, 0.92,
    "INPUT PARAMETERS",
    fontsize=11,
    fontweight="bold"
)


def create_input(position, label, value):

    axis = fig.add_axes(position)

    return TextBox(
        axis,
        label,
        initial=str(value)
    )


target_x_box = create_input(
    [0.13, 0.82, 0.13, 0.045],
    "Target X: ",
    target_x
)

target_y_box = create_input(
    [0.13, 0.75, 0.13, 0.045],
    "Target Y: ",
    target_y
)

base_x_box = create_input(
    [0.13, 0.65, 0.13, 0.045],
    "Base X: ",
    base_x
)

base_y_box = create_input(
    [0.13, 0.58, 0.13, 0.045],
    "Base Y: ",
    base_y
)

length1_box = create_input(
    [0.13, 0.48, 0.13, 0.045],
    "Length 1: ",
    segment_length1
)

length2_box = create_input(
    [0.13, 0.41, 0.13, 0.045],
    "Length 2: ",
    segment_length2
)


# Update panel

update_axis = fig.add_axes(
    [0.07, 0.27, 0.19, 0.065]
)

update_button = Button(
    update_axis,
    "UPDATE",
    color="lightgreen",
    hovercolor="green"
)



switch_axis = fig.add_axes(
    [0.07, 0.17, 0.19, 0.065]
)

switch_button = Button(
    switch_axis,
    "SWITCH TO CONFIG 2",
    color="lightblue",
    hovercolor="deepskyblue"
)




ax = fig.add_axes(
    [0.32, 0.15, 0.42, 0.73]
)

ax.set_xlabel("X coordinate")
ax.set_ylabel("Y coordinate")

ax.grid(
    True,
    which="major",
    linestyle="-",
    linewidth=0.6,
    alpha=0.5
)

ax.xaxis.set_major_locator(
    MultipleLocator(grid_spacing)
)

ax.yaxis.set_major_locator(
    MultipleLocator(grid_spacing)
)

ax.set_aspect("equal", adjustable="box")

robot_line = None


fig.text(
    0.77, 0.92,
    "DEBUG INFORMATION",
    fontsize=11,
    fontweight="bold"
)

debug_text = fig.text(
    0.77, 0.85,
    "Waiting for update...",
    fontsize=8.5,
    verticalalignment="top",
    family="monospace"
)



def update_debug():

    if current_angles is None:
        return

    elbow_x, elbow_y, end_x, end_y = (
        forward_kinematics(current_angles)
    )

    config_label = (
        f"CONFIGURATION {active_config}"
    )

    position_error = np.hypot(
        target_x - end_x,
        target_y - end_y
    )

    debug_text.set_text(

        f"SOLVER STATUS: REACHABLE\n"
        f"ACTIVE: {config_label}\n\n"

        f"CONFIGURATION 1\n"
        f"Angle 1: {config1_angles[0]:.5f}\n"
        f"Angle 2: {config1_angles[1]:.5f}\n\n"

        f"CONFIGURATION 2\n"
        f"Angle 1: {config2_angles[0]:.5f}\n"
        f"Angle 2: {config2_angles[1]:.5f}\n\n"

        f"CURRENT JOINT ANGLES\n"
        f"Angle 1: {current_angles[0]:.5f}\n"
        f"Angle 2: {current_angles[1]:.5f}\n\n"

        f"ELBOW COORDINATES\n"
        f"X: {elbow_x:.5f}\n"
        f"Y: {elbow_y:.5f}\n\n"

        f"END EFFECTOR\n"
        f"X: {end_x:.5f}\n"
        f"Y: {end_y:.5f}\n\n"

        f"TARGET\n"
        f"X: {target_x:.5f}\n"
        f"Y: {target_y:.5f}\n\n"

        f"SEGMENT LENGTHS\n"
        f"L1: {segment_length1:.4f}\n"
        f"L2: {segment_length2:.4f}\n\n"

        f"POSITION ERROR\n"
        f"{position_error:.10f}"
    )

# animation

def animate_step():

    global animation_frame
    global current_angles
    global active_config
    global animation_timer

    if animation_start is None or animation_end is None:
        return

    animation_frame += 1



    t = min(
        animation_frame / animation_frames,
        1.0
    )



    smooth_t = 3 * t**2 - 2 * t**3



    current_angles = (
        animation_start +
        (animation_end - animation_start) * smooth_t
    )



    elbow_x, elbow_y, end_x, end_y = (
        forward_kinematics(current_angles)
    )

# Update

    robot_line.set_data(
        [base_x, elbow_x, end_x],
        [base_y, elbow_y, end_y]
    )



    update_debug()

    fig.canvas.draw_idle()



    if t >= 1.0:

        current_angles = animation_end.copy()

        active_config = target_config

        animation_timer.stop()
        animation_timer = None

        switch_button.label.set_text(
            f"SWITCH TO CONFIG {3 - active_config}"
        )

        update_debug()

        fig.canvas.draw_idle()


# config switch

def switch_configuration(event=None):

    global animation_timer
    global animation_start
    global animation_end
    global animation_frame
    global target_config

    if config1_angles is None or config2_angles is None:

        debug_text.set_text(
            "Please calculate a reachable target first."
        )

        fig.canvas.draw_idle()
        return

# Stop animation

    if animation_timer is not None:

        animation_timer.stop()
        animation_timer = None


    target_config = 3 - active_config

    if target_config == 1:
        destination = config1_angles
    else:
        destination = config2_angles


    animation_start = current_angles.copy()

    animation_end = destination.copy()

    animation_frame = 0


    switch_button.label.set_text(
        f"ANIMATING TO CONFIG {target_config}"
    )

    animation_timer = fig.canvas.new_timer(
        interval=animation_interval
    )

    animation_timer.add_callback(
        animate_step
    )

    animation_timer.start()


def update_all(event=None):

    global target_x, target_y
    global base_x, base_y
    global segment_length1, segment_length2

    global config1_angles
    global config2_angles
    global current_angles

    global active_config
    global target_config
    global animation_timer
    global robot_line


    if animation_timer is not None:

        animation_timer.stop()
        animation_timer = None

    try:

        target_x = float(target_x_box.text)
        target_y = float(target_y_box.text)

        base_x = float(base_x_box.text)
        base_y = float(base_y_box.text)

        segment_length1 = float(length1_box.text)
        segment_length2 = float(length2_box.text)

        if not all(np.isfinite(v) for v in [
            target_x, target_y,
            base_x, base_y,
            segment_length1, segment_length2
        ]):

            raise ValueError(
                "Inputs must be finite numbers"
            )

        if segment_length1 <= 0 or segment_length2 <= 0:

            raise ValueError(
                "Segment lengths must be positive"
            )

    except ValueError as error:

        debug_text.set_text(
            f"INPUT ERROR\n\n{error}"
        )

        fig.canvas.draw_idle()
        return

# Call C solver

    res = lib.solve_ik(
        target_x,
        target_y,
        base_x,
        base_y,
        segment_length1,
        segment_length2
    )

# Reset visualisation

    ax.clear()

    ax.set_title("Robot Visualisation")
    ax.set_xlabel("X coordinate")
    ax.set_ylabel("Y coordinate")

    ax.grid(
        True,
        which="major",
        linestyle="-",
        linewidth=0.6,
        alpha=0.5
    )


    ax.xaxis.set_major_locator(
        MultipleLocator(grid_spacing)
    )

    ax.yaxis.set_major_locator(
        MultipleLocator(grid_spacing)
    )

    ax.set_aspect(
        "equal",
        adjustable="box"
    )


    ax.scatter(
        base_x, base_y,
        color="blue",
        s=60,
        label="Base"
    )

    ax.scatter(
        target_x, target_y,
        color="red",
        s=80,
        label="Target"
    )


    if not res.reachable:

        config1_angles = None
        config2_angles = None
        current_angles = None

        robot_line = None

        switch_button.label.set_text(
            "SWITCH CONFIGURATION"
        )

        debug_text.set_text(

            f"SOLVER STATUS: UNREACHABLE\n\n"

            f"ERROR CODE: {res.error}\n"
            f"DESCRIPTION:\n"
            f"{error_messages.get(res.error, 'Unknown error')}\n\n"

            f"EDGE CASE: {res.edge_case}\n\n"

            f"TARGET\n"
            f"X: {target_x:.4f}\n"
            f"Y: {target_y:.4f}\n\n"

            f"SEGMENT LENGTHS\n"
            f"L1: {segment_length1:.4f}\n"
            f"L2: {segment_length2:.4f}"
        )

        ax.set_title("Target unreachable")

        ax.legend(fontsize=8)

        fig.canvas.draw_idle()
        return

    config1_angles = np.array([
        res.angle1_config1,
        res.angle2_config1
    ], dtype=float)

    config2_angles = np.array([
        res.angle1_config2,
        res.angle2_config2
    ], dtype=float)


    current_angles = config1_angles.copy()

    active_config = 1
    target_config = 1

    switch_button.label.set_text(
        "SWITCH TO CONFIG 2"
    )


    elbow1_x, elbow1_y, end1_x, end1_y = (
        forward_kinematics(config1_angles)
    )

    elbow2_x, elbow2_y, end2_x, end2_y = (
        forward_kinematics(config2_angles)
    )


    robot_line, = ax.plot(
        [base_x, elbow1_x, end1_x],
        [base_y, elbow1_y, end1_y],
        "o-",
        color="black",
        linewidth=3,
        markersize=8,
        label="Robot arm"
    )

    ax.plot(
        [base_x, target_x],
        [base_y, target_y],
        ":",
        color="purple",
        alpha=0.5,
        label="Base to target"
    )

    all_x = [
        base_x, target_x,
        elbow1_x, end1_x,
        elbow2_x, end2_x
    ]

    all_y = [
        base_y, target_y,
        elbow1_y, end1_y,
        elbow2_y, end2_y
    ]



    update_graph_limits(all_x, all_y)

    ax.legend(fontsize=8)

    update_debug()

    fig.canvas.draw_idle()


update_button.on_clicked(update_all)

switch_button.on_clicked(switch_configuration)


update_all()

plt.show()
