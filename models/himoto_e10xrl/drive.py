"""Drive the Himoto chassis with the arrow keys or WASD."""

import math
import time
from pathlib import Path

import glfw
import mujoco as mj
import numpy as np


SCENE = Path(__file__).with_name("scene.xml")
VIEWS = ("Chase", "Circuit", "Chassis", "Onboard")
MAX_STEER = 0.48


def circuit_centerline():
    # One point per centimetre along the two straights and semicircles.
    straight = np.linspace(-1.9, 1.9, 380, endpoint=False)
    zeros = np.zeros_like(straight)
    arc = np.linspace(-math.pi / 2, math.pi / 2, 424, endpoint=False)
    end_x = 1.9 + 1.35 * np.cos(arc)
    end_y = 1.35 * np.sin(arc)
    return np.vstack((
        np.column_stack((straight, zeros)),
        np.column_stack((end_x, 1.35 + end_y)),
        np.column_stack((-straight, zeros + 2.7)),
        np.column_stack((-end_x, 1.35 - end_y)),
    ))


class DriveController:
    def __init__(self, model: mj.MjModel, data: mj.MjData):
        self.data = data
        self.drive_ids = [model.actuator(f"drive_{wheel}").id for wheel in ("fl", "fr", "rl", "rr")]
        self.steer_ids = [model.actuator(f"steering_{wheel}").id for wheel in ("fl", "fr")]
        front = model.body("suspension_fl").pos
        self.wheelbase = front[0] - model.body("suspension_rl").pos[0]
        self.track = front[1] - model.body("suspension_fr").pos[1]
        self.angle = 0.0

    def follow_circuit(self, course):
        chassis = self.data.body("chassis")
        position = chassis.xpos[:2]
        nearest = np.linalg.norm(course - position, axis=1).argmin()
        target = course[(nearest + 48) % len(course)] - position
        forward = chassis.xmat.reshape(3, 3)[:2, 0]
        lateral = forward[0] * target[1] - forward[1] * target[0]
        angle = math.atan2(2 * self.wheelbase * lateral, target @ target)
        return max(-1.0, min(1.0, angle / MAX_STEER))

    def update(self, throttle: int, steer: float, brake: bool, dt: float):
        # A rate-limited bicycle angle gives distinct inner and outer wheel angles.
        delta = MAX_STEER * steer - self.angle
        self.angle += max(-1.6 * dt, min(1.6 * dt, delta))
        curvature = math.tan(self.angle) / self.wheelbase
        for actuator, side in zip(self.steer_ids, (1, -1)):
            self.data.ctrl[actuator] = math.atan2(
                self.wheelbase * curvature, 1 - side * self.track * curvature / 2
            )

        speed = self.data.sensor("imu_velocity").data[0]
        target = 0.0 if brake else (1.8 if throttle > 0 else 0.9) * throttle
        limit = 0.13 if brake else 0.075
        torque = (0.25 if brake else 0.10) * (target - speed)
        self.data.ctrl[self.drive_ids] = max(-limit, min(limit, torque))


def aim_camera(camera, model, data, view):
    if view in ("Circuit", "Onboard"):
        camera.type = mj.mjtCamera.mjCAMERA_FIXED
        camera.fixedcamid = model.camera("external_top" if view == "Circuit" else "onboard").id
        return

    chassis = data.body("chassis")
    forward = chassis.xmat.reshape(3, 3)[:, 0]
    heading = math.degrees(math.atan2(forward[1], forward[0]))
    camera.type = mj.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = chassis.xpos
    if view == "Chase":
        camera.lookat[:] += 0.48 * forward
        camera.distance, camera.elevation, camera.azimuth = 2.45, -35, heading
    else:
        camera.distance, camera.elevation, camera.azimuth = 0.85, -28, heading + 125


def run(window):
    model = mj.MjModel.from_xml_path(str(SCENE))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    controller = DriveController(model, data)
    course = circuit_centerline()
    camera = mj.MjvCamera()
    options = mj.MjvOption()
    scene = mj.MjvScene(model, maxgeom=1000)
    context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150)
    view_index = 0
    demo = False

    def key_event(window, key, scancode, action, mods):
        nonlocal view_index, demo
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_C:
            view_index = (view_index + 1) % len(VIEWS)
        elif key == glfw.KEY_P:
            demo = not demo
        elif key == glfw.KEY_R:
            mj.mj_resetData(model, data)
            mj.mj_forward(model, data)
            controller.angle = 0.0
            demo = False

    def held(*keys):
        return any(glfw.get_key(window, key) == glfw.PRESS for key in keys)

    glfw.set_key_callback(window, key_event)
    previous = time.perf_counter()
    remaining = 0.0
    dt = model.opt.timestep
    try:
        while not glfw.window_should_close(window):
            glfw.poll_events()
            now = time.perf_counter()
            remaining += min(now - previous, 0.1)
            previous = now
            throttle = held(glfw.KEY_UP, glfw.KEY_W) - held(glfw.KEY_DOWN, glfw.KEY_S)
            steer = held(glfw.KEY_LEFT, glfw.KEY_A) - held(glfw.KEY_RIGHT, glfw.KEY_D)
            brake = held(glfw.KEY_SPACE)
            if throttle or steer or brake:
                demo = False
            while remaining >= dt:
                # Refresh feedback at least every 10 ms, independently of rendering.
                steps = min(int(remaining / dt), 10)
                if demo:
                    controller.update(1, controller.follow_circuit(course), False, steps * dt)
                else:
                    controller.update(throttle, steer, brake, steps * dt)
                mj.mj_step(model, data, nstep=steps)
                remaining -= steps * dt

            view = VIEWS[view_index]
            aim_camera(camera, model, data, view)
            width, height = glfw.get_framebuffer_size(window)
            if not width or not height:
                glfw.wait_events_timeout(0.05)
                continue
            viewport = mj.MjrRect(0, 0, width, height)
            mj.mjv_updateScene(model, data, options, None, camera, mj.mjtCatBit.mjCAT_ALL, scene)
            mj.mjr_render(viewport, scene, context)
            speed = data.sensor("imu_velocity").data[0] * 3.6
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_TOPLEFT, viewport,
                           f"{view}    {speed:+.1f} km/h" + ("    Auto lap" if demo else ""), "", context)
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_BOTTOMLEFT, viewport,
                           "WASD / Arrows: drive    Space: brake    P: auto lap    C: camera    R: reset    Esc: exit",
                           "", context)
            glfw.swap_buffers(window)
    finally:
        context.free()


def main():
    if not glfw.init():
        raise SystemExit("GLFW could not open a display.")
    try:
        glfw.window_hint(glfw.SAMPLES, 4)
        window = glfw.create_window(1120, 700, "Himoto RallyX | Club circuit", None, None)
        if window is None:
            raise SystemExit("Could not create an OpenGL window.")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        run(window)
    finally:
        glfw.terminate()


if __name__ == "__main__":
    main()
