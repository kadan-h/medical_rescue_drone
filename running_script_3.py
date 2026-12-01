"""Crazyflie 2.x with Flow Deck V2 and gamepad emergency stop.

Climb, travel the configured distance along the initial heading, hover, return
and land. Zero distance selects a stationary hover at takeoff XY.
The aircraft keeps its initial yaw on both legs.
"""

from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from threading import Lock, Thread
import argparse
import hashlib
import json
from datetime import datetime, timezone
import logging
import math
import time
import queue
import re
import sys
import traceback

URI_DEFAULT = 'radio://0/80/2M/E7E7E7E7E7'

# פרמטרי טיסה וגבהים
CONTROLLER = 'pid'            # 'pid' = original Bitcraze PID, 'srr' = project controller
TARGET_HEIGHT = 0.50          # metres above takeoff position
FORWARD_DISTANCE = 1.0        # metres along initial heading
HOVER_SECONDS = 3.0
TRAVEL_SPEED = 0.70           # m/s commanded horizontal speed
MAX_LOOKAHEAD = 0.30          # maximum lead over measured progress (m)
HEIGHT_TOLERANCE = 0.05

DESCEND_SPEED = 0.15          # מהירות נחיתה מ'/שנייה
UPDATE_SECONDS = 0.05         # קצב חוג הבקרה (20Hz)
WATCHDOG_SECONDS = 0.20
MAX_TELEMETRY_AGE = 0.65

# מעטפת בטיחות
MAX_HEIGHT = 0.75
MAX_XY_DRIFT = 4.20
STAGE_TIMEOUT = 14.0          # זמן מרבי למקטע לפני ביטול בטוח
LAND_TIMEOUT = 6.0

LOG_DIR = Path(r'C:\Users\user\Desktop\running_scripts\logs')


def open_flight_log(directory):
    directory.mkdir(parents=True, exist_ok=True)
    numbers = (int(match[1]) for path in directory.iterdir()
               if (match := re.fullmatch(r'flight_log_([0-9]+)\.txt', path.name, re.I)))
    number = max(numbers, default=0) + 1
    while True:
        path = directory / f'flight_log_{number}.txt'
        try:
            return path.open('x', encoding='utf-8', buffering=1)
        except FileExistsError:
            number += 1


class FlightTrace:
    """Write timestamped events away from radio callbacks and the mission loop."""
    def __init__(self, stream):
        self.stream = stream
        self.start = time.monotonic()
        self.events = queue.SimpleQueue()
        self.error = None
        self.worker = Thread(target=self.write_events, daemon=True)
        self.worker.start()

    def record(self, kind, data, firmware_ms=None):
        self.events.put((time.monotonic() - self.start, kind, firmware_ms, data))

    def sample(self, timestamp, data, config):
        self.record(config.name, dict(data), timestamp)

    def write_events(self):
        try:
            while (row := self.events.get()) is not None:
                elapsed, kind, timestamp, data = row
                self.stream.write(json.dumps(dict(t_s=round(elapsed, 6), event=kind,
                                                  firmware_ms=timestamp, data=data)) + '\n')
        except Exception as exc:
            self.error = exc
            print('Flight trace write failed:', exc, file=sys.stderr)

    def close(self):
        self.events.put(None)
        self.worker.join()
        if self.error:
            print('Flight trace is incomplete:', self.error, file=sys.stderr)


class Tee:
    def __init__(self, console, logfile, lock):
        self.console = console
        self.logfile = logfile
        self.lock = lock

    def write(self, message):
        with self.lock:
            self.console.write(message)
            return self.logfile.write(message)

    def flush(self):
        with self.lock:
            self.console.flush()
            self.logfile.flush()

    def __getattr__(self, name):
        return getattr(self.console, name)


class Gamepad:
    def __init__(self):
        global pygame
        import pygame
        pygame.init()
        pygame.display.set_mode((570, 125))
        pygame.display.set_caption('Crazyflie - Position Control Mission')
        pygame.joystick.init()
        if pygame.joystick.get_count() != 1:
            raise RuntimeError('Connect exactly one gamepad.')
        self.joy = pygame.joystick.Joystick(0)
        self.joy.init()
        self.estop_button = None
        self.status('SETUP')
        print('Controller:', self.joy.get_name())

    def status(self, value):
        print('STATE:', value)
        surface = pygame.display.get_surface()
        if surface is None:
            return
        surface.fill((25, 28, 36))
        font = pygame.font.SysFont('consolas', 19)
        for i, line in enumerate((
            'Mission: ' + value,
            'E-STOP: gamepad / Esc (cuts motors immediately)',
            'Keep this window open; controller buttons work without focus',
        )):
            surface.blit(font.render(line, True, (238, 238, 240)), (12, 12 + 35 * i))
        pygame.display.flip()

    def _map(self, label):
        print(f'Press a gamepad button for {label}, then release it.')
        while True:
            for event in pygame.event.get():
                if event.type in (pygame.QUIT, pygame.JOYDEVICEREMOVED):
                    raise RuntimeError('Controller disconnected or window closed')
                if event.type == pygame.JOYBUTTONDOWN:
                    n = event.button
                    while self.joy.get_button(n):
                        pygame.event.pump()
                        time.sleep(0.025)
                    print(f'  {label}: button {n}')
                    return n
            time.sleep(0.02)

    def events(self):
        for event in pygame.event.get():
            if event.type in (pygame.QUIT, pygame.JOYDEVICEREMOVED):
                return 'emergency'
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    return 'emergency'
            if event.type == pygame.JOYBUTTONDOWN:
                if event.button == self.estop_button:
                    return 'emergency'
        if pygame.joystick.get_count() != 1 or not self.joy.get_init():
            return 'emergency'
        if self.estop_button is not None and self.joy.get_button(self.estop_button):
            return 'emergency'
        return None

    def calibrate(self):
        self.estop_button = self._map('EMERGENCY STOP')
        print('Safety-button verification (no motor commands):')
        print('  Press EMERGENCY STOP to confirm')
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            if self.events() == 'emergency':
                print('  OK: EMERGENCY STOP verified')
                while self.joy.get_button(self.estop_button):
                    pygame.event.pump()
                    time.sleep(0.02)
                break
            time.sleep(0.025)
        else:
            raise RuntimeError('Emergency stop button verification failed')

    def close(self):
        pygame.quit()


class Telemetry:
    def __init__(self, cf, trace, controller=None):
        from cflib.crazyflie.log import LogConfig

        self.trace = trace
        self.cf = cf
        self.updated = 0.0
        self.motors_updated = 0.0
        self.x = self.y = self.z = self.yaw = self.range_m = float('nan')
        self.motors = None
        self.stabilizer_thrust = None
        self.logs = []

        pose = LogConfig('CF_pose', 100)
        for name in ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z',
                     'stateEstimate.yaw', 'range.zrange'):
            pose.add_variable(name)
        pose.data_received_cb.add_callback(self.on_pose)
        pose.data_received_cb.add_callback(trace.sample)
        pose.error_cb.add_callback(self.on_error)
        cf.log.add_config(pose)
        pose.start()
        self.logs.append(pose)

        motorlog = LogConfig('CF_motors', 100)
        for name in ('motor.m1', 'motor.m2', 'motor.m3', 'motor.m4',
                     'stabilizer.thrust'):
            motorlog.add_variable(name)
        motorlog.data_received_cb.add_callback(self.on_motors)
        motorlog.data_received_cb.add_callback(trace.sample)
        motorlog.error_cb.add_callback(self.on_error)
        cf.log.add_config(motorlog)
        motorlog.start()
        self.logs.append(motorlog)

        groups = {
            'attitude': ('stabilizer.roll', 'stabilizer.pitch', 'stateEstimate.vx',
                         'stateEstimate.vy', 'stateEstimate.vz'),
            'flow': ('motion.deltaX', 'motion.deltaY', 'motion.squal', 'motion.outlierCount'),
            'health': ('kalman.varPX', 'kalman.varPY', 'kalman.varPZ', 'pm.vbat', 'supervisor.info'),
        }
        if controller == 'pid':
            groups['pid_targets'] = ('controller.roll', 'controller.pitch', 'controller.yaw')
        if controller == 'srr':
            names = sorted(cf.log.toc.toc.get('srr', {}))
            print('SRR firmware log fields:', names or 'none exposed')
            for start in range(0, len(names), 5):
                groups[f'srr_{start}'] = tuple('srr.' + n for n in names[start:start + 5])
        for label, names in groups.items():
            block = LogConfig(label, 200 if label == 'health' else 100)
            available = [n for n in names if cf.log.toc.get_element_by_complete_name(n)]
            print(f'{label} log fields: {available}; missing: {sorted(set(names) - set(available))}')
            if not available:
                continue
            try:
                for name in available:
                    block.add_variable(name)
                block.data_received_cb.add_callback(trace.sample)
                block.error_cb.add_callback(self.on_error)
                cf.log.add_config(block)
                block.start()
                self.logs.append(block)
            except Exception as exc:
                self.on_error(block, exc)

    def on_pose(self, _timestamp, data, _logconf):
        self.x = float(data['stateEstimate.x'])
        self.y = float(data['stateEstimate.y'])
        self.z = float(data['stateEstimate.z'])
        self.yaw = float(data['stateEstimate.yaw'])
        raw = float(data['range.zrange'])
        self.range_m = raw * 0.001 if 0 < raw < 8000 else float('nan')
        self.updated = time.monotonic()

    def on_motors(self, _timestamp, data, _logconf):
        self.motors = tuple(float(data[f'motor.m{i}']) for i in range(1, 5))
        self.stabilizer_thrust = float(data['stabilizer.thrust'])
        self.motors_updated = time.monotonic()

    def on_error(self, logconf, error):
        print('Logging error:', logconf.name, error)

    def is_fresh(self):
        now = time.monotonic()
        return (now - self.updated < MAX_TELEMETRY_AGE
                and now - self.motors_updated < MAX_TELEMETRY_AGE
                and all(math.isfinite(v) for v in
                        (self.x, self.y, self.z, self.yaw, self.range_m)))

    def report(self):
        motor_text = 'n/a' if self.motors is None else '/'.join(str(int(v)) for v in self.motors)
        print(f'  pos=({self.x:+.2f}, {self.y:+.2f}, {self.z:.2f}) m | '
              f'yaw={self.yaw:+.1f} deg | range={self.range_m:.2f} m | '
              f'motors={motor_text}')

    def close(self):
        for log in self.logs:
            try:
                log.stop()
            except Exception:
                pass


def wait_for_logs(tel, seconds=6.0):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if tel.is_fresh():
            return
        time.sleep(0.05)
    raise RuntimeError('Required position/motor telemetry unavailable; no flight')


def preflight(cf, tel):
    for name in ('deck.bcFlow2', 'deck.bcZRanger2'):
        try:
            val = int(cf.param.get_value(name))
            if val != 1:
                print(f'Warning: {name} returned {val}')
        except Exception:
            pass

    try:
        cf.param.set_value('commander.enHighLevel', '0')
    except Exception:
        pass

    wait_for_logs(tel)
    print('Initial telemetry:')
    tel.report()

    cf.param.set_value('kalman.resetEstimation', '1')
    time.sleep(0.12)
    cf.param.set_value('kalman.resetEstimation', '0')
    time.sleep(2.0)
    wait_for_logs(tel)
    print('After estimator reset:')
    tel.report()

    try:
        states = cf.supervisor.read_state_list()
        print('Supervisor states:', states)
        if 'Is locked' in states:
            print('\n[ATTENTION] Supervisor reports "Is locked"!')
            print('Please power-cycle the drone before proceeding.\n')
    except Exception as e:
        print('Could not read supervisor states:', e)


def check_ground(tel):
    if (not tel.is_fresh() or not tel.motors or any(tel.motors)
            or not 0 < tel.range_m <= 0.12):
        raise RuntimeError('Ground check failed: need fresh near-floor range and stopped motors')


def read_param(cf, name):
    group, key = name.split('.')
    values = queue.Queue()
    def receive(_, value):
        values.put(value)
    cf.param.add_update_callback(group=group, name=key, cb=receive)
    try:
        cf.param.request_param_update(name)
        return float(values.get(timeout=2))
    except queue.Empty as exc:
        raise RuntimeError(f'No radio readback for {name}') from exc
    finally:
        cf.param.remove_update_callback(group=group, name=key, cb=receive)


def report_parameters(cf):
    print('Parameters read from the Crazyflie:')
    for name in ('deck.bcFlow2', 'deck.bcLighthouse4', 'motion.disable',
                 'lighthouse.fwdToEstimator', 'lighthouse.systemType', 'lighthouse.method',
                 'stabilizer.estimator', 'stabilizer.controller', 'srr.enabled'):
        if cf.param.toc.get_element_by_complete_name(name) is None:
            print(f'  {name} = unavailable on this firmware')
            continue
        try:
            value = read_param(cf, name)
        except RuntimeError as exc:
            print(f'  {name} = unavailable ({exc})')
            continue
        print(f'  {name} = {value:g}')
        if name == 'motion.disable' and value == 1:
            print('  Optical-flow input is disabled.')


def configure_position(cf, mode):
    forward = 'lighthouse.fwdToEstimator'
    if mode == 'estimated':
        if cf.param.toc.get_element_by_complete_name(forward) is None:
            if cf.param.toc.get_element_by_complete_name('deck.bcLighthouse4') and read_param(cf, 'deck.bcLighthouse4'):
                raise RuntimeError('Cannot disable Lighthouse input on this firmware')
            return
        settings = [(forward, 0)]
    else:
        if read_param(cf, 'deck.bcLighthouse4') != 1:
            raise RuntimeError('Lighthouse deck was not detected')
        if read_param(cf, 'lighthouse.systemType') != 2:
            raise RuntimeError('Select V2 in the cfclient Lighthouse Positioning tab first')
        settings = [('stabilizer.estimator', 2), ('lighthouse.method', 1), (forward, 1)]
    for name, value in settings:
        cf.param.set_value(name, str(value))
        if read_param(cf, name) != value:
            raise RuntimeError(f'Could not verify {name} = {value}')


class Lighthouse:
    fields = ('status', 'bsReceive', 'bsActive', 'bsGeoVal', 'bsCalVal')

    def __init__(self, cf, trace):
        from cflib.crazyflie.log import LogConfig
        self.sample = None
        self.good_since = None
        self.log = LogConfig('LH_status', 100)
        for field in self.fields:
            name = 'lighthouse.' + field
            if cf.log.toc.get_element_by_complete_name(name) is None:
                raise RuntimeError(f'Firmware lacks required Lighthouse log: {name}')
            self.log.add_variable(name)
        self.log.data_received_cb.add_callback(self.on_data)
        self.log.data_received_cb.add_callback(trace.sample)
        cf.log.add_config(self.log)
        self.log.start()

    def on_data(self, _timestamp, data, _config):
        now = time.monotonic()
        status, rx, active, geo, calib = (int(data['lighthouse.' + f]) for f in self.fields)
        previous = self.sample
        if status != 2 or not (rx & active & geo & calib):
            self.good_since = None
        elif self.good_since is None or previous is None or now - previous[0] > MAX_TELEMETRY_AGE:
            self.good_since = now
        self.sample = (now, status, rx, active, geo, calib, self.good_since)

    def ready(self, duration=0.0):
        sample = self.sample
        return (sample is not None and time.monotonic() - sample[0] < MAX_TELEMETRY_AGE
                and sample[-1] is not None and sample[0] - sample[-1] >= duration)

    def report(self):
        sample = self.sample
        if sample is None or time.monotonic() - sample[0] >= MAX_TELEMETRY_AGE:
            print('LH: no fresh status telemetry')
            return
        def channels(mask):
            return ','.join(str(i + 1) for i in range(16) if mask & (1 << i)) or '-'
        _, status, rx, active, geo, calib, _ = sample
        print(f'LH status={status} | received={channels(rx)} | active={channels(active)}'
              f' | geometry={channels(geo)} | calibration={channels(calib)}')

    def check(self):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            self.report()
            if self.ready(duration=1.0):
                print('Lighthouse V2 reception and estimator input verified.')
                return
            time.sleep(0.5)
        raise RuntimeError('No sustained Lighthouse estimator input. Check the printed channel lists in cfclient.')


def connect_radio(uri):
    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    cflib.crtp.init_drivers()
    return SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache'))


def controller_settings(cf, controller):
    if controller not in ('pid', 'srr'):
        raise ValueError("CONTROLLER must be 'pid' or 'srr'")
    has_srr = cf.param.toc.get_element_by_complete_name('srr.enabled') is not None
    if controller == 'srr' and not has_srr:
        raise RuntimeError('SRR is missing: flash the project firmware before selecting srr')
    settings = [('stabilizer.controller', 6 if controller == 'srr' else 1)]
    if has_srr:
        settings.append(('srr.enabled', int(controller == 'srr')))
    return settings


def verify_controller(cf, settings):
    for name, expected in settings:
        actual = read_param(cf, name)
        if actual != expected:
            raise RuntimeError(f'{name}: drone reported {actual}, expected {expected}')


def run_mission(cf, pad, tel, controller, settings, lighthouse=None, distance=FORWARD_DISTANCE):
    state = 'TAKEOFF'
    pad.status(state)
    tel.trace.record('state', {'state': state})
    watchdog_active = False
    flight_commanded = False
    landed = False
    emergency = False
    last_keepalive = 0.0
    t0 = time.monotonic()
    stage_started = t0
    next_status = t0

    verify_controller(cf, settings)
    check_ground(tel)
    if lighthouse and not lighthouse.ready(duration=1.0):
        raise RuntimeError('Lighthouse reception lost before arming')
    x0, y0, z0, target_yaw = tel.x, tel.y, tel.z, tel.yaw
    tel.trace.record('origin', dict(x=x0, y=y0, z=z0, yaw=target_yaw))
    heading = math.radians(target_yaw)
    dx, dy = math.cos(heading), math.sin(heading)
    target_z = z0 + TARGET_HEIGHT
    landing_z = z0 + 0.02
    if controller == 'srr':
        # The SRR firmware zeroes thrust for an absolute setpoint below 5 cm.
        landing_z = max(0.05, landing_z)
        if target_z > 1.5 or landing_z - z0 + tel.range_m > 0.08:
            raise RuntimeError('Takeoff or near-floor target outside SRR altitude limits in this frame')
    target_x, target_y = x0, y0
    current_cmd_z = landing_z
    progress_cmd = 0.0
    hold_since = None

    def estop(reason):
        nonlocal emergency
        emergency = True
        tel.trace.record('emergency_stop', dict(reason=reason, state=state))
        print('EMERGENCY STOP:', reason, 'Motors stopping immediately.')
        if cf.is_connected():
            for _ in range(3):
                cf.supervisor.send_emergency_stop()
                time.sleep(0.025)
        pad.status('E-STOP')

    def controlled_land(reason, *, at_origin=False):
        nonlocal state, stage_started, target_x, target_y
        if state == 'LAND':
            return
        tel.trace.record('landing', dict(reason=reason, prior_state=state, x=tel.x, y=tel.y,
                                         z=tel.z, z0=z0, range_m=tel.range_m))
        print('Controlled landing:', reason)
        target_x, target_y = (x0, y0) if at_origin else (tel.x, tel.y)
        state = 'LAND'
        pad.status(state)
        stage_started = time.monotonic()

    try:
        cf.supervisor.send_emergency_stop_watchdog()
        watchdog_active = True
        last_keepalive = time.monotonic()
        flight_commanded = True
        cf.supervisor.send_arming_request(True)
        tel.trace.record('arm_request', dict(state=state))

        print('Closed-loop Position Control Mission started!')
        while True:
            now = time.monotonic()
            action = pad.events()
            if action == 'emergency':
                estop('E-STOP button, Esc, or controller disconnected')
                break
            if not cf.is_connected():
                print('Radio lost. Watchdog will cut motors.')
                emergency = True
                break

            if now - last_keepalive >= WATCHDOG_SECONDS:
                cf.supervisor.send_emergency_stop_watchdog()
                last_keepalive = now
            if not tel.is_fresh():
                estop('Lost or invalid telemetry')
                break

            if lighthouse and not lighthouse.ready():
                controlled_land('Lost Lighthouse estimator input')

            # הגנות בטיחות
            range_m, z = tel.range_m, tel.z
            if range_m > MAX_HEIGHT or z - z0 > MAX_HEIGHT + 0.10:
                controlled_land(f'Height limit exceeded: range={range_m:.3f}/{MAX_HEIGHT:.3f} m, '
                                f'z-z0={z-z0:.3f}/{MAX_HEIGHT + 0.10:.3f} m')

            if state != 'LAND' and math.hypot(tel.x - x0, tel.y - y0) > MAX_XY_DRIFT:
                controlled_land('Excessive horizontal drift from origin')

            if state == 'TAKEOFF':
                current_cmd_z = min(target_z, current_cmd_z + 0.18 * UPDATE_SECONDS)
                if current_cmd_z >= target_z and abs(tel.z - target_z) <= HEIGHT_TOLERANCE:
                    state = 'HOVER' if distance == 0 else 'OUTBOUND'
                    if state == 'HOVER':
                        hold_since = now
                    stage_started = now
                    pad.status(state)
                elif now - stage_started >= 6.0:
                    controlled_land('Takeoff timeout')

            elif state in ('OUTBOUND', 'RETURN'):
                outbound = state == 'OUTBOUND'
                measured = (tel.x - x0) * dx + (tel.y - y0) * dy
                step = TRAVEL_SPEED * UPDATE_SECONDS
                if outbound:
                    progress_cmd = min(distance, progress_cmd + step,
                                       max(progress_cmd, measured + MAX_LOOKAHEAD))
                    goal = distance
                else:
                    progress_cmd = max(0.0, progress_cmd - step,
                                       min(progress_cmd, measured - MAX_LOOKAHEAD))
                    goal = 0.0
                target_x, target_y = x0 + progress_cmd * dx, y0 + progress_cmd * dy
                # The leg ends when the commanded trajectory reaches its endpoint.
                if progress_cmd == goal and abs(tel.z - target_z) <= HEIGHT_TOLERANCE:
                    if outbound:
                        state = 'HOVER'
                        stage_started = hold_since = now
                        pad.status(state)
                    else:
                        controlled_land('Return setpoint reached takeoff XY', at_origin=True)
                elif now - stage_started >= STAGE_TIMEOUT:
                    controlled_land(f'{state} waypoint timeout')

            elif state == 'HOVER':
                if abs(tel.z - target_z) > HEIGHT_TOLERANCE:
                    hold_since = None
                elif hold_since is None:
                    hold_since = now
                elif now - hold_since >= HOVER_SECONDS:
                    if distance == 0:
                        controlled_land('Stationary hover complete', at_origin=True)
                    else:
                        state = 'RETURN'
                        stage_started = now
                        pad.status(state)
                if state == 'HOVER' and now - stage_started >= STAGE_TIMEOUT:
                    controlled_land('Hover timeout')

            elif state == 'LAND':
                current_cmd_z = max(landing_z, current_cmd_z - DESCEND_SPEED * UPDATE_SECONDS)
                if (now - stage_started >= 1.5 and tel.range_m <= 0.08
                        and tel.z - z0 <= 0.14):
                    print('Near-floor range confirmed: stopping motors.')
                    cf.commander.send_stop_setpoint()
                    tel.trace.record('stop_setpoint', dict(state=state))
                    flight_commanded = False
                    landed = True
                    pad.status('DONE')
                    break
                if now - stage_started >= LAND_TIMEOUT:
                    estop('Landing timeout')
                    break

            # שליחת פקודת מיקום מוחלטת בבקר הפנימי
            cf.commander.send_position_setpoint(target_x, target_y, current_cmd_z, target_yaw)
            tel.trace.record('setpoint', dict(state=state, x=target_x, y=target_y,
                                              z=current_cmd_z, yaw=target_yaw))
            flight_commanded = True

            if now >= next_status:
                print(f'  {state} sent XYZ=({target_x:+.3f}, {target_y:+.3f}, {current_cmd_z:.3f}) m'
                      f' | commanded XY from takeoff=({target_x-x0:+.3f}, {target_y-y0:+.3f}) m')
                tel.report()
                next_status = now + 0.5
            time.sleep(UPDATE_SECONDS)
    except BaseException as exc:
        if flight_commanded and not emergency:
            estop(f'Python error: {exc}')
        raise
    finally:
        if flight_commanded and not landed and not emergency:
            estop('Unexpected exit before confirmed landing')
        if cf.is_connected() and landed and not emergency:
            try:
                cf.commander.send_notify_setpoint_stop()
                cf.supervisor.send_arming_request(False)
                tel.trace.record('disarm_request', dict(state=state))
            except Exception as exc:
                print('Disarm warning:', exc)
        if watchdog_active:
            print('Mission ended. Power-cycle the drone before next flight.')


def main(trace):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="Examples:\n  python running_script.py --controller pid\n"
               "  python running_script.py --controller srr\n  python running_script.py --dry-run")
    parser.add_argument('--controller', choices=('pid', 'srr'), default=CONTROLLER,
                        help='Flight controller: pid = original, srr = project firmware (default: %(default)s)')
    parser.add_argument('--position', choices=('estimated', 'lighthouse'), default='estimated',
                        help='Onboard estimate without or with Lighthouse V2 updates')
    parser.add_argument('--check-lighthouse', action='store_true',
                        help='Check Lighthouse V2 reception over radio without arming or using the gamepad')
    parser.add_argument('--uri', default=URI_DEFAULT, help='Crazyradio URI (default: %(default)s)')
    parser.add_argument('--dry-run', action='store_true',
                        help='Gamepad-only test, no radio and no motors')
    parser.add_argument('--plan', action='store_true', help='Show script path and flight plan, then exit without hardware')
    parser.add_argument('--check-sensors', action='store_true',
                        help='Monitor the selected position source for 20 seconds without arming')
    parser.add_argument('--hover-only', action='store_true', help='Use zero horizontal travel for controller comparison')
    args = parser.parse_args()
    distance = 0.0 if args.hover_only else FORWARD_DISTANCE
    trace.record('run', dict(utc=datetime.now(timezone.utc).isoformat(), args=vars(args),
                             script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                             constants={k: v for k, v in globals().items()
                                        if k.isupper() and isinstance(v, (int, float, str))}))
    if args.check_sensors:
        if args.dry_run or args.plan or args.check_lighthouse:
            parser.error('Use --check-sensors separately from the other test modes')
        with connect_radio(args.uri) as scf:
            scf.wait_for_params()
            cf = scf.cf
            configure_position(cf, args.position)
            report_parameters(cf)
            tel = Telemetry(cf, trace)
            monitor = None
            try:
                if args.position == 'lighthouse':
                    monitor = Lighthouse(cf, trace)
                print('Hand-motion test: monitor for 20 seconds. No arming or setpoints.')
                deadline = time.monotonic() + 20
                while time.monotonic() < deadline:
                    if not cf.is_connected():
                        raise RuntimeError('Radio lost during sensor check')
                    tel.report()
                    if not tel.is_fresh():
                        print('Waiting for fresh valid telemetry')
                    if monitor:
                        monitor.report()
                    time.sleep(0.5)
            finally:
                tel.close()
                if monitor:
                    monitor.log.stop()
        return
    if args.check_lighthouse and (args.plan or args.dry_run):
        parser.error('--check-lighthouse requires radio; use it separately from --plan or --dry-run')
    if args.check_lighthouse:
        with connect_radio(args.uri) as scf:
            scf.wait_for_params()
            configure_position(scf.cf, 'lighthouse')
            report_parameters(scf.cf)
            monitor = Lighthouse(scf.cf, trace)
            try:
                monitor.check()
            finally:
                monitor.log.stop()
        return
    print('Position mode:', args.position)
    if not math.isfinite(distance) or distance < 0:
        parser.error('FORWARD_DISTANCE must be a finite, non-negative distance in metres')
    route = (f'hover {HOVER_SECONDS:g} s at takeoff XY' if distance == 0 else
             f'forward {distance:g} m -> hover {HOVER_SECONDS:g} s -> return')
    plan = f'climb {TARGET_HEIGHT:g} m -> {route} -> land'
    print(f'Script: {Path(__file__).resolve()}')
    print(f'Controller: {args.controller.upper()} | FORWARD_DISTANCE = {distance!r} m')
    print(f'Plan: {plan}')
    if args.plan:
        return

    pad = Gamepad()
    try:
        pad.calibrate()
        if args.dry_run:
            print('DRY RUN SUCCESS: no flight commands were sent.')
            return
        print('\nCheck clearance for the displayed flight plan.')
        if input('Type YES to connect: ').strip() != 'YES':
            return
        with connect_radio(args.uri) as scf:
            cf = scf.cf
            print('Connected:', args.uri)
            lighthouse = None
            tel = Telemetry(cf, trace, args.controller)
            try:
                scf.wait_for_params()
                wait_for_logs(tel)
                check_ground(tel)
                settings = controller_settings(cf, args.controller)
                configure_position(cf, args.position)
                if args.position == 'lighthouse':
                    lighthouse = Lighthouse(cf, trace)
                preflight(cf, tel)
                if lighthouse:
                    lighthouse.check()
                check_ground(tel)
                for name, value in settings:
                    cf.param.set_value(name, str(value))
                time.sleep(0.2)
                verify_controller(cf, settings)
                report_parameters(cf)
                print(f'Flight controller verified: {args.controller.upper()}')
                if args.controller == 'srr':
                    print(f"SRR configured mass: {read_param(cf, 'srr.massKg'):.4f} kg")
                if pad.events() is not None:
                    raise RuntimeError('Safety control pressed; release buttons before arming')
                print(f'\nReady: {plan}')
                if input('Type FLY to start: ').strip() != 'FLY':
                    print('Cancelled on ground')
                    return
                run_mission(cf, pad, tel, args.controller, settings, lighthouse, distance)
            finally:
                tel.close()
                if lighthouse:
                    lighthouse.log.stop()
    finally:
        pad.close()


def run_with_log():
    with open_flight_log(LOG_DIR) as logfile:
        lock = Lock()
        out = Tee(sys.stdout, logfile, lock)
        err = Tee(sys.stderr, logfile, lock)
        with redirect_stdout(out), redirect_stderr(err):
            logging.basicConfig(level=logging.ERROR)
            print(f'Flight log: {logfile.name}')
            try:
                trace_path = Path(logfile.name).with_suffix('.jsonl')
                print(f'Flight trace: {trace_path}')
                with trace_path.open('x', encoding='utf-8', buffering=1) as stream:
                    trace = FlightTrace(stream)
                    try:
                        main(trace)
                    finally:
                        trace.close()
            except (Exception, KeyboardInterrupt) as exc:
                traceback.print_exc()
                raise SystemExit(130 if isinstance(exc, KeyboardInterrupt) else 1) from None


if __name__ == '__main__':
    run_with_log()
