"""
REST API backend for Autonomous Mobile Manipulator control.
Serves JSON only — frontend is a separate TypeScript app.
"""

import time
import threading
import logging
import math
import json
from flask import Flask, request, jsonify, Response
from flask_cors import CORS
from config import FLASK_HOST, FLASK_PORT, FLASK_DEBUG
from simulation_engine import get_engine, is_valid_command, validate_obstacles

# ROS2 interface is optional (only available when ROS2 is installed)
try:
    from ros2_interface import ROS2Interface
    ROS2_AVAILABLE = True
except ImportError:
    ROS2Interface = None
    ROS2_AVAILABLE = False

logger = logging.getLogger(__name__)

MAX_COMMAND_DURATION_MS = 60000
CONTINUOUS_PERIOD_S = 1.0 / 30.0
MOTION_COMMANDS = frozenset(('f', 'b', 'q', 'e', 'z', 'x', 't', 'y'))
DEFAULT_MOTION_LEASE_MS = 1000
MIN_MOTION_LEASE_MS = 100
MAX_MOTION_LEASE_MS = 3000


def _motion_lease_ms(data):
    value = data.get('lease_ms', DEFAULT_MOTION_LEASE_MS)
    if (isinstance(value, (int, float)) and not isinstance(value, bool)
            and MIN_MOTION_LEASE_MS <= value <= MAX_MOTION_LEASE_MS):
        return value
    return None


class FlaskApp:
    """Main Flask application for robot control"""

    def __init__(self, mega_interface=None, sensor_manager=None, ros2_interface=None, simulation_mode=False, main_app=None):
        logger.info("Initializing Flask application...")
        self.app = Flask(__name__)
        CORS(self.app, resources={r"/api/*": {"origins": "*"}})
        self.mega = mega_interface
        self.sensors = sensor_manager
        self.ros2 = ros2_interface
        self.simulation_mode = simulation_mode
        self.main_app = main_app
        self.safety_bypass = False
        self.started_at = time.time()
        self._ws_clients: list = []
        self._ws_lock = threading.Lock()
        self._continuous_cmd = None
        self._continuous_cond = threading.Condition()
        self._motion_cmd = None
        self._motion_deadline = 0.0
        self._motion_generation = 0
        self._deadman_stops = 0
        self._last_deadman_stop = None
        self._estop_generation = 0
        self._sequences = {
            'test': ['f', 'f', 's', 'b', 's'],
            'square': ['f', 's', 'y', 's', 'f', 's', 'y', 's', 'f', 's', 'y', 's', 'f', 's', 'y', 's'],
        }
        self._continuous_cmd_thread = threading.Thread(target=self._run_continuous_command, daemon=True)
        self._continuous_cmd_thread.start()
        threading.Thread(target=self._run_motion_watchdog, daemon=True).start()

        logger.info(f"Mega interface: {type(mega_interface)}")
        logger.info(f"Sensor manager: {type(sensor_manager)}")
        logger.info(f"ROS2 interface: {type(ros2_interface)}")

        try:
            self._setup_routes()
            logger.info("Routes setup completed")
        except Exception as e:
            logger.error(f"Failed to setup routes: {e}")
            raise

        logger.info("Flask application initialized")

    def _setup_routes(self):
        """Setup Flask routes — pure JSON API, no HTML rendering"""

        @self.app.route('/')
        def api_root():
            return jsonify({
                'service': 'amm-control-api',
                'version': '1.0.0',
                'docs': '/api/status',
            })

        @self.app.route('/health')
        def health():
            return jsonify({
                'status': 'healthy',
                'timestamp': time.time(),
                'simulation_mode': self.simulation_mode,
            })

        # Status and diagnostics
        @self.app.route('/api/robot/sensors')
        def get_sensors():
            return self._get_sensors()

        @self.app.route('/api/robot/perception', methods=['GET'])
        def get_perception():
            return self._get_perception()

        @self.app.route('/api/robot/sensors/diagnostics')
        def get_sensor_diagnostics():
            return self._get_sensor_diagnostics()

        # Movement control
        @self.app.route('/api/robot/speed', methods=['POST'])
        def set_speed():
            return self._set_speed()

        @self.app.route('/api/robot/turbo', methods=['POST'])
        def toggle_turbo():
            return self._toggle_turbo()

        @self.app.route('/api/robot/move', methods=['POST'])
        def move_robot():
            return self._move_robot()

        @self.app.route('/api/robot/turn', methods=['POST'])
        def turn_robot():
            return self._turn_robot()

        @self.app.route('/api/robot/stop', methods=['POST'])
        def stop_robot():
            return self._stop_robot()

        # Wheel control
        @self.app.route('/api/robot/wheels/<int:wheel_id>', methods=['POST'])
        def control_wheel(wheel_id):
            return self._control_wheel(wheel_id)

        @self.app.route('/api/robot/wheels/stop', methods=['POST'])
        def stop_all_wheels():
            return self._stop_all_wheels()

        # Manipulation
        @self.app.route('/api/robot/picker/gripper', methods=['POST'])
        def control_gripper():
            return self._control_gripper()

        @self.app.route('/api/robot/picker/gripper_tilt', methods=['POST'])
        def set_gripper_tilt():
            return self._set_gripper_tilt()

        # Serial communication
        @self.app.route('/api/serial/send', methods=['POST'])
        def send_serial_command():
            return self._send_serial_command()

        # Emergency controls
        @self.app.route('/api/robot/emergency-stop', methods=['POST'])
        def emergency_stop():
            return self._emergency_stop()

        @self.app.route('/api/robot/emergency-stop/release', methods=['POST'])
        def release_emergency_stop():
            main_app = self.main_app
            if not main_app or not hasattr(main_app, 'release_estop'):
                return jsonify({'success': False, 'error': 'estop coordinator unavailable'}), 503
            result = main_app.release_estop()
            return jsonify(result), 200 if result.get('success') else 409

        # Lifter control
        @self.app.route('/api/robot/lifter/up', methods=['POST'])
        def lifter_up():
            if self.mega:
                self.mega.send_command_to_mega('u')
                return jsonify({'ok': True, 'command': 'u'})
            return jsonify({'error': 'mega not connected'}), 503

        @self.app.route('/api/robot/lifter/down', methods=['POST'])
        def lifter_down():
            if self.mega:
                self.mega.send_command_to_mega('d')
                return jsonify({'ok': True, 'command': 'd'})
            return jsonify({'error': 'mega not connected'}), 503

        # Camera tilt control
        @self.app.route('/api/robot/camera/tilt', methods=['POST'])
        def set_camera_tilt():
            data = request.get_json(silent=True) or {}
            position = data.get('position', 'center')
            cmd_map = {'up': 'mu', 'down': 'md', 'center': 'mc'}
            cmd = cmd_map.get(position)
            if cmd and self.mega:
                self.mega.send_command_to_mega(cmd)
                return jsonify({'ok': True, 'command': cmd})
            return jsonify({'error': 'invalid position or mega not connected'}), 400

        # Safety system control
        @self.app.route('/api/robot/safety/perimeter', methods=['POST'])
        def toggle_perimeter_safety():
            data = request.get_json(silent=True) or {}
            enable = data.get('enable', True)
            if self.mega:
                cmd = 'se' if enable else 'sd'
                self.mega.send_command_to_mega(cmd)
                return jsonify({'ok': True, 'command': cmd, 'enabled': enable})
            return jsonify({'error': 'mega not connected'}), 503

        @self.app.route('/api/robot/safety/limit-switches', methods=['GET'])
        def test_limit_switches():
            if self.mega:
                self.mega.send_command_to_mega('ls')
                return jsonify({'ok': True, 'command': 'ls'})
            return jsonify({'error': 'mega not connected'}), 503

        @self.app.route('/api/robot/sensor-publishing', methods=['POST'])
        def toggle_sensor_publishing():
            data = request.get_json(silent=True) or {}
            enable = data.get('enable', True)
            if self.mega:
                cmd = 'spe' if enable else 'spd'
                self.mega.send_command_to_mega(cmd)
                return jsonify({'ok': True, 'command': cmd, 'enabled': enable})
            return jsonify({'error': 'mega not connected'}), 503

        @self.app.route('/api/robot/imu/calibrate', methods=['POST'])
        def imu_calibrate():
            if self.sensors:
                ok = self.sensors.calibrate_imu()
                return jsonify({'success': ok, 'message': 'IMU calibrated' if ok else 'IMU calibration failed'})
            return jsonify({'error': 'sensor manager unavailable'}), 503

        @self.app.route('/api/robot/command/continuous', methods=['POST'])
        def command_continuous():
            data = request.get_json(silent=True)
            if not isinstance(data, dict):
                data = {}
            lease = _motion_lease_ms(data)
            if lease is None:
                return jsonify({'error': 'invalid lease_ms'}), 400
            cmd = data.get('command', '')
            if cmd in ('', 's'):
                with self._continuous_cond:
                    self._clear_continuous()
                    ok = self._dispatch_command('s')
                if ok is False:
                    return jsonify({'error': 'stop dispatch failed'}), 503
                return jsonify({'ok': True, 'command': cmd})
            if not is_valid_command(cmd):
                return jsonify({'error': 'invalid command'}), 400
            if not self.mega and not self.simulation_mode:
                return jsonify({'error': 'mega not connected'}), 503
            with self._continuous_cond:
                if cmd in MOTION_COMMANDS:
                    self._arm_motion(cmd, lease, continuous=True)
                    return jsonify(ok=True, command=cmd, lease_ms=lease)
                if cmd == 'v':
                    self._clear_continuous()
                dispatch_ok = self._dispatch_command(cmd)
            if dispatch_ok is False:
                return jsonify({'error': 'command dispatch failed', 'command': cmd}), 503
            return jsonify({'ok': True, 'command': cmd})

        @self.app.route('/api/robot/command/heartbeat', methods=['POST'])
        def command_heartbeat():
            data = request.get_json(silent=True)
            cmd = data.get('command') if isinstance(data, dict) else None
            if not isinstance(cmd, str) or cmd not in MOTION_COMMANDS:
                return jsonify(ok=False, error='motion command required'), 400
            lease = _motion_lease_ms(data)
            if lease is None:
                return jsonify(ok=False, error='invalid lease_ms'), 400
            with self._continuous_cond:
                now = time.monotonic()
                self._expire_motion(now)
                if self._motion_cmd != cmd:
                    return jsonify(ok=False, error='no matching active motion lease'), 409
                self._motion_deadline = now + lease / 1000
            return jsonify(ok=True, command=cmd, lease_ms=lease, expires_in_ms=lease)

        @self.app.route('/api/robot/mode', methods=['GET', 'POST'])
        def robot_mode():
            main_app = self.main_app
            if not main_app or not hasattr(main_app, 'get_mode_status'):
                return jsonify({'error': 'mode coordinator unavailable'}), 503
            if request.method == 'GET':
                return jsonify({'success': True, **main_app.get_mode_status()})
            data = request.get_json(silent=True)
            if not isinstance(data, dict) or not isinstance(data.get('mode'), str):
                return jsonify({'success': False, 'error': 'mode string required'}), 400
            result = main_app.set_mode(data['mode'])
            if result.get('success'):
                self._stop_manual_motion()
                return jsonify(result)
            err = str(result.get('error', ''))
            return jsonify(result), (409 if 'preempt' in err or 'busy' in err or 'running' in err else 400)

        @self.app.route('/api/robot/wall-follow', methods=['GET', 'POST'])
        def wall_follow():
            main_app = self.main_app
            if not main_app or not hasattr(main_app, 'set_wall_follow'):
                return jsonify({'error': 'wall follower unavailable'}), 503
            if request.method == 'GET':
                return jsonify({
                    'success': True,
                    'status': main_app.wall_follower.status(),
                    'fsm_state': main_app.fsm.state.name,
                })
            data = request.get_json(silent=True) or {}
            enabled = bool(data.get('enabled', True))
            try:
                target = data.get('target_distance_mm')
                front = data.get('front_stop_mm')
                lost = data.get('lost_distance_mm')
                result = main_app.set_wall_follow(
                    enabled,
                    side=data.get('side'),
                    target_distance_mm=float(target) if target is not None else None,
                    front_stop_mm=float(front) if front is not None else None,
                    lost_distance_mm=float(lost) if lost is not None else None,
                )
            except (TypeError, ValueError) as exc:
                return jsonify({'success': False, 'error': str(exc)}), 400
            if result.get('success'):
                self._stop_manual_motion()
            code = 200 if result.get('success') else (409 if 'preempt' in str(result.get('error', '')) else 400)
            return jsonify(result), code

        @self.app.route('/api/robot/line-follow', methods=['GET', 'POST'])
        def line_follow():
            main_app = self.main_app
            if not main_app or not hasattr(main_app, 'set_line_follow'):
                return jsonify({'success': False, 'error': 'line follower unavailable'}), 503
            if request.method == 'GET':
                return jsonify({'success': True, **main_app.get_line_follow_status()})
            data = request.get_json(silent=True) if request.get_data() else {}
            if not isinstance(data, dict):
                return jsonify({'success': False, 'error': 'JSON object required'}), 400
            enabled = data.get('enabled', True)
            if not isinstance(enabled, bool):
                return jsonify({'success': False, 'error': 'enabled must be a boolean'}), 400
            result = main_app.set_line_follow(
                enabled, kp=data.get('kp'), ki=data.get('ki'), kd=data.get('kd'))
            if result.get('success'):
                self._stop_manual_motion()
                return jsonify(result), 200
            code = 409 if 'preempt' in str(result.get('error', '')) else 400
            return jsonify(result), code

        @self.app.route('/api/robot/line-follow/tuning', methods=['POST'])
        def line_follow_tuning():
            main_app = self.main_app
            if not main_app or not hasattr(main_app, 'set_line_follow_tuning'):
                return jsonify({'success': False, 'error': 'line follower unavailable'}), 503
            data = request.get_json(silent=True)
            if not isinstance(data, dict):
                return jsonify({'success': False, 'error': 'JSON object required'}), 400
            gains = {name: data.get(name) for name in ('kp', 'ki', 'kd')}
            if all(value is None for value in gains.values()):
                return jsonify({'success': False, 'error': 'kp, ki or kd required'}), 400
            result = main_app.set_line_follow_tuning(**gains)
            return jsonify(result), 200 if result.get('success') else 400

        @self.app.route('/api/robot/pick-place/execute', methods=['POST'])
        def pick_place_execute():
            main_app = self.main_app
            if not main_app or not hasattr(main_app, 'start_pick_place'):
                return jsonify({'error': 'pick-place executor unavailable'}), 503
            data = request.get_json(silent=True)
            if not isinstance(data, dict):
                return jsonify({'success': False, 'error': 'JSON object required'}), 400
            result = main_app.start_pick_place(data)
            if result.get('success'):
                return jsonify(result), 202
            code = 409 if 'already' in str(result.get('error', '')) else 400
            return jsonify(result), code

        @self.app.route('/api/robot/pick-place/status', methods=['GET'])
        def pick_place_status():
            main_app = self.main_app
            if not main_app or not hasattr(main_app, 'get_pick_place_status'):
                return jsonify({'error': 'pick-place executor unavailable'}), 503
            status = main_app.get_pick_place_status()
            return jsonify({'success': True, **status})

        @self.app.route('/api/robot/pick-place/stop', methods=['POST'])
        def pick_place_stop():
            main_app = self.main_app
            if not main_app or not hasattr(main_app, 'pick_place'):
                return jsonify({'error': 'pick-place executor unavailable'}), 503
            main_app.pick_place.cancel()
            with self._continuous_cond:
                self._clear_continuous()
                self._dispatch_command('s')
            return jsonify({'success': True, 'message': 'Pick-place cancellation requested'})

        @self.app.route('/api/sim/obstacles', methods=['GET', 'POST'])
        def sim_obstacles():
            if request.method == 'GET':
                return jsonify({'success': True, 'obstacles': get_engine().get_obstacles()})
            data = request.get_json(silent=True)
            obstacles = validate_obstacles(data.get('obstacles') if isinstance(data, dict) else None)
            if obstacles is None:
                return jsonify({'error': 'invalid obstacles'}), 400
            get_engine().set_obstacles(obstacles)
            return jsonify({'success': True, 'count': len(obstacles)})

        # Path Planning
        @self.app.route('/api/robot/sequences/execute', methods=['POST'])
        def execute_sequence():
            return self._execute_sequence()

        @self.app.route('/api/robot/sequences/save', methods=['POST'])
        def save_sequence():
            return self._save_sequence()

        @self.app.route('/api/robot/sequences/load/<name>', methods=['GET'])
        def load_sequence(name):
            return self._load_sequence(name)

        @self.app.route('/api/robot/sequences/list', methods=['GET'])
        def list_sequences():
            return self._list_sequences()

        @self.app.route('/api/robot/waypoints/navigate', methods=['POST'])
        def navigate_waypoints():
            return self._navigate_waypoints()

        @self.app.route('/api/robot/safety/bypass', methods=['POST'])
        def toggle_safety_bypass():
            return self._toggle_safety_bypass()

        @self.app.route('/api/debug/sensor-test', methods=['GET'])
        def sensor_test():
            """Debug endpoint to test sensor functionality"""
            if not self.sensors:
                return jsonify({'error': 'No sensor manager available'}), 500

            sensor_data = self.sensors.read_all_sensors()
            return jsonify({
                'timestamp': time.time(),
                'sensor_data': sensor_data,
                'mega_connected': self.mega.mega_connected if self.mega else False,
                'safety_bypass': self.safety_bypass
            })

        @self.app.route('/api/robot/position', methods=['GET'])
        def get_current_position():
            return self._get_current_position()

        @self.app.route('/api/map/canvas', methods=['GET'])
        def get_map_canvas():
            return self._get_map_canvas(), 200, {'Content-Type': 'text/html'}

        @self.app.route('/api/serial/monitor', methods=['GET'])
        def get_serial_monitor_data():
            return self._get_serial_monitor_data()

        @self.app.route('/api/mega/status', methods=['GET'])
        def get_mega_status():
            return self._get_mega_status()

        @self.app.route('/api/mega/reconnect', methods=['POST'])
        def reconnect_mega():
            return self._reconnect_mega()

        # --- Endpoints expected by TypeScript frontend ---

        @self.app.route('/api/sensors')
        def get_sensors_flat():
            """Flat sensor readings for the TS dashboard"""
            if self.sensors:
                data = self.sensors.read_all_sensors()

                if self.simulation_mode:
                    try:
                        from simulation_engine import get_engine
                        sim = get_engine()
                        s = sim.get_sensors()
                        data.update({
                            'laser_left_front': int(s.get('laser_left_front', data.get('laser_left_front', 1500))),
                            'laser_left_back': int(s.get('laser_left_back', data.get('laser_left_back', 1500))),
                            'laser_right_front': int(s.get('laser_right_front', data.get('laser_right_front', 1500))),
                            'laser_right_back': int(s.get('laser_right_back', data.get('laser_right_back', 1500))),
                            'laser_back_left': int(s.get('laser_back_left', data.get('laser_back_left', 1500))),
                            'laser_back_right': int(s.get('laser_back_right', data.get('laser_back_right', 1500))),
                            'ultra_front_left': int(s.get('ultra_front_left', data.get('ultra_front_left', 4000))),
                            'ultra_front_right': int(s.get('ultra_front_right', data.get('ultra_front_right', 4000))),
                            'line_left': int(s.get('line_left', data.get('line_left', 1023))),
                            'line_center': int(s.get('line_center', data.get('line_center', 1023))),
                            'line_right': int(s.get('line_right', data.get('line_right', 1023))),
                            'tf_luna_distance': int(s.get('tf_luna_distance', data.get('tf_luna_distance', 1500))),
                        })
                    except ImportError:
                        pass

                data['mega_connected'] = self.mega.mega_connected if self.mega else False
                return jsonify(data)
            return jsonify({'error': 'sensors unavailable'}), 503

        @self.app.route('/api/status')
        def get_status_flat():
            """System status for the TS frontend (flat format)"""
            mega_connected = self.mega.mega_connected if self.mega else False
            ros2_available = self.ros2 is not None and ROS2_AVAILABLE
            main_app = self.main_app
            fsm_state = None
            mode = None
            if main_app and getattr(main_app, 'fsm', None):
                fsm_state = main_app.fsm.state.name
                mode = fsm_state.lower()
            with self._continuous_cond:
                motion = self._motion_cmd
                remaining = max(0, int((self._motion_deadline - time.monotonic()) * 1000)) if motion else 0
                stops = self._deadman_stops
            return jsonify({
                'mega_connected': mega_connected,
                'ros2_available': ros2_available,
                'simulation_mode': self.simulation_mode,
                'uptime': round(time.time() - self.started_at, 3),
                'fsm_state': fsm_state,
                'mode': mode,
                'emergency_stop': fsm_state == 'ESTOP',
                'motion_command': motion,
                'motion_lease_remaining_ms': remaining,
                'deadman_stops': stops,
            })

        @self.app.route('/api/command', methods=['POST'])
        def send_command():
            """Command from frontend D-Pad / keyboard / click-to-move.
            Supports optional speed and duration (ms) for timed commands.
            """
            data = request.get_json(silent=True)
            if not isinstance(data, dict):
                data = {}
            cmd = data.get('command', '')
            if not is_valid_command(cmd):
                return jsonify({'error': 'valid command required'}), 400
            lease = _motion_lease_ms(data)
            if lease is None:
                return jsonify({'error': 'invalid lease_ms'}), 400
            duration_ms = data.get('duration')
            if duration_ms is not None:
                if (isinstance(duration_ms, bool) or not isinstance(duration_ms, (int, float))
                        or not 0 <= duration_ms < float('inf')):
                    return jsonify({'error': 'invalid duration'}), 400
                duration_ms = min(duration_ms, MAX_COMMAND_DURATION_MS)
            if not self.mega:
                return jsonify({'error': 'mega not connected'}), 503
            response = {'ok': True, 'command': cmd}
            with self._continuous_cond:
                if cmd in ('s', 'v'):
                    self._clear_continuous()
                if self.mega.send_command_to_mega(cmd) is False:
                    return jsonify({'error': 'command dispatch failed', 'command': cmd}), 503
                if cmd in MOTION_COMMANDS:
                    self._arm_motion(cmd, lease)
                    response['lease_ms'] = lease
                generation = self._motion_generation
            if duration_ms:
                def _stop_after_delay():
                    time.sleep(duration_ms / 1000.0)
                    with self._continuous_cond:
                        if generation == self._motion_generation:
                            self._clear_continuous()
                            self._dispatch_command('s')
                threading.Thread(target=_stop_after_delay, daemon=True).start()
            return jsonify(response)

        @self.app.route('/api/feeds')
        def get_all_feeds():
            """All sensor feed values"""
            if self.sensors:
                return jsonify(self.sensors.read_all_sensors())
            return jsonify({})

        @self.app.route('/api/feeds/all')
        def get_all_feeds_flat():
            """All feed values as one flat map (legacy helper)."""
            if self.sensors:
                return jsonify(self.sensors.read_all_sensors())
            return jsonify({})

        @self.app.route('/api/feeds/<key>')
        def get_feed_value(key):
            """Single feed value"""
            if self.sensors:
                data = self.sensors.read_all_sensors()
                return jsonify({'key': key, 'value': data.get(key)})
            return jsonify({'key': key, 'value': None})

        # --- WebSocket endpoint (SSE fallback for simple clients) ---

        @self.app.route('/ws/sensors')
        def ws_sensors():
            """Server-Sent Events stream for real-time sensor data.
            The TS frontend connects via WebSocket; this SSE endpoint
            is a fallback for simple HTTP clients."""
            def stream():
                while True:
                    if self.sensors:
                        data = dict(self.sensors.read_all_sensors())
                        data['mega_connected'] = self.mega.mega_connected if self.mega else False
                        yield f"data: {json.dumps(data)}\n\n"
                    time.sleep(0.5)
            return Response(stream(), mimetype='text/event-stream')

        # End of route setup

    def _get_status(self):
        """Get system status"""
        mega_connected = self.mega.mega_connected if self.mega else False
        ros2_services = self.ros2.actuator_clients_created if self.ros2 else False

        return jsonify({
            'success': True,
            'data': {
                'simulation_mode': self.simulation_mode,
                'mega_connected': mega_connected,
                'ros2_services_available': ros2_services,
                'actuators_available': True,  # GPIO always available
                'timestamp': time.time()
            }
        })

    def _get_perception(self):
        params = {}
        for name, default, upper in (('tilt', 90.0, 145.0), ('lifter', 50.0, 100.0)):
            try:
                value = float(request.args.get(name, default))
            except ValueError:
                value = math.nan
            if not 0.0 <= value <= upper:
                return jsonify({'success': False, 'error': f'{name} must be a number from 0 to {upper:g}'}), 400
            params[name] = value

        unavailable = 'lidar/camera perception requires simulation mode (no hardware lidar driver configured)'
        if not self.simulation_mode:
            return jsonify({'success': False, 'error': unavailable}), 503

        provider = getattr(self.main_app, 'get_perception_state', None)
        try:
            if provider:
                state = provider(params['tilt'], params['lifter'])
            else:
                state = get_engine().get_perception(params['tilt'], params['lifter'])
        except Exception:
            logger.exception('Perception error')
            return jsonify({'success': False, 'error': 'perception failed'}), 500
        if not isinstance(state, dict):
            return jsonify({'success': False, 'error': unavailable}), 503
        return jsonify({'success': True, 'simulation_mode': True, **state})

    def _get_sensors(self):
        """Get sensor data"""
        if self.sensors:
            sensor_data = self.sensors.read_all_sensors()
            return jsonify({
                'success': True,
                'data': sensor_data,
                'timestamp': time.time()
            })
        else:
            return jsonify({
                'success': False,
                'error': 'Sensor manager not available',
                'timestamp': time.time()
            }), 500

    def _get_sensor_diagnostics(self):
        """Get sensor diagnostics"""
        if self.sensors:
            health = self.sensors.get_sensor_health()
            return jsonify({
                'success': True,
                'data': {
                    'simulation_mode': self.simulation_mode,
                    'sensor_health': health,
                    'adc_config': {
                        'vref': 3.3,
                        'resolution': 1024,
                        'spi_speed': 1350000
                    }
                },
                'timestamp': time.time()
            })
        else:
            return jsonify({
                'success': False,
                'error': 'Sensor manager not available',
                'timestamp': time.time()
            }), 500

    def _set_speed(self):
        """Set robot speed"""
        try:
            data = request.get_json()
            if not data or 'speed' not in data:
                return jsonify({'success': False, 'error': 'Speed value required', 'timestamp': time.time()}), 400

            speed_percent = int(data['speed'])
            if not (0 <= speed_percent <= 100):
                return jsonify({'success': False, 'error': 'Speed must be 0-100', 'timestamp': time.time()}), 400

            if self.mega:
                success = self.mega.set_speed(speed_percent)
                if success:
                    return jsonify({
                        'success': True,
                        'message': f'Speed set to {speed_percent}%',
                        'timestamp': time.time()
                    })
                else:
                    return jsonify({'success': False, 'error': 'Failed to set speed', 'timestamp': time.time()}), 500
            else:
                return jsonify({'success': False, 'error': 'Mega interface not available', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Speed control error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _toggle_turbo(self):
        """Toggle turbo mode"""
        try:
            if self.mega:
                success = self.mega.toggle_turbo()
                if success:
                    return jsonify({
                        'success': True,
                        'message': 'Turbo mode toggled',
                        'timestamp': time.time()
                    })
                else:
                    return jsonify({'success': False, 'error': 'Failed to toggle turbo', 'timestamp': time.time()}), 500
            else:
                return jsonify({'success': False, 'error': 'Mega interface not available', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Turbo toggle error: {str(e)}')
            return jsonify({'success': False, 'error': str(e), 'timestamp': time.time()}), 500

    def _move_robot(self):
        """Move robot in specified direction with sensor-based safety checks"""
        try:
            data = request.get_json()
            direction = data.get('direction')
            speed = data.get('speed', 0.5)
            duration = data.get('duration', 0.0)

            if not direction:
                return jsonify({'success': False, 'error': 'Direction required', 'timestamp': time.time()}), 400

            # Sensor-based safety check before movement
            if not self._check_movement_safety(direction):
                return jsonify({
                    'success': False,
                    'error': f'Obstacle detected in {direction} direction. Movement blocked for safety.',
                    'timestamp': time.time()
                }), 403

            # Try Mega first, then ROS2, then GPIO
            success = False
            if self.mega:
                success = self.mega.move_robot(direction, speed, duration)
            if not success and self.ros2:
                success = self.ros2.call_move_robot(direction, speed, duration)

            if success:
                return jsonify({
                    'success': True,
                    'message': f'Robot moved {direction}',
                    'timestamp': time.time()
                })
            else:
                return jsonify({'success': False, 'error': 'Failed to move robot', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Move robot error: {str(e)}')
            return jsonify({'success': False, 'error': str(e), 'timestamp': time.time()}), 500

    def _turn_robot(self):
        """Turn robot in specified direction using IMU-based angle control"""
        try:
            data = request.get_json()
            direction = data.get('direction')
            speed = data.get('speed', 0.5)
            angle = data.get('angle', 90.0)

            if not direction:
                return jsonify({'success': False, 'error': 'Direction required', 'timestamp': time.time()}), 400

            # Get IMU heading function for angle-based stopping
            get_heading_fn = None
            if self.sensors:
                def get_heading_fn():
                    imu_data = self.sensors.read_imu_data()
                    if imu_data and 'orientation' in imu_data:
                        return imu_data['orientation'].get('z', 0.0)
                    return None

            # Try Mega first, then ROS2
            success = False
            if self.mega:
                success = self.mega.turn_robot(direction, speed, angle, get_heading_fn)
            if not success and self.ros2:
                pass

            if success:
                return jsonify({
                    'success': True,
                    'message': f'Robot turned {direction} {angle}°',
                    'timestamp': time.time()
                })
            else:
                return jsonify({'success': False, 'error': 'Failed to turn robot', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Turn robot error: {str(e)}')
            return jsonify({'success': False, 'error': str(e), 'timestamp': time.time()}), 500

    def _stop_robot(self):
        """Stop robot movement"""
        try:
            main_app = self.main_app
            cancelled = False
            if main_app and hasattr(main_app, 'set_mode'):
                result = main_app.set_mode('idle')
                cancelled = bool(result.get('success'))
            self._clear_continuous()
            success = False
            if self.mega:
                success = bool(self.mega.stop_robot())
            if not success and (self.simulation_mode or cancelled):
                success = True

            if success:
                return jsonify({
                    'success': True,
                    'message': 'Robot stopped and autonomous modes cancelled',
                    'fsm_state': main_app.fsm.state.name if main_app and getattr(main_app, 'fsm', None) else None,
                    'timestamp': time.time()
                })
            else:
                return jsonify({'success': False, 'error': 'Failed to stop robot', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Stop robot error: {str(e)}')
            return jsonify({'success': False, 'error': str(e), 'timestamp': time.time()}), 500

    def _control_wheel(self, wheel_id):
        """Control individual wheel"""
        try:
            data = request.get_json()
            speed = data.get('speed', 0.0)

            if self.mega:
                success = self.mega.control_wheel(wheel_id, speed)
                if success:
                    return jsonify({
                        'success': True,
                        'message': f'Wheel {wheel_id} set to speed {speed}',
                        'wheel': wheel_id,
                        'speed': speed,
                        'timestamp': time.time()
                    })
                else:
                    return jsonify({'success': False, 'error': f'Failed to control wheel {wheel_id}', 'timestamp': time.time()}), 500
            else:
                return jsonify({'success': False, 'error': 'Mega interface not available', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Wheel control error: {str(e)}')
            return jsonify({'success': False, 'error': str(e), 'timestamp': time.time()}), 500

    def _stop_all_wheels(self):
        """Stop all wheels"""
        try:
            self._clear_continuous()
            if self.mega:
                success = self.mega.stop_all_wheels()
                if success:
                    return jsonify({
                        'success': True,
                        'action': 'stop_all_wheels',
                        'timestamp': time.time()
                    })
                else:
                    return jsonify({'success': False, 'error': 'Failed to stop wheels', 'timestamp': time.time()}), 500
            else:
                return jsonify({'success': False, 'error': 'Mega interface not available', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Wheel stop error: {str(e)}')
            return jsonify({'success': False, 'error': str(e), 'timestamp': time.time()}), 500

    def _control_gripper(self):
        """Control gripper"""
        try:
            data = request.get_json()
            command = data.get('command')

            if not command:
                return jsonify({'success': False, 'error': 'Command required', 'timestamp': time.time()}), 400

            # Try Mega first, then ROS2
            success = False
            if self.mega:
                success = self.mega.control_gripper(command)
            if not success and self.ros2:
                success = self.ros2.call_control_gripper(command)

            if success:
                return jsonify({
                    'success': True,
                    'message': f'Gripper {command} executed',
                    'command': command,
                    'timestamp': time.time()
                })
            else:
                return jsonify({'success': False, 'error': f'Failed to execute gripper command {command}', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Gripper control error: {str(e)}')
            return jsonify({'success': False, 'error': str(e), 'timestamp': time.time()}), 500

    def _set_gripper_tilt(self):
        """Set gripper tilt angle"""
        try:
            data = request.get_json()
            angle = data.get('angle', 90.0)

            if not (0 <= angle <= 180):
                return jsonify({'success': False, 'error': 'Angle must be 0-180', 'timestamp': time.time()}), 400

            # Try Mega first, then ROS2
            success = False
            if self.mega:
                success = self.mega.set_gripper_tilt(angle)
            if not success and self.ros2:
                success = self.ros2.call_set_gripper_tilt(angle)

            if success:
                return jsonify({
                    'success': True,
                    'message': f'Gripper tilt set to {angle}°',
                    'angle': angle,
                    'timestamp': time.time()
                })
            else:
                return jsonify({'success': False, 'error': f'Failed to set gripper tilt to {angle}°', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Gripper tilt error: {str(e)}')
            return jsonify({'success': False, 'error': str(e), 'timestamp': time.time()}), 500

    def _send_serial_command(self):
        """Send direct serial command to Mega"""
        try:
            data = request.get_json()
            if not data or 'command' not in data:
                return jsonify({'success': False, 'error': 'Command required', 'timestamp': time.time()}), 400

            command = data['command'].strip().lower()
            if len(command) < 1:
                return jsonify({'success': False, 'error': 'Command cannot be empty', 'timestamp': time.time()}), 400

            # Validate command - complete set from COMMANDS.md
            valid_commands = [
                # Movement commands (8 base movements)
                'f', 'b', 'q', 'e', 'z', 'x', 't', 'y', 's',
                # Control commands
                'p', 'v', 'o',
                # Speed control (50%-100%)
                '5', '6', '7', '8', '9', '0',
                # Lifter commands
                'u', 'd',
                # Testing commands
                '1', '2', '3', '4', 'g', 'h',
                # Servo commands
                'mu', 'md', 'mc', 'no', 'nc', 'nh',
                # Sensor commands
                'sr', 'ls',
                # Safety commands
                'se', 'sd',
                # Publishing commands
                'spe', 'spd'
            ]

            # Check for angle commands
            is_valid = command in valid_commands
            if not is_valid:
                if command.startswith('ta') and len(command) >= 3:
                    try:
                        angle = int(command[2:])
                        is_valid = (0 <= angle <= 180)
                    except ValueError:
                        is_valid = False
                elif command.startswith('ga') and len(command) >= 3:
                    try:
                        angle = int(command[2:])
                        is_valid = (0 <= angle <= 180)
                    except ValueError:
                        is_valid = False
                elif command.startswith('w') and len(command) >= 2:
                    # Wheel commands: w[0-3][-100-100]
                    try:
                        parts = command.split('w')
                        if len(parts) == 2 and parts[0] == '':
                            wheel_part, speed_part = parts[1].split('[') if '[' in parts[1] else (parts[1], '')
                            if not speed_part:
                                # w[0-3] format
                                wheel_id = int(wheel_part)
                                speed = 50  # default
                            else:
                                # w[0-3][speed] format
                                wheel_id = int(wheel_part)
                                speed = int(speed_part.rstrip(']'))
                            is_valid = (0 <= wheel_id <= 3) and (-100 <= speed <= 100)
                        elif parts[1] == 'stop':
                            is_valid = True  # wstop command
                    except (ValueError, IndexError):
                        is_valid = False

            if not is_valid:
                return jsonify({'success': False, 'error': f'Invalid command. Valid: {", ".join(valid_commands)}, ta<angle>, ga<angle>, w[0-3]<speed>, wstop', 'timestamp': time.time()}), 400

            if self.mega:
                if command in ('s', 'v', 'wstop'):
                    self._clear_continuous()
                success = self.mega.send_command_to_mega(command)
                if success:
                    return jsonify({
                        'success': True,
                        'message': f'Command sent: {command}',
                        'command': command,
                        'mega_connected': self.mega.mega_connected,
                        'timestamp': time.time()
                    })
                else:
                    return jsonify({'success': False, 'error': f'Failed to send command: {command}', 'timestamp': time.time()}), 500
            else:
                return jsonify({'success': False, 'error': 'Mega interface not available', 'timestamp': time.time()}), 500

        except Exception as e:
            logger.error(f'Direct serial command error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _emergency_stop(self):
        """Emergency stop all systems"""
        with self._continuous_cond:
            self._clear_continuous()
            self._estop_generation += 1
            stopped = self._try_estop_step('send v', lambda: self._dispatch_command('v'))

        main_app = self.main_app
        if main_app and getattr(main_app, 'fsm', None):
            self._try_estop_step('fsm estop', lambda: main_app.fsm.estop('api emergency stop'))
        for label, owner, method in (
            ('pick-place', 'pick_place', 'cancel'),
            ('waypoint replay', 'waypoint_memory', 'stop_replay'),
            ('AI loop', 'ai_engine', 'stop'),
            ('automation engine', 'automation_engine', 'stop'),
            ('line follower', 'line_follower', 'disengage'),
            ('wall follower', 'wall_follower', 'disengage'),
            ('task sequencer', 'task_sequencer', 'stop'),
        ):
            component = getattr(main_app, owner, None)
            if component:
                self._try_estop_step(label, getattr(component, method))

        if hasattr(main_app, 'set_line_follow'):
            self._try_estop_step('line follow mode', lambda: main_app.set_line_follow(False))

        # Repeat so that 'v' is the final word after the stops above
        with self._continuous_cond:
            self._clear_continuous()
            stopped = self._try_estop_step('send v', lambda: self._dispatch_command('v')) and stopped
        return jsonify({
            'success': bool(stopped),
            'message': 'Emergency stop executed' if stopped else 'Emergency stop command failed',
            'fsm_state': main_app.fsm.state.name if main_app and getattr(main_app, 'fsm', None) else None,
            'timestamp': time.time()
        }), 200 if stopped else 500

    def _try_estop_step(self, label, action):
        try:
            result = action()
            return True if result is None or isinstance(result, dict) else bool(result)
        except Exception as e:
            logger.error(f'Emergency stop: {label} failed: {e}')
            return False

    def _dispatch_command(self, command):
        if self.simulation_mode:
            get_engine().drive(command)
        if self.mega:
            return self.mega.send_command_to_mega(command)
        return self.simulation_mode

    def _stop_manual_motion(self):
        with self._continuous_cond:
            active = self._motion_cmd is not None
            self._clear_continuous()
            if active:
                self._dispatch_command('s')

    def _clear_continuous(self):
        with self._continuous_cond:
            self._continuous_cmd = None
            self._motion_cmd = None
            self._motion_deadline = 0.0
            self._motion_generation += 1
            self._continuous_cond.notify_all()

    def _arm_motion(self, cmd, lease_ms, continuous=False):
        # Caller holds the condition across dispatch and lease changes.
        self._motion_generation += 1
        self._motion_cmd = cmd
        self._motion_deadline = time.monotonic() + lease_ms / 1000
        self._continuous_cmd = cmd if continuous else None
        self._continuous_cond.notify_all()

    def _expire_motion(self, now):
        if self._motion_cmd is None or now < self._motion_deadline:
            return
        cmd = self._motion_cmd
        self._clear_continuous()
        self._deadman_stops += 1
        self._last_deadman_stop = now
        logger.warning('Motion lease expired for %s, stopping', cmd)
        try:
            if self._dispatch_command('s') is False:
                logger.error('Deadman stop dispatch failed')
        except Exception:
            logger.exception('Deadman stop dispatch failed')

    def _run_motion_watchdog(self):
        with self._continuous_cond:
            while True:
                self._continuous_cond.wait_for(lambda: self._motion_cmd is not None)
                remaining = self._motion_deadline - time.monotonic()
                if remaining > 0:
                    self._continuous_cond.wait(min(remaining, 0.02))
                self._expire_motion(time.monotonic())

    def _send_motion(self, command, generation):
        """Send a navigation command unless an emergency stop happened since it started."""
        with self._continuous_cond:
            if generation != self._estop_generation:
                return False
            return self._dispatch_command(command)

    def _check_movement_safety(self, direction):
        """Check if movement in given direction is safe using sensor data"""
        try:
            # Safety bypass for testing/debugging
            if self.safety_bypass:
                logger.info(f"Safety bypass enabled - allowing {direction} movement")
                return True

            if not self.sensors:
                logger.warning("No sensor manager available for safety checks")
                return True  # Allow movement if no sensors available

            sensor_data = self.sensors.read_all_sensors()
            laser_sensors = sensor_data.get('laser_sensors', {})
            ultrasonic_sensors = sensor_data.get('ultrasonic_sensors', {})

            # Safety thresholds (mm)
            OBSTACLE_THRESHOLD = 300  # 30cm safety distance

            # Check sensors based on movement direction
            if direction == 'forward':
                # Check front sensors
                front_left_ir = laser_sensors.get('left_front', float('inf'))
                front_right_ir = laser_sensors.get('right_front', float('inf'))
                front_left_us = ultrasonic_sensors.get('front_left', float('inf'))
                front_right_us = ultrasonic_sensors.get('front_right', float('inf'))

                obstacles = []
                if front_left_ir and front_left_ir < OBSTACLE_THRESHOLD:
                    obstacles.append(f"Left IR: {front_left_ir}mm")
                if front_right_ir and front_right_ir < OBSTACLE_THRESHOLD:
                    obstacles.append(f"Right IR: {front_right_ir}mm")
                if front_left_us and front_left_us < OBSTACLE_THRESHOLD:
                    obstacles.append(f"Left Ultrasonic: {front_left_us}mm")
                if front_right_us and front_right_us < OBSTACLE_THRESHOLD:
                    obstacles.append(f"Right Ultrasonic: {front_right_us}mm")

            elif direction == 'backward':
                # Check back sensors
                back_left = laser_sensors.get('back_left', float('inf'))
                back_right = laser_sensors.get('back_right', float('inf'))

                obstacles = []
                if back_left and back_left < OBSTACLE_THRESHOLD:
                    obstacles.append(f"Back Left IR: {back_left}mm")
                if back_right and back_right < OBSTACLE_THRESHOLD:
                    obstacles.append(f"Back Right IR: {back_right}mm")

            elif direction in ['left', 'right']:
                # Check side sensors for lateral movement
                left_sensors = [laser_sensors.get('left_front', float('inf')),
                               laser_sensors.get('left_back', float('inf'))]
                right_sensors = [laser_sensors.get('right_front', float('inf')),
                                laser_sensors.get('right_back', float('inf'))]

                obstacles = []
                if direction == 'left':
                    for i, sensor_val in enumerate(left_sensors):
                        if sensor_val and sensor_val < OBSTACLE_THRESHOLD:
                            obstacles.append(f"Left sensor {i+1}: {sensor_val}mm")
                else:  # right
                    for i, sensor_val in enumerate(right_sensors):
                        if sensor_val and sensor_val < OBSTACLE_THRESHOLD:
                            obstacles.append(f"Right sensor {i+1}: {sensor_val}mm")

            if obstacles:
                logger.warning(f"Safety check failed for {direction} movement. Obstacles detected: {', '.join(obstacles)}")
                return False

            return True

        except Exception as e:
            logger.error(f"Error in movement safety check: {str(e)}")
            return True  # Allow movement if safety check fails

    def _execute_sequence(self):
        """Execute a movement sequence"""
        try:
            data = request.get_json()
            if not data:
                return jsonify({'success': False, 'error': 'Request body required', 'timestamp': time.time()}), 400

            # Accept both 'sequence' (array) and 'name' (load then execute)
            sequence = data.get('sequence')
            name = data.get('name')

            if name and not sequence:
                # Load sequence by name, then execute
                loaded = self._load_sequence_data(name)
                if loaded:
                    sequence = loaded
                else:
                    return jsonify({'success': False, 'error': f'Sequence "{name}" not found', 'timestamp': time.time()}), 404

            if not isinstance(sequence, list) or len(sequence) == 0:
                return jsonify({'success': False, 'error': 'Valid sequence list or name required', 'timestamp': time.time()}), 400
            normalized = []
            for item in sequence:
                if isinstance(item, dict):
                    cmd = item.get('command') or item.get('direction')
                else:
                    cmd = item
                if not isinstance(cmd, str) or not is_valid_command(cmd):
                    return jsonify({'success': False, 'error': f'Invalid sequence command: {cmd!r}', 'timestamp': time.time()}), 400
                normalized.append(cmd)

            # Execute sequence in background
            threading.Thread(target=self._execute_sequence_async, args=(normalized,), daemon=True).start()

            return jsonify({
                'success': True,
                'message': f'Sequence execution started ({len(sequence)} commands)',
                'timestamp': time.time()
            })

        except Exception as e:
            logger.error(f'Sequence execution error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _execute_sequence_async(self, sequence):
        """Execute sequence asynchronously"""
        try:
            generation = self._estop_generation
            for command in sequence:
                if generation != self._estop_generation:
                    logger.warning('Sequence aborted by emergency stop')
                    return
                if self.mega:
                    self._send_motion(command, generation)
                # Add delay between commands
                time.sleep(0.5)

            logger.info(f'Sequence execution completed: {len(sequence)} commands')

        except Exception as e:
            logger.error(f'Async sequence execution error: {str(e)}')

    def _save_sequence(self):
        """Save a movement sequence"""
        try:
            data = request.get_json()
            if not data or 'name' not in data:
                return jsonify({'success': False, 'error': 'Name required', 'timestamp': time.time()}), 400

            name = data['name']
            # Accept both 'sequence' and 'steps' from frontend
            sequence = data.get('sequence') or data.get('steps', [])

            if not isinstance(sequence, list):
                return jsonify({'success': False, 'error': 'Sequence must be a list', 'timestamp': time.time()}), 400
            normalized = []
            for item in sequence:
                cmd = (item.get('command') or item.get('direction')) if isinstance(item, dict) else item
                if not isinstance(cmd, str) or not is_valid_command(cmd):
                    return jsonify({'success': False, 'error': f'Invalid sequence command: {cmd!r}', 'timestamp': time.time()}), 400
                normalized.append(cmd)
            name = str(name).strip()
            if not name:
                return jsonify({'success': False, 'error': 'Name required', 'timestamp': time.time()}), 400
            self._sequences[name] = normalized
            logger.info(f"Sequence saved: {name} ({len(normalized)} commands)")

            return jsonify({
                'success': True,
                'name': name,
                'sequence': normalized,
                'message': f"Sequence \"{name}\" saved ({len(normalized)} commands)",
                'timestamp': time.time()
            })

        except Exception as e:
            logger.error(f'Save sequence error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _load_sequence(self, name):
        """Load a movement sequence"""
        try:
            sequence = self._load_sequence_data(name)
            if sequence:
                return jsonify({
                    'success': True,
                    'sequence': sequence,
                    'name': name,
                    'timestamp': time.time()
                })
            return jsonify({
                'success': False,
                'error': f'Sequence "{name}" not found',
                'timestamp': time.time()
            }), 404

        except Exception as e:
            logger.error(f'Load sequence error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _load_sequence_data(self, name):
        """Load sequence data by name from in-memory store."""
        seq = self._sequences.get(name)
        return list(seq) if seq is not None else None

    def _list_sequences(self):
        """List saved sequences"""
        try:
            return jsonify({
                'success': True,
                'sequences': sorted(self._sequences.keys()),
                'details': {name: {'commands': len(cmds)} for name, cmds in self._sequences.items()},
                'timestamp': time.time()
            })

        except Exception as e:
            logger.error(f'List sequences error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _navigate_waypoints(self):
        """Navigate through waypoints"""
        try:
            data = request.get_json()
            if not data or 'waypoints' not in data:
                return jsonify({'success': False, 'error': 'Waypoints required', 'timestamp': time.time()}), 400

            waypoints = data['waypoints']
            if not isinstance(waypoints, list) or len(waypoints) < 2:
                return jsonify({'success': False, 'error': 'At least 2 waypoints required', 'timestamp': time.time()}), 400

            # Execute waypoint navigation in background
            threading.Thread(target=self._navigate_waypoints_async, args=(waypoints,), daemon=True).start()

            return jsonify({
                'success': True,
                'message': f'Waypoint navigation started ({len(waypoints)} waypoints)',
                'timestamp': time.time()
            })

        except Exception as e:
            logger.error(f'Waypoint navigation error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _navigate_waypoints_async(self, waypoints):
        """Navigate waypoints asynchronously using IMU-based dead reckoning with sensor obstacle avoidance"""
        try:
            logger.info(f'Starting sensor-aware IMU-based waypoint navigation with {len(waypoints)} waypoints')

            # Access the main app's IMU position tracking
            main_app = None
            if hasattr(self, 'main_app'):
                main_app = self.main_app

            # Reset position to origin for waypoint navigation
            if main_app:
                main_app.reset_position()
                logger.info("Position reset to origin (0,0,0) for waypoint navigation")
            else:
                logger.warning("No main app reference - position tracking may not work correctly")

            generation = self._estop_generation
            for i, waypoint in enumerate(waypoints):
                if generation != self._estop_generation:
                    logger.warning('Waypoint navigation aborted by emergency stop')
                    return
                # Handle waypoint data structure (could be dict with action or tuple)
                if isinstance(waypoint, dict):
                    target_x, target_y, target_z = waypoint['x'], waypoint['y'], waypoint.get('z', 0)
                    action = waypoint.get('action')
                else:
                    target_x, target_y, target_z = waypoint[:3]
                    action = None

                if i == 0:
                    logger.info('Starting from first waypoint (origin)')
                    # Execute action at starting waypoint if specified
                    if action:
                        self._execute_waypoint_action(action)
                    continue  # Skip navigation for first waypoint

                logger.info(f'Navigating to waypoint {i + 1}: ({target_x:.1f}, {target_y:.1f}, {target_z:.1f})')

                # Navigate to waypoint using IMU-based position tracking with sensor safety
                success = self._navigate_to_coordinate_imu_sensor_safe(target_x, target_y, main_app, generation)

                if success:
                    logger.info(f'Successfully reached waypoint {i + 1}')
                    # Execute action at waypoint if specified
                    if action:
                        self._execute_waypoint_action(action)
                else:
                    logger.warning(f'Failed to reach waypoint {i + 1} within timeout or due to obstacles, continuing to next waypoint')

                # Brief pause at waypoint
                time.sleep(2)

            logger.info(f'IMU-based waypoint navigation completed: {len(waypoints)} waypoints')

        except Exception as e:
            logger.error(f'IMU waypoint navigation error: {str(e)}')

    def _navigate_to_coordinate_imu_sensor_safe(self, target_x, target_y, main_app=None, generation=None):
        """Navigate to specific coordinate using IMU dead reckoning with sensor-based obstacle avoidance"""
        try:
            timeout = 30.0  # 30 second timeout per waypoint
            start_time = time.time()
            tolerance = 0.2  # 20cm tolerance
            _replan_rate_limit = 0.0  # last replan timestamp

            if generation is None:
                generation = self._estop_generation
            while time.time() - start_time < timeout and generation == self._estop_generation:
                # Get current position from IMU tracking
                if main_app and hasattr(main_app, 'get_current_position'):
                    current_state = main_app.get_current_position()
                    if not current_state['initialized']:
                        logger.warning("IMU position not initialized, waiting...")
                        time.sleep(1)
                        continue

                    current_pos = current_state['position']
                    current_heading = current_state['orientation'][2]  # yaw
                else:
                    # Fallback to simple position tracking
                    current_pos = [0.0, 0.0, 0.0]
                    current_heading = 0.0

                # Calculate distance and bearing to target
                dx = target_x - current_pos[0]
                dy = target_y - current_pos[1]
                distance = math.sqrt(dx*dx + dy*dy)

                logger.debug(f'Current: ({current_pos[0]:.2f}, {current_pos[1]:.2f}) '
                           f'Heading: {current_heading:.1f}°, '
                           f'Target: ({target_x:.1f}, {target_y:.1f}), '
                           f'Distance: {distance:.2f}m')

                # Check if we've reached the waypoint
                if distance <= tolerance:
                    logger.info(f'Waypoint reached! Distance: {distance:.2f}m')
                    if self.mega:
                        self.mega.send_command_to_mega('s')  # Stop
                    return True

                # Sensor safety check → replan instead of abort
                if not self._check_movement_safety('forward'):
                    now = time.time()
                    if now - _replan_rate_limit < 1.0:
                        time.sleep(0.3)
                        continue
                    _replan_rate_limit = now
                    logger.warning("Obstacle detected — replanning path")
                    if self.mega:
                        self.mega.send_command_to_mega('s')
                    time.sleep(0.3)
                    path = self._replan_path(current_pos, target_x, target_y)
                    if path:
                        self._execute_path(path, main_app, generation)
                        continue
                    logger.warning("No viable path — aborting navigation")
                    return False

                # Calculate required bearing to target
                target_bearing = math.degrees(math.atan2(dy, dx))

                # Calculate turn angle
                turn_angle = target_bearing - current_heading

                # Normalize turn angle to -180 to 180 degrees
                while turn_angle > 180:
                    turn_angle -= 360
                while turn_angle < -180:
                    turn_angle += 360

                # Execute turn if needed (5 degree tolerance)
                if abs(turn_angle) > 5:
                    # Check if turn direction is safe
                    turn_direction = 'right' if turn_angle > 0 else 'left'
                    if not self._check_movement_safety(turn_direction):
                        now = time.time()
                        if now - _replan_rate_limit < 1.0:
                            time.sleep(0.3)
                            continue
                        _replan_rate_limit = now
                        logger.warning("Obstacle in %s during turn — replanning", turn_direction)
                        if self.mega:
                            self.mega.send_command_to_mega('s')
                        time.sleep(0.3)
                        path = self._replan_path(current_pos, target_x, target_y)
                        if path:
                            self._execute_path(path, main_app, generation)
                            continue
                        logger.warning("No viable path — aborting navigation")
                        return False

                    turn_command = 'y' if turn_angle > 0 else 't'  # y=turn right CW, t=turn left CCW
                    turn_time = min(abs(turn_angle) / 45.0, 2.0)  # Max 2 seconds turn

                    if self.mega:
                        logger.debug(f'Turning {turn_angle:.1f}° for {turn_time:.1f}s')
                        self._send_motion(turn_command, generation)
                        time.sleep(turn_time)
                        self.mega.send_command_to_mega('s')
                        time.sleep(0.5)  # Brief pause

                        # Update heading based on turn
                        if main_app:
                            actual_turn = turn_angle * (turn_time / (abs(turn_angle) / 45.0))  # Estimate actual turn
                            main_app.current_orientation[2] += actual_turn
                            # Keep heading in -180 to 180 range
                            while main_app.current_orientation[2] > 180:
                                main_app.current_orientation[2] -= 360
                            while main_app.current_orientation[2] < -180:
                                main_app.current_orientation[2] += 360
                            logger.debug(f'Updated heading: {main_app.current_orientation[2]:.1f}°')

                # Move forward (proportional to remaining distance)
                if distance > tolerance:
                    # Speed based on distance (slower when close)
                    speed_factor = min(distance / 2.0, 1.0)  # Max speed at 2m distance
                    move_time = min(distance / 0.3 * speed_factor, 5.0)  # Max 5 seconds

                    # Final safety check → replan instead of abort
                    if not self._check_movement_safety('forward'):
                        now = time.time()
                        if now - _replan_rate_limit < 1.0:
                            time.sleep(0.3)
                            continue
                        _replan_rate_limit = now
                        logger.warning("Obstacle right before movement — replanning")
                        if self.mega:
                            self.mega.send_command_to_mega('s')
                        time.sleep(0.3)
                        path = self._replan_path(current_pos, target_x, target_y)
                        if path:
                            self._execute_path(path, main_app, generation)
                            continue
                        logger.warning("No viable path — aborting navigation")
                        return False

                    if self.mega:
                        logger.debug(f'Moving forward for {move_time:.1f}s (distance: {distance:.2f}m)')
                        self._send_motion('f', generation)
                        time.sleep(move_time)
                        self.mega.send_command_to_mega('s')
                        time.sleep(0.5)  # Brief pause

                        # Update position estimate based on movement
                        if main_app:
                            heading_rad = main_app.current_orientation[2] * 3.14159 / 180.0
                            move_distance = min(distance, 0.3 * move_time * speed_factor)  # Estimate actual movement
                            main_app.current_position[0] += move_distance * math.cos(heading_rad)
                            main_app.current_position[1] += move_distance * math.sin(heading_rad)
                            logger.debug(f'Updated position: ({main_app.current_position[0]:.2f}, {main_app.current_position[1]:.2f})')

                time.sleep(0.2)  # Small delay between navigation iterations

            logger.warning(f'Waypoint navigation timeout after {timeout}s')
            return False

        except Exception as e:
            logger.error(f'Sensor-safe IMU waypoint navigation error: {str(e)}')
            # Emergency stop on error
            if self.mega:
                self.mega.send_command_to_mega('s')
            return False

    def _execute_waypoint_action(self, action):
        """Execute action at waypoint (speed, gripper, lifter, tilt)"""
        try:
            logger.info(f'Executing waypoint action: {action}')

            if not self.mega:
                logger.warning(f'No Mega interface available, skipping action: {action}')
                return

            if action.startswith('speed_'):
                # Set motor speed (e.g., speed_80 for 80%)
                try:
                    speed = int(action.split('_')[1])
                    if 50 <= speed <= 100:
                        # Map speed percentage to Mega command (5=50%, 6=60%, 7=70%, 8=80%, 9=90%, 0=100%)
                        if speed == 100:
                            speed_command = '0'
                        else:
                            speed_command = str(speed // 10)

                        self.mega.send_command_to_mega(speed_command)
                        logger.info(f'Motor speed set to {speed}%')
                        time.sleep(0.5)  # Allow speed change to take effect
                    else:
                        logger.warning(f'Invalid speed value: {speed}, must be 50-100')
                except (ValueError, IndexError):
                    logger.error(f'Invalid speed action format: {action}')

            elif action == 'gripper_open':
                self.mega.send_command_to_mega('no')  # Gripper open
                logger.info('Gripper opened')
                time.sleep(1.5)  # Allow time for servo movement

            elif action == 'gripper_close':
                self.mega.send_command_to_mega('nc')  # Gripper close
                logger.info('Gripper closed')
                time.sleep(1.5)  # Allow time for servo movement

            elif action == 'gripper_half':
                self.mega.send_command_to_mega('nh')  # Gripper half-open
                logger.info('Gripper half-opened')
                time.sleep(1.5)  # Allow time for servo movement

            elif action == 'lifter_up':
                self.mega.send_command_to_mega('u')  # Lifter up
                logger.info('Lifter moving up')
                time.sleep(4.0)  # Allow time for lifter movement (increased for safety)

            elif action == 'lifter_down':
                self.mega.send_command_to_mega('d')  # Lifter down
                logger.info('Lifter moving down')
                time.sleep(4.0)  # Allow time for lifter movement (increased for safety)

            elif action == 'tilt_up':
                self.mega.send_command_to_mega('mu')  # Tilt up
                logger.info('Camera tilted up')
                time.sleep(1.0)  # Allow time for servo movement

            elif action == 'tilt_down':
                self.mega.send_command_to_mega('md')  # Tilt down
                logger.info('Camera tilted down')
                time.sleep(1.0)  # Allow time for servo movement

            elif action == 'tilt_center':
                self.mega.send_command_to_mega('mc')  # Tilt center
                logger.info('Camera centered')
                time.sleep(1.0)  # Allow time for servo movement

            elif action.startswith('wait_'):
                # Wait for specified seconds (e.g., wait_2.5 for 2.5 seconds)
                try:
                    wait_time = float(action.split('_')[1])
                    if 0 < wait_time <= 10:  # Max 10 seconds
                        logger.info(f'Waiting {wait_time}s at waypoint')
                        time.sleep(wait_time)
                    else:
                        logger.warning(f'Invalid wait time: {wait_time}, must be 0-10 seconds')
                except (ValueError, IndexError):
                    logger.error(f'Invalid wait action format: {action}')

            elif action.startswith('tilt_angle_'):
                # Set tilt to specific angle (e.g., tilt_angle_45)
                try:
                    angle = int(action.split('_')[2])
                    if 0 <= angle <= 180:
                        self.mega.send_command_to_mega(f'ta{angle}')
                        logger.info(f'Camera tilted to {angle}°')
                        time.sleep(1.0)
                    else:
                        logger.warning(f'Invalid tilt angle: {angle}, must be 0-180')
                except (ValueError, IndexError):
                    logger.error(f'Invalid tilt angle action format: {action}')

            elif action.startswith('gripper_angle_'):
                # Set gripper to specific angle (e.g., gripper_angle_90)
                try:
                    angle = int(action.split('_')[2])
                    if 0 <= angle <= 180:
                        self.mega.send_command_to_mega(f'ga{angle}')
                        logger.info(f'Gripper set to {angle}°')
                        time.sleep(1.0)
                    else:
                        logger.warning(f'Invalid gripper angle: {angle}, must be 0-180')
                except (ValueError, IndexError):
                    logger.error(f'Invalid gripper angle action format: {action}')

            else:
                logger.warning(f'Unknown waypoint action: {action}')

        except Exception as e:
            logger.error(f'Error executing waypoint action {action}: {str(e)}')
            # Emergency stop on action error
            if self.mega:
                try:
                    self.mega.send_command_to_mega('s')
                    logger.info('Emergency stop sent due to action error')
                except:
                    pass

    def _toggle_safety_bypass(self):
        """Toggle safety bypass for testing"""
        try:
            data = request.get_json()
            if data and 'enabled' in data:
                self.safety_bypass = bool(data['enabled'])
            else:
                self.safety_bypass = not self.safety_bypass

            status = "ENABLED" if self.safety_bypass else "DISABLED"
            logger.warning(f"Safety bypass {status} - USE WITH CAUTION!")

            return jsonify({
                'success': True,
                'safety_bypass': self.safety_bypass,
                'message': f'Safety bypass {status}',
                'warning': 'Safety systems are disabled - robot may collide!',
                'timestamp': time.time()
            })

        except Exception as e:
            logger.error(f'Safety bypass toggle error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _get_current_position(self):
        """Get current robot position — SimulationEngine in sim mode, IMU in real."""
        if self.simulation_mode:
            try:
                from simulation_engine import get_engine
                sim = get_engine()
                state = sim.get_state()
                sensors = sim.get_sensors()
                return jsonify({
                    'success': True,
                    'position': {'x': state['x'], 'y': state['y'], 'z': 0.0},
                    'orientation': {
                        'roll': sensors.get('imu_roll', 0),
                        'pitch': sensors.get('imu_pitch', 0),
                        'yaw': state['heading'],
                    },
                    'initialized': True,
                    'simulation': True,
                    'total_distance': state['total_distance'],
                    'collisions': state['collisions'],
                    'steps': state['steps'],
                    'heading': state['heading'],
                    'timestamp': time.time(),
                })
            except ImportError:
                pass

        try:
            if self.main_app and hasattr(self.main_app, 'get_current_position'):
                position_data = self.main_app.get_current_position()
                return jsonify({
                    'success': True,
                    'position': {
                        'x': position_data['position'][0],
                        'y': position_data['position'][1],
                        'z': position_data['position'][2]
                    },
                    'orientation': {
                        'roll': position_data['orientation'][0],
                        'pitch': position_data['orientation'][1],
                        'yaw': position_data['orientation'][2]
                    },
                    'initialized': position_data['initialized'],
                    'timestamp': time.time()
                })
            else:
                return jsonify({
                    'success': False,
                    'error': 'IMU position tracking not available',
                    'timestamp': time.time()
                }), 503

        except Exception as e:
            logger.error(f'Get current position error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _get_map_canvas(self):
        """Return the map canvas HTML separately to avoid template truncation"""
        map_html = '''<canvas id="waypoint-canvas" width="600" height="400" style="border: 2px solid #374151; border-radius: 8px; background: #1f2937; width: 100%; max-width: 600px;"></canvas>'''
        return map_html

    def _get_serial_monitor_data(self):
        """Get raw serial data from Mega for monitoring with enhanced status"""
        try:
            data_lines = []

            if self.mega:
                # Use the enhanced read method
                data_lines = self.mega.read_available_data(max_lines=50)

                # Add connection status messages
                if not self.mega.mega_connected:
                    if len(data_lines) == 0:  # Only add if no data
                        data_lines.append('[WARNING] Arduino Mega not connected')
                        if self.mega.auto_reconnect:
                            reconnect_info = self.mega.get_connection_status()
                            attempts = reconnect_info.get('reconnect_attempts', 0)
                            max_attempts = getattr(self.mega, 'max_reconnect_attempts', 5)
                            data_lines.append(f'[INFO] Auto-reconnecting... ({attempts}/{max_attempts})')
            else:
                data_lines.append('[ERROR] Mega interface not initialized')

            # Get connection status
            connection_status = self.mega.get_connection_status() if self.mega else {}

            return jsonify({
                'success': True,
                'data': data_lines,
                'timestamp': time.time(),
                'connection': {
                    'connected': connection_status.get('connected', False),
                    'port': connection_status.get('port'),
                    'auto_reconnect': connection_status.get('auto_reconnect', False),
                    'reconnect_attempts': connection_status.get('reconnect_attempts', 0),
                    'last_activity': connection_status.get('last_activity', 0),
                    'healthy': self.mega.is_healthy() if self.mega else False
                },
                'stats': connection_status.get('stats', {})
            })

        except Exception as e:
            logger.error(f'Serial monitor data error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'data': [],
                'timestamp': time.time(),
                'connection': {
                    'connected': False,
                    'healthy': False
                },
                'stats': {}
            }), 500

    def _get_mega_status(self):
        """Get detailed Mega connection status"""
        try:
            if not self.mega:
                return jsonify({
                    'success': False,
                    'error': 'Mega interface not initialized',
                    'status': {}
                }), 503

            status = self.mega.get_connection_status()
            return jsonify({
                'success': True,
                'status': status,
                'timestamp': time.time()
            })

        except Exception as e:
            logger.error(f'Mega status error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'status': {},
                'timestamp': time.time()
            }), 500

    def _reconnect_mega(self):
        """Force Mega reconnection"""
        try:
            if not self.mega:
                return jsonify({
                    'success': False,
                    'error': 'Mega interface not initialized'
                }), 503

            logger.info('Forcing Mega reconnection via API')
            success = self.mega.force_reconnect()

            return jsonify({
                'success': success,
                'message': 'Reconnection ' + ('successful' if success else 'failed'),
                'timestamp': time.time()
            })

        except Exception as e:
            logger.error(f'Mega reconnection error: {str(e)}')
            return jsonify({
                'success': False,
                'error': str(e),
                'timestamp': time.time()
            }), 500

    def _replan_path(self, current_pos, target_x, target_y):
        """Replan from *current_pos* to (target_x, target_y) via RRT*.

        Returns list of (x, y) waypoints, or *None* if no path exists.
        """
        try:
            if not self.main_app:
                return None
            planner = getattr(self.main_app, 'path_planner', None)
            if not planner:
                return None
            start = (current_pos[0], current_pos[1])
            goal = (target_x, target_y)
            path = planner.find_path(start, goal)
            if path and len(path) >= 2:
                logger.info("RRT* replan: %d waypoints", len(path))
                return path
            logger.warning("RRT* replan: no viable path found")
            return None
        except Exception as exc:
            logger.error("Replan error: %s", exc)
            return None

    def _execute_path(self, path, main_app, generation):
        """Walk through *path* waypoints — turn → move for each segment.

        Returns *True* if all segments completed, *False* if blocked.
        """
        if not path or len(path) < 2:
            return False

        for i in range(1, len(path)):
            if generation != self._estop_generation:
                return False
            dx = path[i][0] - path[i - 1][0]
            dy = path[i][1] - path[i - 1][1]
            dist = math.sqrt(dx * dx + dy * dy)
            bearing = math.degrees(math.atan2(dy, dx))

            heading = main_app.current_orientation[2] if main_app else 0.0
            turn_angle = bearing - heading
            while turn_angle > 180:
                turn_angle -= 360
            while turn_angle < -180:
                turn_angle += 360

            if abs(turn_angle) > 5 and self.mega:
                turn_cmd = 'y' if turn_angle > 0 else 't'
                turn_time = min(abs(turn_angle) / 45.0, 2.0)
                self._send_motion(turn_cmd, generation)
                time.sleep(turn_time)
                self.mega.send_command_to_mega('s')
                time.sleep(0.3)
                if main_app:
                    main_app.current_orientation[2] += turn_angle
                    while main_app.current_orientation[2] > 180:
                        main_app.current_orientation[2] -= 360
                    while main_app.current_orientation[2] < -180:
                        main_app.current_orientation[2] += 360

            if dist > 0.2 and self.mega:
                move_time = min(dist / 0.3, 3.0)
                self._send_motion('f', generation)
                time.sleep(move_time)
                self.mega.send_command_to_mega('s')
                time.sleep(0.3)
                if main_app:
                    heading_rad = math.radians(main_app.current_orientation[2])
                    actual_dist = min(dist, 0.3 * move_time)
                    main_app.current_position[0] += actual_dist * math.cos(heading_rad)
                    main_app.current_position[1] += actual_dist * math.sin(heading_rad)

        return True

    def _run_continuous_command(self):
        """Repeat the active continuous command; sleeps on the condition when idle."""
        with self._continuous_cond:
            while True:
                if (self._continuous_cmd is None or self._continuous_cmd != self._motion_cmd
                        or time.monotonic() >= self._motion_deadline):
                    self._continuous_cond.wait()
                    continue
                try:
                    self._dispatch_command(self._continuous_cmd)
                except Exception as e:
                    logger.error(f'Continuous command failed: {e}')
                    self._clear_continuous()
                    self._try_estop_step('stop', lambda: self._dispatch_command('s'))
                    continue
                self._continuous_cond.wait(CONTINUOUS_PERIOD_S)

    def run(self, host=FLASK_HOST, port=FLASK_PORT, debug=FLASK_DEBUG):
        """Run the Flask application"""
        logger.info(f"Starting Flask web server on http://{host}:{port}")
        self.app.run(host=host, port=port, debug=debug)
