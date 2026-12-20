"""
Automation API
Flask blueprint for IFTTT automation engine REST API.
"""

from flask import Blueprint, request, jsonify

import logging
import math
import time
import json
from automation_engine import _run_async
from simulation_engine import MAX_STEP_DT, is_valid_command, validate_obstacles

try:
    import sys, os
    _scripts_dir = os.path.join(os.path.dirname(__file__))
    if _scripts_dir not in sys.path:
        sys.path.insert(0, _scripts_dir)
    from ml.pattern_extractor import PatternExtractor, AutomationDraft
    from ml.rule_generator import RuleGenerator
    ML_AVAILABLE = True
except ImportError:
    PatternExtractor = None
    AutomationDraft = None
    RuleGenerator = None
    ML_AVAILABLE = False

logger = logging.getLogger(__name__)

automation_bp = Blueprint('automation', __name__, url_prefix='/api')

# Global reference to automation engine (set during initialization)
_automation_engine = None


def init_automation_api(engine):
    """Initialize the automation API with the engine instance."""
    global _automation_engine
    _automation_engine = engine


def _get_engine():
    """Get the automation engine instance."""
    if _automation_engine is None:
        return None
    return _automation_engine


def _parse_number(value):
    try:
        num = float(value)
        return num if math.isfinite(num) else value
    except (TypeError, ValueError):
        return value


def _normalize_condition(cond, index=0):
    if not isinstance(cond, dict):
        raise ValueError('condition must be an object')
    feed = cond.get('feedKey')
    operator = cond.get('operator')
    value = cond.get('value', cond.get('threshold'))
    if not feed or not operator or value is None or value == '':
        raise ValueError('condition requires feedKey, operator and value/threshold')
    if operator not in ('>', '<', '==', '!=', '>=', '<='):
        raise ValueError(f'unsupported operator: {operator}')
    return {
        'feedKey': str(feed),
        'operator': operator,
        'value': str(value),
        'isElse': bool(cond.get('isElse', False)),
        'conditionOrder': int(cond.get('conditionOrder', index) or index),
        'logicGate': str(cond.get('logicGate', 'AND')).upper(),
    }


def _normalize_action(act, index=0):
    if not isinstance(act, dict):
        raise ValueError('action must be an object')
    action_type = act.get('actionType')
    if not action_type or not isinstance(action_type, str):
        raise ValueError('action requires actionType')
    action_value = act.get('actionValue')
    params = act.get('parameters')
    if action_value is None and params is not None:
        if isinstance(params, dict):
            for key in ('command', 'direction', 'action', 'value', 'angle', 'speed', 'url', 'triggerId', 'seconds', 'delayMs'):
                if key in params and params[key] not in (None, ''):
                    action_value = str(params[key])
                    break
            else:
                action_value = json.dumps(params)
        else:
            action_value = str(params)
    if action_value is None:
        action_value = ''
    if isinstance(action_value, (dict, list)):
        action_value = json.dumps(action_value)
    try:
        delay = int(act.get('delayMs', 0) or 0)
    except (TypeError, ValueError):
        raise ValueError('delayMs must be an integer')
    if delay < 0:
        raise ValueError('delayMs must be >= 0')
    return {
        'actionType': action_type,
        'actionValue': str(action_value),
        'delayMs': delay,
        'webhookUrl': act.get('webhookUrl'),
        'triggerId': act.get('triggerId'),
        'actionOrder': int(act.get('actionOrder', index) or index),
        'isElse': bool(act.get('isElse', False)),
    }


def _condition_dto(c, index):
    return {
        'id': c.id,
        'automationId': c.automationId,
        'feedKey': c.feedKey,
        'operator': c.operator,
        'value': c.value,
        'threshold': _parse_number(c.value),
        'logicGate': 'AND',
        'conditionOrder': index,
        'isElse': c.isElse,
    }


def _action_dto(a, index):
    params = {}
    if a.actionValue:
        try:
            parsed = json.loads(a.actionValue) if a.actionValue.strip().startswith('{') else None
            params = parsed if isinstance(parsed, dict) else {'value': a.actionValue}
        except Exception:
            params = {'value': a.actionValue}
    return {
        'id': a.id,
        'automationId': a.automationId,
        'actionType': a.actionType,
        'actionValue': a.actionValue,
        'parameters': params,
        'delayMs': a.delayMs,
        'webhookUrl': a.webhookUrl,
        'triggerId': a.triggerId,
        'actionOrder': getattr(a, 'actionOrder', index),
        'isElse': a.isElse,
    }


def _automation_dto(a, conditions, actions):
    conds = [_condition_dto(c, i) for i, c in enumerate(conditions)]
    acts = [_action_dto(act, i) for i, act in enumerate(actions)]
    return {
        'id': a.id,
        'name': a.name,
        'description': '',
        'enabled': bool(a.isActive),
        'isActive': bool(a.isActive),
        'triggerType': a.triggerType,
        'conditionMatch': a.conditionMatch,
        'elseConditionMatch': a.elseConditionMatch,
        'scheduleCron': a.scheduleCron,
        'createdAt': a.createdAt.isoformat() if a.createdAt else None,
        'updatedAt': a.updatedAt.isoformat() if a.updatedAt else None,
        'conditions': conds,
        'actions': acts,
    }


@automation_bp.route('/automations', methods=['GET'])
def list_automations():
    """List all automations."""
    engine = _get_engine()
    if not engine or not engine.db:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        automations = _run_async(engine.db.automation.find_many(order={'createdAt': 'desc'}))
        result = []
        for a in automations:
            conditions = _run_async(engine.db.automationcondition.find_many(
                where={'automationId': a.id}
            ))
            actions = _run_async(engine.db.automationaction.find_many(
                where={'automationId': a.id},
                order={'actionOrder': 'asc'}
            ))
            result.append(_automation_dto(a, conditions, actions))
        return jsonify({'automations': result})
    except Exception as e:
        logger.error(f"Error listing automations: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automations', methods=['POST'])
def create_automation():
    """Create a new automation."""
    engine = _get_engine()
    if not engine or not engine.db:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        data = request.get_json()
        if not data:
            return jsonify({'error': 'No data provided'}), 400

        name = str(data.get('name', '')).strip()
        if not name:
            return jsonify({'error': 'Name is required'}), 400
        raw_conditions = data.get('conditions', [])
        raw_actions = data.get('actions', [])
        if not isinstance(raw_conditions, list) or not isinstance(raw_actions, list):
            return jsonify({'error': 'conditions and actions must be lists'}), 400
        try:
            conditions = [_normalize_condition(c, i) for i, c in enumerate(raw_conditions)]
            actions = [_normalize_action(a, i) for i, a in enumerate(raw_actions)]
        except ValueError as exc:
            return jsonify({'error': str(exc)}), 400
        enabled = data.get('enabled', data.get('isActive', True))
        if not isinstance(enabled, bool):
            return jsonify({'error': 'enabled must be boolean'}), 400
        automation = _run_async(engine.db.automation.create(
            data={
                'name': name,
                'isActive': enabled,
                'triggerType': data.get('triggerType', 'sensor'),
                'conditionMatch': str(data.get('conditionMatch', 'ALL')).upper(),
                'elseConditionMatch': str(data.get('elseConditionMatch', 'ALL')).upper(),
                'scheduleCron': data.get('scheduleCron')
            }
        ))
        for cond in conditions:
            _run_async(engine.db.automationcondition.create(data={
                'automationId': automation.id,
                'feedKey': cond['feedKey'],
                'operator': cond['operator'],
                'value': cond['value'],
                'isElse': cond['isElse']
            }))
        for act in actions:
            _run_async(engine.db.automationaction.create(data={
                'automationId': automation.id,
                'actionType': act['actionType'],
                'actionValue': act['actionValue'],
                'delayMs': act['delayMs'],
                'webhookUrl': act['webhookUrl'],
                'triggerId': act['triggerId'],
                'actionOrder': act['actionOrder'],
                'isElse': act['isElse']
            }))
        return jsonify({'success': True, 'id': automation.id, 'name': automation.name, 'enabled': enabled, 'message': 'Automation created'}), 201
    except Exception as e:
        logger.error(f"Error creating automation: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automations/<int:automation_id>', methods=['GET'])
def get_automation(automation_id):
    """Get a specific automation."""
    engine = _get_engine()
    if not engine or not engine.db:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        automation = _run_async(engine.db.automation.find_unique(where={'id': automation_id}))
        if not automation:
            return jsonify({'error': 'Automation not found'}), 404

        conditions = _run_async(engine.db.automationcondition.find_many(
            where={'automationId': automation.id}
        ))
        actions = _run_async(engine.db.automationaction.find_many(
            where={'automationId': automation.id},
            order={'actionOrder': 'asc'}
        ))

        dto = _automation_dto(automation, conditions, actions)
        return jsonify({'automation': dto, **dto})
    except Exception as e:
        logger.error(f"Error getting automation {automation_id}: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automations/<int:automation_id>', methods=['PUT'])
def update_automation(automation_id):
    """Update an automation with validated DTO mapping."""
    engine = _get_engine()
    if not engine or not engine.db:
        return jsonify({'error': 'Automation engine not initialized'}), 503
    try:
        automation = _run_async(engine.db.automation.find_unique(where={'id': automation_id}))
        if not automation:
            return jsonify({'error': 'Automation not found'}), 404
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or not data:
            return jsonify({'error': 'No data provided'}), 400
        conditions = None
        actions = None
        try:
            if 'conditions' in data:
                if not isinstance(data['conditions'], list):
                    raise ValueError('conditions must be a list')
                conditions = [_normalize_condition(c, i) for i, c in enumerate(data['conditions'])]
            if 'actions' in data:
                if not isinstance(data['actions'], list):
                    raise ValueError('actions must be a list')
                actions = [_normalize_action(a, i) for i, a in enumerate(data['actions'])]
        except ValueError as exc:
            return jsonify({'error': str(exc)}), 400
        update_data = {}
        if 'name' in data:
            name = str(data['name']).strip()
            if not name:
                return jsonify({'error': 'Name cannot be empty'}), 400
            update_data['name'] = name
        if 'isActive' in data or 'enabled' in data:
            enabled = data.get('enabled', data.get('isActive'))
            if not isinstance(enabled, bool):
                return jsonify({'error': 'enabled must be boolean'}), 400
            update_data['isActive'] = enabled
        for key in ('triggerType', 'conditionMatch', 'elseConditionMatch', 'scheduleCron'):
            if key in data:
                update_data[key] = data[key]
        if update_data:
            _run_async(engine.db.automation.update(where={'id': automation_id}, data=update_data))
        if conditions is not None:
            _run_async(engine.db.automationcondition.delete_many(where={'automationId': automation_id}))
            for cond in conditions:
                _run_async(engine.db.automationcondition.create(data={
                    'automationId': automation_id, 'feedKey': cond['feedKey'],
                    'operator': cond['operator'], 'value': cond['value'], 'isElse': cond['isElse']
                }))
        if actions is not None:
            _run_async(engine.db.automationaction.delete_many(where={'automationId': automation_id}))
            for act in actions:
                _run_async(engine.db.automationaction.create(data={
                    'automationId': automation_id, 'actionType': act['actionType'],
                    'actionValue': act['actionValue'], 'delayMs': act['delayMs'],
                    'webhookUrl': act['webhookUrl'], 'triggerId': act['triggerId'],
                    'actionOrder': act['actionOrder'], 'isElse': act['isElse']
                }))
        return jsonify({'success': True, 'message': 'Automation updated', 'id': automation_id})
    except Exception as e:
        logger.error(f"Error updating automation {automation_id}: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automations/<int:automation_id>', methods=['DELETE'])
def delete_automation(automation_id):
    """Delete an automation."""
    engine = _get_engine()
    if not engine or not engine.db:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        automation = _run_async(engine.db.automation.find_unique(where={'id': automation_id}))
        if not automation:
            return jsonify({'error': 'Automation not found'}), 404

        # Delete conditions and actions first (cascade should handle this, but be explicit)
        _run_async(engine.db.automationcondition.delete_many(where={'automationId': automation_id}))
        _run_async(engine.db.automationaction.delete_many(where={'automationId': automation_id}))
        _run_async(engine.db.automation.delete(where={'id': automation_id}))

        return jsonify({'message': 'Automation deleted'})
    except Exception as e:
        logger.error(f"Error deleting automation {automation_id}: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automations/<int:automation_id>/toggle', methods=['POST'])
def toggle_automation(automation_id):
    """Toggle an automation's active state."""
    engine = _get_engine()
    if not engine or not engine.db:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        automation = _run_async(engine.db.automation.find_unique(where={'id': automation_id}))
        if not automation:
            return jsonify({'error': 'Automation not found'}), 404

        new_state = not automation.isActive
        _run_async(engine.db.automation.update(
            where={'id': automation_id},
            data={'isActive': new_state}
        ))

        return jsonify({
            'id': automation_id,
            'isActive': new_state,
            'enabled': new_state,
            'success': True,
            'message': f"Automation {'enabled' if new_state else 'disabled'}"
        })
    except Exception as e:
        logger.error(f"Error toggling automation {automation_id}: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automations/<int:automation_id>/run', methods=['POST'])
def run_automation(automation_id):
    """Manually trigger an automation."""
    engine = _get_engine()
    if not engine or not engine.db:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        result = engine.trigger_manual(automation_id)
        return jsonify(result)
    except Exception as e:
        logger.error(f"Error running automation {automation_id}: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automations/<int:automation_id>/logs', methods=['GET'])
def get_automation_logs(automation_id):
    """Get execution logs for an automation."""
    engine = _get_engine()
    if not engine or not engine.db:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        limit = request.args.get('limit', 50, type=int)
        offset = request.args.get('offset', 0, type=int)

        logs = _run_async(engine.db.automationlog.find_many(
            where={'automationId': automation_id},
            order={'timestamp': 'desc'},
            take=limit,
            skip=offset
        ))

        total = _run_async(engine.db.automationlog.count(
            where={'automationId': automation_id}
        ))

        return jsonify({
            'logs': [
                {
                    'id': log.id,
                    'automationName': log.automationName,
                    'triggerReason': log.triggerReason,
                    'actionsExecuted': log.actionsExecuted,
                    'timestamp': log.timestamp.isoformat() if log.timestamp else None
                } for log in logs
            ],
            'total': total,
            'limit': limit,
            'offset': offset
        })
    except Exception as e:
        logger.error(f"Error getting logs for automation {automation_id}: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automation-feeds', methods=['GET'])
def list_feeds():
    """List available sensor feeds."""
    engine = _get_engine()
    if not engine:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        feeds = engine.get_available_feeds()
        return jsonify({'feeds': feeds})
    except Exception as e:
        logger.error(f"Error listing feeds: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automation-feeds/<key>/value', methods=['GET'])
def get_feed_value(key):
    """Get current value of a sensor feed."""
    engine = _get_engine()
    if not engine:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        value = engine.get_cached_sensor_value(key)
        return jsonify({
            'key': key,
            'value': value,
            'timestamp': time.time()
        })
    except Exception as e:
        logger.error(f"Error getting feed value for {key}: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/automation-feeds/all', methods=['GET'])
def get_all_feed_values():
    """Get current values of all sensor feeds."""
    engine = _get_engine()
    if not engine:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        values = engine.get_all_feed_values()
        return jsonify({
            'feeds': values,
            'timestamp': time.time()
        })
    except Exception as e:
        logger.error(f"Error getting all feed values: {e}")
        return jsonify({'error': str(e)}), 500


@automation_bp.route('/actions', methods=['GET'])
def list_actions():
    """List available action types."""
    engine = _get_engine()
    if not engine:
        return jsonify({'error': 'Automation engine not initialized'}), 503

    try:
        actions = engine.get_available_actions()
        return jsonify({'actions': actions})
    except Exception as e:
        logger.error(f"Error listing actions: {e}")
        return jsonify({'error': str(e)}), 500


# ============================================================
# AI Decision Engine API
# ============================================================

ai_bp = Blueprint('ai', __name__, url_prefix='/api/ai')
_ai_engine = None


def init_ai_api(engine):
    """Set the AI decision engine reference."""
    global _ai_engine
    _ai_engine = engine


@ai_bp.route('/start', methods=['POST'])
def ai_start():
    """Start the AI decision loop."""
    if not _ai_engine:
        return jsonify({'error': 'AI engine not initialized'}), 503
    data = request.get_json(silent=True) or {}
    interval = data.get('interval')
    if interval is not None:
        if isinstance(interval, bool) or not isinstance(interval, (int, float)) or not math.isfinite(interval) or interval <= 0:
            return jsonify({'success': False, 'error': 'interval must be a positive number'}), 400
    result = _ai_engine.start(task_goal=str(data.get('goal', '') or ''), interval=float(interval) if interval is not None else None)
    return jsonify(result), (409 if not result.get('success') and 'already' in str(result.get('error', '')).lower() else 200)


@ai_bp.route('/stop', methods=['POST'])
def ai_stop():
    """Stop the AI decision loop."""
    if not _ai_engine:
        return jsonify({'error': 'AI engine not initialized'}), 503
    result = _ai_engine.stop()
    if not result.get('success'):
        return jsonify(result), 409
    return jsonify(result)


@ai_bp.route('/status', methods=['GET'])
def ai_status():
    """Get AI engine status."""
    if not _ai_engine:
        return jsonify({'error': 'AI engine not initialized'}), 503
    return jsonify(_ai_engine.get_status())


@ai_bp.route('/analyze', methods=['POST'])
def ai_analyze():
    """Run a single AI analysis cycle."""
    if not _ai_engine:
        return jsonify({'error': 'AI engine not initialized'}), 503
    data = request.get_json(silent=True) or {}
    result = _ai_engine.analyze_once(task_goal=data.get('goal'))
    return jsonify(result)


@ai_bp.route('/decisions', methods=['GET'])
def ai_decisions():
    """Get decision history."""
    if not _ai_engine:
        return jsonify({'error': 'AI engine not initialized'}), 503
    limit = request.args.get('limit', 20, type=int)
    return jsonify({'decisions': _ai_engine.get_decisions(limit)})


@ai_bp.route('/guidance', methods=['POST'])
def ai_guidance():
    """Send human guidance to the AI engine."""
    if not _ai_engine:
        return jsonify({'error': 'AI engine not initialized'}), 503
    data = request.get_json(silent=True) or {}
    guidance = data.get('guidance', '')
    _ai_engine.set_human_guidance(guidance)
    return jsonify({'success': True, 'guidance': guidance[:200]})


@ai_bp.route('/camera/snapshot', methods=['GET'])
def ai_camera_snapshot():
    """Get current camera frame as JPEG."""
    if not _ai_engine:
        return jsonify({'error': 'AI engine not initialized'}), 503
    frame = _ai_engine.camera.capture_frame()
    if frame is None:
        return jsonify({'error': 'Camera not available', 'state': _ai_engine.camera.get_state()}), 503
    from flask import Response
    return Response(frame, mimetype='image/jpeg')


@ai_bp.route('/config', methods=['POST'])
def ai_config():
    """Update AI engine settings."""
    if not _ai_engine:
        return jsonify({'error': 'AI engine not initialized'}), 503
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return jsonify({'success': False, 'error': 'JSON object required'}), 400
    if 'interval' in data:
        interval = data['interval']
        if isinstance(interval, bool) or not isinstance(interval, (int, float)) or not math.isfinite(interval) or interval <= 0:
            return jsonify({'success': False, 'error': 'interval must be a positive finite number'}), 400
        _ai_engine.loop_interval = max(1.0, float(interval))
    if 'backend' in data:
        backend = data['backend']
        if not isinstance(backend, str) or not backend.strip():
            return jsonify({'success': False, 'error': 'backend must be a string'}), 400
        _ai_engine.backend = backend.strip()
    if 'model' in data and isinstance(data['model'], str):
        _ai_engine.api_model = data['model']
    if 'goal' in data and isinstance(data['goal'], str):
        _ai_engine.task_goal = data['goal']
    return jsonify({'success': True, 'status': _ai_engine.get_status()})


# ============================================================
# Waypoint Memory API
# ============================================================

waypoint_bp = Blueprint('waypoints', __name__, url_prefix='/api/waypoints')
_waypoint_memory = None


def init_waypoint_api(memory):
    """Set the waypoint memory reference."""
    global _waypoint_memory
    _waypoint_memory = memory


def _waypoint_status(result):
    if not isinstance(result, dict):
        return 500
    if result.get('success'):
        return 200
    err = str(result.get('error', '')).lower()
    if 'not found' in err:
        return 404
    if any(token in err for token in ('already recording', 'not recording', 'too soon', 'already', 'busy')):
        return 409
    if any(token in err for token in ('connection', 'unavailable', 'not initialized')):
        return 503
    return 400


@waypoint_bp.route('/paths', methods=['GET'])
def list_paths():
    """List all saved paths."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    return jsonify({'paths': _waypoint_memory.list_paths()})


@waypoint_bp.route('/paths', methods=['POST'])
def create_path():
    """Start recording a new path."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    data = request.get_json(silent=True) or {}
    name = data.get('name')
    if not name:
        return jsonify({'error': 'Name is required'}), 400
    start = _waypoint_memory.create_path if data.get('record') is False else _waypoint_memory.start_recording
    result = start(name, data.get('description'))
    return jsonify(result), _waypoint_status(result)


@waypoint_bp.route('/paths/<int:path_id>', methods=['GET'])
def get_path(path_id):
    """Get a path with all waypoints."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    path = _waypoint_memory.get_path(path_id)
    if not path:
        return jsonify({'error': 'Path not found'}), 404
    return jsonify(path)


@waypoint_bp.route('/paths/<int:path_id>', methods=['DELETE'])
def delete_path(path_id):
    """Delete a path."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    result = _waypoint_memory.delete_path(path_id)
    return jsonify(result), _waypoint_status(result)


@waypoint_bp.route('/record', methods=['POST'])
def record_waypoint():
    """Record a single waypoint at current position."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    data = request.get_json(silent=True) or {}
    result = _waypoint_memory.record_waypoint(actions=data.get('actions'))
    return jsonify(result), _waypoint_status(result)


@waypoint_bp.route('/stop', methods=['POST'])
def stop_recording():
    """Stop recording."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    result = _waypoint_memory.stop_recording()
    return jsonify(result), _waypoint_status(result)


@waypoint_bp.route('/replay/<int:path_id>', methods=['POST'])
def start_replay(path_id):
    """Start replaying a saved path."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    result = _waypoint_memory.start_replay(path_id)
    return jsonify(result), _waypoint_status(result)


@waypoint_bp.route('/replay/stop', methods=['POST'])
def stop_replay():
    """Stop the current replay."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    _waypoint_memory.stop_replay()
    return jsonify({'success': True})


@waypoint_bp.route('/paths/<int:path_id>/waypoints', methods=['POST'])
def add_waypoints_to_path(path_id):
    """Add waypoints with explicit coordinates to an existing path."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    data = request.get_json(silent=True) or {}
    wps = data.get('waypoints', [])
    if not isinstance(wps, list) or not wps:
        return jsonify({'error': 'No waypoints provided'}), 400
    cleaned = []
    for wp in wps:
        if not isinstance(wp, dict):
            return jsonify({'error': 'waypoint must be an object'}), 400
        try:
            x = float(wp.get('x')); y = float(wp.get('y')); heading = float(wp.get('heading', 0))
        except (TypeError, ValueError):
            return jsonify({'error': 'waypoint x/y/heading must be numbers'}), 400
        if not all(math.isfinite(v) for v in (x, y, heading)) or abs(x) > 5.0 or abs(y) > 5.0:
            return jsonify({'error': 'waypoint coordinates must be finite and within +/-5m'}), 400
        out = {'x': x, 'y': y, 'heading': heading}
        if 'actions' in wp:
            out['actions'] = wp['actions']
        cleaned.append(out)
    result = _waypoint_memory.add_waypoints(path_id, cleaned)
    return jsonify(result), _waypoint_status(result)


@waypoint_bp.route('/status', methods=['GET'])
def waypoint_status():
    """Get recording/replay status."""
    if not _waypoint_memory:
        return jsonify({'error': 'Waypoint memory not initialized'}), 503
    return jsonify({
        'recording': _waypoint_memory.recording,
        'current_path_id': _waypoint_memory.current_path_id,
        'replaying': _waypoint_memory.replaying,
        'replay_index': _waypoint_memory.replay_index,
    })


# ============================================================
# ML / Training API
# ============================================================

ml_bp = Blueprint('ml', __name__, url_prefix='/api/ml')
_ml_engine = None
_ml_collector = None
_ml_pattern_extractor = None
_ml_rule_generator = None


def init_ml_api(ai_engine):
    """Set ML API references from the AI engine's offline engine."""
    global _ml_engine, _ml_collector, _ml_pattern_extractor, _ml_rule_generator
    if not ML_AVAILABLE:
        return
    if ai_engine and hasattr(ai_engine, 'offline_engine') and ai_engine.offline_engine:
        _ml_engine = ai_engine.offline_engine
        _ml_collector = _ml_engine.collector
        _ml_pattern_extractor = PatternExtractor(_ml_collector)
        _ml_rule_generator = RuleGenerator(_ml_pattern_extractor)


# --- Model ---

@ml_bp.route('/model/status', methods=['GET'])
def ml_model_status():
    """Get ML model status."""
    if not _ml_engine:
        return jsonify({'loaded': False, 'error': 'Not initialized'})
    return jsonify(_ml_engine.get_model_info())


@ml_bp.route('/model/predict', methods=['POST'])
def ml_model_predict():
    """Run a single MLP prediction with given sensor data."""
    if not _ml_engine or not _ml_engine.model_loaded:
        return jsonify({'error': 'Model not loaded'}), 503
    data = request.get_json(silent=True) or {}
    sensor_data = data.get('sensor_data', {})
    camera_frame = data.get('camera_frame')
    result = _ml_engine.analyze(
        sensor_data=sensor_data,
        camera_frame=camera_frame,
        task_goal=data.get('task_goal', ''),
    )
    return jsonify(result)


@ml_bp.route('/model/load', methods=['POST'])
def ml_model_load():
    """Load a specific model by name."""
    if not _ml_engine:
        return jsonify({'error': 'Not initialized'}), 503
    data = request.get_json(silent=True) or {}
    data.get('name', 'mlp_decision')
    _ml_engine.load_model(
        model_path=data.get('model_path'),
        config_path=data.get('config_path'),
    )
    return jsonify({'success': True, ** _ml_engine.get_model_info()})


@ml_bp.route('/model/export', methods=['POST'])
def ml_model_export():
    """Export model in specified format (pt, onnx)."""
    if not _ml_engine:
        return jsonify({'error': 'Not initialized'}), 503
    data = request.get_json(silent=True) or {}
    fmt = data.get('format', 'onnx')
    if fmt == 'onnx':
        path = _ml_engine.model_path.replace('.pt', '.onnx')
        _ml_engine.model.export_onnx(path)
        return jsonify({'success': True, 'path': path, 'format': fmt})
    return jsonify({'error': f'Unsupported format: {fmt}'}), 400


# --- Training Data ---

@ml_bp.route('/data/stats', methods=['GET'])
def ml_data_stats():
    """Get training data statistics."""
    if not _ml_collector:
        return jsonify({'error': 'Collector not initialized'}), 503
    return jsonify(_ml_collector.get_stats())


@ml_bp.route('/data/export', methods=['GET'])
def ml_data_export():
    """Export training data as JSON."""
    if not _ml_collector:
        return jsonify({'error': 'Collector not initialized'}), 503
    session_id = request.args.get('session_id')
    limit = request.args.get('limit', 1000, type=int)
    frames = _ml_collector.get_frames(session_id=session_id, limit=limit)
    return jsonify({'frames': frames, 'count': len(frames)})


@ml_bp.route('/data/session/<session_id>', methods=['DELETE'])
def ml_data_delete_session(session_id):
    """Delete a training session."""
    if not _ml_collector:
        return jsonify({'error': 'Collector not initialized'}), 503
    _ml_collector.delete_session(session_id)
    return jsonify({'success': True})


# --- Patterns & Rules ---

@ml_bp.route('/patterns', methods=['GET'])
def ml_patterns():
    """Get recurring patterns from training data."""
    if not _ml_pattern_extractor:
        return jsonify({'error': 'Initializing'}), 503
    min_count = request.args.get('min_count', 5, type=int)
    patterns = _ml_pattern_extractor.find_recurring_patterns(min_count=min_count)
    return jsonify({
        'patterns': [p.to_dict() for p in patterns],
        'count': len(patterns),
    })


@ml_bp.route('/rules/generate', methods=['POST'])
def ml_rules_generate():
    """Generate automation drafts from patterns."""
    if not _ml_rule_generator:
        return jsonify({'error': 'Initializing'}), 503
    data = request.get_json(silent=True) or {}
    min_count = data.get('min_count', 5)
    drafts = _ml_rule_generator.generate_from_patterns(min_count=min_count)
    return jsonify({
        'drafts': [d.to_dict() for d in drafts],
        'count': len(drafts),
    })


@ml_bp.route('/rules/dry-run', methods=['POST'])
def ml_rules_dry_run():
    """Dry-run a specific draft against historical data."""
    if not _ml_rule_generator:
        return jsonify({'error': 'Initializing'}), 503
    data = request.get_json(silent=True) or {}
    from ml.pattern_extractor import AutomationDraft
    draft = AutomationDraft(
        name=data.get('name', 'draft'),
        trigger_type=data.get('triggerType', 'sensor'),
        condition_match=data.get('conditionMatch', 'ALL'),
        conditions=data.get('conditions', []),
        actions=data.get('actions', []),
        source='api',
        confidence=data.get('confidence', 0.7),
    )
    return jsonify(_ml_rule_generator.dry_run(draft))


@ml_bp.route('/rules/apply', methods=['POST'])
def ml_rules_apply():
    """Apply a draft as a real automation rule."""
    if not _ml_rule_generator or not _automation_engine:
        return jsonify({'error': 'Not initialized'}), 503
    data = request.get_json(silent=True) or {}
    from ml.pattern_extractor import AutomationDraft
    draft = AutomationDraft(
        name=data.get('name', 'draft'),
        trigger_type=data.get('triggerType', 'sensor'),
        condition_match=data.get('conditionMatch', 'ALL'),
        conditions=data.get('conditions', []),
        actions=data.get('actions', []),
        source='api',
        confidence=data.get('confidence', 0.7),
    )
    rule = _ml_rule_generator.apply_draft(draft)
    if not rule:
        return jsonify({'error': 'Rule rejected (duplicate or rate limited)'}), 409

    try:
        created = _run_async(_automation_engine.db.automation.create(data={
            'name': rule['name'],
            'isActive': rule['enabled'],
            'triggerType': rule['triggerType'],
            'conditionMatch': rule['conditionMatch'],
            'aiGenerated': rule['aiGenerated'],
        }))
        for cond in rule['conditions']:
            _run_async(_automation_engine.db.automationcondition.create(data={
                'automationId': created.id,
                'feedName': cond['feed'],
                'operator': cond['op'],
                'threshold': cond['threshold'],
            }))
        for act in rule['actions']:
            _run_async(_automation_engine.db.automationaction.create(data={
                'automationId': created.id,
                'actionType': act.get('type', 'move'),
                'actionValue': act.get('value', ''),
                'actionOrder': 0,
            }))
        _automation_engine.reload_rules()
        return jsonify({'success': True, 'id': created.id, 'name': rule['name']})
    except Exception as e:
        logger.error(f"Failed to apply rule: {e}")
        return jsonify({'error': str(e)}), 500


# --- Training ---

_sim_trainer_instance = None


@ml_bp.route('/train/start', methods=['POST'])
def ml_train_start():
    """Start simulation training in background thread."""
    global _sim_trainer_instance
    try:
        from ml.sim_trainer import SimulationTrainer
        from ml.mlp_model import MLPDecisionModel
        from ml.training_collector import TrainingCollector

        data = request.get_json(silent=True) or {}
        model = MLPDecisionModel()
        collector = TrainingCollector()
        trainer = SimulationTrainer(model, collector)

        scenario = data.get('scenario', 'obstacle_course')
        episodes = data.get('episodes', 50)
        result = trainer.start_training(scenario, episodes)
        if result.get('success'):
            _sim_trainer_instance = trainer
        return jsonify(result)
    except Exception as e:
        logger.error(f"Failed to start training: {e}")
        return jsonify({'error': str(e)}), 500


@ml_bp.route('/train/stop', methods=['POST'])
def ml_train_stop():
    """Stop running simulation training."""
    global _sim_trainer_instance
    if _sim_trainer_instance:
        _sim_trainer_instance.stop_training()
        _sim_trainer_instance = None
        return jsonify({'success': True})
    return jsonify({'error': 'No training running'}), 400


@ml_bp.route('/train/status', methods=['GET'])
def ml_train_status():
    """Get simulation training status."""
    global _sim_trainer_instance
    if _sim_trainer_instance:
        return jsonify(_sim_trainer_instance.get_stats())
    return jsonify({'running': False})


# --- Simulation State ---

@ml_bp.route('/sim/state', methods=['GET'])
def ml_sim_state():
    """Get SimulationEngine physics state (position, obstacles, sensors)."""
    try:
        from simulation_engine import get_engine
        sim = get_engine()
        state = sim.get_state()
        sensors = sim.get_sensors()
        return jsonify({'state': state, 'sensors': sensors})
    except ImportError:
        return jsonify({'error': 'SimulationEngine not available'}), 503


@ml_bp.route('/sim/reset', methods=['POST'])
def ml_sim_reset():
    """Reset SimulationEngine to initial state."""
    data = request.get_json(silent=True) or {}
    obstacles = data.get('obstacles')
    if obstacles is not None:
        obstacles = validate_obstacles(obstacles)
        if obstacles is None:
            return jsonify({'error': 'invalid obstacles'}), 400
    try:
        from simulation_engine import reset_engine
        reset_engine(obstacles)
        return jsonify({'success': True})
    except ImportError:
        return jsonify({'error': 'SimulationEngine not available'}), 503


@ml_bp.route('/sim/step', methods=['POST'])
def ml_sim_step():
    """Run a single command step through SimulationEngine."""
    data = request.get_json(silent=True) or {}
    cmd = data.get('command', 's')
    dt = data.get('dt', 1.0/30.0)
    if not is_valid_command(cmd):
        return jsonify({'error': 'invalid command'}), 400
    if isinstance(dt, bool) or not isinstance(dt, (int, float)) or not 0 < dt <= MAX_STEP_DT:
        return jsonify({'error': f'dt must be in (0, {MAX_STEP_DT}]'}), 400
    try:
        from simulation_engine import get_engine
        sim = get_engine()
        sim.step(cmd, dt)
        sensors = sim.get_sensors()
        return jsonify({'sensors': sensors, 'state': sim.get_state()})
    except ImportError:
        return jsonify({'error': 'SimulationEngine not available'}), 503


@ml_bp.route('/sim/obstacles', methods=['POST'])
def ml_sim_obstacles():
    """Set obstacles for SimulationEngine (synced from map)."""
    data = request.get_json(silent=True) or {}
    obstacles = validate_obstacles(data.get('obstacles'))
    if obstacles is None:
        return jsonify({'error': 'invalid obstacles'}), 400
    try:
        from simulation_engine import get_engine
        sim = get_engine()
        sim.set_obstacles(obstacles)
        return jsonify({'success': True, 'count': len(obstacles)})
    except ImportError:
        return jsonify({'error': 'SimulationEngine not available'}), 503


@ml_bp.route('/sim/calibrate', methods=['POST'])
def ml_sim_calibrate():
    """Calibrate SimulationEngine heading (zero current heading)."""
    try:
        from simulation_engine import get_engine
        sim = get_engine()
        sim.calibrate_heading()
        return jsonify({'success': True})
    except ImportError:
        return jsonify({'error': 'SimulationEngine not available'}), 503


# --- Navigation Goal ---

_nav_goal = None


@ml_bp.route('/navigate/goal', methods=['POST'])
def ml_nav_set_goal():
    """Set a validated navigation goal for simulation mode."""
    global _nav_goal
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return jsonify({'success': False, 'error': 'JSON object required'}), 400
    if data.get('simulation_mode') is False:
        return jsonify({'success': False, 'error': 'navigation goal requires simulation mode'}), 503
    x = data.get('x'); y = data.get('y')
    if isinstance(x, bool) or isinstance(y, bool):
        return jsonify({'success': False, 'error': 'x and y must be numbers'}), 400
    try:
        fx, fy = float(x), float(y)
    except (TypeError, ValueError):
        return jsonify({'success': False, 'error': 'x and y must be numbers'}), 400
    if not (math.isfinite(fx) and math.isfinite(fy)) or abs(fx) > 5.0 or abs(fy) > 5.0:
        return jsonify({'success': False, 'error': 'goal must be finite and within +/-5m arena'}), 400
    try:
        from simulation_engine import get_engine
        sim = get_engine()
        state = sim.get_state()
        dx = fx - state['x']; dy = fy - state['y']
        _nav_goal = {
            'x': fx, 'y': fy, 'set_at': time.time(), 'reached': False,
            'label': str(data.get('label', '') or ''),
            'distance': round(math.sqrt(dx * dx + dy * dy), 2),
            'heading_to_goal': round(math.degrees(math.atan2(dx, dy)), 1),
        }
        sim.navigate_to(fx, fy)
    except ImportError:
        return jsonify({'success': False, 'error': 'SimulationEngine unavailable'}), 503
    except Exception as exc:
        return jsonify({'success': False, 'error': f'navigation goal failed: {exc}'}), 500
    logger.info(f"Navigation goal set: ({fx}, {fy}), dist={_nav_goal['distance']}m")
    return jsonify({'success': True, 'message': 'Navigation goal set', 'goal': _nav_goal})


@ml_bp.route('/navigate/goal', methods=['GET'])
def ml_nav_get_goal():
    """Get current navigation goal and progress."""
    global _nav_goal
    if not _nav_goal:
        return jsonify({'goal': None})
    try:
        from simulation_engine import get_engine
        sim = get_engine()
        state = sim.get_state()
        dx = _nav_goal['x'] - state['x']
        dy = _nav_goal['y'] - state['y']
        remaining = round(math.sqrt(dx*dx + dy*dy), 2)
        start_dist = _nav_goal.get('distance', remaining)
        progress = round(max(0, min(100, (1 - remaining / max(start_dist, 0.01)) * 100)), 1)
        _nav_goal['remaining_distance'] = remaining
        _nav_goal['progress_pct'] = progress
        _nav_goal['heading_to_goal'] = round(math.degrees(math.atan2(dx, dy)), 1)
        _nav_goal['robot_position'] = {'x': round(state['x'], 3), 'y': round(state['y'], 3)}
        if remaining < 0.3 and not _nav_goal.get('reached'):
            _nav_goal['reached'] = True
            _nav_goal['reached_at'] = time.time()
            logger.info("Navigation goal REACHED!")
    except Exception:
        pass
    return jsonify({'goal': _nav_goal})


@ml_bp.route('/navigate/goal', methods=['DELETE'])
def ml_nav_clear_goal():
    """Clear the current navigation goal and active simulator goal."""
    global _nav_goal
    _nav_goal = None
    try:
        from simulation_engine import get_engine
        get_engine().clear_goal()
    except Exception:
        pass
    return jsonify({'success': True})
