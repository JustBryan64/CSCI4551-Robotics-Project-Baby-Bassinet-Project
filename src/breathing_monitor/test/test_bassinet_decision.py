from unittest.mock import Mock

import pytest
import rclpy
from std_msgs.msg import Float32, String

from breathing_monitor import bassinet_decision_node, breathing_estimator_node


@pytest.fixture
def clock():
    return Mock(return_value=0.0)


@pytest.fixture
def decision(monkeypatch, clock):
    monkeypatch.setattr(bassinet_decision_node, 'monotonic', clock)
    rclpy.init()
    node = bassinet_decision_node.BassinetDecision()
    node.alert_pub = Mock()
    node.pickup_pub = Mock()
    node.get_logger = Mock()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_startup_safe_and_unknown(decision):
    decision.pickup_heartbeat()
    assert decision.pickup_pub.publish.call_args.args[0].data is False

    decision.on_face(String(data='visible'))
    assert decision.pickup_allowed is False
    decision.on_breathing(String(data='breathing'))
    assert decision.pickup_pub.publish.call_args.args[0].data is True

    decision.on_face(String(data='unknown'))
    assert decision.pickup_pub.publish.call_args.args[0].data is False
    decision.on_face(String(data='visible'))
    decision.on_breathing(String(data='unknown'))
    assert decision.pickup_pub.publish.call_args.args[0].data is False
    decision.alert_pub.publish.assert_not_called()


def test_independent_alert_episodes(decision):
    decision.on_face(String(data='visible'))
    decision.on_breathing(String(data='breathing'))

    for face in ('covered', 'covered', 'unknown', 'covered'):
        decision.on_face(String(data=face))
        assert decision.pickup_allowed is False
    decision.on_face(String(data='visible'))
    assert decision.pickup_allowed is True

    for status in ('apnea', 'apnea', 'unknown', 'apnea'):
        decision.on_breathing(String(data=status))
        assert decision.pickup_allowed is False

    decision.on_face(String(data='covered'))
    decision.on_breathing(String(data='breathing'))
    assert decision.pickup_allowed is False
    decision.on_breathing(String(data='apnea'))
    decision.on_face(String(data='visible'))
    decision.on_breathing(String(data='breathing'))
    assert decision.pickup_allowed is True

    alerts = [call.args[0].data for call in decision.alert_pub.publish.call_args_list]
    assert alerts == ['covered face', 'apnea', 'covered face', 'apnea']


def test_possible_apnea_warns_and_blocks_pickup(decision):
    decision.on_face(String(data='visible'))
    decision.on_breathing(String(data='breathing'))
    decision.on_breathing(String(data='possible apnea'))
    decision.on_breathing(String(data='possible apnea'))

    assert decision.pickup_allowed is False
    decision.alert_pub.publish.assert_not_called()
    decision.get_logger.return_value.warning.assert_called_once_with('possible apnea')


@pytest.mark.parametrize('sensor', ['face', 'breathing'])
def test_pickup_expires_without_fresh_status(decision, clock, sensor):
    decision.on_face(String(data='visible'))
    decision.on_breathing(String(data='breathing'))
    assert decision.pickup_allowed is True

    clock.return_value = 1.9
    if sensor == 'face':
        decision.on_breathing(String(data='breathing'))
        clock.return_value = 2.0
    else:
        decision.on_face(String(data='visible'))
        clock.return_value = 2.5

    decision.pickup_heartbeat()
    assert decision.pickup_pub.publish.call_args.args[0].data is False
    decision.alert_pub.publish.assert_not_called()


@pytest.mark.parametrize('resume_before_filter_tick', [False, True])
def test_estimator_discards_stale_radar_window(monkeypatch, clock, resume_before_filter_tick):
    monkeypatch.setattr(breathing_estimator_node, 'monotonic', clock)
    rclpy.init()
    node = breathing_estimator_node.BreathingEstimator()
    node.status_pub = Mock()
    try:
        for i in range(node.window_size):
            node.radar_callback(Float32(data=float(i % 3)))
        node.filter_step()
        node.status_pub.publish.assert_called_once()

        clock.return_value = 0.5
        if resume_before_filter_tick:
            node.radar_callback(Float32(data=0.0))
        node.filter_step()
        assert len(node.window) == int(resume_before_filter_tick)
        node.status_pub.publish.assert_called_once()
    finally:
        node.destroy_node()
        rclpy.shutdown()
