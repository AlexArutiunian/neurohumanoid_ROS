"""No API key, audio device or robot required."""

import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from voice_gate import end_request


@pytest.mark.parametrize(
    'text',
    [
        'Заканчиваем разговор',
        'Заканчиваем.',
        'Всё, Абу, заканчиваем!',
        'На этом завершаем',
        'Закончи презентацию',
        'Давай закончим доклад',
        'Абу, завершаем разговор!',
        'Завершаем общение',
        'Давай закончим наш диалог',
        'Ладно, до свидания!',
        'Заканчивай разговор, пожалуйста',
        'Можешь завершить нашу беседу?',
        'Пока!',
        'Всё, пока, Абу',
        'Не мог бы ты закончить этот диалог?',
        'Абу, заверши разговор',
        'Что ты видишь? Закончи диалог.',
        'Я прошу закончить разговор',
        'На сегодня хватит',
        'Вернись в режим ожидания',
    ],
)
def test_stop(text):
    assert end_request(text)


@pytest.mark.parametrize(
    'text',
    [
        'Пока я говорю',
        'Не заканчиваем',
        'Что значит «заканчиваем»?',
        'Заканчиваем этот слайд и идём дальше',
        'Прочитай «Пока»',
        'Завершаем разговор?',
        'Не надо завершать разговор',
        'Скажи: «Пока!»',
        'Я попросил закончить разговор, а ты не вышел',
        'Можешь закончить отчёт?',
        'Не завершай разговор',
        'Что значит завершаем разговор?',
        'Повтори: до свидания',
        'Пока продолжай',
    ],
)
def test_not_stop(text):
    assert not end_request(text)


def test_only_completed_tool_can_close_session():
    pytest.importorskip('websockets.sync.client')
    from live_voice import Calls

    for status in ('cancelled', 'completed'):
        calls = Calls()

        def event(kind, calls=calls, **kwargs):
            return calls.event(
                dict(delegation_id='d', event=dict(type='response.' + kind, **kwargs)),
                lambda _: pytest.fail('unexpected output'),
                lambda _: pytest.fail('no motion on end_dialog'),
            )

        assert not event('created', response={'id': 'r'})
        assert not event(
            'output_item.done',
            item=dict(
                type='function_call',
                name='end_dialog',
                call_id='stop',
                arguments=json.dumps({'user_request': 'Пока'}),
            ),
        )
        assert bool(event(status, response={'id': 'r'})) == (status == 'completed')


@pytest.mark.parametrize('status', ['completed', 'driver_disabled', 'tracking_priority'])
def test_speech_starts_at_dispatch_and_has_no_completion_report(monkeypatch, status):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live

    ws, events, robot = Mock(), Mock(), Mock()
    ws.recv.return_value = '{"type":"session.started"}'
    monkeypatch.setattr(live, 'threading', Mock())
    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(live, 'time', clock)
    item = dict(type='function_call', name='ArmHello', call_id='w', arguments='{"intent":"requested"}')

    def stream():
        yield ws, dict(type='session.input_transcript.delta', delta='Абу, помаши!')
        for kind, body in [
            ('created', {'response': {'id': 'r'}}),
            ('output_item.done', {'item': item}),
            ('completed', {'response': {'id': 'r'}}),
        ]:
            yield ws, dict(type='response.event', delegation_id='d', event=dict(type='response.' + kind, **body))
        robot.assert_called_once_with({'call_id': 'w', 'args': {'intent': 'requested'}, 'local': False})
        assert json.loads(ws.send.call_args.args[0])['type'] != 'response.create'
        if status == 'completed':
            yield None, {'reserved': 'w'}
        else:
            yield None, {'call_id': 'w', 'result': {'status': status}}
        sent = [json.loads(c.args[0]) for c in ws.send.call_args_list]
        assert json.loads(sent[-2]['item']['output'])['status'] == (
            'arm_reserved' if status == 'completed' else status
        )
        assert sent[-1]['type'] == 'response.create'
        clock.monotonic.return_value = 0.25
        yield ws, {'type': 'session.output_audio.delta', 'delta': 'ABQ='}
        robot.assert_called_with({'audio': 'ABQ='})
        clock.monotonic.return_value = 2.6
        yield None, {'call_id': 'w', 'result': {'status': status}}
        assert ws.send.call_count == len(sent)
        yield ws, {'type': 'session.closed'}

    events.get.side_effect = stream()
    assert live.session(ws, events, robot, b'') == 'server closed'
    assert robot.call_count == 2


@pytest.mark.parametrize('reason', ['end transcript', 'end tool', 'end farewell', 'idle timeout', 'server closed'])
def test_local_goodbye(tmp_path, monkeypatch, reason):
    pytest.importorskip('websockets.sync.client')
    import base64
    import wave

    import live_voice as live

    path = str(tmp_path / 'goodbye.wav')
    pcm = bytes(range(256)) * 11
    with wave.open(path, 'wb') as wav:
        wav.setparams((1, 2, 16000, 0, 'NONE', ''))
        wav.writeframes(pcm)
    monkeypatch.setenv('GOODBYE_WAV', path)
    output = []
    live.play_goodbye(output.append, reason)
    expected = b'' if reason == 'server closed' else pcm
    assert b''.join(base64.b64decode(e['audio']) for e in output) == expected


def delegate(calls, output, robot, name, args, cid='one', key='d', transcript=''):
    item = dict(type='function_call', name=name, call_id=cid, arguments=json.dumps(args))
    for kind, body in [
        ('created', {'response': {'id': 'r'}}),
        ('output_item.done', {'item': item}),
        ('completed', {'response': {'id': 'r'}}),
    ]:
        result = calls.event(
            dict(delegation_id=key, event=dict(type='response.' + kind, **body)),
            output.append,
            robot.append,
            transcript,
        )
    return result


def test_snapshot_is_single_use_and_cannot_issue_actions():
    pytest.importorskip('websockets.sync.client')
    from live_voice import Calls

    calls, output, robot = Calls(), [], []
    delegate(calls, output, robot, 'inspect_scene', {})
    delegate(calls, output, robot, 'inspect_scene', {})
    calls.photo_result(output.append, 'unrelated', 'old')
    assert robot == [{'snapshot': 'one'}] and not output
    calls.photo_result(output.append, 'one', 'abc')
    calls.photo_result(output.append, 'one', 'late')
    assert len(output) == 2 and output[-1]['type'] == 'response.create'
    parts = output[0]['item']['output']
    assert json.loads(parts[0]['text'])['status'] == 'ok'
    assert parts[1] == dict(type='input_image', detail='high', image_url='data:image/jpeg;base64,abc')
    delegate(calls, output, robot, 'ArmHello', {'intent': 'requested'}, 'two')
    assert not delegate(calls, output, robot, 'end_dialog', {'user_request': 'Пока'}, 'three')
    assert len(robot) == 1
    delegate(calls, output, robot, 'inspect_scene', {}, 'four', 'new')
    assert robot[-1] == {'snapshot': 'four'}
    calls.photo_result(output.append, 'four', None)
    assert json.loads(output[-2]['item']['output'])['status'] == 'camera_unavailable'


def test_semantic_end_honors_negation():
    pytest.importorskip('websockets.sync.client')
    from live_voice import Calls

    assert not delegate(Calls(), [], [], 'end_dialog', {})
    assert delegate(Calls(), [], [], 'end_dialog', {'user_request': 'Всё, мне пора'})
    assert not delegate(Calls(), [], [], 'end_dialog', {'user_request': 'Не заканчивай разговор'})
    assert not delegate(Calls(), [], [], 'end_dialog', {'user_request': 'Пока'}, transcript='Скажи «пока»')


@pytest.mark.parametrize(
    'text,expected',
    [
        ('Закончи разговор', 'end transcript'),
        ('Мне уже пора', 'end farewell'),
        ('Произнеси «Пока»', 'server closed'),
    ],
)
def test_goodbye_without_tool(monkeypatch, text, expected):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live

    ws, events, robot = Mock(), Mock(), Mock()
    ws.recv.return_value = '{"type":"session.started"}'
    monkeypatch.setattr(live, 'threading', Mock())
    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(live, 'time', clock)

    def stream():
        yield ws, dict(type='session.input_transcript.delta', delta='Что ты видишь?', end_ms=400)
        yield ws, dict(type='session.input_transcript.delta', delta=' ' + text, start_ms=1000)
        if expected == 'end transcript':
            clock.monotonic.return_value = 0.7
            yield ws, dict(type='session.output_audio.delta', delta='muted')
        yield ws, dict(type='session.output_transcript.delta', delta='Пока')
        yield ws, dict(type='session.output_transcript.delta', delta='!')
        yield ws, dict(type='session.closed')

    events.get.side_effect = stream()
    assert live.session(ws, events, robot, b'') == expected
    robot.assert_not_called()


def test_explicit_wave_without_model_tool_and_no_late_duplicate(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live
    from voice_gate import wave_request

    for text in ['Не маши рукой', 'Попросил помахать', 'Абу, помаши, хотя нет', '«Помаши»', 'Скажи помаши']:
        assert not wave_request(text)
    ws, events, robot = Mock(), Mock(), Mock()
    ws.recv.return_value = '{"type":"session.started"}'
    monkeypatch.setattr(live, 'threading', Mock())
    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(live, 'time', clock)
    item = dict(type='function_call', name='ArmHello', call_id='late', arguments='{"intent":"requested"}')

    def stream():
        yield ws, dict(type='session.input_transcript.delta', delta='Абу, помаши мне рукой!')
        clock.monotonic.return_value = 0.7
        yield None, {'audio': ''}
        request = robot.call_args.args[0]
        assert request['args'] == {'intent': 'requested'} and request['local']
        yield None, {'call_id': request['call_id'], 'result': {'status': 'tracking_priority'}}
        for kind, body in [
            ('created', {'response': {'id': 'r'}}),
            ('output_item.done', {'item': item}),
            ('completed', {'response': {'id': 'r'}}),
        ]:
            yield ws, dict(type='response.event', delegation_id='d', event=dict(type='response.' + kind, **body))
        yield ws, {'type': 'session.closed'}

    events.get.side_effect = stream()
    assert live.session(ws, events, robot, b'') == 'server closed'
    robot.assert_called_once()


@pytest.mark.parametrize('status', ['completed', 'tracking_priority', 'driver_disabled'])
def test_confirmed_wake_sends_one_wave_even_if_model_also_calls(monkeypatch, status):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live

    ws, events, robot = Mock(), Mock(), Mock()
    ws.recv.return_value = '{"type":"session.started"}'
    monkeypatch.setattr(live, 'threading', Mock())

    clock = Mock()
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 0.0
    calls = live.Calls()
    calls.wave(robot, 'wake', {'intent': 'greeting'}, local=True)

    def stream():
        request = robot.call_args.args[0]
        assert request['args'] == {'intent': 'greeting'}
        assert not request['local']  # no refusal prompt during a background greeting
        yield None, {'call_id': request['call_id'], 'result': {'status': status}}
        assert not any(json.loads(c.args[0])['type'] == 'response.create' for c in ws.send.call_args_list)
        clock.monotonic.return_value = 10.0  # Late replay after the cooldown.
        yield ws, dict(type='session.input_transcript.delta', delta='Привет, Абу!')
        item = dict(type='function_call', name='ArmHello', call_id='late', arguments='{"intent":"greeting"}')
        for kind, body in [
            ('created', {'response': {'id': 'r'}}),
            ('output_item.done', {'item': item}),
            ('completed', {'response': {'id': 'r'}}),
        ]:
            yield ws, dict(type='response.event', delegation_id='d', event=dict(type='response.' + kind, **body))
        assert (
            json.loads(json.loads(ws.send.call_args_list[-2].args[0])['item']['output'])['status']
            == 'already_requested'
        )
        yield ws, {'type': 'session.closed'}

    events.get.side_effect = stream()
    assert live.session(ws, events, robot, b'confirmed wake', calls=calls) == 'server closed'
    robot.assert_called_once()


def test_idle_counts_speech_but_ignores_silent_packets(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live

    monkeypatch.setattr(live, 'IDLE_SECONDS', 20.0)
    ws, events, robot = Mock(), Mock(), Mock()
    ws.recv.return_value = '{"type":"session.started"}'
    monkeypatch.setattr(live, 'threading', Mock())
    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(live, 'time', clock)

    def stream():
        clock.monotonic.return_value = 2.0
        yield ws, dict(type='session.output_audio.delta', delta='ABQ=')
        clock.monotonic.return_value = 21.0
        yield ws, dict(type='session.output_audio.delta', delta='AAA=')
        clock.monotonic.return_value = 22.1
        yield None, {'audio': 'AAA='}
        yield ws, {'type': 'session.closed'}

    events.get.side_effect = stream()
    assert live.session(ws, events, robot, b'') == 'idle timeout'
    assert robot.call_count == 2


@pytest.mark.parametrize('timeout', [20, 30, 45, 60])
def test_idle_starts_after_queued_reply_playback(monkeypatch, timeout):
    pytest.importorskip('websockets.sync.client')
    import base64
    from unittest.mock import Mock

    import live_voice as live

    ws, events, robot = Mock(), Mock(), Mock()
    ws.recv.return_value = '{"type":"session.started"}'
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'IDLE_SECONDS', timeout)
    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(live, 'time', clock)
    audio = base64.b64encode(b'\x00\x14' * 16000).decode()

    def stream():
        # Five seconds of speech in one burst, followed by pure silence.
        for _ in range(5):
            yield ws, dict(type='session.output_audio.delta', delta=audio)
        yield ws, dict(type='session.output_audio.delta', delta=base64.b64encode(bytes(32000)).decode())
        clock.monotonic.return_value = timeout + 4.99
        yield None, {'audio': 'AAA='}
        clock.monotonic.return_value = timeout + 5.1
        yield None, {'audio': 'AAA='}
        yield ws, dict(type='session.closed')

    events.get.side_effect = stream()
    assert live.session(ws, events, robot, b'') == 'idle timeout'
    assert clock.monotonic.return_value == timeout + 5.1


@pytest.mark.parametrize('finish', ['answer', 'end', 'missing', 'silent'])
def test_photo_near_three_minutes_keeps_active_conversation(monkeypatch, finish):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live

    ws, events, robot = Mock(), Mock(), Mock()
    ws.recv.return_value = '{"type":"session.started"}'
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'IDLE_SECONDS', 20.0)
    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(live, 'time', clock)
    item = dict(type='function_call', name='inspect_scene', call_id='photo', arguments='{}')

    def stream():
        for second in range(10, 161, 10):
            clock.monotonic.return_value = second
            yield ws, dict(type='session.input_transcript.delta', delta='Что я показываю?')
        # Last question at 160 s, camera result at 173 s, former cutoff at 180 s.
        clock.monotonic.return_value = 173.0
        for kind, body in [
            ('created', {'response': {'id': 'r'}}),
            ('output_item.done', {'item': item}),
            ('completed', {'response': {'id': 'r'}}),
        ]:
            yield ws, dict(type='response.event', delegation_id='d', event=dict(type='response.' + kind, **body))
        robot.assert_called_once_with({'snapshot': 'photo'})
        if finish == 'end':
            yield ws, dict(type='session.input_transcript.delta', delta='Завершаем разговор')
            clock.monotonic.return_value = 173.7
            yield None, {'audio': 'AAA='}
            pytest.fail('explicit end must interrupt camera wait')
        if finish == 'missing':
            clock.monotonic.return_value = 175.1
            yield None, {'audio': 'AAA='}
            output = json.loads(ws.send.call_args_list[-2].args[0])['item']['output']
            assert json.loads(output)['status'] == 'camera_unavailable'
        else:
            yield None, {'snapshot': 'photo', 'jpeg': 'abc'}
        clock.monotonic.return_value = 180.0
        yield None, {'audio': 'AAA='}
        clock.monotonic.return_value = 191.0
        yield None, {'audio': 'AAA='}
        if finish == 'answer':
            yield ws, dict(type='session.output_audio.delta', delta='ABQ=')
            clock.monotonic.return_value = 200.0
            yield ws, dict(type='session.input_transcript.delta', delta='Спасибо!')
            yield ws, dict(type='session.closed')
        else:
            clock.monotonic.return_value += 6
            yield None, {'audio': 'AAA='}
            pytest.fail('a missing answer must not keep a paid session open')

    events.get.side_effect = stream()
    reason = live.session(ws, events, robot, b'')
    if finish == 'answer':
        assert reason == 'server closed'
        robot.assert_called_with({'audio': 'ABQ='})
    elif finish == 'end':
        assert reason == 'end transcript'
    else:
        assert reason == 'idle timeout' and clock.monotonic.return_value == 197.0


@pytest.mark.parametrize('finish', ['completed', 'failed', 'stalled', 'stop'])
def test_hosted_web_search_wait_is_bounded_and_interruptible(monkeypatch, finish):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live

    backend = live.SESSION['delegation']['responses']
    assert {'type': 'web_search'} in backend['tools'] and backend['tool_choice'] == 'auto'
    ws, events, robot, clock = Mock(), Mock(), Mock(), Mock()
    ws.recv.return_value = '{"type":"session.started"}'
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'IDLE_SECONDS', 20.0)
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(live, 'time', clock)

    def event(kind, **body):
        return ws, dict(type='response.event', delegation_id='web', event=dict(type='response.' + kind, **body))

    def stream():
        yield event('created', response={'id': 'r'})
        yield event('output_item.added', item={'type': 'web_search_call'})
        clock.monotonic.return_value = 21.0
        yield event('web_search_call.searching')
        if finish == 'stop':
            yield ws, dict(type='session.input_transcript.delta', delta='Заверши разговор')
            clock.monotonic.return_value = 22.0
        elif finish == 'stalled':
            clock.monotonic.return_value = 41.0
        else:
            yield event('output_item.done', item={'type': 'web_search_call', 'status': finish})
            yield event(finish, response={'id': 'r'})
            clock.monotonic.return_value = 39.0
            yield None, {'audio': 'AAA='}
            clock.monotonic.return_value = 41.1
        yield None, {'audio': 'AAA='}
        pytest.fail('web search must not hold the session open indefinitely')

    events.get.side_effect = stream()
    reason = live.session(ws, events, robot, b'')
    assert reason == ('end transcript' if finish == 'stop' else 'idle timeout')
    robot.assert_not_called()


def test_web_result_cannot_request_local_tools_in_same_delegation():
    pytest.importorskip('websockets.sync.client')
    from live_voice import Calls

    calls, output, robot = Calls(), [], []
    for kind, body in [
        ('created', {'response': {'id': 'r'}}),
        ('output_item.done', {'item': {'type': 'web_search_call', 'status': 'completed'}}),
        ('completed', {'response': {'id': 'r'}}),
    ]:
        calls.event(
            dict(delegation_id='d', event=dict(type='response.' + kind, **body)), output.append, robot.append
        )
    assert not output
    delegate(calls, output, robot, 'ArmHello', {'intent': 'requested'})
    assert not delegate(calls, output, robot, 'end_dialog', {}, 'two')
    delegate(calls, output, robot, 'inspect_scene', {}, 'three')
    assert not robot
    delegate(calls, output, robot, 'inspect_scene', {}, 'four', 'new')
    assert robot == [{'snapshot': 'four'}]


@pytest.mark.parametrize(
    'text,age,expected',
    [
        ('Привет, Абу!', 0.2, False),
        ('Найди в интернете погоду в Москве', 0.2, False),
        ('Что нового в робототехнике?', 2.08, False),
        ('Почему ты не помахал?', 0.2, False),
        ('Абу, не маши рукой', 0.2, False),
        ('Помаши мне рукой', 2.08, False),
        ('Помаши мне рукой', 0.2, True),
        ('Абу, можешь помахать рукой?', 0.4, True),
    ],
)
def test_model_wave_needs_recent_matching_speech_after_previous_wave(monkeypatch, text, age, expected):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live

    clock = Mock()
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 17.0
    calls, output, robot = live.Calls(), [], []
    calls.last = 0.0  # Previous gesture completed, cooldown expired.
    item = dict(type='function_call', name='ArmHello', call_id='another', arguments='{"intent":"requested"}')
    for kind, body in [
        ('created', {'response': {'id': 'r'}}),
        ('output_item.done', {'item': item}),
        ('completed', {'response': {'id': 'r'}}),
    ]:
        calls.event(
            dict(delegation_id='new', event=dict(type='response.' + kind, **body)),
            output.append,
            robot.append,
            text,
            17.0 - age,
        )
    assert len(robot) == int(expected)
    if not expected:
        assert json.loads(output[0]['item']['output'])['status'] == 'rejected'


def test_web_blocks_wave_even_in_a_different_delegation():
    pytest.importorskip('websockets.sync.client')
    import time

    from live_voice import Calls

    calls, output, robot = Calls(), [], []

    def event(key, kind, **kwargs):
        calls.event(
            dict(delegation_id=key, event=dict(type='response.' + kind, **kwargs)),
            output.append,
            robot.append,
            'Помаши рукой',
            time.monotonic(),
        )

    event('web', 'created', response={'id': 'a'})
    event('web', 'web_search_call.searching')
    event('gesture', 'created', response={'id': 'b'})
    event(
        'gesture',
        'output_item.done',
        item=dict(type='function_call', name='ArmHello', call_id='wave', arguments='{"intent":"requested"}'),
    )
    event('gesture', 'completed', response={'id': 'b'})
    assert not robot and json.loads(output[0]['item']['output'])['status'] == 'rejected'


def test_vosk_wave_precedes_connection_and_survives_offline(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    from unittest.mock import Mock

    import live_voice as live

    bridge, gate, events = Mock(), Mock(), Mock()
    gate.feed.return_value = b'confirmed wake'
    events.get.side_effect = [(None, {'audio': 'ABQ='})] * 2 + [EOFError('done')]
    events.empty.return_value = True
    monkeypatch.setattr(live, 'queue', Mock(Queue=Mock(return_value=events)))
    monkeypatch.setattr(live, 'subprocess', Mock(Popen=Mock(return_value=bridge)))
    monkeypatch.setattr(live, 'threading', Mock())

    def offline(*args, **kwargs):
        # Even two rapid offline wakes must dispatch just one ROS command.
        messages = [json.loads(c.args[0]) for c in bridge.stdin.write.call_args_list if c.args[0].strip()]
        assert len(messages) == 1 and messages[0]['args'] == {'intent': 'greeting'}
        raise OSError('offline')

    monkeypatch.setattr(live, 'connect', Mock(side_effect=offline))
    with pytest.raises(EOFError, match='done'):
        live.listen([], '', gate)
    assert live.connect.call_count == 2
