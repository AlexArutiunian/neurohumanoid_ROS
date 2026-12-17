"""Offline regression tests. No network API, physical microphone or motion."""

import base64
import json
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))


def page(revision, notes='Текст первого абзаца.\nТекст второго абзаца.'):
    return dict(revision=revision, ready=True, state='running', content=dict(title='Тема', notes=notes))


def test_narration_interrupted_mid_paragraph(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    import live_voice as live

    clock, ws, events = Mock(), Mock(), Mock()
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 0.0
    ws.recv.return_value = '{"type":"session.started"}'
    pcm = base64.b64encode(b'\x00\x10' * 16000).decode()
    bridge = []

    def stream():
        for t, text in [
            (0, 'Текст первого абзаца.'),
            (3, 'Текст второго'),
            (5, 'Камера на руке.'),
            (8, 'абзаца.'),
        ]:
            clock.monotonic.return_value = t
            yield ws, dict(type='session.output_transcript.delta', delta=text)
            yield ws, dict(type='session.output_audio.delta', delta=pcm)
            if t == 3:
                yield ws, dict(type='session.input_transcript.delta', delta='Где камера?')
                continue
            clock.monotonic.return_value = t + 2.0
            yield None, {'audio': 'AA=='}
            assert not any('narrated' in m for m in bridge)
            clock.monotonic.return_value = t + 2.9
            yield None, {'audio': 'AA=='}
        yield None, {'slide': dict(state='finished', ready=False)}

    events.get.side_effect = stream()
    assert live.session(ws, events, bridge.append, b'', page('a')) == 'presentation finished'
    sent = [json.loads(c.args[0]) for c in ws.send.call_args_list]
    assert sent[0]['session']['delegation'] == {'type': 'client'}
    prompts = [e['content'].splitlines()[-1] for e in sent if e['type'] == 'session.commentary.append']
    assert prompts == ['Текст первого абзаца.', 'Текст второго абзаца.', 'абзаца.']
    assert [m for m in bridge if 'audio' not in m] == [{'narrated': 'a'}]


def test_narration_waits_for_screen_and_ignores_duplicate_status():
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    talk.show(dict(page('a'), ready=False), sent.append, 0)
    talk.tick(60, 0, sent.append, bridge.append)
    assert not sent and not bridge
    for _ in range(2):
        talk.show(page('a', 'Тест.'), sent.append, 60)
    talk.spoken, talk.audible_seconds = 'Тест.', 0.5
    talk.tick(63, 61, sent.append, bridge.append)
    talk.tick(64, 61, sent.append, bridge.append)
    assert [e['type'] for e in sent] == ['session.thinking.append', 'session.commentary.append'] and bridge == [
        {'narrated': 'a'}
    ]


def test_silence_and_short_reply_do_not_turn_page():
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    talk.show(page('b'), sent.append, 0)
    talk.spoken, talk.audible_seconds = 'Хорошо!', 0.6
    talk.tick(5, 1, sent.append, bridge.append)
    assert not bridge and len(sent) == 2
    talk.tick(9, 1, sent.append, bridge.append)
    assert sent[-1]['type'] == 'session.instructions.append'
    talk.spoken += ' Сейчас обсудим первую часть.'
    talk.audible_seconds += 2.0
    talk.tick(14, 12, sent.append, bridge.append)
    assert not bridge and sent[-1]['content'] == 'Текст второго абзаца.'


@pytest.mark.parametrize('transcript', ['', 'Основание меняет направление, а два сгиба задают высоту.'])
def test_sixth_slide_without_literal_transcript(transcript):
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    notes = (
        'Если лицо оказалось сбоку, трекер рассчитывает поворот основания. '
        'Высоту кадра помогают менять локоть и запястье.'
    )
    talk.show(page('six', notes), sent.append, 0)
    talk.spoken, talk.audible_seconds = transcript, 3.8
    talk.tick(6, 5, sent.append, bridge.append)
    assert not bridge
    talk.tick(7, 5, sent.append, bridge.append)
    talk.tick(11, 5, sent.append, bridge.append)
    assert bridge == [{'narrated': 'six'}]
    assert len(sent) == 2


def test_paraphrase_and_echo_do_not_repeat_paragraph():
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    talk.show(page('rev', 'Я Абу. Камера следит за лицом и реагирует на голос.'), sent.append, 0)
    talk.audible_seconds = 2.0
    talk.spoken = 'Я Абу. Камера следит за лицом и реагирует на речь.'
    talk.interrupt(1, 'э')
    talk.interrupt(1, 'камера следит за лицом')
    talk.tick(4, 2, sent.append, bridge.append)
    assert bridge == [{'narrated': 'rev'}]
    assert len([e for e in sent if e['type'] == 'session.commentary.append']) == 1


def test_question_after_final_words_does_not_restart_slide():
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    talk.show(page('rev', 'Камера на руке.'), sent.append, 0)
    talk.audible_seconds, talk.spoken = 1.0, 'Камера на руке.'
    talk.interrupt(1, 'Почему именно там?')
    assert not bridge
    talk.audible_seconds, talk.spoken = 1.0, 'Так видно захват.'
    talk.tick(5, 3, sent.append, bridge.append)
    assert bridge == [{'narrated': 'rev'}]
    assert len(sent) == 2


def test_silent_server_is_prompted_without_resending_text():
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    talk.show(page('rev'), sent.append, 0)
    talk.tick(9, 0, sent.append, bridge.append)
    with pytest.raises(RuntimeError, match='no_narration'):
        talk.tick(18, 0, sent.append, bridge.append)
    assert sum(e['type'] == 'session.commentary.append' for e in sent) == 1
    assert not bridge


@pytest.mark.parametrize(
    'text,expected',
    [
        ('Абу, вернись на прошлый слайд, пожалуйста.', 'previous'),
        ('Можно вернуться к предыдущему слайду?', 'previous'),
        ('Покажи предыдущий слайд', 'previous'),
        ('На один слайд назад', 'previous'),
        ('Перейди на следующий слайд', 'next'),
        ('Абу, перейди на 2 слайд', 2),
        ('Вернись на 2-й', 2),
        ('Вернись ко второму слайду', 2),
        ('Покажи слайд номер два', 2),
        ('Слайд 13', 13),
        ('Покажи двенадцатый слайд', 12),
        ('Продолжай доклад', 'resume'),
        ('У меня есть вопрос.', 'discuss'),
        ('Подожди, у меня вопрос по этому слайду', 'discuss'),
        ('Абу, можно задать вопрос?', 'discuss'),
        ('Ты меня слышишь?', 'hearing'),
        ('У меня есть вопрос. Ты меня слышишь?', 'hearing'),
        ('Меня слышно?', 'hearing'),
        ('Если возникнет вопрос, задайте его вслух.', None),
        ('Что значит «у меня есть вопрос»?', None),
        ('У меня нет вопросов', None),
        ('Не переходи на второй слайд', None),
        ('Что на втором слайде?', None),
        ('А что на прошлом слайде?', None),
        ('Что значит «предыдущий слайд»?', None),
        ('Не возвращайся на прошлый слайд', None),
        ('Почему ты не вернулся на прошлый слайд?', None),
        ('Поверни руку назад', None),
    ],
)
def test_slide_request(text, expected):
    from narration import slide_command

    assert slide_command(text) == expected


def test_voice_previous_supersedes_narration_once(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    import live_voice as live

    clock, ws, events = Mock(), Mock(), Mock()
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 0.0
    ws.recv.return_value = '{"type":"session.started"}'
    bridge = []

    def stream():
        for part in ('Верни', 'сь на про', 'шлый слайд', '.'):
            yield ws, dict(type='session.input_transcript.delta', delta=part)
        assert not bridge
        clock.monotonic.return_value = 0.8
        yield None, {'audio': 'AA=='}
        yield ws, dict(type='session.output_audio.delta', delta='AAA=')
        clock.monotonic.return_value = 3.0
        yield None, {'slide': dict(page('b'), ready=False)}
        yield None, {'slide': page('b', 'Новый текст.')}
        yield None, {'slide': page('b', 'Новый текст.')}
        yield None, {'slide': dict(state='paused', ready=False)}

    events.get.side_effect = stream()
    assert live.session(ws, events, bridge.append, b'', page('a')) == 'presentation paused'
    assert bridge == [{'navigate': 'previous', 'revision': 'a'}]
    sent = [json.loads(c.args[0]) for c in ws.send.call_args_list]
    assert [e['content'] for e in sent if e['type'] == 'session.commentary.append'] == [
        'Текст первого абзаца.',
        'Новый текст.',
    ]


def test_review_waits_for_questions_and_resumes_at_bookmark():
    from narration import INVITATION, Narration

    talk, sent, bridge = Narration(), [], []
    original = dict(page('a'), slide=6)
    talk.show(original, sent.append, 0)
    talk.audible_seconds, talk.spoken = 1.0, 'Текст первого'
    talk.interrupt(1, 'Перейди на второй слайд')
    for number in (2, 3):
        talk.show(dict(page(str(number)), return_slide=6, slide=number), sent.append, 2)
        assert talk.review
        talk.tick(12, 2, sent.append, bridge.append)
        for question in ('Что за схема?', 'А дальше?'):
            talk.interrupt(13, question)
            talk.tick(16, 13, sent.append, bridge.append)
            assert talk.answering
            talk.spoken, talk.audible_seconds = 'Ответ.', 1.0
            talk.tick(24, 17, sent.append, bridge.append)
            assert not talk.answering
        assert not bridge
    talk.show(dict(original, revision='back'), sent.append, 25)
    assert [e['content'] for e in sent if e['type'] == 'session.commentary.append'] == [
        'Текст первого абзаца.',
        INVITATION,
        INVITATION,
        'абзаца.',
    ]


@pytest.mark.parametrize('review', [False, True])
def test_stop_overrides_next_paragraph(monkeypatch, review):
    pytest.importorskip('websockets.sync.client')
    import live_voice as live

    clock, ws, events = Mock(), Mock(), Mock()
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 0.0
    ws.recv.return_value = '{"type":"session.started"}'
    bridge = []

    def stream():
        yield ws, dict(type='session.output_transcript.delta', delta='Текст первого абзаца.')
        yield ws, dict(type='session.output_audio.delta', delta='ABA=')
        for part in ('Закан', 'чиваем', '.'):
            yield ws, dict(type='session.input_transcript.delta', delta=part)
        yield ws, dict(type='session.output_audio.delta', delta='ABA=')
        clock.monotonic.return_value = 3.0
        yield None, {'audio': 'AA=='}

    events.get.side_effect = stream()
    slide = dict(page('a'), slide=2, return_slide=5 if review else 0)
    assert live.session(ws, events, bridge.append, b'', slide) == 'end transcript'
    assert [e for e in bridge if 'audio' not in e] == [{'navigate': 'stop', 'revision': 'a'}]
    assert sum('audio' in e for e in bridge) == (0 if review else 1)
    prompts = [json.loads(c.args[0])['type'] for c in ws.send.call_args_list]
    assert prompts.count('session.commentary.append') == (0 if review else 1)


def test_review_timeout_pauses_without_reading(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    import live_voice as live

    clock, ws, events = Mock(), Mock(), Mock()
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 0.0
    ws.recv.return_value = '{"type":"session.started"}'
    bridge = []

    def stream():
        clock.monotonic.return_value = live.IDLE_SECONDS + 1
        yield None, {'audio': 'AA=='}

    events.get.side_effect = stream()
    slide = dict(page('q'), slide=2, return_slide=6)
    assert live.session(ws, events, bridge.append, b'', slide) == 'idle timeout'
    assert bridge == [{'navigate': 'pause', 'revision': 'q'}]
    assert all(json.loads(c.args[0])['type'] != 'session.commentary.append' for c in ws.send.call_args_list)


def test_review_question_while_loading_retries_once_in_same_session(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    import live_voice as live

    clock, ws, events = Mock(), Mock(), Mock()
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 0.0
    ws.recv.return_value = '{"type":"session.started"}'
    bridge = []
    review = dict(page('four'), slide=4, return_slide=5)

    def stream():
        yield None, {'slide': dict(review, ready=False)}
        yield ws, dict(type='session.input_transcript.delta', delta='А как работает поиск лица?')
        yield None, {'slide': review}
        yield ws, dict(type='session.delegation.created', delegation=dict(target='client', id='del_q'))
        for t in (1, 4, 8):
            clock.monotonic.return_value = t
            yield None, {'audio': 'AA=='}
        yield ws, dict(type='session.output_audio.delta', delta='ABA=')
        clock.monotonic.return_value = 10
        yield None, {'audio': 'AA=='}
        yield ws, dict(type='session.input_transcript.delta', delta='Продолжай доклад')
        clock.monotonic.return_value = 11
        yield None, {'audio': 'AA=='}
        yield None, {'slide': dict(page('resume'), slide=5)}
        yield None, {'slide': dict(state='paused', ready=False)}

    events.get.side_effect = stream()
    assert live.session(ws, events, bridge.append, b'', dict(page('five'), slide=5)) == 'presentation paused'
    sent = [json.loads(c.args[0]) for c in ws.send.call_args_list]
    assert sum(m['type'] == 'session.start' for m in sent) == 1
    assert [m['delegation_id'] for m in sent if m['type'] == 'session.instructions.append'] == ['del_q']
    assert bridge == [{'audio': 'ABA='}, {'navigate': 'resume', 'revision': 'four'}]


def test_prompt_answer_in_review_never_triggers_a_retry():
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    talk.show(dict(page('four'), slide=4, return_slide=5), sent.append, 0)
    talk.interrupt(1, 'Почему?')
    talk.audible_seconds = 1.0
    talk.tick(5, 2, sent.append, bridge.append)
    talk.tick(15, 2, sent.append, bridge.append)
    assert not bridge and [e['type'] for e in sent] == ['session.thinking.append']


def test_echo_then_real_question_and_spontaneous_continuation():
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    line = 'Я Абу. Вот как устроена камера на запястье.'
    talk.show(page('rev', line), sent.append, 0)
    for partial in ('Я Абу', 'вот как устро', 'угу да', 'э', 'если мы'):
        talk.interrupt(1, partial)
        assert not talk.answering
    talk.spoken, talk.audible_seconds = 'Я Абу.', 1.0
    talk.interrupt(2, 'Где камера?')
    assert talk.answering
    talk.spoken, talk.audible_seconds = 'На руке. ', 1.0
    talk.interrupt(3, 'Где камера у робота?')
    assert talk.spoken == 'На руке. '
    talk.transcribe('Вот как устроена камера на запястье.', 4)
    talk.tick(7, 5, sent.append, bridge.append)
    assert bridge == [{'narrated': 'rev'}] and len(sent) == 2


def test_repeated_output_stops_at_paragraph_boundary():
    from narration import Narration

    talk, sent, bridge = Narration(), [], []
    talk.show(page('a'), sent.append, 0)
    talk.audible_seconds = 2
    talk.transcribe('Текст первого абзаца. Текст первого абзаца.', 2)
    assert talk.repeating
    talk.tick(4, 2, sent.append, bridge.append)
    assert not talk.repeating and sent[-1]['content'] == 'Текст второго абзаца.'


def test_mic_discards_backlog_and_rejects_delayed_echo():
    pytest.importorskip('websockets.sync.client')
    import numpy as np
    from live_voice import PresentationMic

    rng = np.random.default_rng(42)
    speaker = rng.integers(-16000, 16000, size=6400, dtype=np.int16)
    mic, sent = PresentationMic(1), []
    mic.played(speaker)

    def feed(samples, timestamp):
        mic.push(dict(captured=timestamp, audio=base64.b64encode(samples).decode()), 1.01)
        mic.pump(1.01, sent.append)

    feed(speaker[:1280], 0.99)
    assert not sent
    feed(speaker[109:1389] // 4, 1)
    assert base64.b64decode(sent[0]['audio']) == bytes(2560)
    for _ in range(20):
        voice = rng.integers(-12000, 12000, size=1280, dtype=np.int16)
        feed(voice, 1.01)
    mic.pump(1.07, sent.append)
    assert len(sent) == 1
    mic.pump(1.10, sent.append)
    assert len(sent) == 2 and base64.b64decode(sent[1]['audio']) == voice.tobytes()
    feed(voice, 1.01)
    mic.pump(4, sent.append)
    assert len(sent) == 2


@pytest.mark.parametrize('pause', [False, True])
def test_one_rate_recovery_preserves_bookmark_and_respects_pause(monkeypatch, pause):
    pytest.importorskip('websockets.sync.client')
    import queue
    from contextlib import nullcontext

    import live_voice as live

    class Events(queue.Queue):
        def get(self, *args, **kwargs):
            if self.empty():
                raise EOFError('test complete')
            return super().get(*args, **kwargs)

    events, bridge, sent = Events(), Mock(), []
    events.put((None, {'slide': dict(page('a'), slide=4)}))

    def fail(ws, events, robot, greeting, slide, talk, calls):
        talk.show(slide, sent.append, 0)
        talk.spoken, talk.audible_seconds = 'Текст первого', 1.0
        raise RuntimeError('input_audio_rate_limit_exceeded')

    def during_wait(seconds):
        if pause:
            events.put((None, {'slide': dict(state='paused', ready=False)}))

    monkeypatch.setattr(live, 'queue', Mock(Queue=Mock(return_value=events)))
    monkeypatch.setattr(live, 'subprocess', Mock(Popen=Mock(return_value=bridge)))
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'connect', Mock(side_effect=lambda *a, **k: nullcontext(Mock())))
    monkeypatch.setattr(live, 'session', fail)
    monkeypatch.setattr(live, 'time', Mock(sleep=during_wait))
    with pytest.raises(EOFError, match='test complete'):
        live.listen([], '', Mock())
    prompts = [e['content'] for e in sent if e['type'] == 'session.commentary.append']
    assert prompts == ['Текст первого абзаца.'] + ([] if pause else ['абзаца.'])
    assert bridge.stdin.write.called == (not pause)


def test_continuous_mic_noise_does_not_block_advancement(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    import live_voice as live

    clock, ws, events = Mock(), Mock(), Mock()
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 0.0
    ws.recv.return_value = '{"type":"session.started"}'
    bridge = []
    line = 'Когда лицо близко к центру, трекер ждёт.'

    def stream():
        yield ws, dict(type='session.output_transcript.delta', delta=line)
        yield ws, dict(type='session.output_audio.delta', delta='ABA=')
        yield ws, dict(type='session.input_transcript.delta', delta='Когда лицо близк')
        for i in range(1, 15):
            clock.monotonic.return_value = i * 0.25
            yield ws, dict(type='session.input_transcript.delta', delta=' эм')
        yield None, {'slide': dict(state='finished', ready=False)}

    events.get.side_effect = stream()
    live.session(ws, events, bridge.append, b'', page('a', line))
    assert [e for e in bridge if 'narrated' in e] == [{'narrated': 'a'}]
    sent = [json.loads(c.args[0]) for c in ws.send.call_args_list]
    assert [e['type'] for e in sent] == ['session.start', 'session.thinking.append', 'session.commentary.append']


def test_back_to_diagram_invites_once_and_waits_for_a_real_answer():
    from narration import INVITATION, Narration

    talk, sent, bridge = Narration(), [], []
    notes = 'Овалы обозначают узлы. Прямоугольники обозначают каналы данных.'
    review = dict(page('diagram', notes), slide=2, return_slide=3)
    talk.show(dict(review, ready=False), sent.append, 0)
    talk.tick(2, 0, sent.append, bridge.append)
    assert not sent
    talk.show(review, sent.append, 2)
    talk.tick(2.8, 2, sent.append, bridge.append)
    talk.show(review, sent.append, 3)
    assert [m['content'] for m in sent if m['type'] == 'session.commentary.append'] == [INVITATION]
    assert all(notes not in m['content'] for m in sent)
    talk.transcribe(INVITATION, 4)
    talk.audible_seconds = 2
    talk.interrupt(4, INVITATION, sent.append)
    talk.tick(6, 4, sent.append, bridge.append)
    assert not talk.answering and not talk.inviting
    talk.interrupt(7, 'Что значат овалы?', sent.append)
    assert talk.answering and notes in sent[-1]['content'] and sent[-1]['type'] == 'session.thinking.append'
    talk.transcribe('Секунду...', 8)
    talk.audible_seconds = 0.8
    talk.tick(12, 8, sent.append, bridge.append)
    assert sent[-1]['type'] == 'session.instructions.append'
    talk.transcribe('Это узлы ROS.', 13)
    talk.audible_seconds = 1.5
    talk.tick(16, 14, sent.append, bridge.append)
    assert talk.review and not talk.answering and not bridge
    assert sum(m['type'] == 'session.commentary.append' for m in sent) == 1


def test_silent_answer_asks_for_clarification_once_without_resuming():
    from narration import CLARIFY, Narration

    talk, sent, bridge = Narration(), [], []
    talk.show(dict(page('two'), slide=2, return_slide=3), sent.append, 0)
    talk.interrupt(0.2, 'Как устроен граф?', sent.append)
    for t in (4, 10, 12, 16):
        talk.tick(t, 0, sent.append, bridge.append)
    assert [m['content'] for m in sent if m['type'] == 'session.commentary.append'] == [CLARIFY]
    assert talk.review and not talk.answering and not bridge


def test_request_to_speak_and_mic_check_hold_the_current_slide(monkeypatch):
    pytest.importorskip('websockets.sync.client')
    import live_voice as live
    from narration import HEARING, INVITATION

    clock, ws, events = Mock(), Mock(), Mock()
    monkeypatch.setattr(live, 'threading', Mock())
    monkeypatch.setattr(live, 'time', clock)
    clock.monotonic.return_value = 0.0
    ws.recv.return_value = '{"type":"session.started"}'
    bridge = []
    slide = dict(page('read'), slide=11, return_slide=0)

    def stream():
        yield ws, dict(type='session.output_transcript.delta', delta='Текст первого')
        yield ws, dict(type='session.output_audio.delta', delta='ABA=')
        for t, parts, revision in [
            (1, ('У меня', ' есть', ' вопрос.'), 'question'),
            (5, ('Ты меня', ' слышишь?'), 'check'),
        ]:
            clock.monotonic.return_value = t
            for part in parts:
                yield ws, dict(type='session.input_transcript.delta', delta=part)
            clock.monotonic.return_value = t + 0.8
            yield None, {'audio': 'AA=='}
            assert bridge[-1]['navigate'] == 11
            review = dict(slide, revision=revision, return_slide=11)
            yield None, {'slide': dict(review, ready=False)}
            yield None, {'slide': review}
            clock.monotonic.return_value = t + 1.6
            yield None, {'audio': 'AA=='}
            yield ws, dict(type='session.output_audio.delta', delta='ABA=')
        clock.monotonic.return_value = 12
        yield None, {'audio': 'AA=='}
        yield ws, dict(type='session.input_transcript.delta', delta='Как работает распознавание?')
        yield ws, dict(type='session.output_transcript.delta', delta='Локально.')
        yield ws, dict(type='session.output_audio.delta', delta='ABA=')
        clock.monotonic.return_value = 20
        yield None, {'audio': 'AA=='}
        yield None, {'audio': 'AA=='}
        assert not any('narrated' in m for m in bridge)
        yield ws, dict(type='session.input_transcript.delta', delta='Продолжай доклад')
        clock.monotonic.return_value = 21
        yield None, {'audio': 'AA=='}
        assert bridge[-1] == {'navigate': 'resume', 'revision': 'check'}
        yield None, {'slide': dict(slide, revision='resume')}
        yield None, {'slide': dict(state='paused', ready=False)}

    events.get.side_effect = stream()
    assert live.session(ws, events, bridge.append, b'', slide.copy()) == 'presentation paused'
    sent = [json.loads(c.args[0]) for c in ws.send.call_args_list]
    assert [m['content'] for m in sent if m['type'] == 'session.commentary.append'] == [
        'Текст первого абзаца.',
        INVITATION,
        HEARING,
        'абзаца.',
    ]
