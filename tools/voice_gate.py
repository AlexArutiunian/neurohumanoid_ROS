"""Offline phrase detector. No network or audio recording."""

import json
import re
from collections import deque


class WakePhrase:
    def __init__(self, path):
        import vosk

        vosk.SetLogLevel(-1)
        model = vosk.Model(path)
        if any(model.vosk_model_find_word(w) < 0 for w in ('привет', 'абу')):
            raise ValueError('The Vosk model must contain both привет and абу')
        grammar = [
            'привет абу',
            'привет как дела',
            'привет друг',
            'привет всем',
            'привет кекс',
            'привет алиса',
            'привет а вы',
            '[unk]',
        ]
        self.rec = vosk.KaldiRecognizer(model, 16000, json.dumps(grammar, ensure_ascii=False))
        self.rec.SetWords(True)
        self.samples = 0
        self.frames = deque(maxlen=50)  # 4 seconds of 80 ms PCM blocks, RAM only

    def feed(self, pcm):
        self.samples += len(pcm) // 2
        self.frames.append(pcm)
        if not self.rec.AcceptWaveform(pcm):
            return
        result = json.loads(self.rec.Result())
        words = result.get('result', [])
        if (
            result.get('text') != 'привет абу'
            or len(words) != 2
            or min(w['conf'] for w in words) < 0.88
            or words[1]['start'] - words[0]['end'] > 0.55
        ):
            return
        # Only replay the confirmed greeting, never the preceding ambient audio.
        clip = b''.join(self.frames)
        self.frames.clear()
        origin = self.samples - len(clip) // 2
        start = round(words[0]['start'] * 16000) - origin
        end = round(words[1]['end'] * 16000) - origin
        if 0 <= start < end <= len(clip) // 2:
            return clip[2 * start : 2 * end]


def contradicts_end(text):
    return bool(
        re.search(
            r'["«»“”]|\b(?:не (?:надо |нужно |будем )?(?:заканч|заверш|прекра|отключ)\w*|'
            r'продолж\w*|передумал[аи]?|скажи|повтори|произнеси|переведи|перевести|сказать|'
            r'прочти|прочитай|написано|надпис\w*|процитируй|объясни|фраз\w*|цитат\w*|что значит|как сказать)\b',
            text,
            re.I,
        )
    )


def end_request(text):
    if contradicts_end(text):
        return False
    # Keep the last sentence separate from previous turns delivered in one burst.
    tail = re.split(r'[.!?;]+\s*', text.strip().rstrip('.!?;'))[-1]
    if '?' in text[-2:] and not re.search(r'\b(?:можешь|можете|можно|мог|могли)\b', tail, re.I):
        return False
    words = ' '.join(re.findall(r'\w+', tail.casefold().replace('ё', 'е')))
    return bool(
        re.fullmatch(
            r'(?:(?:абу|спасибо|ладно|давай(?:те)?|ну|все|хорошо|тогда|пожалуйста|так) )*'
            r'(?:(?:(?:(?:ты |вы )?(?:можешь|можете)|можно|(?:ты |вы )?(?:не )?мог(?:ли)? бы(?: ты| вы)?|'
            r'я (?:хочу|прошу)) (?:пожалуйста )?)?'
            r'(?:завершаем|заверши(?:те|м|ть)?|завершай(?:те)?|закончим|закончи(?:те|ть)?|'
            r'заканчивай(?:те)?|заканчиваем|прекрати(?:те|ть)?) (?:пожалуйста )?'
            r'(?:(?:наш|нашу|этот|эту|текущий|текущую) )?(?:общение|разговор|диалог|беседу|сеанс|презентацию|доклад|выступление)|'
            r'(?:на этом )?(?:заканчиваем|завершаем|закончим|заканчивай|завершай)|'
            r'пока(?: пока)?|до свидания|до встречи|на сегодня (?:все|хватит)|на этом (?:закончим|остановимся)|'
            r'закругляемся|закруглимся|попрощаемся|(?:перейди|вернись|возвращайся) в (?:режим ожидания|ожидание))'
            r'(?: (?:абу|спасибо|пожалуйста|на этом|пока|до встречи))*',
            words,
        )
    )


def wave_request(text):
    """Only a standalone request, never a quote or discussion of the gesture."""
    if any(c in text for c in '"«»“”'):
        return False
    words = ' '.join(re.findall(r'\w+', text.casefold()))
    return bool(
        re.fullmatch(
            r'(?:(?:абу|давай|ну|пожалуйста) )*(?:помаши|помахай|помашите|помахайте|махни|'
            r'(?:(?:ты |вы )?може(?:шь|те)|прошу тебя) (?:пожалуйста )?(?:помахать|махнуть))'
            r'(?: (?:мне|нам|рукой|ручкой|еще раз|ещё раз|пожалуйста|абу))*',
            words,
        )
    )


def wave_intent(text):
    if wave_request(text):
        return 'requested'
    if re.fullmatch(r'(?:привет|здравствуй|здравствуйте)[, ]+абу[.!]*', text.strip(), re.I):
        return 'greeting'
