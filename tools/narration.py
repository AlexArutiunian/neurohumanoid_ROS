"""One Live session, one visible slide and one paragraph at a time."""

import re
from difflib import SequenceMatcher

INSTRUCTIONS = (
    'Ты Абу. Веди доклад на русском. Каждый раз, когда приходит текст реплики в commentary, '
    'сразу произнеси его вслух дословно без вступлений и дополнений. Не жди слов от слушателя. '
    'Закончив реплику, жди следующую. Если слушатель заговорил, уступи ему слово, '
    'кратко ответь на вопрос и подожди следующего текста. На просьбу переключить слайд или завершить доклад молчи, команду выполнит программа. Не управляй роботом.'
)


def words(text):
    return re.findall(r'\w+', text.lower().replace('ё', 'е'))


NUMBERS = {
    form: n
    for n, forms in enumerate(
        (
            'один первый первому',
            'два второй второму',
            'три третий третьему',
            'четыре четвертый четвертому',
            'пять пятый пятому',
            'шесть шестой шестому',
            'семь седьмой седьмому',
            'восемь восьмой восьмому',
            'девять девятый девятому',
            'десять десятый десятому',
            'одиннадцать одиннадцатый одиннадцатому',
            'двенадцать двенадцатый двенадцатому',
            'тринадцать тринадцатый тринадцатому',
        ),
        1,
    )
    for form in forms.split()
}


def slide_command(text):
    """Match a complete request, never a mention of another slide in a question."""
    if any(c in text for c in '"«»“”'):
        return None
    phrase = ' '.join(words(text))
    phrase = re.sub(r'^(?:(?:абу|ну|давай|пожалуйста|можешь|можно|ты) )+', '', phrase)
    phrase = re.sub(r'(?: (?:пожалуйста|абу))+$', '', phrase)
    phrase, verb = re.subn(
        r'^(?:вернись|верни|вернуться|вернемся|возвращайся|покажи|показать|перейди|перейти|'
        r'переключи(?:сь)?|переключить|перелистни|открой|листни)(?: нас| мне)? ',
        '',
        phrase,
    )
    if re.fullmatch(
        r'(?:продолжай|продолжим|продолжи|возобнови)(?: доклад| презентацию| выступление| рассказ)?', phrase
    ):
        return 'resume'
    phrase = re.sub(r'\b([0-9]+) ?(?:й|ой|ый|ий|му|ому|ему)\b', r'\1', phrase)
    number = re.fullmatch(r'(?:(?:на|ко?) )?(?:(\w+) слайду?|слайду? (?:номер )?(\w+))', phrase)
    if not number and verb:
        number = re.fullmatch(r'(?:на|ко?) (\w+)', phrase)
    if number:
        token = next(word for word in number.groups() if word)
        if token.isdecimal() and len(token) <= 6:
            return int(token)
        if token in NUMBERS:
            return NUMBERS[token]
    if phrase == 'назад':
        return 'previous'
    if re.fullmatch(
        r'(?:(?:на |к )?(?:предыдущий|прошлый|предыдущему|прошлому) слайд(?:у)?|(?:на )?(?:один )?слайд назад|назад на (?:один )?слайд)',
        phrase,
    ):
        return 'previous'
    if re.fullmatch(r'(?:(?:на |к )?(?:следующий|следующему) слайд(?:у)?|(?:на )?(?:один )?слайд вперед)', phrase):
        return 'next'
    return None


class Narration:
    def __init__(self):
        self.revision = None
        self.waiting = True
        self.review = False
        self.number = None
        self.parts = []

    def show(self, slide, send, now):
        if slide['revision'] == self.revision:
            return
        if slide.get('return_slide') and not self.review and self.number and not self.answering:
            self.save_progress()
            self.audible_seconds = 0.0
        self.revision = slide['revision']
        self.waiting = not slide['ready']
        if self.waiting:
            self.revision = None
            return
        content = slide['content']
        script = content.get('notes') or content.get('text') or content['title']
        returning = self.review and self.number is not None and self.number == slide.get('slide')
        self.review = bool(slide.get('return_slide'))
        self.answering = False
        self.spoken = ''
        self.audible_seconds = 0.0
        self.last = now
        title = content['title'] or 'Схема'
        context = content.get('text', '')[:300]
        if self.review:
            context += f' Режим вопросов. Молчи до вопроса, не пересказывай слайд. Заметки: {script[:550]}'
        send(
            {
                'type': 'session.thinking.append',
                'delegation_id': None,
                'content': f'Текущий слайд «{title}». {context}',
            }
        )
        if self.review:
            return
        self.number = slide.get('slide')
        if not returning:
            self.parts = [line.strip() for line in script.splitlines() if line.strip()]
            if not self.parts:
                raise RuntimeError('missing_notes')
        if self.parts:
            self.read(send, now)

    def read(self, send, now):
        self.retried = False
        self.answering = False
        self.spoken = ''
        self.audible_seconds = 0.0
        self.last = now
        send({'type': 'session.commentary.append', 'delegation_id': None, 'content': self.parts[0]})

    def save_progress(self):
        """Use word alignment only to find the resume point after a question."""
        if not self.audible_seconds or not self.parts:
            return
        target, said = words(self.parts[0]), words(self.spoken)
        blocks = SequenceMatcher(None, target, said, autojunk=False).get_matching_blocks()[:-1]
        if target and len(said) >= 0.85 * len(target):
            self.parts.pop(0)
        elif blocks and blocks[0].a <= 1 and sum(b.size for b in blocks) >= 2:
            end = blocks[-1].a + blocks[-1].size
            if end == len(target):
                self.parts.pop(0)
            else:
                start = list(re.finditer(r'\w+', self.parts[0]))[end].start()
                self.parts[0] = self.parts[0][start:]

    def interrupt(self, now, text):
        heard = words(text)
        if self.waiting or not heard:
            return
        if self.review:
            self.start_answer(now)
            return
        if not self.answering:
            # Partial transcripts include fillers and fragments of the speaker's own audio.
            if len(heard) == 1 and '?' not in text and heard[0] not in ('почему', 'как', 'зачем', 'стоп', 'назад'):
                return
            if ' '.join(heard) in ' '.join(words(self.spoken)):
                return
            self.save_progress()
        self.start_answer(now)

    def start_answer(self, now):
        self.waiting = False
        self.retried = False
        self.answering = True
        self.spoken = ''
        self.audible_seconds = 0.0
        self.last = now

    def tick(self, now, playback, send, robot):
        if self.waiting or now - max(self.last, playback) < 1.5:
            return
        if self.review:
            if self.audible_seconds:
                self.answering = False
            return
        if not self.parts and not self.answering:
            self.waiting = True
            robot({'narrated': self.revision})
            return
        # A spoken paragraph may be paraphrased or have no transcript. A brief
        # acknowledgement alone must not advance a slide with a longer script.
        short_reply = (
            not self.answering
            and self.audible_seconds < 1.5
            and len(words(self.spoken)) < 3
            and words(self.spoken) != words(self.parts[0])
        )
        if not self.audible_seconds or short_reply:
            if now - self.last < 8:
                return
            if self.retried:
                raise RuntimeError('no_narration')
            self.retried = True
            self.last = now
            send(
                {
                    'type': 'session.instructions.append',
                    'delegation_id': None,
                    'content': 'Произнеси ожидающую реплику сейчас.'
                    if not self.answering
                    else 'Ответь на вопрос слушателя.',
                }
            )
            return
        if not self.answering:
            self.parts.pop(0)
        if self.parts:
            self.read(send, now)
        else:
            self.waiting = True
            robot({'narrated': self.revision})
