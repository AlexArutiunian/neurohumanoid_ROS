"""One Live session, one visible slide and one paragraph at a time."""

import re
from difflib import SequenceMatcher

INVITATION = 'Что именно тебя интересует на этом слайде?'
HEARING = 'Да, слышу. Задавай вопрос.'
CLARIFY = 'Уточни, пожалуйста, вопрос по этому слайду.'

INSTRUCTIONS = (
    'Ты Абу. Веди доклад на русском. Каждый раз, когда приходит текст реплики в commentary, '
    'сразу произнеси его вслух дословно без вступлений и дополнений. Не жди слов от слушателя. '
    'Каждую реплику читай один раз. Не повторяй и не возобновляй текст сам. '
    'Игнорируй эхо своего голоса, шум и обрывки слов. Уступай слово при понятном обращении. '
    'Отвечай вслух на каждый его вопрос по текущему слайду, даже после перехода назад. '
    'Отвечай самостоятельно, без делегирования. Если данных мало, попроси уточнить. '
    '«У меня есть вопрос» и проверка слышимости останавливают доклад. Жди реплики ведущего. '
    'В режиме вопросов доклад остановлен. Никогда не зачитывай справку по слайду. '
    'После ответа жди вопроса или новой реплики. При командах навигации и завершения молчи. Не управляй роботом.'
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
    # A request for the floor is not the question itself.
    phrase = re.sub(r'^(?:погоди|подожди|секунду|постой) (?:абу )?', '', phrase)
    request = (
        r'(?:(?:у меня |есть у меня |у нас )?(?:есть )?(?:(?:один|небольшой|такой) )?вопрос'
        r'|(?:я )?(?:хочу |могу |хотел бы |хотела бы )?(?:тебе )?задать (?:тебе )?вопрос)'
    )
    hearing = r'(?:ты )?(?:меня (?:хорошо )?слышишь|слышишь (?:ли ты )?меня|меня (?:хорошо )?слышно)'
    if re.fullmatch(rf'(?:{request} )?{hearing}(?: или нет)?', phrase):
        return 'hearing'
    if (phrase != 'вопрос' or len(words(text)) > 1) and re.fullmatch(
        rf'{request}(?: по (?:этому )?слайду| к тебе)?', phrase
    ):
        return 'discuss'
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
        self.review = self.inviting = self.invite_due = False
        self.context = ''
        self.invitation = INVITATION
        self.number = None
        self.parts = []
        self.pending_question = False
        self.spoken = self.previous = ''
        self.audible_seconds = 0.0
        self.reconnected = False
        self.repeating = False
        self.answering = False
        self.delegation = None

    def show(self, slide, send, now):
        if slide['revision'] == self.revision:
            return
        if slide.get('return_slide') and not self.review and self.number and not self.answering:
            self.save_progress()
            self.audible_seconds = 0.0
        self.review = bool(slide.get('return_slide'))
        self.revision = slide['revision']
        self.waiting = not slide['ready']
        if self.waiting:
            self.revision = None
            return
        content = slide['content']
        script = content.get('notes') or content.get('text') or content['title']
        returning = self.number is not None and self.number == slide.get('slide')
        self.repeating = self.inviting = False
        self.invite_due = self.review and not self.pending_question
        self.answering = False
        self.spoken = ''
        self.audible_seconds = 0.0
        self.last = now
        title = content['title'] or 'Схема'
        context = content.get('text', '')[:300]
        if self.review:
            # Keep the notes out of the voice context until someone actually asks.
            self.context = (
                f'Справка по слайду {slide["slide"]} «{title}» для ответа своими словами: {script[:550]}'
            )
            context = 'Режим вопросов. Доклад на паузе. Жди вопроса, не пересказывай слайд.'
            print(f'Обсуждение слайда {slide["slide"]}. Возврат к слайду {slide["return_slide"]}.', flush=True)
        send(
            {
                'type': 'session.thinking.append',
                'delegation_id': None,
                'content': f'Текущий слайд «{title}». {context}',
            }
        )
        if self.review and self.pending_question:
            self.start_answer(now)
            self.ground_answer(send)
        self.pending_question = False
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
        self.retried = self.repeating = False
        self.answering = False
        self.spoken = ''
        self.audible_seconds = 0.0
        self.last = now
        print(f'Доклад: слайд {self.number}, осталось абзацев {len(self.parts)}', flush=True)
        send({'type': 'session.commentary.append', 'delegation_id': None, 'content': self.parts[0]})

    def transcribe(self, delta, now):
        self.spoken += delta
        if not delta.strip():
            return
        self.last = now
        if self.review or self.answering or not self.parts or not self.audible_seconds:
            return
        # The model can start a second reading even with only one prompt.
        target, said = words(self.parts[0]), words(self.spoken)
        prefix = target[:4]
        if prefix and said[: len(target)] == target and said[len(target) : len(target) + len(prefix)] == prefix:
            self.repeating = True

    def save_progress(self, *, after_answer=False):
        """Trim the spoken prefix. An answer alone must never consume the pending paragraph."""
        if not self.audible_seconds or not self.parts:
            return
        target, said = words(self.parts[0]), words(self.spoken)
        blocks = SequenceMatcher(None, target, said, autojunk=False).get_matching_blocks()[:-1]
        matched = sum(b.size for b in blocks)
        if after_answer:
            # Live sometimes continues on its own after answering.
            if not blocks or blocks[0].a or blocks[0].size < min(4, len(target)):
                return
            if len(target) < 4 and said[-len(target) :] != target:
                return
        if not after_answer and target and len(said) >= 0.85 * len(target):
            end = len(target)
        elif blocks and blocks[0].a <= 1 and matched >= min(2, len(target)):
            end = blocks[-1].a + blocks[-1].size
        elif not after_answer and said and self.audible_seconds >= 1.5:
            end = min(len(said), len(target))
        else:
            return
        if end == len(target):
            self.previous = self.parts.pop(0)
        else:
            start = list(re.finditer(r'\w+', self.parts[0]))[end].start()
            self.previous = self.parts[0][:start]
            self.parts[0] = self.parts[0][start:]

    def checkpoint(self):
        if not self.review and not self.waiting:
            self.save_progress(after_answer=self.answering)
        self.revision = None
        self.waiting = True
        self.pending_question = False
        self.audible_seconds = 0.0

    def interrupt(self, now, text, send=None):
        """Return whether this input should delay the next paragraph."""
        heard = [word for word in words(text) if not re.fullmatch(r'э+м*|м+|угу', word)]
        if slide_command(text) is not None:
            return True
        if not heard:
            return False
        # A partial transcript is not a new question. Check the script too, since
        # the microphone transcript can arrive before the corresponding output.
        phrase = ' '.join(heard)
        if self.review:
            # Partial navigation and speaker echo must not open the answer channel.
            if len(heard) == 1 and '?' not in text:
                return False
            if '?' not in text and re.match(r'^(?:абу )?(?:верни|перей|продолж|покажи|переключ|слайд)', phrase):
                return False
            if len(heard) > 1 and any(
                ' '.join(words(line)).startswith(phrase) for line in (INVITATION, HEARING, CLARIFY)
            ):
                return False
        else:
            reference = ' '.join(words(' '.join([self.previous, *self.parts, self.spoken])))
            if f' {phrase}' in f' {reference}' and not (len(heard) == 1 and '?' in text):
                return False
            if len(heard) == 1 and '?' not in text:
                return False
            if '?' not in text and not re.search(
                r'\b(абу|почему|зачем|кто|что|как|где|когда|како[йеяю]|какие|сколько|куда|откуда|'
                r'объясни|расскажи|поясни|погоди|подожди|вопрос|уточни|можно|можешь)\b',
                phrase,
            ):
                return False
        if self.waiting:
            self.pending_question = True
        elif not self.answering:
            if not self.review:
                self.save_progress()
            self.start_answer(now)
            if self.review and send:
                self.ground_answer(send)
        return True

    def ground_answer(self, send):
        send({'type': 'session.thinking.append', 'delegation_id': self.delegation, 'content': self.context})

    def start_answer(self, now):
        self.delegation = None
        self.waiting = False
        self.retried = self.repeating = False
        self.inviting = self.invite_due = False
        self.answering = True
        self.spoken = ''
        self.audible_seconds = 0.0
        self.last = now

    def tick(self, now, playback, send, robot):
        if self.waiting:
            return
        quiet = now - max(self.last, playback)
        if self.invite_due and quiet >= 0.65:
            self.invite_due = False
            self.inviting = True
            self.last = now
            send({'type': 'session.commentary.append', 'delegation_id': None, 'content': self.invitation})
            self.invitation = INVITATION
            return
        if quiet < 1.5:
            return
        if self.review:
            # A brief hesitation is not an answer to the question.
            if (
                self.answering
                and self.audible_seconds
                and re.fullmatch(
                    r'(?:сейчас|секунду|так|хм|эм|давай посмотрим|сейчас посмотрю|одну секунду)',
                    ' '.join(words(self.spoken)),
                )
            ):
                self.audible_seconds = 0.0
            if self.audible_seconds or (self.inviting and quiet >= 5):
                self.answering = self.inviting = False
            elif self.answering and not self.retried and quiet >= 3:
                self.retried = True
                self.last = now
                print('Ответ не прозвучал. Запрашиваю ответ по текущему слайду.', flush=True)
                send(
                    {
                        'type': 'session.instructions.append',
                        'delegation_id': self.delegation,
                        'content': 'Сейчас кратко ответь вслух на последний вопрос по слайду своими словами. '
                        'Если вопрос непонятен, попроси уточнить. Дождись следующего вопроса.',
                    }
                )
            elif self.answering and self.retried and quiet >= 5:
                self.answering = False
                self.inviting = True
                self.last = now
                send({'type': 'session.commentary.append', 'delegation_id': self.delegation, 'content': CLARIFY})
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
        if self.answering and not self.audible_seconds and self.retried and now - self.last >= 5:
            # A spurious interruption must not stop the entire talk.
            self.answering = False
            if self.parts:
                self.read(send, now)
            return
        if not self.audible_seconds or short_reply:
            if now - self.last < (3 if self.answering else 8):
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
        if self.answering:
            self.save_progress(after_answer=True)
        else:
            self.previous = self.parts.pop(0)
        if self.parts:
            self.read(send, now)
        else:
            self.waiting = True
            robot({'narrated': self.revision})
