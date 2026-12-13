# SO-ARM-101 на ROS 2 Humble

Абу следит за лицом с камеры на запястье, отвечает голосом и ведёт презентацию в браузере. По просьбе он может показать жест приветствия, описать кадр или найти информацию в интернете. Движение трекера имеет приоритет перед жестом.

![Архитектура SO-ARM-101](docs/architecture_soarm.svg)

[Снимок rqt_graph](docs/rqt_graph.png) · [Презентация](presentations/abu.pptx) · [Исходники нод](soarm_control/nodes) · [Интерфейсы ROS](soarm_interfaces)

## Первый запуск

Для Ubuntu 22.04 x86-64 с ROS 2 Humble Desktop, Python 3.10 и настроенным rosdep. Используйте терминал без активного Conda или другого ROS workspace. Этот клон можно собрать прямо из корня.

```bash
git clone --branch soarm101-ros2 https://github.com/AlexArutiunian/neurohumanoid_ROS.git
cd neurohumanoid_ROS
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-venv python3-pip python3-yaml \
  curl unzip pulseaudio-utils alsa-utils espeak-ng ffmpeg libreoffice-impress \
  poppler-utils fonts-liberation ros-humble-rqt-graph
rosdep install --from-paths soarm_interfaces soarm_control --ignore-src -y
bash tools/setup.bash
source tools/env.bash
ros2 launch soarm_control bringup.launch.py
```

[Установщик](tools/setup.bash) создаёт окружение в `local/venv`, проверяет контрольные суммы YuNet и Vosk, готовит голосовые уведомления и собирает оба пакета. Повторный запуск сохраняет настройки в `local/bringup.json`, `local/driver.yaml` и `local/voice.env`.

**При первом запуске моторы симулируются, микрофон и Live выключены.** Камера по умолчанию RealSense. Без камеры добавьте `camera:=false` в команду запуска. Откройте `http://localhost:8090/` для просмотра детекции или `http://localhost:8091/` для слайдов. Дождитесь адреса в терминале, пока LibreOffice готовит страницы.

Во втором терминале из корня клона выполните

```bash
source tools/env.bash
ros2 run soarm_control arm_console
```

В каждом новом терминале нужен `source tools/env.bash`. Окружение использует локальный ROS-домен 101, если `ROS_DOMAIN_ID` не задан. Выбирайте отдельный домен для каждого экземпляра системы.

## Подключение руки и голоса

1. Для реальной руки подготовьте калибровку, крепление и рабочие границы по [инструкции](docs/face-tracking.md#профиль-конкретной-руки). Сначала проверьте `local/driver.yaml` с `dry_run: true`. В `local/bringup.json` замените только имя `simulation.yaml` на `driver.yaml` в пути `driver_params`.
2. В `local/voice.env` задайте `OPENAI_API_KEY` для аккаунта с доступом к Live. В `local/bringup.json` установите `"voice": "true"`. Проверьте [микрофон и динамик](docs/integration.md#единый-запуск). Для работы с голосом нужен интернет.
3. После изменения профиля перезапустите `ros2 launch soarm_control bringup.launch.py`. Дождитесь `Offline Vosk` и скажите «Привет, Абу». Для остановки диалога скажите «Заканчиваем». Для проверки с симулятором можно включить только голос.

| В консоли руки | Действие после Enter |
| --- | --- |
| E | Разрешить слежение и жесты |
| G | Разрешить только жесты |
| H | Остановить движение с удержанием |
| R | После осмотра вернуть запястье при прерванном жесте |
| Q или Ctrl+C | Выйти с удержанием |

**При выходе приводы сохраняют удержание.** Закройте консоль руки перед остановкой launch. При `fault` проверьте причину перед повторным запуском. Система не проверяет столкновения и не заменяет аппаратную аварийную остановку.

## Граф работающей системы

[![Снимок активных топиков в rqt_graph](docs/rqt_graph.png)](docs/rqt_graph.png)

Снимок сделан при работающих девяти узлах, без открытой консоли оператора. Овалы обозначают ноды, прямоугольники — топики. Стрелки идут от издателя к подписчику. У действий видны каналы обратной связи и статуса. Вызовы сервисов показаны на схеме в начале страницы.

Чтобы увидеть свою систему, запустите `ros2 run rqt_graph rqt_graph` в том же окружении. Выберите **Nodes/Topics (active)**, снимите **Actions** в группе **Group** и нажмите обновление.

| Компонент | Где смотреть |
| --- | --- |
| Камера, YuNet и веб-просмотр | [Camera](soarm_control/nodes/camera_node.py), [FaceDetector](soarm_control/nodes/face_detector_node.py), [Preview](tools/wrist_preview.py), [настройка](docs/wrist-camera.md) |
| Трекинг и приводы | [LocoTracker](soarm_control/nodes/loco_tracker_node.py), [MotorDriver](soarm_control/nodes/motor_driver_node.py), [расчёты и обмен с моторами](soarm_control/utils) |
| Координация и приветствие | [MainLogic](soarm_control/nodes/main_logic_node.py), [ArmControl](soarm_control/nodes/arm_control_node.py), [арбитраж](docs/integration.md#приветствие) |
| Голос | [Duplex](soarm_control/nodes/duplex_node.py), [Live](tools/live_voice.py), [Vosk](tools/voice_gate.py) |
| Доклад | [Presentation](soarm_control/nodes/presentation_node.py), [экран](soarm_control/utils/slides.py), [озвучка и команды](tools/narration.py) |

## Проверка без оборудования

Запускайте тесты в свободном ROS-домене. Ключ API не требуется.

```bash
source tools/env.bash
ROS_DOMAIN_ID=106 local/venv/bin/python -m pytest -q -rs soarm_control/test
```

Для обычного colcon workspace можно оставить репозиторий в `src/` и собрать оба пакета через `colcon build --packages-select soarm_interfaces soarm_control`. Без [профиля запуска](docs/integration.md#единый-запуск) драйвер останется в `unconfigured`, камера, детектор и голосовой клиент будут выключены.

## Границы доступа

Запускайте узлы управления в доверенном ROS-окружении. Номер домена разделяет графы, но не проверяет права участников. Узел с доступом к сервисам драйвера может подавать команды. По умолчанию веб-просмотр камеры доступен только на localhost. Встроенной авторизации у просмотра нет.

До пробуждения Vosk обрабатывает звук локально. После «Привет, Абу» голосовой клиент передаёт в OpenAI фрагмент приветствия и последующий звук. По запросу агент может отправить снимок с камеры. Храните ключ API, индивидуальные калибровки и рабочие параметры оборудования за пределами репозитория.

## Показ слайдов

[Презентация Абу](presentations/abu.pptx) содержит 13 слайдов с заметками докладчика. Схема ROS 2 видна на слайдах 2–12. В [готовом профиле](config/bringup.example.json) веб-экран запускается автоматически. Для озвучки включите голос. На другом устройстве в локальной сети откройте `http://<IP робота>:8091/`. Нажмите «На весь экран» и в терминале введите `S` и Enter.

Во время доклада скажите «Перейди на второй слайд». Абу покажет его и будет ждать вопросов. «Продолжай доклад» возвращает к прерванному рассказу. «Заканчиваем» останавливает показ и закрывает голосовой сеанс.

Открытие страницы само по себе не запускает Live. При старте доклада Duplex передаёт микрофон и текст выступления в OpenAI без фразы пробуждения. Страница на порту 8091 доступна без пароля и показывает только текущий слайд. Используйте доверенную сеть.
