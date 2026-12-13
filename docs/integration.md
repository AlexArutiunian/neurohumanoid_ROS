# SO-ARM-101: интеграция ROS 2 Humble

Отдельная ветка для настольного манипулятора. G1, ходьба, RealSense, рукопожатие и Unitree SDK здесь не используются. Пакеты soarm_control и soarm_interfaces. MainLogic координирует команды, данные передаются напрямую.

## Ноды

- CameraNode: одна камера на запястье, V4L2 или опциональный RealSense RGB backend. /camera/wrist/image_raw (sensor_msgs/Image, bgr8, sensor QoS). /camera/get_snapshot (GetSnapshot) возвращает JPEG напрямую в Duplex. /camera/error сообщает ошибки. Указать правильный camera_device, проверить профиль.
- CV: внешний модуль, подписка на изображение. Публикует /cv/face_center (geometry_msgs/PointStamped): x и y нормализованы в [0,1] относительно кадра, z=0, header исходного кадра. При потере лица не выдавать старую цель как новую. Реальный трекер должен проверять свежесть и качество цели; текущая заглушка этого не делает. Доступен опциональный YuNet CV: см. wrist-camera.md.
- LocoTracker: название сохранено по роли, теперь это трекинг лица движением запястья, без ног и корпуса. Заглушка получает координаты, но не двигает руку.
- ArmControl: Action /arm_control/execute_motion, motion_name=wave_hand. Приветственный жест одной рукой, траектория пока не реализована. Заглушка не подключает моторы.
- Duplex: ROS-адаптер голосового движка. GPT Live, микрофон, динамик и обработка перебиваний остаются во внешней реализации.
- PresentationNode: состояние презентации, сценарий, переходы по слайдам. Реализована работа с JSON, не графический показ и не генерация речи.

## Управление движением

Duplex вызывает /main_logic/execute_tool (ExecuteTool, tool_name=wave_hand, arguments_json={"intent":"greeting"} или {"intent":"requested"}).
MainLogic запрашивает /loco/reserve_arm (ReserveArm). Реальный трекер сам решает, может ли остановить физическое движение и уступить управление; при отказе жест пропускается. При успехе резерв должен удерживаться до подтверждённого завершения жеста. Пока действует резерв, CV и обработка координат продолжаются, управляющие команды трекера запрещены. ArmControl повторно проверяет резерв с тем же ID. После simulated или completed MainLogic освобождает резерв. Неопределённый результат удерживает резерв до ручного подтверждения.

В текущих заглушках никто не посылает команды моторам. При подключении реальной руки заменить обе заглушки согласованно, проверять пределы суставов, безопасную рабочую область, свежесть цели, остановку и исключительный доступ к последовательному порту. Лучше один владелец порта/контроллер моторов, которому трекер и жесты передают цели. Не подключать реальный контроллер к заглушке резервирования.

## Презентация

Формат: JSON с массивом slides. Каждый слайд содержит title, необязательные text, notes, image (относительный путь к изображению). Пример presentations/example.json. Указать путь к файлу через deck:=. Файл загружается по start, а не по произвольному пути от модели.

Duplex отправляет через /main_logic/execute_tool с arguments_json={}:
presentation_start, presentation_next, presentation_previous, presentation_pause, presentation_resume, presentation_stop.
MainLogic вызывает /presentation/command (PresentationCommand). /presentation/get_context (std_srvs/Trigger) доступен Duplex напрямую: message содержит JSON с state, slide, total, content. /presentation/status (std_msgs/String, transient local) отдаёт тот же контекст для внешнего экрана. /presentation/error (std_msgs/String) сообщает ошибки.

Голосовой агент получает контекст после каждого успешного переключения, говорит по notes/text и вызывает next после окончания реплики. При вопросе агента пауза/продолжение организуются в голосовом движке. PresentationNode не управляет аудио, не считает озвучку завершённой и не открывает окно. Экранный адаптер подписывается на status и отображает title/text или image; он пока не реализован. Прямой импорт PPTX/PDF не реализован.

## Запуск

В чистом ROS 2 workspace (не использовать старый install от G1):

    source /opt/ros/humble/setup.bash
    colcon build --packages-select soarm_interfaces soarm_control
    source install/setup.bash
    ros2 launch soarm_control bringup.launch.py deck:="$(realpath presentations/example.json)"

По умолчанию запускаются MainLogic, Duplex-адаптер, LocoTracker и ArmControl (обе заглушки), PresentationNode. Камера и внешний CV опциональны:

    ros2 launch soarm_control bringup.launch.py camera:=true camera_device:=/dev/video0 deck:="$(realpath presentations/example.json)"

Параметры main_logic, camera, arm, tracker, duplex, presentation, cv принимают true/false. Для внешнего CV указать cv_package и cv_executable. Для остальных можно аналогично переопределять пакет и executable. Не запускать одновременно заглушку и реальный контроллер с теми же интерфейсами. Проверить список параметров через --show-args.

Проверка презентации напрямую:

    ros2 service call /presentation/command soarm_interfaces/srv/PresentationCommand "{command: start}"
    ros2 service call /presentation/get_context std_srvs/srv/Trigger "{}"
    ros2 service call /presentation/command soarm_interfaces/srv/PresentationCommand "{command: next}"

Проверка пути через MainLogic:

    ros2 action send_goal /main_logic/execute_tool soarm_interfaces/action/ExecuteTool "{call_id: pres-1, tool_name: presentation_start, arguments_json: '{}'}"

Это каркас для дальнейшей реализации. Физические движения, распознавание личности, GPT Live и экран в этой ветке не реализованы. Детекция лица и RGB-камера описаны ниже.

Дополнение: RGB-захват RealSense, бинарный поворот по положениям руки и детекция лиц YuNet
описаны в [wrist-camera.md](wrist-camera.md). CV публикует центр в системе повёрнутого
изображения; перед физическим управлением требуется обратное преобразование координат.
Моторные команды и голосовой движок по-прежнему не подключены.
