# Интеграция ROS 2 Humble

Duplex -> MainLogic -> ArmControl. Результат возвращается обратно по Action.

## Duplex

Содержательная часть: https://github.com/SupSun13/g1-g1_keks_live

Сергей сохраняет существующие аудиопотоки, эхоподавление, GPT Live и обработку диалога.
Вместо запуска ros_wave.sh обработчик wave_hand вызывает DuplexNode.request_tool(call_id, 'wave_hand', args).
Метод возвращает Future: проверять done() и result() в существующем цикле dispatch, не блокировать аудио.
Для ROS executor нужен отдельный поток или процесс; Python-окружение голоса и Humble нужно проверить на совместимость.
Если нужен отдельный процесс, использовать тот же Action через адаптер.
В Duplex нет arm_sdk, LocoSDK, прямых вызовов /api/arm/request и запуска движений.
end_dialog остаётся локальной функцией. inspect_scene пока не интегрирован.

## ArmControl

Штатный жест из ros_wave.py Сергея: /api/arm/request, API 7106, data=25 (wave_under_head).
Ответ /api/arm/response сопоставляется по ID запроса. accepted значит принят контроллером, а не физически завершён.
Повторная отправка при таймауте запрещена. Отмена пока не поддерживается.

## Приоритет

Трекинг в приоритете. MainLogic не выключает и не приостанавливает его.
Если трекер занят, жест отклоняется. Пока нет подтверждения конца штатного жеста,
на реальном роботе автоматическое приветственное махание пропускается.
Явная просьба может получить резерв только у свободного трекера.
При accepted или неопределённом результате резерв не освобождается автоматически:
оператор должен проверить состояние и вызвать /main_logic/confirm_motion_finished.
Это временное ограничение до появления достоверного сигнала завершения.

Максиму: https://github.com/Nepike/mipt-unitree-tracking

Добавить /loco/reserve_arm (g1_interfaces/srv/ReserveArm). При acquire:
- отказать, если трекинг активен или ещё удерживает arm_sdk или выполняет поворот ногами;
- иначе зарезервировать управление под reservation_id;
- повторный acquire с тем же ID идемпотентен;
- не начинать физический трекинг до release с тем же ID.
Проверка и захват должны быть атомарными с циклом управления трекера.
Не менять enabled и не останавливать текущий трекинг ради приветствия.
Обработку перезапуска, аварийного освобождения и подтверждения завершения нужно согласовать перед испытанием.
MockTrackerNode только имитирует этот контракт. Не использовать его на физическом роботе.

## Проверка без робота

В корне репозитория:

    source /opt/ros/humble/setup.bash
    colcon build
    source install/setup.bash
    ros2 launch g1_control bringup.launch.py

В другом терминале после source:

    ros2 service call /duplex/test_wave std_srvs/srv/Trigger "{}"
    ros2 service call /loco/mock_tracking std_srvs/srv/SetBool "{data: true}"
    ros2 service call /duplex/test_wave std_srvs/srv/Trigger "{}"

Первый запрос должен вернуть simulated в логе Duplex. Дождаться результата перед включением mock_tracking.
Второй запрос должен вернуть tracking_priority; трекинг остаётся активным.
Для возврата mock-трекера в idle:

    ros2 service call /loco/mock_tracking std_srvs/srv/SetBool "{data: false}"

Реальный режим ArmControl требует установленного unitree_api, настроенного DDS и настоящего
сервиса резервирования трекера. Не запускать его вместе со старым скриптом махания или mock_tracker.
Параметр dry_run должен быть согласован у MainLogic и ArmControl.
ROS 2 не является границей авторизации: резервирование защищает согласованные ноды,
но не сторонние DDS-публикаторы. Перед работой на роботе проверить все источники команд.

## Структура пакета

В `g1_control/nodes/` файлы с суффиксом `_node.py` содержат ROS 2-ноды, а не полные проекты участников. `duplex_node.py` - адаптер голосового проекта Сергея; `main_logic_node.py` - координатор; `arm_control_node.py` - контроллер жестов; `mock_tracker_node.py` - тестовая имитация. `g1_control/utils/` содержит вспомогательные модули `common.py` и `priority.py`. Имена ROS 2-топиков, сервисов, actions и нод сохраняются.
