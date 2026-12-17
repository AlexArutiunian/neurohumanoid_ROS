#!/usr/bin/env bash
# Run from a clean ROS 2 Humble terminal. No sudo, motor or audio access.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
mkdir -p local/models local/prompts
touch local/COLCON_IGNORE
/usr/bin/python3 -m venv --system-site-packages local/venv
export PYTHONNOUSERSITE=1
local/venv/bin/python -m pip install -r requirements.txt

fetch_model() {
    local path="local/models/$1" hash=$2 url=$3
    if [[ ! -f "$path" ]]; then
        curl --fail --location --retry 3 --output "$path.part" "$url"
        echo "$hash  $path.part" | sha256sum --check
        mv "$path.part" "$path"
    fi
    echo "$hash  $path" | sha256sum --check
}

fetch_model face_detection_yunet_2023mar.onnx \
    8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4 \
    https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx
fetch_model palm_detection_mediapipe_2023feb.onnx 78ff51c38496b7fc8b8ebdb6cc8c1abb02fa6c38427c6848254cdaba57fcce7c \
    https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/palm_detection_mediapipe/palm_detection_mediapipe_2023feb.onnx
fetch_model handpose_estimation_mediapipe_2023feb.onnx db0898ae717b76b075d9bf563af315b29562e11f8df5027a1ef07b02bef6d81c \
    https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/handpose_estimation_mediapipe/handpose_estimation_mediapipe_2023feb.onnx
fetch_model vosk-model-small-ru-0.22.zip \
    961d5ff98a17f4aa6de69864d0aa71fa5bac682301d2b5d17a3f24c5c99a46d4 \
    https://alphacephei.com/vosk/models/vosk-model-small-ru-0.22.zip
unzip -qo local/models/vosk-model-small-ru-0.22.zip -d local/models

# Generate the same short offline alerts even on a host without a cloud account.
while read -r name phrase; do
    file="local/prompts/$name.wav"
    if [[ ! -f "$file" ]]; then
        espeak-ng -v ru -s 155 --stdout "$phrase" | ffmpeg -loglevel error -y -i pipe:0 -ar 16000 -ac 1 "$file.tmp.wav"
        mv "$file.tmp.wav" "$file"
    fi
done <<'PROMPTS'
goodbye До встречи!
cooling Привод нагрелся. Жду охлаждения.
resuming Привод остыл. Продолжаю.
fault Движение остановлено. Проверьте руку.
driver_disabled Управление рукой выключено.
tracking_priority Сейчас я слежу за лицом.
failed Не удалось выполнить жест.
PROMPTS

local/venv/bin/python - <<'PY'
import json
from pathlib import Path
import yaml

folder = Path('local').resolve()
for name in ('bringup.json', 'driver.yaml', 'voice.env'):
    target = folder / name
    if target.exists():
        continue
    example = name.replace('.', '.example.') if name != 'voice.env' else 'voice.env.example'
    template = (Path('config') / example).read_text()
    target.touch(mode=0o600)
    target.write_text(template.replace('@LOCAL@', str(folder)))

# Simulated encoders have no real homing offsets, port or persistent recovery state.
names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
cal = folder / 'simulation.json'
cal.write_text(json.dumps({n: dict(id=i, range_min=100, range_max=4000) for i, n in enumerate(names, 1)}))
joints = [names[0], names[2], names[3]]
limits = folder / 'simulation-limits.json'
limits.write_text(json.dumps({n: [200, 3900] for n in joints}))
params = dict(dry_run=True, calibration_file=str(cal), tracking_joints=joints,
              range_mode='operating', operating_limits_file=str(limits),
              mount_file=str(Path('config/wrist_mount.example.json').resolve()),
              allow_arm_hello=True, fast_arm_hello=True)
(folder / 'simulation.yaml').write_text(yaml.safe_dump({'motor_driver': {'ros__parameters': params}}))
PY

colcon build --base-paths soarm_interfaces soarm_control --packages-select soarm_interfaces soarm_control
echo 'source tools/env.bash'
echo 'ros2 launch soarm_control bringup.launch.py'
