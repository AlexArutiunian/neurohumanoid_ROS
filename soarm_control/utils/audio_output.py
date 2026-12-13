"""Optional local speaker setup. Device names are supplied by the deployment."""

import os
import subprocess


def configure_output(sink):
    volume = os.getenv('ABU_OUTPUT_VOLUME')
    if volume is None:
        return
    percent = int(volume)
    if not 0 <= percent <= 100:
        raise ValueError('ABU_OUTPUT_VOLUME must be 0..100')
    card = os.getenv('ABU_ALSA_CARD')
    control = os.getenv('ABU_ALSA_CONTROL')
    if bool(card) != bool(control):
        raise ValueError('Set both ABU_ALSA_CARD and ABU_ALSA_CONTROL')
    commands = []
    if card:
        commands.append(['amixer', '-q', '-c', card, 'set', control, '0dB'])
    physical = os.getenv('ABU_PHYSICAL_SINK', '@DEFAULT_SINK@')
    for device in dict.fromkeys((physical, sink)):
        commands.extend(
            [
                ['pactl', 'set-sink-volume', device, f'{percent}%'],
                ['pactl', 'set-sink-mute', device, '0'],
            ]
        )
    for command in commands:
        subprocess.run(command, check=True, timeout=3, stdout=subprocess.DEVNULL)
