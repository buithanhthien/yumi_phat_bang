"""Nghia cua cac trang thai dock_node, dung chung cho cua so docking va giao dien robot_ui."""

STATES = {'IDLE': 'Sẵn sàng', 'NAVIGATE': 'Nav2 đang đưa xe tới pre-dock',
          'SEARCH': 'Đang tìm tag', 'FACE': 'Đang quay đuôi vào tường',
          'REVERSE': 'Đang lùi vào dock', 'WAIT': 'Đang chờ vật cản rời đi',
          'ALIGN': 'Đang cân góc và kiểm tra',
          'DOCKED': 'Đã dock', 'FAILED': 'Không dock được', 'CANCELLED': 'Đã hủy'}
RESTING = ('IDLE', 'DOCKED', 'FAILED', 'CANCELLED')     # xe khong chay theo lenh docking
LEDS = (('DOCKED', '#2ecc71', 'đã dock'), ('WAIT', '#f2c230', 'chưa dock'),
        ('FAILED', '#a0602c', 'không dock được'))


def lit_led(state):
    """Den nao sang ung voi trang thai cua dock_node."""
    return state if state in ('DOCKED', 'FAILED') else 'WAIT'


def describe(status):
    """(chu hien canh den, dong nhat ky) cua mot ban tin /dock/status. Khong co gi de ghi thi dong rong."""
    state, text = status['state'], status['text']
    tries = f'Lần {status["attempt"]}/{status["max_attempts"]}. ' if status['attempt'] else ''
    name = f'{tries}{STATES.get(state, state)}'
    shown = f'{name}\n{text}' if text else name
    if status['reason'] and state != 'FAILED':          # FAILED da ghi san ly do trong text
        shown += f'\nLần trước hỏng vì: {status["reason"]}'
    return shown, f'{name}: {text}' if text else ''
