"""Modal dialog to choose and persist the active Nav2 controller profile."""
import json
import os
from pathlib import Path
import tempfile

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QDialog,
    QHBoxLayout,
    QLabel,
    QVBoxLayout,
    QWidget,
)
from PyQt6.QtWidgets import QPushButton

from config import SOURCE_PATH, UI_DIRECTORY
from language_config import get_language
from styles import DIALOG_STYLESHEET


CONTROLLERS = [
    {
        'id': 'rpp',
        'name': 'Regulated Pure Pursuit (RPP)',
        'rel_path': 'src/yumi_robot_pkg/config/nav2_gostraight.yaml',
        'desc': {
            'vi': 'Bám đường thẳng mượt, xoay tại chỗ khi lệch hướng (nav2_gostraight.yaml)',
            'en': 'Smooth straight-path tracking with rotate-to-heading (nav2_gostraight.yaml)',
        },
    },
    {
        'id': 'mppi',
        'name': 'MPPI (RotationShim + MPPI)',
        'rel_path': 'src/yumi_robot_pkg/config/nav2_params.yaml',
        'desc': {
            'vi': 'Tối ưu quỹ đạo theo mẫu, né vật cản linh hoạt (nav2_params.yaml)',
            'en': 'Sampling-based trajectory optimization for obstacle avoidance (nav2_params.yaml)',
        },
    },
    {
        'id': 'dwb',
        'name': 'DWB (DWBLocalPlanner)',
        'rel_path': 'src/yumi_robot_pkg/config/nav2_dwb.yaml',
        'desc': {
            'vi': 'Bộ điều khiển cửa sổ động DWB (nav2_dwb.yaml)',
            'en': 'Dynamic Window Approach controller (nav2_dwb.yaml)',
        },
    },
]

_CONTROLLERS_BY_ID = {item['id']: item for item in CONTROLLERS}
DEFAULT_CONTROLLER_ID = 'rpp'
SELECTION_FILE = UI_DIRECTORY / 'selected_controller.json'


def get_selected_controller_id():
    try:
        if not SELECTION_FILE.is_file():
            return DEFAULT_CONTROLLER_ID
        data = json.loads(SELECTION_FILE.read_text(encoding='utf-8'))
        cid = data.get('controller_id', DEFAULT_CONTROLLER_ID)
        return cid if cid in _CONTROLLERS_BY_ID else DEFAULT_CONTROLLER_ID
    except (OSError, ValueError, TypeError):
        return DEFAULT_CONTROLLER_ID


def set_selected_controller_id(controller_id):
    if controller_id not in _CONTROLLERS_BY_ID:
        raise ValueError(f'Unknown controller id: {controller_id}')
    payload = json.dumps({'controller_id': controller_id}, ensure_ascii=False, indent=2) + '\n'
    SELECTION_FILE.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(dir=SELECTION_FILE.parent, prefix='.selected_controller-', suffix='.tmp')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp_path, SELECTION_FILE)
    finally:
        if os.path.exists(tmp_path):
            os.unlink(tmp_path)
    return True


def get_selected_controller_info(controller_id=None):
    cid = controller_id if controller_id in _CONTROLLERS_BY_ID else get_selected_controller_id()
    entry = dict(_CONTROLLERS_BY_ID[cid])
    entry['params_path'] = Path(SOURCE_PATH) / entry['rel_path']
    return entry


class ControllerSelectorDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        lang = 'en' if get_language() == 'en' else 'vi'
        self._selected_id = get_selected_controller_id()

        self.setWindowTitle('Select Nav2 Controller' if lang == 'en' else 'Chọn Controller Nav2')
        self.setModal(True)
        self.setMinimumWidth(560)
        self.setStyleSheet(DIALOG_STYLESHEET)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 20, 24, 20)
        layout.setSpacing(12)

        title = QLabel('NAV2 CONTROLLER' if lang == 'en' else 'CHỌN BỘ ĐIỀU KHIỂN NAV2')
        title.setObjectName('title')
        layout.addWidget(title)

        subtitle = QLabel(
            'Choose one controller profile to use for Nav2:'
            if lang == 'en' else
            'Chọn một bộ điều khiển để áp dụng cho Nav2:'
        )
        subtitle.setObjectName('muted')
        subtitle.setWordWrap(True)
        layout.addWidget(subtitle)

        self._group = QButtonGroup(self)
        self._group.setExclusive(True)
        self._checkboxes = {}

        for item in CONTROLLERS:
            cid = item['id']
            card = QWidget()
            card.setObjectName('status-card')
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(14, 10, 14, 10)
            card_layout.setSpacing(4)

            cb = QCheckBox(item['name'])
            cb.setChecked(cid == self._selected_id)
            cb.toggled.connect(lambda checked, key=cid: self._on_toggled(key, checked))
            self._group.addButton(cb)
            self._checkboxes[cid] = cb
            card_layout.addWidget(cb)

            desc = QLabel(item['desc'][lang])
            desc.setObjectName('muted')
            desc.setWordWrap(True)
            desc.setContentsMargins(32, 0, 0, 0)
            card_layout.addWidget(desc)

            layout.addWidget(card)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)
        btn_apply = QPushButton('Apply' if lang == 'en' else 'Áp dụng')
        btn_apply.setObjectName('primary-btn')
        btn_apply.setMinimumHeight(48)
        btn_apply.clicked.connect(self.accept)

        btn_cancel = QPushButton('Cancel' if lang == 'en' else 'Hủy')
        btn_cancel.setMinimumHeight(48)
        btn_cancel.clicked.connect(self.reject)

        btn_row.addWidget(btn_apply, 1)
        btn_row.addWidget(btn_cancel, 1)
        layout.addLayout(btn_row)

    def _on_toggled(self, controller_id, checked):
        if checked:
            self._selected_id = controller_id

    def get_selected_controller_id(self):
        return self._selected_id
