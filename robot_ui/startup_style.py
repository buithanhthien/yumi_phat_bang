"""Startup-only visual language; shared screens/dialog styles stay independent."""
from PyQt6.QtWidgets import QWidget

# IUH brand handbook, colour specification (page 5):
# https://www.senviet.art/wp-content/uploads/2025/11/So-tay-thuong-hieu-IUH-moi-chinh-thuc.pdf
# Dark Blue RGB(33, 64, 154), Yellow RGB(253, 185, 36), White RGB(255, 255, 255).
PALETTE = dict(bg="#f5f7fc", surface="#ffffff", ink="#21409a", muted="#526580",
               line="#d7e0ec", sidebar="#ffffff", blue="#21409a", yellow="#fdb924",
               blue_hover="#19327b", blue_tint="#f3f6ff", yellow_tint="#fff5db",
               red="#b42332", amber="#865d10")

STARTUP_STYLESHEET = """
QWidget#startup-root, QWidget#content-panel { background: %(bg)s; }
QWidget#startup-root { color: %(ink)s; font-family: "Noto Sans", "DejaVu Sans", sans-serif; font-size: 18px; }
QWidget#startup-root QLabel { background: transparent; color: %(ink)s; }
QWidget#left-panel { background: %(sidebar)s; border-right: 1px solid %(line)s; }
QWidget#left-panel QLabel#wordmark { color: %(blue)s; font-size: 26px; font-weight: 700; padding: 4px 8px 12px 8px; }
QWidget#left-panel QLabel#section-label { color: %(muted)s; font-size: 15px; padding: 8px 10px; }
QWidget#startup-root QPushButton { min-height: 44px; border: 1px solid %(line)s; border-radius: 8px; padding: 0 12px; background: white; color: %(ink)s; font-size: 18px; }
QWidget#startup-root QPushButton:hover { background: #eaf0fc; border-color: %(blue)s; }
QWidget#startup-root QPushButton:pressed { background: #dce7fc; }
QWidget#startup-root QPushButton:focus { border: 2px solid %(blue)s; }
QWidget#startup-root QPushButton:disabled { background: #e8edf4; color: #63738a; border-color: %(line)s; }
QWidget#left-panel QPushButton#mode-btn { background: transparent; color: %(muted)s; border: 2px solid transparent; text-align: left; padding: 0 12px; }
QWidget#left-panel QPushButton#mode-btn:hover { background: %(yellow_tint)s; color: %(blue)s; }
QWidget#left-panel QPushButton#mode-btn:focus { border-color: %(yellow)s; }
QWidget#left-panel QPushButton#mode-btn:pressed { background: #ffe293; color: %(blue)s; }
QWidget#left-panel QPushButton#mode-btn:disabled { color: #91a2ba; }
QWidget#startup-root QLabel#header-title { font-size: 30px; font-weight: 700; }
QWidget#startup-root QLabel#panel-title { font-size: 22px; font-weight: 700;  }
QWidget#startup-root QLabel#muted, QWidget#startup-root QLabel#clock { color: %(muted)s; font-size: 17px; }
QWidget#startup-root QWidget#voice-panel, QWidget#startup-root QWidget#conversation-panel,
QWidget#startup-root QWidget#status-card { background: %(surface)s; border: 1px solid %(line)s; border-radius: 16px; }
QWidget#startup-root QLabel#device-name { color: %(muted)s; font-size: 17px; }
QWidget#startup-root QLabel#device-state { font-size: 17px; font-weight: 600; padding: 5px 8px; border-radius: 6px; background: %(blue_tint)s; }
QWidget#startup-root QWidget#status-card[state="checking"] QLabel#device-state,
QWidget#startup-root QWidget#status-card[state="checking"] QLabel#status-dot { color: %(amber)s; }
QWidget#startup-root QWidget#status-card[state="online"] QLabel#device-state,
QWidget#startup-root QWidget#status-card[state="online"] QLabel#status-dot { color: %(blue)s; }
QWidget#startup-root QWidget#status-card[state="offline"] QLabel#device-state,
QWidget#startup-root QWidget#status-card[state="offline"] QLabel#status-dot { color: %(red)s; }
QWidget#startup-root QPushButton#voice-btn { background: %(yellow)s; color: %(blue)s; min-height: 56px; font-size: 24px; font-weight: 700; border: 2px solid %(yellow)s; border-radius: 12px; }
QWidget#startup-root QPushButton#voice-btn:hover { background: #ffe293; }
QWidget#startup-root QPushButton#voice-btn:checked { background: %(blue)s; color: white; border-color: %(blue)s; }
QWidget#startup-root QPushButton#voice-btn:disabled { background: %(yellow)s; color: %(blue)s; border-color: %(yellow)s; }
QWidget#startup-root QPushButton#interrupt-btn { background: %(red)s; color: white; border: 2px solid %(red)s; min-height: 54px; font-size: 21px; font-weight: 800; border-radius: 12px; padding: 4px 6px; }
QWidget#startup-root QPushButton#interrupt-btn:hover { background: #941a28; }
QWidget#startup-root QPushButton#interrupt-btn:pressed { background: #711320; border-color: #ffb8c0; }
QWidget#startup-root QFrame#safety-card { background: #fef2f2; border: 2px solid #dc2626; border-radius: 14px; }
QWidget#startup-root QFrame#safety-card[state="locked"] { background: #fee2e2; border: 3px solid #b91c1c; }
QWidget#startup-root QLabel#safety-title { color: #b91c1c; font-size: 14px; font-weight: 800; background: transparent; border: none; }
QWidget#startup-root QLabel#safety-desc { color: #7f1d1d; font-size: 13px; background: transparent; border: none; }
QWidget#startup-root QLabel#safety-badge { border-radius: 8px; padding: 4px 8px; font-size: 13px; font-weight: 700; }
QWidget#startup-root QLabel#safety-badge[state="ready"] { background: #dcfce7; color: #15803d; border: 1px solid #86efac; }
QWidget#startup-root QLabel#safety-badge[state="locked"] { background: #fecaca; color: #991b1b; border: 1px solid #ef4444; }
QWidget#startup-root QPushButton#resume-btn { background: white; color: #15803d; border: 2px solid #16a34a; border-radius: 10px; min-height: 46px; font-size: 17px; font-weight: 700; padding: 4px 6px; }
QWidget#startup-root QPushButton#resume-btn:hover { background: #dcfce7; }
QWidget#startup-root QPushButton#resume-btn:pressed { background: #bbf7d0; }
QWidget#startup-root QPushButton#resume-btn[state="locked"] { background: #16a34a; color: white; border: 2px solid #15803d; }
QWidget#startup-root QPushButton#resume-btn[state="locked"]:hover { background: #15803d; }
QWidget#startup-root QPushButton#resume-btn[state="locked"]:pressed { background: #166534; }
QWidget#startup-root QPushButton#interrupt-btn:focus, QWidget#startup-root QPushButton#voice-btn:focus { border-color: %(yellow)s; }
QWidget#startup-root QPushButton#send-btn { background: %(yellow)s; color: %(blue)s; border-color: %(yellow)s; font-weight: 600; }
QWidget#startup-root QPushButton#send-btn:hover { background: #ffe293; }
QWidget#startup-root QPushButton#keyboard-toggle:checked { background: %(yellow_tint)s; border-color: %(yellow)s; }
QWidget#startup-root QTextEdit#chat-history { background: white; color: %(ink)s; border: none; border-radius: 8px; padding: 8px; font-size: 20px; }
QWidget#startup-root QLineEdit#chat-input { background: white; color: %(ink)s; border: 1px solid %(line)s; border-radius: 8px; padding: 0 12px; font-size: 19px; selection-background-color: %(blue)s; }
QWidget#startup-root QLineEdit#chat-input:focus { border: 2px solid %(blue)s; }
QWidget#startup-root QScrollBar:vertical { background: #edf1f6; width: 10px; }
QWidget#startup-root QScrollBar::handle:vertical { background: #a8b8cc; min-height: 28px; border-radius: 4px; }
QWidget#startup-root QScrollBar::add-line:vertical, QWidget#startup-root QScrollBar::sub-line:vertical { height: 0; }
QWidget#startup-root QLabel#device-icon { background: %(yellow_tint)s; border-radius: 12px; }
QWidget#startup-root QWidget#voice-panel { background: %(blue)s; border: 1px solid %(blue)s; }
QWidget#startup-root QWidget#voice-panel QLabel#panel-title { color: white; }
QWidget#startup-root QWidget#voice-panel QLabel#muted { color: #e2e9fc; }
QWidget#startup-root QWidget#voice-panel QLabel { color: white; }
QWidget#startup-root QPushButton#voice-btn:checked { background: %(yellow)s; color: %(blue)s; border-color: %(yellow)s; }
QWidget#startup-root QPushButton#voice-btn:pressed { background: #ffe293; color: %(blue)s; }
QWidget#startup-root QPushButton#voice-btn[state="interrupt"] { background: #ea580c; color: white; border: 2px solid #c2410c; }
QWidget#startup-root QPushButton#voice-btn[state="interrupt"]:hover { background: #dc4c05; }
QWidget#startup-root QPushButton#voice-btn[state="interrupt"]:pressed { background: #c2410c; border-color: #fed7aa; }
QWidget#startup-root QLabel#clock { background: white; border: 1px solid %(line)s; border-radius: 8px; padding: 12px; }
QWidget#quick-panel { background: %(sidebar)s; border-left: 1px solid %(line)s; }
QWidget#quick-panel QLabel#quick-title { color: %(blue)s; font-size: 22px; font-weight: 700; }
QWidget#quick-panel QLabel#quick-status { color: %(muted)s; font-size: 17px; background: %(blue_tint)s; border: 1px solid %(line)s; border-radius: 8px; padding: 8px 10px; }
QWidget#quick-panel QLabel#quick-legend-empty { background: white; color: %(muted)s; border: 1px solid %(line)s; border-radius: 6px; padding: 4px 6px; font-size: 14px; font-weight: 600; }
QWidget#quick-panel QLabel#quick-legend-saved { background: %(blue)s; color: white; border: 1px solid %(blue)s; border-radius: 6px; padding: 4px 6px; font-size: 14px; font-weight: 600; }
QWidget#quick-panel QLabel#quick-legend-selected { background: %(yellow_tint)s; color: %(blue)s; border: 2px solid %(yellow)s; border-radius: 6px; padding: 3px 6px; font-size: 14px; font-weight: 700; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-slot-btn { min-height: 62px; border-radius: 12px; font-size: 25px; font-weight: 700; padding: 0; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-slot-btn[saved="false"][selected="false"] { background: white; color: %(muted)s; border: 1px solid %(line)s; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-slot-btn[saved="false"][selected="false"]:hover { background: %(blue_tint)s; border-color: %(blue)s; color: %(blue)s; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-slot-btn[saved="true"][selected="false"] { background: %(blue)s; color: white; border: 2px solid %(blue)s; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-slot-btn[saved="true"][selected="false"]:hover { background: %(blue_hover)s; border-color: %(blue_hover)s; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-slot-btn[saved="false"][selected="true"] { background: %(yellow_tint)s; color: %(blue)s; border: 3px solid %(yellow)s; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-slot-btn[saved="true"][selected="true"] { background: %(blue_hover)s; color: %(yellow)s; border: 3px solid %(yellow)s; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-save-btn { background: %(yellow)s; color: %(blue)s; border: 2px solid %(yellow)s; border-radius: 10px; min-height: 50px; font-size: 19px; font-weight: 700; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-save-btn:hover { background: #ffe293; border-color: #ffe293; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-save-btn:pressed { background: #f2aa16; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-delete-btn { background: #fff4f5; color: %(red)s; border: 2px solid %(red)s; border-radius: 10px; min-height: 50px; font-size: 19px; font-weight: 700; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-delete-btn:hover { background: %(red)s; color: white; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-delete-btn:pressed { background: #941a28; color: white; border-color: #941a28; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-run-btn { background: %(blue)s; color: white; border: 2px solid %(blue)s; border-radius: 12px; min-height: 56px; font-size: 22px; font-weight: 700; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-run-btn:hover { background: %(blue_hover)s; border-color: %(blue_hover)s; }
QWidget#startup-root QWidget#quick-panel QPushButton#quick-run-btn:pressed { background: #13255c; }
QWidget#left-panel QPushButton#tab-btn { background: transparent; color: %(muted)s; border: 2px solid transparent; border-radius: 10px; text-align: left; padding: 0 12px; }
QWidget#left-panel QPushButton#tab-btn:hover { background: %(yellow_tint)s; color: %(blue)s; }
QWidget#left-panel QPushButton#tab-btn[active="true"] { background: %(blue)s; color: white; border-color: %(blue)s; border-left: 4px solid %(yellow)s; font-weight: 600; }
QWidget#dock-panel { background: %(sidebar)s; border-left: 1px solid %(line)s; }
QWidget#startup-root QWidget#dock-panel QLabel#dock-title { color: %(blue)s; font-size: 22px; font-weight: 700; }
QWidget#startup-root QWidget#dock-panel QLabel#dock-caption { color: %(muted)s; font-size: 14px; }
QWidget#startup-root QWidget#dock-panel QLabel#dock-value { color: %(ink)s; font-size: 18px; font-weight: 700; }
QWidget#startup-root QWidget#dock-panel QLabel#dock-status { color: %(ink)s; font-size: 15px; background: %(blue_tint)s; border: 1px solid %(line)s; border-radius: 8px; padding: 8px 10px; }
QWidget#startup-root QWidget#dock-panel QLabel#dock-banner { background: %(muted)s; color: white; font-size: 17px; font-weight: 700; border-radius: 8px; padding: 5px; }
QWidget#startup-root QWidget#dock-panel QLabel#dock-banner[sight="SEEN"] { background: #1f8a4c; }
QWidget#startup-root QWidget#dock-panel QLabel#dock-banner[sight="LOST"] { background: %(red)s; }
QWidget#startup-root QWidget#dock-panel QLabel#dock-view { background: #222731; color: white; font-size: 15px; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-btn { background: %(blue)s; color: white; border: 2px solid %(blue)s; border-radius: 12px; font-size: 26px; font-weight: 700; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-btn:hover { background: %(blue_hover)s; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-btn[busy="true"] { background: %(red)s; border-color: %(red)s; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-btn[busy="true"]:hover { background: #941a28; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-save { background: %(yellow)s; border-color: %(yellow)s; font-size: 17px; font-weight: 700; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-save:hover { background: #ffe293; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-delete { background: #fff4f5; color: %(red)s; border: 2px solid %(red)s; font-size: 17px; font-weight: 700; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-delete:hover { background: %(red)s; color: white; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-key { min-height: 70px; border-radius: 10px; font-size: 16px; font-weight: 700; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-key[held="true"] { background: %(blue)s; color: white; border-color: %(blue)s; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-small { min-height: 40px; font-size: 16px; }
QWidget#startup-root QWidget#dock-panel QPushButton#dock-btn:disabled, QWidget#startup-root QWidget#dock-panel QPushButton#dock-save:disabled,
QWidget#startup-root QWidget#dock-panel QPushButton#dock-delete:disabled, QWidget#startup-root QWidget#dock-panel QPushButton#dock-key:disabled,
QWidget#startup-root QWidget#dock-panel QPushButton#dock-small:disabled { background: #e8edf4; color: #8b9bb2; border-color: %(line)s; }
QWidget#startup-root QComboBox#dock-choice { min-height: 44px; border: 1px solid %(line)s; border-radius: 8px; padding: 0 12px; background: white; color: %(ink)s; font-size: 16px; }
QWidget#startup-root QComboBox#dock-choice:disabled { background: #e8edf4; color: #8b9bb2; }
QWidget#startup-root QComboBox#dock-choice::drop-down { border: none; width: 40px; }
QWidget#startup-root QComboBox#dock-choice::down-arrow { image: none; }
QWidget#startup-root QComboBox#dock-choice QAbstractItemView { background: white; color: %(ink)s; border: 1px solid %(line)s; font-size: 16px; selection-background-color: %(blue)s; selection-color: white; }
QWidget#startup-root QComboBox#dock-choice QAbstractItemView::item { min-height: 46px; padding: 0 10px; }
QWidget#startup-root QComboBox#dock-choice QAbstractItemView::item:disabled { color: #8b9bb2; }
QWidget#startup-root QWidget#view-switch { background: %(surface)s; border: 1px solid %(line)s; border-radius: 10px; }
QWidget#startup-root QPushButton#switch-btn { min-height: 40px; padding: 0 20px; border: none; border-radius: 7px; background: transparent; color: %(muted)s; font-size: 17px; font-weight: 600; }
QWidget#startup-root QPushButton#switch-btn:hover { background: %(blue_tint)s; color: %(blue)s; }
QWidget#startup-root QPushButton#switch-btn:checked { background: %(blue)s; color: white; }
QWidget#startup-root QWidget#rviz-placeholder { background: %(surface)s; border: 1px solid %(line)s; border-radius: 16px; }
QWidget#startup-root QLabel#rviz-placeholder-label { color: %(muted)s; font-size: 26px; font-weight: 700; }
QWidget#startup-root QPushButton#map-toggle { background: white; color: %(blue)s; border: 1px solid %(line)s; border-radius: 8px; padding: 0 14px; font-weight: 600; }
QWidget#startup-root QPushButton#map-toggle:hover { background: %(blue_tint)s; border-color: %(blue)s; }
QWidget#startup-root QPushButton#learning-toggle { min-height: 40px; min-width: 60px; padding: 0 10px; font-size: 15px; font-weight: 600; }
""" % PALETTE

TEXT = {
    'vi': dict(
        checking='Đang kiểm tra',
        online='Hoạt động',
        offline='Mất kết nối',
        front='LiDAR trước',
        rear='LiDAR sau',
        diagnostics='Chẩn đoán STM32',
        learning='Học tập',
        learning_checking='Đang kiểm tra',
        learning_on='ĐANG BẬT',
        learning_off='ĐANG TẮT',
        learning_starting='Đang bật…',
        learning_stopping='Đang tắt…',
        learning_error='Lỗi / chưa rõ',
        learning_enable='Bật',
        learning_disable='Tắt',
        title='Bảng điều khiển robot',
        map='Bản đồ',
        chat_tab='Hội thoại',
        rviz_tab='RViz',
        rviz_off_placeholder='Nav2 chưa bật',
        overview='Tổng quan',
        waypoints='Địa điểm và lộ trình',
        load_map='Tải bản đồ',
        new_map='Tạo bản đồ',
        yumi_connection='Giao tiếp với Yumi',
        nav2_start='Bật Nav2 và RViz',
        nav2_stop='Tắt Nav2 và RViz',
        docking='Docking',
        reestimate='Định vị lại',
        language='Ngôn ngữ',
        developer='Developer',
        stop='■  DỪNG ROBOT',
        resume='Cho phép chạy lại',
        safety_title='⚠  AN TOÀN DI CHUYỂN',
        safety_desc='Dừng khẩn cấp hoặc mở khóa chạy lại robot',
        safety_ready='● Sẵn sàng di chuyển',
        safety_locked='● ĐANG KHÓA DỪNG',
        hint_rviz='Đặt vị trí ban đầu của robot trong RViz.',
        exit='Thoát',
        voice_title='Điều khiển giọng nói',
        voice_hint='Bấm Mic để nói, bấm lần nữa để gửi.',
        mango_hint='Chạm để chơi · Kéo để di chuyển',
        chat_title='Trò chuyện với Yumi',
        input='Nhập tin nhắn…',
        send='Gửi',
        keyboard='Hiện hoặc ẩn bàn phím ảo',
        listen_button='Bắt đầu nghe',
        listening_button='Gửi giọng nói',
        thinking_button='Đang nghĩ…',
        speaking_button='Ngắt lời',
        ready='Nhập tin nhắn hoặc bấm Mic để nói.',
        listening='Yumi đang nghe. Bấm Gửi giọng nói để kết thúc.',
        processing_voice='Yumi đang xử lý giọng nói…',
        thinking='Yumi đang phân tích yêu cầu…',
        speaking='Yumi đang trả lời…',
        processing_cmd='Yumi đang xử lý lệnh…',
        quick_title='Điểm nhanh',
        quick_prompt='Chọn một số (1–10) để thao tác.',
        quick_empty='Trống',
        quick_saved='Đã lưu',
        quick_selected='Đang chọn',
        quick_save='Lưu',
        quick_delete='Xóa',
        quick_run='Chạy',
    ),
    'en': dict(
        checking='Checking',
        online='Connected',
        offline='Disconnected',
        front='Front LiDAR',
        rear='Rear LiDAR',
        diagnostics='STM32 diagnostics',
        learning='Learning mode',
        learning_checking='Checking',
        learning_on='ON',
        learning_off='OFF',
        learning_starting='Starting…',
        learning_stopping='Stopping…',
        learning_error='Error / unknown',
        learning_enable='Enable',
        learning_disable='Disable',
        title='Robot dashboard',
        map='Map',
        chat_tab='Chat',
        rviz_tab='RViz',
        rviz_off_placeholder="Nav2 isn't on",
        overview='Overview',
        waypoints='Destinations & Routes',
        load_map='Load Map',
        new_map='New Map',
        yumi_connection='Yumi Connection',
        nav2_start='Start Nav2 & RViz',
        nav2_stop='Stop Nav2 & RViz',
        docking='Docking',
        reestimate='Relocalize',
        language='Language',
        developer='Developer',
        stop='■  STOP ROBOT',
        resume='Resume',
        safety_title='⚠  ROBOT SAFETY',
        safety_desc='Emergency stop or unlock robot movement',
        safety_ready='● Ready to move',
        safety_locked='● STOP LOCKED',
        hint_rviz='Set the robot initial pose in RViz.',
        exit='Exit',
        voice_title='Voice control',
        voice_hint='Press Mic to speak, press again to send.',
        mango_hint='Click to play · Drag to move',
        chat_title='Chat with Yumi',
        input='Type a message…',
        send='Send',
        keyboard='Show or hide the on-screen keyboard',
        listen_button='Start listening',
        listening_button='Send voice',
        thinking_button='Thinking…',
        speaking_button='Interrupt',
        ready='Type a message or press Mic to speak.',
        listening='Yumi is listening. Press Send voice to finish.',
        processing_voice='Yumi is processing speech…',
        thinking='Yumi is thinking…',
        speaking='Yumi is speaking…',
        processing_cmd='Yumi is processing command…',
        quick_title='Quick spots',
        quick_prompt='Select a slot (1–10) to manage.',
        quick_empty='Empty',
        quick_saved='Saved',
        quick_selected='Selected',
        quick_save='Save',
        quick_delete='Delete',
        quick_run='Run',
    ),
}

def startup_text(language='vi'):
    return TEXT.get(language, TEXT['vi'])

def repolish(widget):
    widget.style().unpolish(widget)
    widget.style().polish(widget)
    widget.update()
