"""Stylesheet for rviz_minimize matching startup_layout.py (IUH palette, touch-friendly)."""

PALETTE = dict(
    bg="#f5f7fc",
    surface="#ffffff",
    ink="#21409a",
    muted="#526580",
    line="#d7e0ec",
    blue="#21409a",
    blue_hover="#19327b",
    yellow="#fdb924",
    yellow_tint="#fff5db",
    red="#b42332",
    green="#18864b",
)

RVIZ_MINIMIZE_STYLESHEET = """
QWidget#rviz-minimize-root {
    background: %(bg)s;
    color: %(ink)s;
    font-family: "Noto Sans", "DejaVu Sans", sans-serif;
    font-size: 14px;
}
QWidget#rviz-toolbar {
    background: %(surface)s;
    border-bottom: 1px solid %(line)s;
}
QWidget#rviz-toolbar QPushButton {
    min-height: 44px;
    padding: 0 14px;
    border: 1px solid %(line)s;
    border-radius: 9px;
    background: %(surface)s;
    color: %(ink)s;
    font-size: 14px;
    font-weight: 600;
}
QWidget#rviz-toolbar QPushButton:hover {
    background: #eaf0fc;
    border-color: %(blue)s;
}
QWidget#rviz-toolbar QPushButton:checked {
    background: %(blue)s;
    color: #ffffff;
    border-color: %(blue)s;
}
QWidget#rviz-toolbar QPushButton#pose-btn:checked {
    background: %(green)s;
    border-color: %(green)s;
    color: #ffffff;
}
QWidget#rviz-toolbar QPushButton#goal-btn:checked {
    background: %(yellow)s;
    border-color: %(yellow)s;
    color: %(blue)s;
}
QWidget#rviz-toolbar QPushButton#cancel-goal-btn {
    background: %(red)s;
    border-color: %(red)s;
    color: #ffffff;
}
QWidget#rviz-toolbar QPushButton#goal-btn:disabled, QWidget#rviz-toolbar QPushButton#cancel-goal-btn:disabled {
    background: #e8edf4;
    border-color: %(line)s;
    color: #8b9bb2;
}
QWidget#rviz-layer-drawer {
    background: %(surface)s;
    border-left: 1px solid %(line)s;
}
QWidget#rviz-layer-drawer QLabel#drawer-title {
    font-size: 15px;
    font-weight: 700;
    color: %(blue)s;
    padding-bottom: 4px;
}
QWidget#rviz-layer-drawer QCheckBox {
    spacing: 10px;
    padding: 6px 4px;
    font-size: 14px;
    color: %(ink)s;
}
QWidget#rviz-layer-drawer QCheckBox::indicator {
    width: 22px;
    height: 22px;
    border-radius: 6px;
    border: 2px solid %(line)s;
    background: #ffffff;
}
QWidget#rviz-layer-drawer QCheckBox::indicator:checked {
    background: %(blue)s;
    border-color: %(blue)s;
}
QWidget#rviz-statusbar {
    background: %(surface)s;
    border-top: 1px solid %(line)s;
}
QWidget#rviz-statusbar QLabel {
    color: %(muted)s;
    font-size: 13px;
}
QWidget#rviz-statusbar QLabel#nav-pill {
    background: #eef3ff;
    color: %(blue)s;
    font-weight: 700;
    padding: 4px 10px;
    border-radius: 6px;
}
""" % PALETTE
