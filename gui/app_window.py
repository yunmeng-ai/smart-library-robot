import os
import queue
import re
import sys
import threading
from typing import Optional

from PySide6.QtWidgets import (
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QFrame,
    QSizePolicy,
    QGraphicsDropShadowEffect,
)
from PySide6.QtCore import Qt, QTimer, QSize, QRectF
from PySide6.QtGui import QPalette, QColor, QIcon, QPixmap, QPainter, QPainterPath, QPen

from config.settings import (
    APP_MODE,
    BAUD_RATE,
    MOTION_BAUD_RATE,
    MOTION_SERIAL_PORT,
    MOTION_TIMEOUT,
    NFC_BAUD_RATE,
    NFC_SERIAL_PORT,
    NFC_TIMEOUT,
    POSITION_FILE,
    PROJECT_DIR,
    SERIAL_PORT,
    TIMEOUT,
)
from core.book_repository import (
    identify_book_from_prompt,
    load_book_data as load_lookup_book_data,
)
from core.lookup_assistant import LookupOnlyAssistant
from hardware.lidar_ros import LidarSubscriber, lidar_data, rclpy, serial
from hardware.mocks import MockNfcReader, MockSerialCommunicator
from hardware.serial_motion import SerialCommunicator
from navigation.astar import Coord, GRID_COLS, GRID_ROWS, astar, update_grid_with_lidar
from navigation.position_mapping import extract_hid_part, load_position_mapping

from .search_dialog import SearchDialog
from .themes import ElegantTheme
from .widgets import AnimatedButton, ChatArea, CircularSendButton, PromptInput

LibraryAssistant = None
LIBRARY_CORE_IMPORT_ERROR = None

GOAL = (5, 3)


def load_icon(rel_path: str, size: QSize) -> QIcon:
    try_paths = [
        rel_path,
        os.path.join("icons", os.path.basename(rel_path)),
        os.path.join(PROJECT_DIR, "icons", os.path.basename(rel_path)),
        os.path.join(PROJECT_DIR.parent, "icons", os.path.basename(rel_path)),
    ]
    for path in try_paths:
        if os.path.exists(path):
            pixmap = QPixmap(path)
            if not pixmap.isNull():
                return QIcon(pixmap.scaled(size, Qt.KeepAspectRatio, Qt.SmoothTransformation))
    print(f"图标未找到：{rel_path}")
    return QIcon()


def line_icon(name: str, size: QSize, color: str = "#2F6F6D") -> QIcon:
    width = size.width()
    height = size.height()
    pixmap = QPixmap(width, height)
    pixmap.fill(Qt.transparent)

    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.Antialiasing)
    pen = QPen(QColor(color), 2.0, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
    painter.setPen(pen)
    painter.setBrush(Qt.NoBrush)

    scale_x = width / 22
    scale_y = height / 22

    def x(value):
        return value * scale_x

    def y(value):
        return value * scale_y

    if name == "menu":
        for y_pos in (7, 11, 15):
            painter.drawLine(x(5), y(y_pos), x(17), y(y_pos))
    elif name == "search":
        painter.drawEllipse(QRectF(x(4), y(4), x(9), y(9)))
        painter.drawLine(x(12), y(12), x(17), y(17))
    elif name == "pin":
        path = QPainterPath()
        path.moveTo(x(11), y(19))
        path.cubicTo(x(6), y(14), x(5), y(11), x(5), y(8))
        path.cubicTo(x(5), y(4.7), x(7.7), y(2.8), x(11), y(2.8))
        path.cubicTo(x(14.3), y(2.8), x(17), y(4.7), x(17), y(8))
        path.cubicTo(x(17), y(11), x(16), y(14), x(11), y(19))
        painter.drawPath(path)
        painter.drawEllipse(QRectF(x(8.6), y(6), x(4.8), y(4.8)))
    elif name == "home":
        path = QPainterPath()
        path.moveTo(x(4), y(11))
        path.lineTo(x(11), y(5))
        path.lineTo(x(18), y(11))
        path.moveTo(x(6.5), y(10))
        path.lineTo(x(6.5), y(18))
        path.lineTo(x(15.5), y(18))
        path.lineTo(x(15.5), y(10))
        painter.drawPath(path)
    elif name == "spark":
        painter.drawLine(x(11), y(3), x(11), y(8))
        painter.drawLine(x(11), y(14), x(11), y(19))
        painter.drawLine(x(3), y(11), x(8), y(11))
        painter.drawLine(x(14), y(11), x(19), y(11))
        painter.drawLine(x(6.5), y(6.5), x(8.4), y(8.4))
        painter.drawLine(x(13.6), y(13.6), x(15.5), y(15.5))
        painter.drawLine(x(15.5), y(6.5), x(13.6), y(8.4))
        painter.drawLine(x(8.4), y(13.6), x(6.5), y(15.5))
    elif name == "book_plus":
        painter.drawRoundedRect(QRectF(x(4), y(5), x(10), y(13)), x(1.5), y(1.5))
        painter.drawLine(x(7), y(8), x(11), y(8))
        painter.drawLine(x(7), y(11), x(11), y(11))
        painter.drawLine(x(17), y(8), x(17), y(16))
        painter.drawLine(x(13), y(12), x(21), y(12))
    elif name == "info":
        painter.drawEllipse(QRectF(x(4), y(4), x(14), y(14)))
        painter.drawPoint(x(11), y(8))
        painter.drawLine(x(11), y(11), x(11), y(15))
    else:
        painter.drawEllipse(QRectF(x(5), y(5), x(12), y(12)))

    painter.end()
    return QIcon(pixmap)


class LibraryAssistantGUI(QMainWindow):
    def __init__(self, app_mode: Optional[str] = None):
        super().__init__()
        self.app_mode = (app_mode or APP_MODE).strip().lower()
        if self.app_mode in {"lookup-only", "lookup", "query_only", "query-only"}:
            self.app_mode = "lookup_only"
        self.lookup_only = self.app_mode == "lookup_only"
        print(f"当前运行模式: {self.app_mode}")

        self.sidebar_width_expanded = 248
        self.sidebar_width_collapsed = 76
        self.sidebar_expanded = True
        self.last_selected_book = None

        if self.lookup_only:
            self.assistant = LookupOnlyAssistant()
        else:
            global LibraryAssistant, LIBRARY_CORE_IMPORT_ERROR
            if LibraryAssistant is None and LIBRARY_CORE_IMPORT_ERROR is None:
                try:
                    from library_core_cpu import LibraryAssistant as CoreLibraryAssistant
                except ImportError as e:
                    LIBRARY_CORE_IMPORT_ERROR = e
                else:
                    LibraryAssistant = CoreLibraryAssistant
            if LibraryAssistant is None:
                raise RuntimeError(f"当前模式需要 library_core_cpu 依赖，但导入失败：{LIBRARY_CORE_IMPORT_ERROR}")
            self.assistant = LibraryAssistant()

        self.message_queue = queue.Queue()
        self.is_thinking = False
        self.astar_function = None
        self.grid = [[0] * GRID_COLS for _ in range(GRID_ROWS)]
        self.navigation_active = False
        self.nav_timer = QTimer(self)
        self.nav_timer.setInterval(1000)
        self.nav_timer.timeout.connect(self.navigation_step)

        self.last_pos = None
        self.last_move_direction = None
        self.ser = None
        self.card_to_position = {}
        self.lidar_subscriber = None
        self.lidar_thread = None
        self.mock_nfc_reader = None

        self.setup_runtime_adapters()
        self.setup_ui()
        self.setup_connections()
        self.update_status(True)
        self.show()
        self.show_welcome_message()

    def setup_runtime_adapters(self):
        if self.lookup_only:
            self.serial_comm = None
            self.mock_nfc_reader = None
            for key in lidar_data:
                lidar_data[key] = float("inf")
            print("纯查询模式：已跳过串口、NFC、运动控制和ROS雷达初始化")
            return

        if self.app_mode == "mock":
            self.serial_comm = MockSerialCommunicator()
            self.mock_nfc_reader = MockNfcReader()
            for key in lidar_data:
                lidar_data[key] = float("inf")
            print("Mock 雷达数据已启用，默认无障碍物")
            return

        if serial is None:
            raise RuntimeError("hardware 模式需要 pyserial，但当前环境无法导入 serial")
        if SerialCommunicator is None:
            raise RuntimeError("hardware 模式需要 serial_communicator，但当前环境无法导入")
        if rclpy is None:
            raise RuntimeError("hardware 模式需要 ROS2 rclpy，但当前环境无法导入 rclpy")

        self.serial_comm = SerialCommunicator(
            port=MOTION_SERIAL_PORT,
            baudrate=MOTION_BAUD_RATE,
            timeout=MOTION_TIMEOUT,
        )

        if not rclpy.ok():
            rclpy.init()
        nfc_port = NFC_SERIAL_PORT or SERIAL_PORT
        nfc_baud_rate = NFC_BAUD_RATE or BAUD_RATE
        nfc_timeout = NFC_TIMEOUT or TIMEOUT
        try:
            self.ser = serial.Serial(nfc_port, nfc_baud_rate, timeout=nfc_timeout)
            print(f"串口 {nfc_port} 已打开，等待 RFID 数据...")
        except Exception as e:
            print(f"串口打开失败：{e}")
            sys.exit(1)

        self.card_to_position = load_position_mapping(str(POSITION_FILE))
        self.lidar_subscriber = LidarSubscriber()
        self.lidar_thread = threading.Thread(target=rclpy.spin, args=(self.lidar_subscriber,), daemon=True)
        self.lidar_thread.start()

    def set_astar_function(self, astar_func, goal):
        self.astar_function = astar_func
        global GOAL
        GOAL = goal

    def get_current_position_from_nfc(self) -> Optional[Coord]:
        if self.app_mode == "mock":
            return self.mock_nfc_reader.get_position() if self.mock_nfc_reader else (0, 0)

        if self.ser is None:
            return None

        if self.ser.in_waiting > 0:
            data = self.ser.read(self.ser.in_waiting)
            full_uid = data.hex().upper()
            card_id = extract_hid_part(full_uid)
            if not card_id:
                return None
            return self.card_to_position.get(card_id)
        return None

    def apply_elegant_theme(self):
        colors = ElegantTheme.COLORS
        palette = QPalette()
        palette.setColor(QPalette.Window, QColor(colors["background"]))
        palette.setColor(QPalette.WindowText, QColor(colors["foreground"]))
        palette.setColor(QPalette.Base, QColor(colors["panel"]))
        palette.setColor(QPalette.AlternateBase, QColor(colors["panel_alt"]))
        palette.setColor(QPalette.Text, QColor(colors["foreground"]))
        palette.setColor(QPalette.Button, QColor(colors["primary"]))
        palette.setColor(QPalette.ButtonText, QColor("#FFFFFF"))
        self.setPalette(palette)

    def setup_ui(self):
        self.setWindowTitle("图书馆智能助手")
        self.setGeometry(100, 80, 1280, 820)
        self.setMinimumSize(1080, 720)
        self.apply_elegant_theme()

        central_widget = QWidget()
        central_widget.setObjectName("AppRoot")
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        self.setup_sidebar(main_layout)
        self.setup_main_content(main_layout)

    def setup_sidebar(self, main_layout):
        self.sidebar = QFrame()
        self.sidebar.setObjectName("Sidebar")
        self.sidebar.setFixedWidth(self.sidebar_width_expanded)
        self.sidebar_layout = QVBoxLayout(self.sidebar)
        self.sidebar_layout.setContentsMargins(18, 22, 18, 20)
        self.sidebar_layout.setSpacing(14)

        title_row = QHBoxLayout()
        title_row.setSpacing(10)
        self.toggle_btn = QPushButton()
        self.toggle_btn.setObjectName("IconButton")
        self.toggle_btn.setFixedSize(40, 40)
        self.toggle_btn.setCursor(Qt.PointingHandCursor)
        self.toggle_btn.setIcon(line_icon("menu", QSize(20, 20)))
        self.toggle_btn.setIconSize(QSize(20, 20))
        self.toggle_btn.clicked.connect(self.toggle_sidebar)

        title_box = QVBoxLayout()
        title_box.setSpacing(2)
        self.sidebar_title_label = QLabel("图书馆助手")
        self.sidebar_title_label.setObjectName("SidebarTitle")
        self.sidebar_subtitle_label = QLabel("Library Assistant")
        self.sidebar_subtitle_label.setObjectName("SidebarSubtitle")
        title_box.addWidget(self.sidebar_title_label)
        title_box.addWidget(self.sidebar_subtitle_label)

        title_row.addWidget(self.toggle_btn)
        title_row.addLayout(title_box)
        title_row.addStretch(1)
        self.sidebar_layout.addLayout(title_row)

        self.add_sidebar_section("核心功能")
        self.btn_search = self.make_nav_button("查找图书", "search", self.show_search_dialog)
        self.btn_nav = self.make_nav_button("导航到当前图书", "pin", self.navigate_to_book)
        self.btn_back_origin = self.make_nav_button("回到起点", "home", self.go_back_to_origin)
        self.sidebar_layout.addWidget(self.btn_search)
        self.sidebar_layout.addWidget(self.btn_nav)
        self.sidebar_layout.addWidget(self.btn_back_origin)

        self.add_sidebar_section("快捷提问")
        quick_actions = [
            ("热门图书推荐", "spark", self.show_hot_recommendations),
            ("新书上架信息", "book_plus", self.show_new_books),
            ("图书借阅指南", "info", self.show_borrowing_guide),
        ]
        self.quick_buttons = []
        for text, icon_name, callback in quick_actions:
            btn = AnimatedButton(text, variant="ghost")
            btn.setIcon(line_icon(icon_name, QSize(18, 18)))
            btn.setIconSize(QSize(18, 18))
            btn.clicked.connect(callback)
            self.quick_buttons.append(btn)
            self.sidebar_layout.addWidget(btn)

        self.sidebar_layout.addStretch(1)

        self.status_card = QFrame()
        self.status_card.setObjectName("SidebarStatusCard")
        status_layout = QVBoxLayout(self.status_card)
        status_layout.setContentsMargins(14, 12, 14, 12)
        status_layout.setSpacing(8)
        status_title = QLabel("运行状态")
        status_title.setObjectName("CardTinyTitle")
        status_layout.addWidget(status_title)
        status_row = QHBoxLayout()
        status_row.setSpacing(8)
        self.status_icon = QLabel()
        self.status_icon.setFixedSize(10, 10)
        self.status_label = QLabel("系统在线")
        self.status_label.setObjectName("StatusText")
        status_row.addWidget(self.status_icon)
        status_row.addWidget(self.status_label)
        status_row.addStretch(1)
        status_layout.addLayout(status_row)
        self.mode_badge = QLabel(self.readable_mode())
        self.mode_badge.setObjectName("ModeBadge")
        status_layout.addWidget(self.mode_badge)
        self.sidebar_layout.addWidget(self.status_card)

        main_layout.addWidget(self.sidebar)

    def add_sidebar_section(self, text):
        label = QLabel(text)
        label.setObjectName("SidebarSection")
        self.sidebar_layout.addWidget(label)

    def make_nav_button(self, text, icon_name, callback):
        btn = AnimatedButton(text, variant="nav")
        btn.setIcon(line_icon(icon_name, QSize(18, 18)))
        btn.setIconSize(QSize(18, 18))
        btn.clicked.connect(callback)
        return btn

    def toggle_sidebar(self):
        self.sidebar_expanded = not self.sidebar_expanded
        self.sidebar.setFixedWidth(self.sidebar_width_expanded if self.sidebar_expanded else self.sidebar_width_collapsed)
        visible = self.sidebar_expanded
        if visible:
            self.sidebar_layout.setContentsMargins(18, 22, 18, 20)
            self.toggle_btn.setFixedSize(40, 40)
            self.set_collapsed_button_style(self.toggle_btn, False)
        else:
            self.sidebar_layout.setContentsMargins(14, 18, 14, 18)
            self.toggle_btn.setFixedSize(48, 44)
            self.set_collapsed_button_style(self.toggle_btn, True)
        self.sidebar_layout.setSpacing(14 if visible else 10)
        self.sidebar_title_label.setVisible(visible)
        self.sidebar_subtitle_label.setVisible(visible)
        self.status_label.setVisible(visible)
        self.mode_badge.setVisible(visible)
        self.status_card.setVisible(visible)
        for label in self.sidebar.findChildren(QLabel):
            if label.objectName() == "SidebarSection":
                label.setVisible(visible)
        buttons = [
            (self.btn_search, "查找图书"),
            (self.btn_nav, "导航到当前图书"),
            (self.btn_back_origin, "回到起点"),
        ]
        buttons.extend((btn, btn.property("full_text") or btn.text()) for btn in self.quick_buttons)
        if visible:
            for btn, text in buttons:
                btn.setText(text)
                btn.setMinimumWidth(0)
                btn.setMaximumWidth(16777215)
                btn.setFixedHeight(40)
                btn.setToolTip("")
                self.set_collapsed_button_style(btn, False)
        else:
            for btn, _ in buttons:
                if not btn.property("full_text"):
                    btn.setProperty("full_text", btn.text())
                btn.setToolTip(btn.property("full_text"))
                btn.setText("")
                btn.setFixedSize(48, 44)
                self.set_collapsed_button_style(btn, True)

    def set_collapsed_button_style(self, button, collapsed):
        button.setProperty("collapsed", "true" if collapsed else "false")
        button.style().unpolish(button)
        button.style().polish(button)
        button.update()

    def setup_main_content(self, main_layout):
        content = QFrame()
        content.setObjectName("MainContent")
        content_layout = QVBoxLayout(content)
        content_layout.setContentsMargins(24, 22, 24, 22)
        content_layout.setSpacing(18)

        self.setup_topbar(content_layout)

        workspace = QHBoxLayout()
        workspace.setSpacing(18)

        chat_panel = QFrame()
        chat_panel.setObjectName("ChatPanel")
        add_shadow(chat_panel, blur=28, y=8)
        chat_layout = QVBoxLayout(chat_panel)
        chat_layout.setContentsMargins(0, 0, 0, 0)
        chat_layout.setSpacing(0)

        chat_header = QFrame()
        chat_header.setObjectName("ChatHeader")
        chat_header_layout = QHBoxLayout(chat_header)
        chat_header_layout.setContentsMargins(22, 18, 22, 14)
        chat_header_layout.setSpacing(10)
        title_group = QVBoxLayout()
        title_group.setSpacing(3)
        chat_title = QLabel("AI 馆藏助手")
        chat_title.setObjectName("PanelTitle")
        chat_subtitle = QLabel("查书、问书、规划路径都可以在这里完成")
        chat_subtitle.setObjectName("PanelSubtitle")
        title_group.addWidget(chat_title)
        title_group.addWidget(chat_subtitle)
        chat_header_layout.addLayout(title_group)
        chat_header_layout.addStretch(1)
        self.navigation_badge = QLabel("导航未启动")
        self.navigation_badge.setObjectName("NeutralBadge")
        chat_header_layout.addWidget(self.navigation_badge)
        chat_layout.addWidget(chat_header)

        self.chat_area = ChatArea()
        chat_layout.addWidget(self.chat_area, 1)
        self.setup_input_area(chat_layout)

        workspace.addWidget(chat_panel, 1)
        self.setup_info_panel(workspace)
        content_layout.addLayout(workspace, 1)
        main_layout.addWidget(content, 1)

    def setup_topbar(self, parent_layout):
        topbar = QHBoxLayout()
        topbar.setSpacing(12)
        title_group = QVBoxLayout()
        title_group.setSpacing(4)
        title = QLabel("图书馆智能助手")
        title.setObjectName("AppTitle")
        subtitle = QLabel("亮白简约版 · 适配 Windows mock 与 Linux hardware")
        subtitle.setObjectName("AppSubtitle")
        title_group.addWidget(title)
        title_group.addWidget(subtitle)
        topbar.addLayout(title_group)
        topbar.addStretch(1)

        self.mode_chip = QLabel(self.readable_mode())
        self.mode_chip.setObjectName("TopChip")
        topbar.addWidget(self.mode_chip)
        parent_layout.addLayout(topbar)

    def setup_input_area(self, chat_layout):
        input_wrap = QFrame()
        input_wrap.setObjectName("InputPanel")
        input_layout = QVBoxLayout(input_wrap)
        input_layout.setContentsMargins(18, 14, 18, 16)
        input_layout.setSpacing(12)

        chips = QHBoxLayout()
        chips.setSpacing(8)
        for text in ["红楼梦在哪", "推荐几本高分书", "借书规则", "带我去找最近查询的书"]:
            chip = QPushButton(text)
            chip.setObjectName("PromptChip")
            chip.setCursor(Qt.PointingHandCursor)
            chip.clicked.connect(lambda checked=False, t=text: self.select_topic(t))
            chips.addWidget(chip)
        chips.addStretch(1)
        input_layout.addLayout(chips)

        row = QHBoxLayout()
        row.setSpacing(12)
        self.message_input = PromptInput()
        self.send_button = CircularSendButton()
        self.send_button.clicked.connect(self.send_message)
        row.addWidget(self.message_input, 1)
        row.addWidget(self.send_button)
        input_layout.addLayout(row)
        chat_layout.addWidget(input_wrap)

    def setup_info_panel(self, workspace):
        self.info_panel = QFrame()
        self.info_panel.setObjectName("InfoPanel")
        self.info_panel.setFixedWidth(300)
        add_shadow(self.info_panel, blur=24, y=7)
        info_layout = QVBoxLayout(self.info_panel)
        info_layout.setContentsMargins(18, 18, 18, 18)
        info_layout.setSpacing(14)

        title = QLabel("当前信息")
        title.setObjectName("PanelTitle")
        info_layout.addWidget(title)

        self.current_book_card = self.make_info_card(
            "当前图书",
            "尚未选择",
            "点击查找图书，或直接在聊天框输入书名。",
        )
        info_layout.addWidget(self.current_book_card)

        self.nav_status_card = self.make_info_card(
            "导航状态",
            "未启动",
            "导航启动后会显示目标区域和路径状态。",
        )
        info_layout.addWidget(self.nav_status_card)

        self.hardware_status_card = self.make_info_card(
            "硬件模式",
            self.readable_mode(),
            self.hardware_description(),
        )
        info_layout.addWidget(self.hardware_status_card)

        info_layout.addStretch(1)

        stop_btn = AnimatedButton("停止导航", variant="danger")
        stop_btn.clicked.connect(self.stop_navigation)
        info_layout.addWidget(stop_btn)
        workspace.addWidget(self.info_panel)

    def make_info_card(self, title, main_text, sub_text):
        card = QFrame()
        card.setObjectName("InfoCard")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(8)
        title_label = QLabel(title)
        title_label.setObjectName("CardTinyTitle")
        main_label = QLabel(main_text)
        main_label.setObjectName("CardMainText")
        main_label.setWordWrap(True)
        sub_label = QLabel(sub_text)
        sub_label.setObjectName("CardSubText")
        sub_label.setWordWrap(True)
        layout.addWidget(title_label)
        layout.addWidget(main_label)
        layout.addWidget(sub_label)
        card.main_label = main_label
        card.sub_label = sub_label
        return card

    def setup_connections(self):
        self.message_input.submitted.connect(self.send_message)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.process_message_queue)
        self.timer.start(50)

    def readable_mode(self):
        labels = {
            "lookup_only": "纯查书模式",
            "mock": "Windows Mock",
            "hardware": "Linux 硬件",
            "auto": "自动模式",
        }
        return labels.get(self.app_mode, self.app_mode)

    def hardware_description(self):
        if self.lookup_only:
            return "不加载硬件、不发送运动命令，适合快速验证馆藏查询。"
        if self.app_mode == "mock":
            return "串口、NFC、雷达均使用模拟数据，适合 Windows 调试。"
        return "连接真实串口、NFC 和 ROS2 雷达，适合 Linux 实机。"

    def update_status(self, online: bool):
        color = ElegantTheme.COLORS["success"] if online else ElegantTheme.COLORS["danger"]
        self.status_label.setText("系统在线" if online else "系统离线")
        self.status_icon.setStyleSheet(f"background:{color}; border-radius:5px;")

    def update_current_book(self, title):
        self.last_selected_book = title
        self.current_book_card.main_label.setText(title or "尚未选择")
        self.current_book_card.sub_label.setText("可以继续查询详情，或启动导航到这本书所在区域。")

    def update_navigation_ui(self, title, detail):
        self.nav_status_card.main_label.setText(title)
        self.nav_status_card.sub_label.setText(detail)
        self.navigation_badge.setText(title)
        self.navigation_badge.setObjectName("ActiveBadge" if self.navigation_active else "NeutralBadge")
        self.navigation_badge.style().unpolish(self.navigation_badge)
        self.navigation_badge.style().polish(self.navigation_badge)

    def show_welcome_message(self):
        if self.lookup_only:
            welcome_msg = (
                "您好，我是图书馆查书助手。\n\n"
                "当前是纯查书模式，只查询馆藏位置，不连接串口、NFC 或 ROS2。\n\n"
                "你可以输入书名，也可以点击左侧“查找图书”。"
            )
        else:
            welcome_msg = (
                "您好，我是图书馆智能助手。\n\n"
                "我可以帮你查询馆藏位置、介绍图书内容，也可以在硬件模式下规划导航路径。"
            )
        self.chat_area.add_message(welcome_msg, False)

    def send_message(self):
        message = self.message_input.toPlainText().strip()
        if not message:
            return
        self.message_input.clear()
        self.chat_area.add_message(message, True)
        self.is_thinking = True
        self.chat_area.show_thinking()

        matched_book = self.identify_current_book(message)
        if matched_book:
            self.update_current_book_from_match(matched_book)

        if self.lookup_only:
            threading.Thread(target=self.get_ai_response_thread, args=(message,), daemon=True).start()
            return

        if any(k in message for k in ["带我去", "带路", "导航", "带我找"]):
            response = self.assistant.handle_navigation_request(message)
            self.chat_area.hide_thinking()
            self.is_thinking = False
            self.chat_area.add_message(response, False)
            self.send_navigation_command(response)
            return

        threading.Thread(target=self.get_ai_response_thread, args=(message,), daemon=True).start()

    def identify_current_book(self, text):
        if not hasattr(self.assistant, "book_data"):
            return None
        return identify_book_from_prompt(text, self.assistant.book_data)

    def update_current_book_from_match(self, book_match):
        title = book_match.get("书名")
        if not title:
            return
        self.last_selected_book = title
        if hasattr(self.assistant, "last_book_title"):
            self.assistant.last_book_title = title
        if hasattr(self.assistant, "last_location"):
            self.assistant.last_location = book_match.get("图书位置")
        location = book_match.get("图书位置") or "暂无位置"
        match_type = book_match.get("匹配方式") or "馆藏匹配"
        score = book_match.get("匹配分数")
        score_text = f"，置信度 {score:.2f}" if isinstance(score, (int, float)) and score < 1 else ""
        self.current_book_card.main_label.setText(title)
        self.current_book_card.sub_label.setText(
            f"{match_type}{score_text}。馆藏位置：{location}。"
        )

    def get_ai_response_thread(self, user_input):
        try:
            response, error = self.assistant.get_ai_response(user_input)
            if error:
                self.message_queue.put(("error", f"抱歉，处理请求时出错：\n{error}"))
            elif response:
                self.message_queue.put(("message", response))
        except Exception as e:
            self.message_queue.put(("error", f"发生意外错误：\n{str(e)}"))

    def process_message_queue(self):
        try:
            while not self.message_queue.empty():
                msg_type, content = self.message_queue.get_nowait()
                if self.is_thinking:
                    self.chat_area.hide_thinking()
                    self.is_thinking = False
                response_book = self.identify_current_book(content)
                if response_book:
                    self.update_current_book_from_match(response_book)
                self.chat_area.add_message(content, False)
        except queue.Empty:
            pass

    def navigate_to_book(self):
        if self.lookup_only:
            self.query_book_location()
            return
        if self.last_selected_book:
            self.message_input.setPlainText(f"带我去找《{self.last_selected_book}》")
        else:
            self.message_input.setPlainText("带我去找最近查询的书")
        self.send_message()

    def show_search_dialog(self):
        dialog = SearchDialog(self)
        dialog.exec()

    def start_book_search(self, book_title):
        self.update_current_book(book_title)
        self.message_input.setPlainText(f"《{book_title}》在什么位置？")
        self.send_message()

    def select_topic(self, topic):
        self.message_input.setPlainText(topic)
        self.send_message()

    def send_navigation_command(self, response: str):
        if self.lookup_only:
            print("纯查询模式：已忽略导航命令，不发送任何串口数据")
            return None

        area_to_coordinates = {
            "B": (4, 2),
            "C": (4, 4),
            "D": (2, 5),
            "A": (6, 3),
        }
        match = re.search(r"位置\s+([A-Z])", response)
        if not match:
            print("未从回复中解析出目标位置")
            self.update_navigation_ui("解析失败", "没有从回复中识别到目标区域。")
            return None

        area = match.group(1).upper()
        if area not in area_to_coordinates:
            print(f"未知区域: {area}")
            self.update_navigation_ui("区域未知", f"无法识别区域 {area}。")
            return None

        coordinates = area_to_coordinates[area]
        global GOAL
        GOAL = coordinates
        self.last_pos = None
        self.last_move_direction = None
        self.navigation_active = True
        self.nav_timer.start()
        self.update_navigation_ui("导航中", f"目标区域 {area}，目标坐标 {coordinates}。")
        print(f"导航到区域 {area}，坐标: {coordinates}")
        return coordinates

    def navigation_step(self):
        if not self.navigation_active:
            return

        if self.lookup_only:
            self.navigation_active = False
            self.nav_timer.stop()
            self.update_navigation_ui("未启动", "纯查询模式不会执行导航。")
            return

        pos = self.get_current_position_from_nfc()
        if not pos:
            print("当前没有读到 NFC 卡")
            return

        if self.last_pos is not None and pos == self.last_pos:
            return

        print(f"\n检测到新的 NFC 坐标: {pos}")
        try:
            self.serial_comm.send_motion_command("停止")
        except Exception as e:
            print(f"发送停止命令失败: {e}")

        self.last_pos = pos
        update_grid_with_lidar(self.grid, pos, lidar_data)
        path = astar(self.grid, pos, GOAL)
        if not path:
            print("无法规划路径，可能被障碍阻挡")
            self.update_navigation_ui("路径受阻", f"当前位置 {pos} 无法规划到 {GOAL}。")
            return

        if len(path) == 1:
            try:
                self.serial_comm.send_motion_command("停止")
            except Exception as e:
                print(f"终点停止命令失败: {e}")
            self.navigation_active = False
            self.nav_timer.stop()
            self.last_move_direction = None
            self.update_navigation_ui("已到达", f"当前位置 {pos} 已到达目标。")
            return

        next_step = path[1]
        move_direction = ""
        if next_step[0] < pos[0]:
            move_direction = "左"
        elif next_step[0] > pos[0]:
            move_direction = "右"
        elif next_step[1] < pos[1]:
            move_direction = "下"
        elif next_step[1] > pos[1]:
            move_direction = "上"

        print(f"下一步建议：{move_direction}，前往坐标: {next_step}")
        self.update_navigation_ui("导航中", f"当前位置 {pos}，下一步 {move_direction} 到 {next_step}。")
        try:
            self.serial_comm.send_motion_command(move_direction)
            if self.app_mode == "mock" and self.mock_nfc_reader:
                self.mock_nfc_reader.move_to(next_step)
        except Exception as e:
            print(f"发送运动命令失败: {e}")

        self.last_move_direction = move_direction

    def go_back_to_origin(self):
        if self.lookup_only:
            self.chat_area.add_message("当前是纯查询模式，不执行返回起点，也不会发送串口指令。", False)
            return

        origin = (0, 0)
        global GOAL
        GOAL = origin
        try:
            self.serial_comm.send_motion_command("停止")
        except Exception as e:
            print(f"发送 STOP 命令失败: {e}")

        self.last_pos = None
        self.last_move_direction = None
        self.navigation_active = True
        self.grid = [[0] * GRID_COLS for _ in range(GRID_ROWS)]
        if not self.nav_timer.isActive():
            self.nav_timer.start()
        self.update_navigation_ui("返回起点", f"目标坐标 {origin}，已重新规划。")

    def stop_navigation(self):
        self.navigation_active = False
        self.nav_timer.stop()
        self.last_move_direction = None
        if not self.lookup_only and getattr(self, "serial_comm", None):
            try:
                self.serial_comm.send_motion_command("停止")
            except Exception as e:
                print(f"停止导航命令失败: {e}")
        self.update_navigation_ui("未启动", "导航已停止。")

    def query_book_location(self):
        if self.lookup_only:
            if self.last_selected_book:
                self.message_input.setPlainText(f"《{self.last_selected_book}》在什么位置？")
            elif getattr(self.assistant, "last_book_title", None):
                self.message_input.setPlainText(f"《{self.assistant.last_book_title}》在什么位置？")
            else:
                self.message_input.setPlainText("请输入书名查询位置")
            self.send_message()
            return

        self.navigate_to_book()

    def get_book_details(self):
        if self.last_selected_book:
            self.message_input.setPlainText(f"请介绍一下《{self.last_selected_book}》这本书的详细信息")
        else:
            self.message_input.setPlainText("没有查询过书籍，无法提供详情。")
        self.send_message()

    def navigate_to_shelf(self):
        self.navigate_to_book()

    def show_hot_recommendations(self):
        def to_score(value):
            if value is None:
                return 0.0
            if isinstance(value, (int, float)):
                return float(value)
            try:
                return float(str(value).strip())
            except ValueError:
                return 0.0

        high_rated_books = [
            book for book in load_lookup_book_data()
            if to_score(book.get("豆瓣评分")) > 0
        ]
        if not high_rated_books:
            self.message_input.clear()
            self.chat_area.add_message("暂时没有热门图书可以推荐。", False)
            return

        high_rated_books.sort(key=lambda b: to_score(b.get("豆瓣评分")), reverse=True)
        top_books = high_rated_books[:10]
        lines = ["热门图书推荐（前10本）："]
        for idx, book in enumerate(top_books, 1):
            title = book.get("书名", "未命名")
            author = book.get("作者", "未知")
            score = book.get("豆瓣评分", "暂无")
            lines.append(f"{idx}. 《{title}》 - {author}（评分：{score}）")
        self.message_input.clear()
        self.chat_area.add_message("\n".join(lines), False)

    def show_new_books(self):
        self.message_input.clear()
        self.chat_area.add_message("暂时没有新书上架，敬请期待。", False)

    def show_borrowing_guide(self):
        borrowing_guide = (
            "图书馆借阅指南：\n"
            "1. 读者凭有效证件办理借书卡。\n"
            "2. 每次借书不超过5本，借期为30天。\n"
            "3. 可续借一次，每次续借时间为15天。\n"
            "4. 逾期未还将收取滞纳金，每本每天5元。\n"
            "5. 请爱护书籍，勿撕页、涂写。"
        )
        self.message_input.clear()
        self.chat_area.add_message(borrowing_guide, False)


def add_shadow(widget, blur=22, x=0, y=6, alpha=50):
    shadow = QGraphicsDropShadowEffect(widget)
    shadow.setBlurRadius(blur)
    shadow.setOffset(x, y)
    shadow.setColor(QColor(16, 24, 40, alpha))
    widget.setGraphicsEffect(shadow)
