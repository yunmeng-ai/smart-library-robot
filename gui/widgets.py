import html
import os
import re

from PySide6.QtWidgets import (
    QPushButton,
    QTextEdit,
    QFrame,
    QScrollArea,
    QLabel,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QSizePolicy,
    QGraphicsOpacityEffect,
)
from PySide6.QtCore import Qt, QTimer, QPropertyAnimation, QEasingCurve, QSize, Signal
from PySide6.QtGui import QColor, QIcon, QPainter, QPixmap

from .themes import ElegantTheme


class AnimatedButton(QPushButton):
    def __init__(self, text, parent=None, variant="secondary"):
        super().__init__(text, parent)
        self.setProperty("variant", variant)
        self.setCursor(Qt.PointingHandCursor)
        self.setMinimumHeight(40)
        self._eff = QGraphicsOpacityEffect(self)
        self.setGraphicsEffect(self._eff)
        self._fade = QPropertyAnimation(self._eff, b"opacity", self)
        self._fade.setDuration(130)
        self._fade.setEasingCurve(QEasingCurve.OutCubic)

    def enterEvent(self, event):
        self._fade.stop()
        self._fade.setStartValue(self._eff.opacity())
        self._fade.setEndValue(0.88)
        self._fade.start()
        super().enterEvent(event)

    def leaveEvent(self, event):
        self._fade.stop()
        self._fade.setStartValue(self._eff.opacity())
        self._fade.setEndValue(1.0)
        self._fade.start()
        super().leaveEvent(event)


class CircularSendButton(QPushButton):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(48, 48)
        self.setCursor(Qt.PointingHandCursor)
        self.setToolTip("发送")
        self._setup_icon()

    def _setup_icon(self):
        possible_paths = [
            "icons/send_icon.png",
            os.path.join(os.path.dirname(os.path.dirname(__file__)), "icons", "send_icon.png"),
        ]
        for icon_path in possible_paths:
            if os.path.exists(icon_path):
                icon_pixmap = QPixmap(icon_path)
                if not icon_pixmap.isNull():
                    scaled_pixmap = icon_pixmap.scaled(22, 22, Qt.KeepAspectRatio, Qt.SmoothTransformation)
                    visible_pixmap = self._tint_icon(scaled_pixmap, "#FFFFFF")
                    self.setIcon(QIcon(visible_pixmap))
                    self.setIconSize(QSize(22, 22))
                    return
        self.setText("发送")

    def _tint_icon(self, pixmap, color):
        tinted = QPixmap(pixmap.size())
        tinted.fill(Qt.transparent)

        painter = QPainter(tinted)
        painter.drawPixmap(0, 0, pixmap)
        painter.setCompositionMode(QPainter.CompositionMode_SourceIn)
        painter.fillRect(tinted.rect(), QColor(color))
        painter.end()

        return tinted


class PromptInput(QTextEdit):
    submitted = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAcceptRichText(False)
        self.setPlaceholderText("输入你的问题，Shift+Enter 换行")
        self.setMinimumHeight(72)
        self.setMaximumHeight(120)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)

    def keyPressEvent(self, event):
        if event.key() in (Qt.Key_Return, Qt.Key_Enter) and not event.modifiers() & Qt.ShiftModifier:
            self.submitted.emit()
            return
        super().keyPressEvent(event)


class ThinkingBubble(QFrame):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.dot_count = 0
        self.thinking_text = "正在处理"
        self.setup_ui()

    def setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 10, 16, 10)
        self.message_label = QLabel(self.thinking_text)
        self.message_label.setStyleSheet(
            f"color:{ElegantTheme.COLORS['muted']}; font-size:13px; background:transparent;"
        )
        layout.addWidget(self.message_label)
        self.setObjectName("ThinkingBubble")
        self.setSizePolicy(QSizePolicy.Minimum, QSizePolicy.Fixed)
        self.thinking_timer = QTimer(self)
        self.thinking_timer.timeout.connect(self.update_thinking_dots)
        self.thinking_timer.start(450)

    def stop_thinking_animation(self):
        self.thinking_timer.stop()

    def update_thinking_dots(self):
        self.dot_count = (self.dot_count + 1) % 4
        self.message_label.setText(f"{self.thinking_text}{'.' * self.dot_count}")


class TypingMessageBubble(QFrame):
    def __init__(self, message, is_user=False, parent=None):
        super().__init__(parent)
        self.is_user = is_user
        self.full_message = message
        self.displayed_message = ""
        self.current_index = 0
        self.typing_speed = 8
        self.typing_timer = QTimer(self)
        self.typing_timer.timeout.connect(self.type_next_char)
        self.setup_ui()

    def setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 12, 16, 12)
        self.message_label = QLabel()
        self.message_label.setWordWrap(True)
        self.message_label.setTextFormat(Qt.PlainText)
        self.message_label.setTextInteractionFlags(Qt.TextSelectableByMouse | Qt.LinksAccessibleByMouse)
        self.message_label.setOpenExternalLinks(True)
        self.message_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Minimum)
        self.message_label.setStyleSheet(
            f"QLabel {{ background: transparent; color: {ElegantTheme.COLORS['foreground']}; "
            "font-size: 14px; border: none; padding: 0; line-height: 1.5; }}"
        )
        layout.addWidget(self.message_label)
        self.setObjectName("AssistantBubble")
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Minimum)

    def start_typing(self):
        self.typing_timer.start(self.typing_speed)

    def type_next_char(self):
        if self.current_index < len(self.full_message):
            self.displayed_message += self.full_message[self.current_index]
            self.message_label.setTextFormat(Qt.PlainText)
            self.message_label.setText(self.displayed_message)
            self.current_index += 1
            self._refresh_size()
            return
        self.typing_timer.stop()
        self.convert_to_markdown()

    def convert_to_markdown(self):
        try:
            self.message_label.setTextFormat(Qt.RichText)
            self.message_label.setText(self.parse_simple_markdown(self.full_message))
        except Exception as e:
            print(f"Markdown转换失败: {e}")
            self.message_label.setTextFormat(Qt.PlainText)
            self.message_label.setText(self.full_message)
        self._refresh_size()

    def _refresh_size(self):
        self.message_label.adjustSize()
        self.adjustSize()
        self.updateGeometry()

    def _format_inline_markdown(self, text):
        escaped = html.escape(text)
        escaped = re.sub(r"\*\*(.*?)\*\*", r"<b>\1</b>", escaped)
        escaped = re.sub(
            r"`(.*?)`",
            rf"<code style='background:{ElegantTheme.COLORS['sidebar_alt']}; padding:1px 5px; border-radius:4px;'>\1</code>",
            escaped,
        )
        return escaped

    def parse_simple_markdown(self, text):
        normalized = text.replace("\r\n", "\n").replace("\r", "\n").strip()
        normalized = re.sub(r"\n{3,}", "\n\n", normalized)

        parts = []
        paragraph_lines = []
        list_type = None

        def close_list():
            nonlocal list_type
            if list_type:
                parts.append(f"</{list_type}>")
                list_type = None

        def flush_paragraph():
            if not paragraph_lines:
                return
            paragraph = " ".join(line.strip() for line in paragraph_lines if line.strip())
            if paragraph:
                parts.append(
                    "<p style='margin:0 0 8px 0;'>"
                    f"{self._format_inline_markdown(paragraph)}</p>"
                )
            paragraph_lines.clear()

        heading_styles = {
            1: (ElegantTheme.COLORS["foreground"], "18px", "4px 0 6px"),
            2: (ElegantTheme.COLORS["primary"], "16px", "6px 0 5px"),
            3: (ElegantTheme.COLORS["primary"], "15px", "6px 0 4px"),
            4: (ElegantTheme.COLORS["accent"], "14px", "5px 0 4px"),
        }

        for raw_line in normalized.split("\n"):
            stripped = raw_line.strip()
            if not stripped:
                flush_paragraph()
                continue

            heading_match = re.match(r"^(#{1,4})\s+(.+)$", stripped)
            if heading_match:
                flush_paragraph()
                close_list()
                level = len(heading_match.group(1))
                color, size, margin = heading_styles[level]
                parts.append(
                    f"<h{level} style='color:{color}; margin:{margin}; "
                    f"font-size:{size}; line-height:1.3;'>"
                    f"{self._format_inline_markdown(heading_match.group(2))}</h{level}>"
                )
                continue

            bullet_match = re.match(r"^[-*]\s+(.+)$", stripped)
            ordered_match = re.match(r"^\d+\.\s+(.+)$", stripped)
            if bullet_match or ordered_match:
                flush_paragraph()
                next_type = "ul" if bullet_match else "ol"
                if list_type != next_type:
                    close_list()
                    left_padding = "19px" if next_type == "ul" else "22px"
                    parts.append(
                        f"<{next_type} style='margin:2px 0 8px 0; padding-left:{left_padding};'>"
                    )
                    list_type = next_type
                item_text = bullet_match.group(1) if bullet_match else ordered_match.group(1)
                parts.append(
                    "<li style='margin:1px 0; line-height:1.42;'>"
                    f"{self._format_inline_markdown(item_text)}</li>"
                )
                continue

            close_list()
            paragraph_lines.append(stripped)

        flush_paragraph()
        close_list()

        body = "".join(parts)
        return (
            "<div style='font-family: Segoe UI, Microsoft YaHei, Arial; "
            f"font-size:14px; color:{ElegantTheme.COLORS['foreground']}; line-height:1.42;'>{body}</div>"
        )


class MessageBubble(QFrame):
    def __init__(self, message, is_user=False, parent=None):
        super().__init__(parent)
        self.is_user = is_user
        self.setup_ui(message)

    def setup_ui(self, message):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 11, 16, 11)
        message_label = QLabel(message)
        message_label.setWordWrap(True)
        message_label.setStyleSheet(
            f"QLabel {{ color:{ElegantTheme.COLORS['chat_user_text']}; font-size:14px; "
            "background:transparent; line-height:1.45; }}"
        )
        message_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        layout.addWidget(message_label)
        self.setObjectName("UserBubble")
        self.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)


class ChatArea(QScrollArea):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.thinking_bubble = None
        self.setup_ui()

    def setup_ui(self):
        self.setWidgetResizable(True)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setObjectName("ChatArea")
        self.container = QWidget()
        self.container.setObjectName("ChatContainer")
        self.layout = QVBoxLayout(self.container)
        self.layout.setAlignment(Qt.AlignTop)
        self.layout.setSpacing(12)
        self.layout.setContentsMargins(18, 18, 18, 18)
        self.setWidget(self.container)

    def add_message(self, message, is_user=False):
        if is_user:
            bubble = MessageBubble(message, is_user)
            self.add_bubble_to_layout(bubble, is_user)
            return
        bubble = TypingMessageBubble(message, is_user)
        self.add_bubble_to_layout(bubble, is_user)
        QTimer.singleShot(60, bubble.start_typing)

    def show_thinking(self):
        self.hide_thinking()
        self.thinking_bubble = ThinkingBubble()
        self.add_bubble_to_layout(self.thinking_bubble, False)

    def hide_thinking(self):
        if not self.thinking_bubble:
            return
        self.thinking_bubble.stop_thinking_animation()
        for i in range(self.layout.count()):
            item = self.layout.itemAt(i)
            row = item.widget() if item else None
            if row and row.property("thinking_row"):
                taken = self.layout.takeAt(i)
                if taken and taken.widget():
                    taken.widget().deleteLater()
                break
        self.thinking_bubble = None

    def add_bubble_to_layout(self, bubble, is_user):
        row = QWidget()
        row.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        if isinstance(bubble, ThinkingBubble):
            row.setProperty("thinking_row", True)
        hl = QHBoxLayout(row)
        hl.setContentsMargins(0, 0, 0, 0)
        hl.setSpacing(0)
        if is_user:
            bubble.setMaximumWidth(560)
            hl.addStretch(1)
            hl.addWidget(bubble)
        else:
            bubble.setMaximumWidth(860)
            hl.addWidget(bubble)
            hl.addStretch(1)
        self.layout.addWidget(row)
        QTimer.singleShot(80, self.scroll_to_bottom)

    def scroll_to_bottom(self):
        sb = self.verticalScrollBar()
        sb.setValue(sb.maximum())
