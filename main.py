import sys
import os
from PySide6.QtWidgets import QApplication
from PySide6.QtCore import QTimer, Qt ,QCoreApplication # 添加 Qt 导入
from config.settings import resolve_app_mode


def main():
    """主函数"""
    app_mode = parse_app_mode()
    if app_mode:
        os.environ["APP_MODE"] = app_mode

    from library_gui_pyside import LibraryAssistantGUI

    # 启用高DPI缩放
    QApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
    )
    QCoreApplication.setAttribute(Qt.AA_DisableSessionManager)
    app = QApplication(sys.argv)

    # 设置应用程序属性
    app.setApplicationName("图书馆智能助手")
    app.setApplicationVersion("2.0.0")

    # 设置应用图标
    from PySide6.QtGui import QIcon
    app_icon = QIcon("icons/app_icon.png")
    app.setWindowIcon(app_icon)  # 设置应用全局图标

    # 加载样式表
    load_stylesheet(app)

    # 创建主窗口
    window = LibraryAssistantGUI(app_mode=app_mode)
    window.setWindowIcon(app_icon)  # 为主窗口设置图标
    window.show()

    sys.exit(app.exec())


def parse_app_mode():
    """解析轻量启动参数。"""
    if "--lookup-only" in sys.argv:
        sys.argv.remove("--lookup-only")
        return "lookup_only"

    return resolve_app_mode(os.getenv("APP_MODE"))


def load_stylesheet(app):
    """加载Dracula样式表"""
    try:
        style_sheets = []

        # 加载组件样式
        components_path = os.path.join(os.path.dirname(__file__), 'styles', 'components.qss')
        if os.path.exists(components_path):
            with open(components_path, 'r', encoding='utf-8') as f:
                style_sheets.append(f.read())
            print("✅ 组件样式表加载成功")
        else:
            print("⚠️ 组件样式表文件未找到")

        # 加载主样式表
        dracula_path = os.path.join(os.path.dirname(__file__), 'styles', 'dracula_style.qss')
        if os.path.exists(dracula_path):
            with open(dracula_path, 'r', encoding='utf-8') as f:
                style_sheets.append(f.read())
            print("✅ Dracula样式表加载成功")
        else:
            print("⚠️ Dracula样式表文件未找到")

        # 合并所有样式表
        combined_style = '\n'.join(style_sheets)
        app.setStyleSheet(combined_style)
        print("🎨 所有样式表加载完成")

    except Exception as e:
        print(f"❌ 加载样式表失败: {e}")


if __name__ == "__main__":
    main()
