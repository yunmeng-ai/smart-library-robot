class ElegantTheme:
    COLORS = {
        "background": "#F6F7F9",
        "panel": "#FFFFFF",
        "panel_alt": "#F9FAFB",
        "sidebar": "#FFFFFF",
        "sidebar_alt": "#F2F4F7",
        "foreground": "#1F2937",
        "muted": "#667085",
        "subtle": "#98A2B3",
        "border": "#E5E7EB",
        "border_strong": "#D0D5DD",
        "primary": "#2F6F6D",
        "primary_hover": "#255D5B",
        "primary_soft": "#E7F0EF",
        "accent": "#A8894F",
        "accent_soft": "#F3EEE2",
        "success": "#16A34A",
        "warning": "#D97706",
        "danger": "#DC2626",
        "chat_user": "#2F6F6D",
        "chat_user_text": "#FFFFFF",
        "chat_assistant": "#FFFFFF",
        "shadow": "#D0D5DD",
        "input": "#FFFFFF",
        "chip": "#F2F4F7",
        "chip_hover": "#E7F0EF",
        # Legacy keys kept so older compatibility widgets still render safely.
        "current_line": "#FFFFFF",
        "comment": "#98A2B3",
        "cyan": "#2F6F6D",
        "green": "#16A34A",
        "orange": "#D97706",
        "pink": "#A8894F",
        "purple": "#2F6F6D",
        "red": "#DC2626",
        "yellow": "#A8894F",
    }


class LightTheme(ElegantTheme):
    pass


class DraculaTheme(ElegantTheme):
    pass
