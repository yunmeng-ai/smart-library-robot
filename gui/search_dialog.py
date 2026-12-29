from PySide6.QtWidgets import QDialog, QVBoxLayout, QHBoxLayout, QLabel, QLineEdit, QListView
from PySide6.QtCore import Qt, QTimer, QStringListModel, QSortFilterProxyModel

from core.book_repository import load_book_data as load_lookup_book_data
from .widgets import AnimatedButton


class SearchDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.parent = parent
        self.setup_ui()

    def setup_ui(self):
        self.setWindowTitle("查找图书")
        self.setFixedSize(560, 640)
        self.setObjectName("SearchDialog")

        layout = QVBoxLayout(self)
        layout.setContentsMargins(28, 26, 28, 24)
        layout.setSpacing(18)

        title = QLabel("查找馆藏")
        title.setObjectName("DialogTitle")
        subtitle = QLabel("输入书名关键词，双击结果或点击查询。")
        subtitle.setObjectName("DialogSubtitle")
        layout.addWidget(title)
        layout.addWidget(subtitle)

        self.search_input = QLineEdit()
        self.search_input.setPlaceholderText("输入书名，例如：红楼梦")
        self.search_input.setObjectName("SearchInput")
        layout.addWidget(self.search_input)

        book_data = load_lookup_book_data()
        self._all_titles = sorted({
            book.get("书名", "")
            for book in book_data
            if isinstance(book, dict) and book.get("书名")
        })
        self._title_model = QStringListModel(self._all_titles, self)
        self._proxy = QSortFilterProxyModel(self)
        self._proxy.setSourceModel(self._title_model)
        self._proxy.setFilterCaseSensitivity(Qt.CaseInsensitive)
        self._proxy.setFilterKeyColumn(0)

        self.book_list = QListView()
        self.book_list.setObjectName("BookResultList")
        self.book_list.setModel(self._proxy)
        self.book_list.setUniformItemSizes(True)
        layout.addWidget(self.book_list, 1)

        button_layout = QHBoxLayout()
        button_layout.setSpacing(10)
        cancel_btn = AnimatedButton("取消", variant="ghost")
        cancel_btn.clicked.connect(self.reject)
        search_btn = AnimatedButton("查询位置", variant="primary")
        search_btn.clicked.connect(self.search_book)
        button_layout.addStretch(1)
        button_layout.addWidget(cancel_btn)
        button_layout.addWidget(search_btn)
        layout.addLayout(button_layout)

        self._filter_timer = QTimer(self)
        self._filter_timer.setSingleShot(True)
        self._filter_timer.setInterval(220)
        self._filter_timer.timeout.connect(self._apply_filter)
        self.search_input.textChanged.connect(self.filter_books)
        self.book_list.doubleClicked.connect(self.search_book)
        self.search_input.returnPressed.connect(self.search_first_match)

    def filter_books(self):
        self._filter_timer.start()

    def _apply_filter(self):
        query = self.search_input.text().strip()
        self._proxy.setFilterFixedString(query)

    def search_first_match(self):
        if self._proxy.rowCount() > 0:
            self.book_list.setCurrentIndex(self._proxy.index(0, 0))
            self.search_book()

    def search_book(self):
        index = self.book_list.currentIndex()
        if not index.isValid() and self._proxy.rowCount() > 0:
            index = self._proxy.index(0, 0)
        if not index.isValid():
            return
        src = self._proxy.mapToSource(index)
        book_title = self._title_model.data(src)
        self.parent.start_book_search(book_title)
        self.accept()
