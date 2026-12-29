from .book_repository import load_book_data, search_books_by_title


class LookupOnlyAssistant:
    """轻量查书助手：只使用本地馆藏数据，不加载模型、不访问串口。"""

    def __init__(self, book_data=None):
        self.last_location = None
        self.last_book_title = None
        self.last_book_candidates = []
        self.book_data = book_data if book_data is not None else load_book_data()
        print("纯查询模式已启用：只查询图书位置，不连接任何硬件")

    def search_books_by_title(self, prompt, top_k=8):
        return search_books_by_title(prompt, self.book_data, top_k=top_k)

    def get_ai_response(self, prompt):
        matches = self._resolve_followup_matches(prompt) or self.search_books_by_title(prompt)
        if not matches:
            return "没有在本地馆藏数据中找到这本书的位置，请检查书名是否完整。", None

        first = matches[0]
        self.last_book_title = first.get("书名")
        self.last_location = first.get("图书位置")
        self.last_book_candidates = matches[:8]

        lines = ["查询到以下馆藏位置："]
        for i, book in enumerate(matches, 1):
            line = f"{i}. 《{book.get('书名', '')}》"
            if book.get("作者"):
                line += f"，作者：{book['作者']}"
            if book.get("出版社"):
                line += f"，出版社：{book['出版社']}"
            if book.get("ISBN"):
                line += f"，ISBN：{book['ISBN']}"
            line += f"，位置：{book.get('图书位置', '暂无位置')}"
            lines.append(line)

        return "\n".join(lines), None

    def _resolve_followup_matches(self, prompt):
        if not self.last_book_candidates:
            return []
        text = str(prompt or "").strip()
        pronouns = [
            "这个书", "这个书籍", "这本书", "这本", "这书", "这本书籍",
            "它", "他", "这个", "那个", "刚才那个", "上面那个",
            "刚才这本", "上一本", "上一条", "前面那个", "该书", "本书",
        ]
        followup_actions = [
            "介绍", "详细", "详情", "内容", "讲讲", "说了什么", "讲了什么",
            "作者", "出版社", "评分", "位置", "在哪",
        ]
        if not (any(word in text for word in pronouns) or (
            len(text) <= 18 and any(word in text for word in followup_actions)
        )):
            return []

        import re
        numbered = re.search(r"(第|选)?\s*([1-9])\s*(个|本|号)?", text)
        if numbered:
            index = int(numbered.group(2)) - 1
            if 0 <= index < len(self.last_book_candidates):
                return [self.last_book_candidates[index]]

        if self.last_book_title:
            for book in self.last_book_candidates:
                if book.get("书名") == self.last_book_title:
                    return [book]

        return [self.last_book_candidates[0]]

    def handle_navigation_request(self, user_input):
        response, error = self.get_ai_response(user_input)
        if error:
            return error
        return response
