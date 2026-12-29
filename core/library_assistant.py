import re
import sys
from pathlib import Path

from config.settings import JSON_FILE_PATHS, PROJECT_DIR
from core.ai_client import CHAT_MODEL, SiliconFlowClient
from core.book_repository import load_book_data as load_light_book_data
from core.embedding_search import (
    DEFAULT_EMBEDDING_MODEL_DIR,
    DEFAULT_EMBEDDING_MODEL_ID,
    EmbeddingSearchMixin,
)

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass


def load_book_data_from_files(file_paths):
    """从多个 JSON 文件加载书籍数据并合并。"""
    print("🔍 开始加载JSON文件数据...")
    all_books = load_light_book_data(file_paths)
    print(f"🎉 所有JSON文件加载完成！总共加载 {len(all_books)} 条书籍数据")
    return all_books


print("=" * 50)
BOOK_DATA = load_book_data_from_files(JSON_FILE_PATHS)
print("=" * 50)
if not BOOK_DATA:
    print("⚠️  警告：未从JSON文件中加载到任何书籍数据")
    BOOK_DATA = []


class LibraryAssistant(EmbeddingSearchMixin):
    def __init__(self, local_model_path=None, book_data=None, ai_client=None):
        print("🤖 初始化图书馆助手...")

        self.book_data = book_data if book_data is not None else BOOK_DATA
        self.ai_client = ai_client or SiliconFlowClient()
        self.embedding_device = self._configure_embedding_device()

        # 简化系统提示，避免token超限
        self.conversation_history = [
            {
                "role": "system",
                "content": (
                    "你是一个图书馆助手，负责帮助用户查找书籍位置，以及介绍书籍的详细内容。"
                    "你可以访问一个包含数万本书籍的数据库。"
                    "当用户询问书籍位置时，请根据数据库信息回答具体位置。"
                    "如果书籍不在数据库中，请如实告知用户。"
                    "请保持友好、专业的服务态度。"
                )
            }
        ]
        self.last_location = None
        self.last_book_title = None
        self.last_book_candidates = []

        # 在初始化时清理旧的缓存文件
        self._cleanup_old_cache_files()

        # 使用项目内缓存的本地模型
        print("🧠 开始加载语义嵌入模型...")
        local_model_path = Path(local_model_path) if local_model_path else DEFAULT_EMBEDDING_MODEL_DIR
        if not local_model_path.is_absolute():
            local_model_path = PROJECT_DIR / local_model_path
        self.embedding_model_name = DEFAULT_EMBEDDING_MODEL_ID

        if local_model_path.exists():
            print(f"📁 使用本地模型: {local_model_path}")
            model_choice = str(local_model_path)
        else:
            model_choice = DEFAULT_EMBEDDING_MODEL_ID
            print(f"🤖 本地模型不存在，尝试从模型名加载: {model_choice}")
        self.embedding_model = self._load_model_with_progress(model_choice)

        print("📚 开始处理书籍信息嵌入向量...")
        self.book_metadatas = self._prepare_book_metadata()
        print(f"📖 共有 {len(self.book_metadatas)} 本书籍需要处理")

        # 智能加载嵌入向量
        self.book_embeddings = self._smart_load_embeddings()

        print("✅ 书籍信息嵌入处理完成！")
        print("🎊 图书馆助手初始化完成，准备就绪！")

    def get_ai_response(self, prompt):
        """获取AI的流式响应并返回完整回复"""
        print(f"💭 处理用户查询: {prompt}")
        # 添加用户消息到历史记录
        self.conversation_history.append({"role": "user", "content": prompt})

        followup_book = self._resolve_book_followup(prompt)
        book_related = self._is_book_intent(prompt)
        similar_books = []
        if followup_book:
            print(f"🔁 检测到追问，沿用上一轮当前图书: {followup_book.get('书名')}")
            similar_books = [followup_book]
        elif book_related:
            print("🔍 优先执行本地书名匹配...")
            similar_books = self.search_books_by_title(prompt)
            if similar_books:
                print(f"✅ 本地书名匹配到 {len(similar_books)} 本相关书籍")
            else:
                print("🔍 本地书名未命中，执行语义搜索...")
                similar_books = self.search_similar_books(prompt)
                print(f"✅ 语义搜索找到 {len(similar_books)} 本相关书籍")
        elif len(prompt.strip()) >= 2:
            print("🔍 非明确图书问题，尝试语义搜索辅助判断...")
            similar_books = self.search_similar_books(prompt)
            print(f"✅ 找到 {len(similar_books)} 本相关书籍")

        if similar_books:
            first_book = similar_books[0]
            self.last_book_title = first_book.get("书名") or self.last_book_title
            self.last_location = first_book.get("图书位置") or self.last_location
            self.last_book_candidates = similar_books[:8]

        # 构建请求体
        payload_messages = [message.copy() for message in self.conversation_history]
        payload = {
            "model": self.ai_client.model,
            "messages": payload_messages,
            "stream": True,
            "temperature": 0.3,
            "max_tokens": 4096,
        }

        # 如果有馆藏检索结果，添加到用户消息中作为强约束上下文
        if similar_books:
            search_context = "\n\n【数据库中的书籍信息】\n"
            for i, book in enumerate(similar_books, 1):
                # 使用数据库中实际存在的信息，包括ISBN和豆瓣评分
                book_info = f"{i}. 《{book['书名']}》"
                if book.get('作者'):
                    book_info += f"，作者：{book['作者']}"
                if book.get('出版社'):
                    book_info += f"，出版社：{book['出版社']}"
                if book.get('ISBN'):
                    book_info += f"，ISBN：{book['ISBN']}"
                if book.get('豆瓣评分'):
                    book_info += f"，豆瓣评分：{book['豆瓣评分']}"
                if book.get('内容简介'):
                    book_info += f"，简介：{book['内容简介']}"
                book_info += f"，位置：{book['图书位置']}"
                search_context += book_info + "\n"

            primary_book = similar_books[0]
            search_context += "\n【强制回答规则】\n"
            search_context += (
                f"1. 用户要找的书已经在本地图书数据库中命中，首选匹配是"
                f"《{primary_book.get('书名', '')}》，位置：{primary_book.get('图书位置', '暂无位置')}。\n"
            )
            search_context += "2. 严禁回答“知识库没有”“数据库没有”“没有找到这本书”。\n"
            search_context += "3. 如果用户输入书名有错别字，请说明已按馆藏最相近书名匹配，并使用数据库中的真实书名回答。\n"
            search_context += "4. 只能使用上述提供的书籍信息，不要编造不存在的作者、评分、简介。\n"
            search_context += "5. 图书位置必须完整提供，不能只说区域。\n"
            search_context += "6. 如果同名书有多个版本或多个位置，请列出主要匹配项并提醒用户确认版本。\n"
            search_context += "7. 如果数据库中没有某些字段信息，请如实说该字段暂无记录，但不能否认这本书存在。\n"

            # 将搜索上下文添加到用户消息中
            payload["messages"][-1]["content"] = prompt + search_context
            print("📋 已将馆藏命中结果和强制指令添加到上下文")

        print("🌐 发送请求到AI API...")
        print(f"📊 当前对话历史消息数: {len(self.conversation_history)}")
        full_content, error = self.ai_client.stream_chat(payload)
        if error:
            return None, error

        # 添加AI回复到历史记录
        if full_content:
            if similar_books and self._looks_like_known_book_denial(full_content):
                print("⚠️ AI回复否认了已命中的馆藏，已改用本地馆藏结果回答")
                full_content = self._build_local_book_response(prompt, similar_books)
            ai_response_entry = {"role": "assistant", "content": full_content}
            self.conversation_history.append(ai_response_entry)
            self._extract_location_and_title(full_content)
            print("✅ AI响应处理完成")

        return full_content, None

    def _resolve_book_followup(self, prompt):
        """识别“这本书/它/刚才那个”这类追问，并沿用最近一次馆藏上下文。"""
        if not self.last_book_candidates:
            return None

        text = str(prompt or "").strip()
        if not text:
            return None

        pronouns = [
            "这个书", "这个书籍", "这本书", "这本", "这书", "这本书籍",
            "它", "他", "她", "这个", "那个", "刚才那个", "上面那个",
            "刚才这本", "上一本", "上一条", "前面那个", "该书", "本书",
        ]
        followup_actions = [
            "介绍", "详细", "详情", "内容", "讲讲", "说了什么", "讲了什么",
            "作者", "出版社", "评分", "位置", "在哪", "导航", "带我去",
        ]
        asks_followup = any(word in text for word in pronouns) or (
            len(text) <= 18 and any(word in text for word in followup_actions)
        )
        if not asks_followup:
            return None

        numbered = re.search(r"(第|选)?\s*([1-9])\s*(个|本|号)?", text)
        if numbered:
            index = int(numbered.group(2)) - 1
            if 0 <= index < len(self.last_book_candidates):
                return self.last_book_candidates[index]

        if self.last_book_title:
            for book in self.last_book_candidates:
                if book.get("书名") == self.last_book_title:
                    return book

        return self.last_book_candidates[0]

    @staticmethod
    def _looks_like_known_book_denial(response):
        denial_phrases = [
            "没有找到",
            "未找到",
            "没有在",
            "数据库中没有",
            "知识库没有",
            "不存在这本书",
            "没有这本书",
            "未能找到",
        ]
        return any(phrase in str(response or "") for phrase in denial_phrases)

    def _build_local_book_response(self, prompt, books):
        book = books[0]
        title = book.get("书名", "")
        author = book.get("作者", "")
        publisher = book.get("出版社", "")
        score = book.get("豆瓣评分", "")
        isbn = book.get("ISBN", "")
        location = book.get("图书位置", "暂无位置")
        intro = str(book.get("内容简介", "") or "").strip()
        match_type = book.get("匹配方式", "馆藏匹配")

        lines = [f"已在本地馆藏中找到《{title}》。"]
        if match_type and "精确" not in match_type:
            lines.append(f"你输入的书名可能有些偏差，我按馆藏中的《{title}》进行匹配。")

        details = []
        if author:
            details.append(f"作者：{author}")
        if publisher:
            details.append(f"出版社：{publisher}")
        if score:
            details.append(f"豆瓣评分：{score}")
        if isbn:
            details.append(f"ISBN：{isbn}")
        details.append(f"馆藏位置：{location}")
        lines.append("；".join(details) + "。")

        wants_detail = any(keyword in prompt for keyword in ["介绍", "详细", "详情", "内容", "讲讲"])
        if wants_detail and intro:
            lines.append("")
            lines.append("内容简介：")
            lines.append(intro[:700] + ("..." if len(intro) > 700 else ""))
        elif wants_detail:
            lines.append("")
            lines.append("这本书在馆藏数据中暂无内容简介记录，但位置信息已经确认。")

        if len(books) > 1:
            lines.append("")
            lines.append("另外还匹配到其他版本，可以继续说明作者或出版社来缩小范围。")

        return "\n".join(lines)

    def _extract_location_and_title(self, response):
        """从AI回复中提取位置信息和书名"""
        # 尝试匹配位置信息
        location_match = re.search(
            r'(位置|在|位于)\s*([A-Z]|历史与社会科学|设计与技术|\b[A-Z]区\b|\b[A-Z]位置\b)',
            response
        )
        if location_match:
            loc = location_match.group(2)
            if loc:
                self.last_location = loc
                print(f"📍 提取到位置信息: {loc}")

        # 尝试匹配书名
        book_match = re.search(r'《(.+?)》', response)
        if book_match:
            self.last_book_title = book_match.group(1)
            print(f"📖 提取到书名: {self.last_book_title}")

    def handle_navigation_request(self, user_input):
        """处理导航请求"""
        print(f"🧭 处理导航请求: {user_input}")
        # 尝试从用户输入中提取书名
        if not self.last_book_title:
            book_match = re.search(r'《(.+?)》', user_input)
            if book_match:
                self.last_book_title = book_match.group(1)
                print(f"📖 从用户输入提取书名: {self.last_book_title}")
            else:
                title_matches = self.search_books_by_title(user_input, top_k=1)
                if title_matches:
                    self.last_book_title = title_matches[0]["书名"]
                    self.last_location = title_matches[0]["图书位置"]
                    print(f"📖 从用户输入匹配到书名: {self.last_book_title}")
                    print(f"📍 匹配到书籍位置: {self.last_location}")

        # 如果位置信息缺失但书名存在，尝试查找位置
        if not self.last_location and self.last_book_title:
            print(f"🔍 根据书名查找位置: {self.last_book_title}")
            title_matches = self.search_books_by_title(self.last_book_title, top_k=1)
            if title_matches:
                self.last_book_title = title_matches[0]["书名"]
                self.last_location = title_matches[0]["图书位置"]
                print(f"📍 找到书籍位置: {self.last_location}")

        if not self.last_location:
            return "抱歉，我还没有记录任何位置信息，请先查询一本书的位置。"

        if not self.last_book_title:
            return f"请前往位置 {self.last_location} 寻找您要的书籍。"

        return f"请前往位置 {self.last_location} 寻找《{self.last_book_title}》。"

    def get_conversation_history(self):
        """获取对话历史"""
        return self.conversation_history.copy()
