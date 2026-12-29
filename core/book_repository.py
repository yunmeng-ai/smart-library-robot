import json
import re
from difflib import SequenceMatcher
from pathlib import Path
from typing import Iterable

from config.settings import DATA_DIR, JSON_FILE_PATHS

BOOK_DATA_FILENAMES = ("流行.json", "文化.json", "文学.json", "科技.json")

NOISE_WORDS = [
    "请问", "麻烦", "帮我", "给我", "你", "我想", "想要", "我要", "有没有", "是否有",
    "这本书", "那本书", "一本书", "这个书", "那个书", "这本", "那本", "这个", "那个",
    "图书", "书籍", "书",
    "在哪里", "在哪儿", "在哪", "哪里", "哪儿", "什么位置", "位置",
    "查询", "查找", "查一下", "查", "找一下", "找", "借阅", "借",
    "给我", "一下", "介绍一下", "介绍", "详细内容", "详细信息", "详情", "内容",
    "导航", "带我去", "带路",
    "带我找", "吗", "呢", "啊", "的",
]


def load_book_data(file_paths: Iterable[Path] | None = None) -> list[dict]:
    """轻量加载本地馆藏 JSON，不导入语义模型。"""
    paths = list(file_paths or JSON_FILE_PATHS)
    all_books: list[dict] = []

    for path in paths:
        path = Path(path)
        if not path.is_absolute():
            path = DATA_DIR / path

        try:
            with open(path, "r", encoding="utf-8") as f:
                books = json.load(f)
        except Exception as e:
            print(f"加载馆藏数据失败 {path}: {e}")
            continue

        if isinstance(books, list):
            all_books.extend(book for book in books if isinstance(book, dict))

    print(f"轻量馆藏数据已加载 {len(all_books)} 条")
    return all_books


def normalize_book_text(text) -> str:
    text = str(text or "").lower()
    return re.sub(r"[《》〈〉“”\"'‘’\s,，。.!！?？:：;；、\-_\\/\\|()（）\[\]【】]+", "", text)


def _char_bigrams(text: str) -> set[str]:
    if len(text) < 2:
        return {text} if text else set()
    return {text[i:i + 2] for i in range(len(text) - 1)}


def _title_similarity(term: str, title: str) -> float:
    if not term or not title:
        return 0.0
    term_bigrams = _char_bigrams(term)
    title_bigrams = _char_bigrams(title)
    overlap = len(term_bigrams & title_bigrams) / max(1, len(title_bigrams))
    ratio = SequenceMatcher(None, term, title).ratio()
    same_positions = sum(1 for left, right in zip(term, title) if left == right)
    positional = same_positions / max(len(term), len(title))
    return max(ratio, overlap, positional)


def _is_probable_title_match(term: str, title: str, score: float, min_score: float) -> bool:
    if len(term) < 2 or len(title) < 2:
        return False
    if score >= min_score:
        return True
    if len(term) == len(title) and len(title) >= 3:
        same_positions = sum(1 for left, right in zip(term, title) if left == right)
        return same_positions >= len(title) - 1
    return False


def _candidate_fragments(prompt: str) -> list[str]:
    cleaned = str(prompt or "")
    for word in NOISE_WORDS:
        cleaned = cleaned.replace(word, " ")
    fragments = re.split(r"[\s,，。.!！?？:：;；、]+", cleaned)
    candidates = []
    for fragment in fragments:
        normalized = normalize_book_text(fragment)
        if len(normalized) >= 2:
            candidates.append(fragment.strip())
    return candidates


def extract_book_query_terms(prompt: str) -> list[str]:
    terms: list[str] = []
    for title in re.findall(r"《([^》]+)》", prompt):
        title = title.strip()
        if title:
            terms.append(title)

    cleaned = str(prompt or "")
    for word in NOISE_WORDS:
        cleaned = cleaned.replace(word, "")
    cleaned = cleaned.strip()
    if cleaned:
        terms.append(cleaned)
    terms.extend(_candidate_fragments(prompt))

    unique_terms: list[str] = []
    seen: set[str] = set()
    for term in terms:
        normalized = normalize_book_text(term)
        if len(normalized) < 2 or normalized in seen:
            continue
        seen.add(normalized)
        unique_terms.append(term)
    return unique_terms


def identify_book_from_prompt(prompt: str, book_data: Iterable[dict], min_score: float = 0.72) -> dict | None:
    """从自然语言问题中识别馆藏中的真实书名。

    只返回本地馆藏里存在的书，避免 GUI 把整句误当成“当前图书”。
    """
    books = list(book_data)
    terms = extract_book_query_terms(prompt)
    if not terms:
        return None

    def build_result(book: dict, match_type: str, score: float) -> dict:
        return {
            "书名": book.get("书名", ""),
            "作者": book.get("作者", ""),
            "出版社": book.get("出版社", ""),
            "内容简介": book.get("内容简介", ""),
            "图书位置": book.get("图书位置", ""),
            "ISBN": book.get("ISBN", ""),
            "豆瓣评分": book.get("豆瓣评分", ""),
            "匹配方式": match_type,
            "匹配分数": round(score, 4),
        }

    normalized_terms = [normalize_book_text(term) for term in terms]

    for normalized_term in normalized_terms:
        for book in books:
            title = normalize_book_text(book.get("书名", ""))
            if title and title == normalized_term:
                return build_result(book, "书名精确匹配", 1.0)

    for normalized_term in normalized_terms:
        for book in books:
            title = normalize_book_text(book.get("书名", ""))
            if len(title) < 2 or len(normalized_term) < 2:
                continue
            if len(title) <= 2 and title != normalized_term:
                continue
            if normalized_term in title or title in normalized_term:
                base = min(len(normalized_term), len(title)) / max(len(normalized_term), len(title))
                return build_result(book, "书名包含匹配", max(0.86, base))

    best_book = None
    best_score = 0.0
    best_type = "书名相似匹配"
    for normalized_term in normalized_terms:
        for book in books:
            title = normalize_book_text(book.get("书名", ""))
            if len(title) < 2:
                continue
            score = _title_similarity(normalized_term, title)
            if score > best_score:
                best_book = book
                best_score = score

    if best_book and _is_probable_title_match(
        max(normalized_terms, key=lambda term: _title_similarity(term, normalize_book_text(best_book.get("书名", "")))),
        normalize_book_text(best_book.get("书名", "")),
        best_score,
        min_score,
    ):
        return build_result(best_book, best_type, best_score)
    return None


def search_books_by_title(prompt: str, book_data: Iterable[dict], top_k: int = 8) -> list[dict]:
    terms = extract_book_query_terms(prompt)
    if not terms:
        return []

    results: list[dict] = []
    seen: set[tuple[str, str, str, str]] = set()

    def add_result(book: dict, match_type: str) -> bool:
        key = (
            book.get("书名", ""),
            book.get("作者", ""),
            book.get("ISBN", ""),
            book.get("图书位置", ""),
        )
        if key in seen:
            return len(results) >= top_k
        seen.add(key)
        results.append({
            "书名": book.get("书名", ""),
            "作者": book.get("作者", ""),
            "出版社": book.get("出版社", ""),
            "内容简介": book.get("内容简介", ""),
            "图书位置": book.get("图书位置", ""),
            "ISBN": book.get("ISBN", ""),
            "豆瓣评分": book.get("豆瓣评分", ""),
            "匹配方式": match_type,
        })
        return len(results) >= top_k

    books = list(book_data)
    for term in terms:
        normalized_term = normalize_book_text(term)
        for book in books:
            if normalize_book_text(book.get("书名", "")) == normalized_term:
                if add_result(book, "书名精确匹配"):
                    return results
    if results:
        return results

    for term in terms:
        normalized_term = normalize_book_text(term)
        for book in books:
            normalized_title = normalize_book_text(book.get("书名", ""))
            if len(normalized_title) < 2 or len(normalized_term) < 2:
                continue
            if len(normalized_title) <= 2 and normalized_title != normalized_term:
                continue
            if normalized_title and (normalized_term in normalized_title or normalized_title in normalized_term):
                if add_result(book, "书名包含匹配"):
                    return results
    if results:
        return results

    fuzzy_match = identify_book_from_prompt(prompt, books)
    if fuzzy_match:
        fuzzy_key = (
            fuzzy_match.get("书名", ""),
            fuzzy_match.get("作者", ""),
            fuzzy_match.get("ISBN", ""),
            fuzzy_match.get("图书位置", ""),
        )
        if fuzzy_key not in seen:
            results.append(fuzzy_match)

    return results
