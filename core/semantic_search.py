import re

from .book_repository import (
    extract_book_query_terms,
    identify_book_from_prompt,
    normalize_book_text,
    search_books_by_title as repository_search_books_by_title,
)
from .embedding_dependencies import require_sentence_transformers, require_torch


class SemanticSearchMixin:
    def _prepare_book_metadata(self):
        """准备书籍的元数据，组合多个字段用于语义搜索"""
        metadatas = []
        for book in self.book_data:
            # 组合多个字段创建更丰富的文本描述
            metadata_parts = [
                book.get("书名", ""),
                book.get("作者", ""),
                book.get("出版社", ""),
                book.get("内容简介", "")[:200],  # 限制内容简介长度避免过长
                book.get("ISBN", ""),  # 添加ISBN信息
                str(book.get("豆瓣评分", "")),  # 添加豆瓣评分信息
            ]
            # 过滤空值并组合
            combined_metadata = " ".join([part for part in metadata_parts if part])
            metadatas.append(combined_metadata)
        return metadatas

    @staticmethod
    def _normalize_book_text(text):
        """归一化书名/查询文本，便于做稳定的本地匹配。"""
        return normalize_book_text(text)

    def _extract_book_query_terms(self, prompt):
        """从用户问题中提取可能的书名关键词。"""
        return extract_book_query_terms(prompt)

    @staticmethod
    def _is_book_intent(prompt):
        """判断用户问题是否明显和图书查询相关。"""
        keywords = [
            "书", "书籍", "图书", "推荐", "位置", "在哪", "哪里", "哪儿",
            "有没有", "查询", "查找", "借阅", "作者", "出版社", "isbn", "ISBN"
        ]
        return bool(re.search(r"《[^》]+》", prompt)) or any(keyword in prompt for keyword in keywords)

    def search_books_by_title(self, prompt, top_k=8):
        """优先按本地书名做精确/包含匹配，避免大模型误判知识库不存在。"""
        results = repository_search_books_by_title(prompt, self.book_data, top_k=top_k)
        for result in results:
            result.setdefault("内容简介", "")
            result.setdefault("相似度", result.get("匹配分数", 1.0))
            result.setdefault("豆瓣评分", "")
        return results

    def identify_book_from_prompt(self, prompt):
        return identify_book_from_prompt(prompt, self.book_data)

    def search_similar_books(self, query, top_k=3):
        """
        根据用户输入的文本搜索最相似的书籍
        """
        # 检查嵌入向量是否正常加载
        if self.book_embeddings is None:
            print("❌ 错误：嵌入向量未正确加载")
            return []

        if len(self.book_embeddings) == 0:
            print("❌ 错误：嵌入向量为空")
            return []

        print(f"🔍 执行语义搜索，使用 {len(self.book_embeddings)} 个嵌入向量...")

        # 生成查询文本的嵌入向量
        query_embedding = self.embedding_model.encode(
            query,
            convert_to_tensor=True,
            normalize_embeddings=True,
            device=self.embedding_device
        )

        # 计算相似度
        torch = require_torch()
        _, util = require_sentence_transformers()
        cos_scores = util.cos_sim(query_embedding, self.book_embeddings)[0]

        # 获取最相似的结果
        top_k = min(top_k, len(self.book_metadatas))
        top_results = torch.topk(cos_scores, k=top_k)

        # 整理结果
        similar_books = []
        for score, idx in zip(top_results[0], top_results[1]):
            book = self.book_data[int(idx)]
            similar_books.append({
                "书名": book.get("书名", ""),
                "作者": book.get("作者", ""),
                "出版社": book.get("出版社", ""),
                "内容简介": self._truncate_text(book.get("内容简介", ""), 100),
                "图书位置": book.get("图书位置", ""),
                "相似度": float(score),
                "ISBN": book.get("ISBN", ""),  # 添加ISBN信息
                "豆瓣评分": book.get("豆瓣评分", "")  # 添加豆瓣评分信息
            })

        return similar_books

    def _truncate_text(self, text, max_length):
        """截断文本并添加省略号"""
        if len(text) <= max_length:
            return text
        return text[:max_length] + "..."
