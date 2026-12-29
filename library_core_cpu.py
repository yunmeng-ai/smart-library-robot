"""兼容旧入口：核心实现已拆到 core 包。"""

from core.ai_client import API_KEY, API_URL, CHAT_MODEL, SiliconFlowClient
from core.embedding_search import (
    DEFAULT_EMBEDDING_DEVICE,
    DEFAULT_EMBEDDING_MODEL_DIR,
    DEFAULT_EMBEDDING_MODEL_ID,
    EmbeddingSearchMixin,
)
from core.library_assistant import BOOK_DATA, LibraryAssistant, load_book_data_from_files

__all__ = [
    "API_KEY",
    "API_URL",
    "BOOK_DATA",
    "CHAT_MODEL",
    "DEFAULT_EMBEDDING_DEVICE",
    "DEFAULT_EMBEDDING_MODEL_DIR",
    "DEFAULT_EMBEDDING_MODEL_ID",
    "EmbeddingSearchMixin",
    "LibraryAssistant",
    "SiliconFlowClient",
    "load_book_data_from_files",
]

