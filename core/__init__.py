from .book_repository import (
    BOOK_DATA_FILENAMES,
    extract_book_query_terms,
    load_book_data,
    normalize_book_text,
    search_books_by_title,
)
from .lookup_assistant import LookupOnlyAssistant
from .ai_client import SiliconFlowClient

__all__ = [
    "BOOK_DATA",
    "BOOK_DATA_FILENAMES",
    "LibraryAssistant",
    "LookupOnlyAssistant",
    "SiliconFlowClient",
    "extract_book_query_terms",
    "load_book_data",
    "normalize_book_text",
    "search_books_by_title",
]


def __getattr__(name):
    if name in {"BOOK_DATA", "LibraryAssistant"}:
        from .library_assistant import BOOK_DATA, LibraryAssistant

        return {"BOOK_DATA": BOOK_DATA, "LibraryAssistant": LibraryAssistant}[name]
    raise AttributeError(f"module 'core' has no attribute {name!r}")
