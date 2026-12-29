from .embedding_model import (
    DEFAULT_EMBEDDING_DEVICE,
    DEFAULT_EMBEDDING_MODEL_DIR,
    DEFAULT_EMBEDDING_MODEL_ID,
    EmbeddingModelMixin,
)
from .embedding_cache import EmbeddingCacheMixin
from .semantic_search import SemanticSearchMixin


class EmbeddingSearchMixin(EmbeddingModelMixin, EmbeddingCacheMixin, SemanticSearchMixin):
    pass