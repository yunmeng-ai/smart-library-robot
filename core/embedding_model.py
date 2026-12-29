import os

from config.settings import MODEL_CACHE_DIR
from .embedding_dependencies import require_sentence_transformers, require_torch

DEFAULT_EMBEDDING_MODEL_ID = "Qwen/Qwen3-Embedding-0.6B"
DEFAULT_EMBEDDING_MODEL_DIR = MODEL_CACHE_DIR / "Qwen_Qwen3-Embedding-0.6B"
DEFAULT_EMBEDDING_DEVICE = os.getenv("EMBEDDING_DEVICE", "auto").strip().lower()


class EmbeddingModelMixin:
    def _configure_embedding_device(self):
        """配置嵌入模型运行设备，默认有CUDA就用GPU。"""
        requested_device = DEFAULT_EMBEDDING_DEVICE
        if requested_device not in {"auto", "cpu", "cuda"}:
            print(f"⚠️ 未知 EMBEDDING_DEVICE={requested_device}，已回退到 auto")
            requested_device = "auto"

        torch = require_torch()
        cuda_available = torch.cuda.is_available()
        if requested_device == "cuda" and not cuda_available:
            print("⚠️ 已请求使用CUDA，但当前PyTorch检测不到可用GPU，回退到CPU")
            requested_device = "cpu"

        if requested_device == "auto":
            device = "cuda" if cuda_available else "cpu"
        else:
            device = requested_device

        print(f"🔍 嵌入模型设备模式: {requested_device}")
        if device == "cuda":
            gpu_name = torch.cuda.get_device_name(0)
            print(f"✅ 使用GPU生成嵌入向量: {gpu_name}")
        else:
            print("✅ 使用CPU生成嵌入向量")
            print("💻 CPU计算速度较慢，如有NVIDIA显卡可设置 EMBEDDING_DEVICE=cuda")
        return device

    def _load_model_with_progress(self, model_name: str):
        """直接从本地加载模型 - 不进行下载"""
        current_dir = os.path.dirname(os.path.abspath(__file__))

        device = self.embedding_device
        print(f"🚀 嵌入模型使用设备: {device}")

        # 检查是本地路径还是模型名称
        if os.path.exists(model_name):
            # 如果是本地路径，直接加载
            print(f"📁 从本地路径加载模型: {model_name}")
            try:
                SentenceTransformer, _ = require_sentence_transformers()
                model = SentenceTransformer(model_name)
                model = model.to(device)
                print("✅ 本地模型加载成功！")
                return model
            except Exception as e:
                print(f"❌ 本地模型加载失败: {e}")
                print("🔄 尝试从默认缓存目录加载...")
                # 如果本地路径加载失败，尝试从缓存目录加载
                cache_dir = str(MODEL_CACHE_DIR)
                model_name = self.embedding_model_name
        else:
            # 如果是模型名称，尝试从缓存加载
            cache_dir = str(MODEL_CACHE_DIR)
            print(f"📁 模型缓存路径: {cache_dir}")

        # 尝试从缓存加载模型
        max_retries = 2
        for attempt in range(max_retries):
            try:
                if attempt == 0:
                    print("🔄 尝试从缓存加载模型...")
                else:
                    print(f"🔄 重试加载模型 (尝试 {attempt + 1}/{max_retries})...")

                # 直接加载模型，不设置cache_folder让sentence-transformers自动查找
                SentenceTransformer, _ = require_sentence_transformers()
                model = SentenceTransformer(model_name)
                model = model.to(device)
                print(f"✅ 模型已加载到 {device} 内存！")
                return model

            except Exception as e:
                print(f"❌ 模型加载失败 (尝试 {attempt + 1}): {e}")

                if attempt < max_retries - 1:
                    print("🔄 检查缓存目录...")
                    # 列出缓存目录内容用于调试
                    if os.path.exists(cache_dir):
                        print(f"📁 缓存目录内容: {os.listdir(cache_dir)}")
                    continue
                else:
                    print("❌ 所有尝试都失败，使用虚拟模型...")
                    # 创建虚拟模型作为最后手段
                    return self._create_dummy_model()

        # 如果所有重试都失败，返回虚拟模型
        return self._create_dummy_model()

    def _create_dummy_model(self):
        """创建虚拟模型作为备用"""
        print("⚠️ 创建虚拟模型用于基本功能...")

        class DummyModel:
            def encode(self, texts, **kwargs):
                # 返回随机嵌入向量
                import numpy as np
                if isinstance(texts, str):
                    texts = [texts]
                return np.random.randn(len(texts), 384)

        return DummyModel()
