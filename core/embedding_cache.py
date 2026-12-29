import hashlib
import os
import pickle
import shutil
import time

from config.settings import MODEL_CACHE_DIR
from .embedding_dependencies import require_torch, require_tqdm


class EmbeddingCacheMixin:
    def _get_embeddings_cache_path(self):
        """获取嵌入向量缓存文件路径"""
        cache_dir = str(MODEL_CACHE_DIR)
        os.makedirs(cache_dir, exist_ok=True)
        return os.path.join(cache_dir, "book_embeddings.pkl")

    def _cleanup_old_cache_files(self):
        """清理旧的缓存文件，只保留最新的"""
        cache_dir = os.path.dirname(self._get_embeddings_cache_path())
        if not os.path.exists(cache_dir):
            return

        # 查找所有相关的缓存文件
        cache_files = []
        for file in os.listdir(cache_dir):
            if file.startswith("book_embeddings") and file.endswith(".pkl"):
                file_path = os.path.join(cache_dir, file)
                # 获取文件修改时间
                mtime = os.path.getmtime(file_path)
                cache_files.append((file_path, mtime))

        # 如果没有多个缓存文件，直接返回
        if len(cache_files) <= 1:
            return

        # 按修改时间排序，最新的在前
        cache_files.sort(key=lambda x: x[1], reverse=True)

        # 保留最新的文件，删除其他旧文件
        kept_file = cache_files[0][0]
        deleted_count = 0

        for file_path, mtime in cache_files[1:]:
            try:
                os.remove(file_path)
                deleted_count += 1
                print(f"🗑️  删除旧缓存文件: {os.path.basename(file_path)}")
            except Exception as e:
                print(f"⚠️  删除旧缓存文件失败 {file_path}: {e}")

        if deleted_count > 0:
            print(f"✅ 缓存清理完成，删除了 {deleted_count} 个旧缓存文件")
            print(f"📁 保留的缓存文件: {os.path.basename(kept_file)}")

    def _get_data_signature(self):
        """
        生成数据签名，用于检测数据变化
        使用关键字段的组合来生成签名
        """
        signature_parts = []
        for book in self.book_data:
            # 使用书名、作者、位置、ISBN等关键字段
            book_signature = f"{book.get('书名', '')}|{book.get('作者', '')}|{book.get('图书位置', '')}|{book.get('ISBN', '')}|{book.get('豆瓣评分', '')}"
            signature_parts.append(book_signature)

        # 排序确保顺序不影响签名
        signature_parts.sort()
        data_str = "||".join(signature_parts)
        return hashlib.md5(data_str.encode('utf-8')).hexdigest()

    def _check_cache_validity(self, cache_path):
        """
        检查缓存文件的有效性
        返回: (是否有效, 错误信息)
        """
        if not os.path.exists(cache_path):
            return False, "缓存文件不存在"

        try:
            with open(cache_path, 'rb') as f:
                cache_data = pickle.load(f)

            # 检查缓存数据结构
            required_keys = ['embeddings', 'data_signature', 'book_count', 'created_time']
            for key in required_keys:
                if key not in cache_data:
                    return False, f"缓存缺少必要字段: {key}"

            # 检查数据签名是否匹配
            current_signature = self._get_data_signature()
            if cache_data.get('data_signature') != current_signature:
                return False, "数据签名不匹配，数据已更新"

            # 检查书籍数量是否一致
            if cache_data.get('book_count') != len(self.book_metadatas):
                return False, f"书籍数量不匹配: 缓存 {cache_data.get('book_count')} vs 当前 {len(self.book_metadatas)}"

            # 检查模型是否一致，避免新模型误用旧模型生成的向量
            cached_model_name = cache_data.get('model_name')
            if cached_model_name != self.embedding_model_name:
                return False, f"模型不匹配: 缓存 {cached_model_name} vs 当前 {self.embedding_model_name}"

            # 检查嵌入向量形状是否匹配
            embeddings = cache_data['embeddings']
            if len(embeddings) != len(self.book_metadatas):
                return False, f"嵌入向量数量不匹配: {len(embeddings)} vs {len(self.book_metadatas)}"

            return True, "缓存有效"

        except Exception as e:
            return False, f"缓存文件损坏: {str(e)}"

    def _smart_load_embeddings(self):
        """
        智能加载嵌入向量
        1. 检查缓存是否存在且有效
        2. 如果有效则加载
        3. 如果无效则重新计算并更新缓存
        """
        cache_path = self._get_embeddings_cache_path()

        # 检查缓存有效性
        is_valid, message = self._check_cache_validity(cache_path)

        if is_valid:
            print(f"✅ {message}")
            print("🔄 加载缓存的嵌入向量...")
            with open(cache_path, 'rb') as f:
                cache_data = pickle.load(f)
            print(f"📊 成功加载 {cache_data.get('book_count', '未知')} 本书籍的嵌入向量")
            print(f"🕒 缓存创建时间: {time.ctime(cache_data.get('created_time', 0))}")
            embeddings = cache_data['embeddings']
            if hasattr(embeddings, 'to'):
                embeddings = embeddings.to(self.embedding_device)
            return embeddings
        else:
            print(f"🔄 {message}，需要重新计算嵌入向量")
            # 在创建新缓存前备份旧缓存（如果有）
            self._backup_old_cache(cache_path)
            return self._create_new_embeddings(cache_path)

    def _backup_old_cache(self, current_cache_path):
        """备份旧的缓存文件"""
        if not os.path.exists(current_cache_path):
            return

        try:
            # 创建备份文件名（带时间戳）
            timestamp = time.strftime("%Y%m%d_%H%M%S")
            backup_filename = f"book_embeddings_backup_{timestamp}.pkl"
            backup_path = os.path.join(os.path.dirname(current_cache_path), backup_filename)

            # 复制文件
            shutil.copy2(current_cache_path, backup_path)
            print(f"📦 已备份旧缓存: {backup_filename}")

        except Exception as e:
            print(f"⚠️  备份旧缓存失败: {e}")

    def _create_new_embeddings(self, cache_path):
        """创建新的嵌入向量。"""
        device = self.embedding_device
        print(f"🔄 计算新的嵌入向量（{device}模式）...")
        print("⏳ 请耐心等待，首次计算会生成本地缓存...")

        batch_size = 32 if device == "cuda" else 16
        print(f"⚡ 嵌入计算: 使用设备 {device}，批次大小 {batch_size}")

        start_time = time.time()

        try:
            # 显示进度条计算嵌入向量
            embeddings = self.embedding_model.encode(
                self.book_metadatas,
                convert_to_tensor=True,
                show_progress_bar=True,
                batch_size=batch_size,
                normalize_embeddings=True,
                device=device
            )

            computation_time = time.time() - start_time
            print(f"⏱️ 嵌入计算完成！耗时: {self._format_time(computation_time)}")

            # 显示处理速度
            speed = len(self.book_metadatas) / computation_time
            print(f"🚀 处理速度: {speed:.1f} 条/秒")

        except RuntimeError as e:
            if "out of memory" in str(e):
                print("❌ 内存不足，尝试减小批次大小...")
                # 减小批次大小重试
                return self._create_new_embeddings_with_smaller_batch(cache_path)
            else:
                raise e

        # 创建缓存数据
        cache_data = {
            'embeddings': embeddings.cpu() if hasattr(embeddings, 'cpu') else embeddings,
            'data_signature': self._get_data_signature(),
            'book_count': len(self.book_metadatas),
            'created_time': time.time(),
            'model_name': self.embedding_model_name,
            'embedding_dim': embeddings.shape[1] if hasattr(embeddings, 'shape') else 'unknown',
            'device_used': device,
            'computation_time': computation_time,
            'computation_speed': speed
        }

        # 保存到缓存
        try:
            with open(cache_path, 'wb') as f:
                pickle.dump(cache_data, f)
            print(f"💾 嵌入向量已保存到缓存: {cache_path}")
            print(f"📊 包含 {len(self.book_metadatas)} 本书籍，维度: {cache_data['embedding_dim']}")
            print("✅ 下次启动将快速加载缓存")

            # 保存后再次清理旧备份文件（避免备份文件积累）
            self._cleanup_old_backup_files()

        except Exception as e:
            print(f"⚠️  保存缓存失败: {e}，但不影响程序运行")

        return embeddings.to(device) if hasattr(embeddings, 'to') else embeddings

    def _create_new_embeddings_with_smaller_batch(self, cache_path):
        """使用更小的批次大小重新计算嵌入向量"""
        print("🔄 使用更小的批次大小重新计算...")

        device = self.embedding_device

        # 尝试更小的批次大小
        batch_sizes = [16, 8, 4, 2, 1] if device == "cuda" else [8, 4, 2, 1]

        for batch_size in batch_sizes:
            print(f"🔄 尝试批次大小: {batch_size}")

            try:
                start_time = time.time()

                embeddings = self.embedding_model.encode(
                    self.book_metadatas,
                    convert_to_tensor=True,
                    show_progress_bar=True,
                    batch_size=batch_size,
                    normalize_embeddings=True,
                    device=device
                )

                computation_time = time.time() - start_time
                print(f"✅ 成功使用批次大小 {batch_size}")
                print(f"⏱️ 嵌入计算完成！耗时: {self._format_time(computation_time)}")

                # 创建缓存数据
                cache_data = {
                    'embeddings': embeddings.cpu() if hasattr(embeddings, 'cpu') else embeddings,
                    'data_signature': self._get_data_signature(),
                    'book_count': len(self.book_metadatas),
                    'created_time': time.time(),
                    'model_name': self.embedding_model_name,
                    'embedding_dim': embeddings.shape[1],
                    'device_used': device,
                    'computation_time': computation_time,
                    'batch_size_used': batch_size
                }

                # 保存到缓存
                with open(cache_path, 'wb') as f:
                    pickle.dump(cache_data, f)

                print(f"💾 嵌入向量已保存到缓存")
                return embeddings

            except RuntimeError as e:
                if "out of memory" in str(e):
                    print(f"❌ 批次大小 {batch_size} 仍然内存不足，继续尝试更小批次")
                    if device == "cuda":
                        torch = require_torch()
                        torch.cuda.empty_cache()
                    continue
                else:
                    raise e

        # 如果所有批次大小都失败，使用逐条处理
        print("❌ 所有批次大小都失败，使用逐条处理")
        embeddings_list = []

        tqdm = require_tqdm()
        for i, metadata in enumerate(tqdm(self.book_metadatas, desc="逐条计算嵌入")):
            embedding = self.embedding_model.encode(
                [metadata],
                convert_to_tensor=True,
                normalize_embeddings=True,
                device=device
            )
            embeddings_list.append(embedding)

        # 合并所有嵌入向量
        torch = require_torch()
        embeddings = torch.cat(embeddings_list, dim=0)

        # 创建缓存数据
        cache_data = {
            'embeddings': embeddings.cpu() if hasattr(embeddings, 'cpu') else embeddings,
            'data_signature': self._get_data_signature(),
            'book_count': len(self.book_metadatas),
            'created_time': time.time(),
            'model_name': self.embedding_model_name,
            'embedding_dim': embeddings.shape[1],
            'device_used': device,
            'batch_size_used': 1
        }

        # 保存到缓存
        with open(cache_path, 'wb') as f:
            pickle.dump(cache_data, f)

        return embeddings.to(device) if hasattr(embeddings, 'to') else embeddings

    def _cleanup_old_backup_files(self, max_backups=3):
        """清理旧的备份文件，只保留最近的几个"""
        cache_dir = os.path.dirname(self._get_embeddings_cache_path())
        if not os.path.exists(cache_dir):
            return

        # 查找所有备份文件
        backup_files = []
        for file in os.listdir(cache_dir):
            if file.startswith("book_embeddings_backup_") and file.endswith(".pkl"):
                file_path = os.path.join(cache_dir, file)
                mtime = os.path.getmtime(file_path)
                backup_files.append((file_path, mtime))

        # 如果备份文件数量不超过限制，直接返回
        if len(backup_files) <= max_backups:
            return

        # 按修改时间排序，最新的在前
        backup_files.sort(key=lambda x: x[1], reverse=True)

        # 删除超出数量限制的旧备份文件
        deleted_count = 0
        for file_path, mtime in backup_files[max_backups:]:
            try:
                os.remove(file_path)
                deleted_count += 1
                print(f"🗑️  删除旧备份文件: {os.path.basename(file_path)}")
            except Exception as e:
                print(f"⚠️  删除备份文件失败 {file_path}: {e}")

        if deleted_count > 0:
            print(f"✅ 备份文件清理完成，删除了 {deleted_count} 个旧备份")

    @staticmethod
    def _format_time(seconds: float) -> str:
        """格式化时间显示"""
        if seconds < 60:
            return f"{seconds:.1f}秒"
        elif seconds < 3600:
            minutes = seconds / 60
            return f"{minutes:.1f}分钟"
        else:
            hours = seconds / 3600
            return f"{hours:.1f}小时"

    def get_cache_info(self):
        """
        获取缓存信息，用于调试和监控
        """
        cache_path = self._get_embeddings_cache_path()
        info = {
            'cache_path': cache_path,
            'cache_exists': os.path.exists(cache_path),
            'current_books_count': len(self.book_metadatas),
            'current_data_signature': self._get_data_signature()
        }

        if os.path.exists(cache_path):
            try:
                with open(cache_path, 'rb') as f:
                    cache_data = pickle.load(f)
                info.update({
                    'cached_books_count': cache_data.get('book_count'),
                    'cached_data_signature': cache_data.get('data_signature'),
                    'cache_created_time': time.ctime(cache_data.get('created_time', 0)),
                    'embedding_dim': cache_data.get('embedding_dim'),
                    'is_valid': cache_data.get('data_signature') == info['current_data_signature']
                })
            except Exception as e:
                info['cache_error'] = str(e)

        return info
