import json
import os

import requests

API_URL = os.getenv("SILICONFLOW_API_URL", "https://api.siliconflow.cn/v1/chat/completions")
API_KEY = os.getenv("SILICONFLOW_API_KEY", "")
CHAT_MODEL = os.getenv("CHAT_MODEL", "deepseek-ai/DeepSeek-V4-Flash")


class SiliconFlowClient:
    """SiliconFlow Chat Completions 流式客户端。"""

    def __init__(self, api_url: str = API_URL, api_key: str = API_KEY, model: str = CHAT_MODEL):
        self.api_url = api_url
        self.api_key = api_key
        self.model = model
        self.headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": "application/json",
            "Accept": "text/event-stream",
        }

    def build_payload(self, messages, stream: bool = True, temperature: float = 0.3, max_tokens: int = 4096):
        return {
            "model": self.model,
            "messages": messages,
            "stream": stream,
            "temperature": temperature,
            "max_tokens": max_tokens,
        }

    def stream_chat(self, payload) -> tuple[str | None, str | None]:
        if not self.api_key.strip():
            return None, "尚未配置 SILICONFLOW_API_KEY，可使用本地查书模式。"
        full_content = ""
        try:
            response = requests.post(self.api_url, headers=self.headers, json=payload, stream=True, timeout=(10, 60))

            if response.status_code != 200:
                print(f"❌ API请求失败: {response.status_code}")
                error_msg = f"请求失败: {response.status_code} - {response.text}"
                if "max_prompt_tokens" in response.text:
                    error_msg = "抱歉，查询内容过长，请尝试更具体的问题或分多次查询。"
                return None, error_msg

            print("📡 接收流式响应...")
            for chunk in response.iter_lines():
                if not chunk:
                    continue

                decoded_chunk = chunk.decode("utf-8").strip()
                if not decoded_chunk or decoded_chunk == "data: [DONE]":
                    continue

                if decoded_chunk.startswith("data:"):
                    json_str = decoded_chunk[5:].strip()
                    try:
                        data = json.loads(json_str)
                    except json.JSONDecodeError:
                        continue

                    if "choices" in data and data["choices"]:
                        content = data["choices"][0].get("delta", {}).get("content", "")
                        if content:
                            full_content += content

            return full_content, None

        except requests.RequestException as e:
            print(f"❌ 请求异常: {e}")
            return None, f"请求异常: {e}"

